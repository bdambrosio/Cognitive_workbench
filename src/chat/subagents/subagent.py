"""Base class for the tool subagents.

`recall`, `inspect`/`inspect_external`, and `security` each carried a
private copy of the same control loop — emit one JSON action, dispatch a
primitive, bind the observation to $stepN, repeat until `respond` or the
iteration cap. The copies were made by hand from each other (the module
docstrings still say so), which propagated the design forward once but
propagated no improvement backward. This class is the single definition.

Subclasses supply what genuinely differs:

    label            name for logs, answer wording, and trace filename
    max_iters        iteration cap
    system_prompt()  the static system prompt (stable across iterations,
                     so the backend's prefix cache hits)
    primitives()     ordered {tool name: callable(action) -> observation}
    precheck()       optional early guards (empty query, missing root)

Deliberately NOT shared: the primitive implementations. `recall` reads a
gitignored world directory while `inspect` reads a git checkout and uses
`git ls-files` / `git check-ignore` / ripgrep. Pointing recall at the
git-aware versions would make it blind to every memory file it exists to
read — the memory dir matches `scenarios/*/` in .gitignore. Same three
verb names, deliberately different implementations.

Also not shared: the main chat ReAct loop in `react.py`. It carries
$stepN resolution across tools, citation tracking, affect signalling,
image blocks, yield semantics, and an exit_reason contract the concern
layer branches on. Folding it in here is a separate decision that needs
characterization tests on that loop first.
"""

import json
import logging
import time
import uuid
from pathlib import Path
from typing import Any, Callable, Dict, List, Optional

from chat.react import REACT_ACTION_SCHEMA
from utils.json_utils import repair_json_string, unparseable_action_note
from utils.subagent_trace import write_subagent_trace

logger = logging.getLogger(__name__)


class Subagent:
    """One ReAct-shaped investigation loop over a fixed primitive set."""

    label: str = 'subagent'
    max_iters: int = 12
    # 16384 since 2026-09-15 (Bruce). A reasoning model's thinking counts
    # against this ceiling on the hosted route, and an emission cut at the
    # ceiling is paid for and then retried at double: a wasted call each
    # time it bites. A ceiling costs nothing until it is reached.
    max_tokens: int = 16384
    # None -> the model's configured temperature. inspect_external is a
    # subagent, so this sits on the audit path; a literal here is the
    # same silent variable as the one in the ReAct loop.
    temperature: Optional[float] = None

    # Consecutive unparseable emissions tolerated before the loop gives up
    # and reports from the working log. The schema below removes the
    # malformed-shape cause but NOT truncation: a schema-constrained action
    # still gets cut at max_tokens if the model stuffs a huge payload into
    # a field. Observed 2026-08-16 — seven identical retries pasting 300
    # lines of source into `respond.text`, ~6 minutes for zero progress,
    # each one spending an iteration of max_iters.
    max_consecutive_unparseable: int = 3

    # Structured-output constraint on the action emission. All three
    # subagents already prompt for the main loop's shape — {thought, tool,
    # ...args} — so this reuses REACT_ACTION_SCHEMA rather than defining a
    # second one that would drift from it.
    #
    # Added 2026-08-15 after a model swap. The judgement call before that
    # was "not yet": zero unparseable emissions in ~1400 traced iterations
    # since May. That evidence was model-specific. On the first run against
    # Gemma-4-31B the failure mode returned immediately — 9 unparseable
    # emissions in a single 12-iteration call, which burned the whole call.
    # An unbounded denylist of models that happen to emit clean JSON is not
    # a robustness story; the schema makes it structural. _ChatBackend
    # applies it on local engines only and skips it on cloud paths.
    response_schema: Optional[Dict[str, Any]] = REACT_ACTION_SCHEMA

    # Ceiling on the reasoning effort a subagent inherits from its
    # character. A character baseline reaches EVERY emission, and almost
    # none of a subagent's are the thinking: it picks a primitive, picks a
    # path, emits JSON, and only the final `respond` is synthesis. Measured
    # 2026-08-16 on a cloud reasoning model — one turn made 19 inspect
    # calls of ~5 iterations each, so ~100 of ~130 emissions that turn were
    # a subagent deciding which file to read, all at effort=high. Cloud
    # reasoning tokens are billed and not returned, so the whole cost
    # surfaced as latency with nothing in the logs to account for it.
    #
    # A ceiling, not an override: a character already at or below this
    # keeps its own value, and None (nothing sent) stays None. A subclass
    # whose work really is reasoning can raise its own.
    max_reasoning_effort: Optional[str] = 'low'
    #: Most thinking tokens per model call (local route only), and a
    #: sentence put first in the system prompt telling the model about it.
    #: None for every subagent except a research worker on a task
    #: (chat/subagents/research.py).
    thinking_budget: Optional[int] = None
    effort_note: Optional[str] = None

    # CONTINUATION (2026-09-12, agreed with Jill). A subclass that sets
    # `continuable` and `state_dir` persists its working log when it hits
    # the cap, and its answer ends with a continuation id; a later call with
    # that id resumes the same request from the log for one more round of
    # `max_iters`. Once: a request not done at twice the cap is too big, and
    # splitting it beats a blind second resumption. The whole log is kept,
    # not a summary: the observations that found nothing are what stop the
    # resumed run treading the same ground. Ids are UUIDs so a stale log
    # cannot be resumed by an unrelated request; files older than
    # `state_ttl_s` are removed whenever one is written.
    continuable: bool = False
    state_dir: Optional[Path] = None
    state_ttl_s: float = 6 * 3600.0
    #: One extra emission at the cap, no tool, to report what was found.
    #: Off by default; the code, research and recall subagents turn it on.
    last_word: bool = False

    _EFFORT_RANK = {'low': 1, 'medium': 2, 'high': 3}

    @classmethod
    def _clamp_effort(cls, effort: Optional[str]) -> Optional[str]:
        ceiling = cls.max_reasoning_effort
        if effort is None or ceiling is None:
            return effort
        rank = cls._EFFORT_RANK
        if rank.get(effort, 0) <= rank.get(ceiling, 0):
            return effort
        return ceiling

    def __init__(self, llm_backend, trace_dir: Path, *,
                 reasoning_effort: Optional[str] = None,
                 deadline: Optional[float] = None,
                 unclamped: bool = False):
        """`unclamped` skips `max_reasoning_effort`, so the subagent runs at
        the effort it is given or, given none, the model's main level."""
        self.llm_backend = llm_backend
        self.trace_dir = Path(trace_dir)
        # A backend using model reasoning levels gives a call that names no
        # effort the model's main level, so the ceiling is applied to that
        # level too; otherwise a subagent on GLM would run at high.
        if reasoning_effort is None:
            main = getattr(llm_backend, 'main_reasoning_effort', None)
            reasoning_effort = main() if callable(main) else None
        self.reasoning_effort = (reasoning_effort if unclamped
                                 else self._clamp_effort(reasoning_effort))
        if self.reasoning_effort != reasoning_effort:
            logger.info(
                f"{self.label}: reasoning_effort {reasoning_effort!r} -> "
                f"{self.reasoning_effort!r} (subagent ceiling)")
        self.deadline = deadline
        # Set by run(); present from the start so a caller can read them
        # after a run that ended at precheck.
        self.trace_path = None
        self.exit_reason: Optional[str] = None
        self.steps = 0
        # The most recent image a tool returned (view-image), sent with every
        # later model call of this run, as in the main loop: a retry after a
        # parse failure must still see it. Never written to the log or trace.
        self._image_uri: Optional[str] = None

    def _budget_kw(self) -> Dict[str, Any]:
        # Sent only when set, so a backend without the argument sees the
        # call unchanged.
        if self.thinking_budget is None:
            return {}
        return {'thinking_token_budget': self.thinking_budget}

    def attach_image(self, data_uri: str, label: str = '') -> None:
        """Show this image to the model from the next call on, in place of
        any image attached before."""
        self._image_uri = data_uri

    # -- subclass surface ------------------------------------------------

    def system_prompt(self) -> str:
        raise NotImplementedError

    def primitives(self) -> Dict[str, Callable[[Dict[str, Any]], str]]:
        """Ordered map of tool name to handler. Order is user-visible: it
        drives the `available:` list in the unknown-tool observation."""
        raise NotImplementedError

    def precheck(self, query: str) -> Optional[str]:
        """Return an answer string to short-circuit on (bad query, missing
        root), or None to run the loop."""
        return None

    def answer_suffix(self) -> str:
        """Text appended to the answer by the harness, not the model: what a
        subclass's primitives carried verbatim during the run (code_subagent's
        `cite`). Empty by default. Appended on every exit, because material
        the tool copied is evidence whether or not the model got to respond."""
        return ''

    def budget_exhausted_observation(self) -> str:
        """Observation substituted for a primitive once `deadline` passes.
        Only reached by subagents constructed with a deadline."""
        return (f"ERROR: {self.label} has used its whole time budget and no "
                f"further work will run — respond NOW with what the log "
                f"above already shows, and say plainly which part of the "
                f"question you did not get to.")

    def last_word_note(self) -> str:
        """The note that asks for the last word at the step cap. The default
        mentions cited spans, which only the code subagent carries."""
        return ("NOTE: you are out of steps and no further tool will run. "
                "Report what you found and what you did not get to, and stop: "
                "emit a respond action now. Spans you cited are already "
                "carried into your answer.")

    # -- the loop --------------------------------------------------------

    def continuation_preamble(self) -> str:
        """Placed at the top of the system prompt of a resumed run."""
        return (f"This is a continuation of a request you did not finish. "
                f"Your prior working log follows the query. You have "
                f"{self.max_iters} further steps. Continue from where the "
                f"log stopped; do not repeat work the log already shows.")

    def continuation_state(self) -> Dict[str, Any]:
        """Subclass state to persist beside the log (code_subagent: the
        spans already carried)."""
        return {}

    def restore_continuation_state(self, state: Dict[str, Any]) -> None:
        pass

    @classmethod
    def load_continuation(cls, state_dir: Optional[Path],
                          continue_id: str) -> Optional[Dict[str, Any]]:
        """The persisted state for `continue_id`, removed on read so a
        request is resumed at most once; None when unknown or expired."""
        if not state_dir or not continue_id:
            return None
        path = Path(state_dir) / f"{continue_id}.json"
        if not path.is_file():
            return None
        try:
            state = json.loads(path.read_text(encoding='utf-8'))
        except Exception as e:                                   # noqa: BLE001
            logger.warning(f"continuation {continue_id}: unreadable ({e})")
            state = None
        try:
            path.unlink()
        except OSError:
            pass
        return state

    @staticmethod
    def _resume_log(resume: Dict[str, Any]) -> List[str]:
        """The prior log as a resumed run sees it.

        The file keeps every line as written, so the record still answers
        "what was the model told before it wrote its last word". Only the
        view changes, and the two harness-authored lines are found by the
        indices persisted beside the log, never by matching their text,
        which the model may have quoted back into its own report (Jill,
        2026-09-12). The out-of-steps note is dropped: a resumed run that
        reads it as current responds at once with no new work (chhoto
        2026-09-12, 9 of 9 resumptions). The last word is kept and
        relabelled as an interim report, so the run knows it stopped, why,
        and what it already told the caller."""
        lines = list(resume.get('log_lines') or [])
        marks = resume.get('harness') or {}
        lw = marks.get('last_word')
        if isinstance(lw, int) and 0 <= lw < len(lines) \
                and lines[lw].startswith("LAST WORD: "):
            lines[lw] = ("INTERIM REPORT at the step cap (what you told the "
                         "caller when the steps ran out; the request is not "
                         "finished): " + lines[lw][len("LAST WORD: "):])
        note = marks.get('note')
        if isinstance(note, int) and 0 <= note < len(lines):
            del lines[note]                  # after the relabel: indices shift
        return lines

    def _persist_continuation(self, query: str, log_lines: List[str],
                              harness: Optional[Dict[str, int]] = None
                              ) -> Optional[str]:
        """`harness` names, by index into `log_lines`, the lines this loop
        wrote rather than the model: the out-of-steps note and the last
        word. `_resume_log` uses them."""
        if not (self.continuable and self.state_dir):
            return None
        state_dir = Path(self.state_dir)
        try:
            state_dir.mkdir(parents=True, exist_ok=True)
            now = time.time()
            for old in state_dir.glob('*.json'):
                try:
                    if now - old.stat().st_mtime > self.state_ttl_s:
                        old.unlink()
                except OSError:
                    pass
            cid = uuid.uuid4().hex
            (state_dir / f"{cid}.json").write_text(json.dumps({
                'query': query, 'log_lines': log_lines,
                'harness': harness or {},
                'state': self.continuation_state(), 'created': now,
            }), encoding='utf-8')
            return cid
        except Exception as e:                                   # noqa: BLE001
            logger.warning(f"{self.label}: continuation not persisted: {e}")
            return None

    def run(self, query: str, resume: Optional[Dict[str, Any]] = None) -> str:
        early = self.precheck(query)
        if early is not None:
            return early

        sys_prompt = self.system_prompt()
        if self.effort_note:
            sys_prompt = self.effort_note + "\n\n" + sys_prompt
        if resume is not None:
            sys_prompt = self.continuation_preamble() + "\n\n" + sys_prompt
            self.restore_continuation_state(resume.get('state') or {})
        prims = self.primitives()
        available = ', '.join(list(prims) + ['respond'])
        user_prefix = f"Query: {query.strip()}\n\n## Working log\n"
        log_lines: List[str] = self._resume_log(resume) if resume else []
        iters: List[Dict[str, Any]] = []

        def _build_user_msg() -> str:
            body = user_prefix + ('\n'.join(log_lines) + '\n' if log_lines
                                  else '')
            return body + '\nEmit next action:\n'

        def _user_content() -> Any:
            """The user message, with the attached image when there is one
            (text first, then the image, the order vLLM expects)."""
            text = _build_user_msg()
            if self._image_uri is None:
                return text
            return [{'type': 'text', 'text': text},
                    {'type': 'image_url', 'image_url': {'url': self._image_uri}}]

        answer = ''
        exit_reason = 'max_iters'
        consecutive_unparseable = 0
        last_unparseable_truncated = False
        # BUDGET FOR ONE ACTION EMISSION, raised once when the model is cut
        # off mid-emission. Mirrors the main ReAct loop: the corrective note
        # below steers a model that overran a payload field, and cannot steer
        # one whose reasoning consumed the whole budget and left nothing for
        # the action. Retrying that at the same ceiling spends an attempt to
        # hit the same wall — measured 2026-08-28, three consecutive
        # `finish=length` emissions here exhausting the retry budget in ~3
        # minutes for no progress. Reset on any emission that parses.
        budget = self.max_tokens
        for i in range(self.max_iters):
            self.steps_left = self.max_iters - i - 1    # after this one
            messages = [
                {'role': 'system', 'content': sys_prompt},
                {'role': 'user', 'content': _user_content()},
            ]
            try:
                raw = self.llm_backend.chat(
                    messages, max_tokens=budget,
                    temperature=self.temperature,
                    reasoning_effort=self.reasoning_effort,
                    response_schema=self.response_schema,
                    **self._budget_kw())
            except Exception as e:
                logger.warning(
                    f"{self.label}: llm call failed at iter {i+1}: {e}")
                answer = f"({self.label}: llm error at iter {i+1}: {e})"
                exit_reason = 'llm_error'
                break

            action = repair_json_string(raw or '')
            action = action if isinstance(action, dict) else None
            iter_rec: Dict[str, Any] = {'raw': raw, 'action': action}
            iters.append(iter_rec)
            if action is None:
                # Steer the retry by WHY the parse failed. "Unparseable"
                # alone reads as bad JSON, so a model cut off mid-payload
                # re-emits the same oversized action verbatim.
                truncated = getattr(self.llm_backend, 'last_finish_reason',
                                    None) in ('length', 'max_tokens')
                consecutive_unparseable += 1
                last_unparseable_truncated = truncated
                if truncated and budget == self.max_tokens:
                    budget *= 2
                    logger.warning(
                        f"{self.label}: cut off at {self.max_tokens} tokens; "
                        f"retrying at {budget}")
                logger.warning(
                    f"{self.label}: unparseable emission at iter {i+1} "
                    f"({consecutive_unparseable}/"
                    f"{self.max_consecutive_unparseable}, "
                    f"finish={getattr(self.llm_backend, 'last_finish_reason', None)})")
                iter_rec['observation'] = '(unparseable)'
                if consecutive_unparseable >= self.max_consecutive_unparseable:
                    exit_reason = 'format_failed'
                    break
                log_lines.append("NOTE: " + unparseable_action_note(truncated))
                continue
            consecutive_unparseable = 0
            budget = self.max_tokens

            tool = action.get('tool')
            if tool is None:
                # Parsed, but not an action. Observed 2026-08-16 on a cloud
                # model with no schema constraint: it emitted its ANSWER as
                # JSON — {"text": ...}, {"creation_occurrences": ...} — and
                # once it decided the tools were broken, {"error": ...}.
                #
                # The old reply was "unknown tool None", which names nothing
                # the model can act on and reads as a tool failure rather
                # than a format slip. That mattered: 160 of 217 observations
                # in one run were this error, and the model concluded from
                # the density that its file reads were returning nothing —
                # they never were, not once. Say what is wrong and how to
                # deliver an answer, so a format slip cannot compound into a
                # belief that the primitives are dead.
                keys = ', '.join(sorted(action)[:6]) or '(none)'
                obs = (f"ERROR: that was valid JSON but not an action — it "
                       f"has no `tool` field (keys: {keys}). Every emission "
                       f"must name one of: {available}. Your primitives are "
                       f"working; this is a formatting problem, not a tool "
                       f"failure. To deliver a finished answer, put it in "
                       f"the `text` field of a respond action: "
                       f'{{"thought": "<terse>", "tool": "respond", '
                       f'"text": "<your answer>"}}')
                iter_rec['observation'] = obs
                log_lines.append(f"ACTION {i+1}: {json.dumps(action)}")
                log_lines.append(f"$step{i+1}:")
                log_lines.append(obs)
                log_lines.append('')
                continue

            if tool == 'respond':
                # EMPTY MUST STAY EMPTY. This was `or '(no answer)'`, and
                # that sentinel is a NON-EMPTY string, so the caller's guard
                # (`if not text: return 'EMPTY: ...'`, react.py) could never
                # fire — the parent was handed a cheerful `OK: (no answer)`.
                # Observed 2026-08-23: a subagent read METHOD.md in full
                # across four `read` calls, emitted a respond carrying no
                # `text`, and its parent was told the read had SUCCEEDED and
                # returned nothing. 14 of 29 inspect calls that run; the
                # parent spent two legs re-asking a tool reporting OK, then
                # yielded blocked. A subagent that answers nothing has to say
                # so in the one place that checks, which is emptiness.
                answer = str(action.get('text', '') or '').strip()
                exit_reason = 'respond'
                iter_rec['observation'] = '(respond)'
                break

            binding = f'$step{i+1}'
            if self.deadline is not None and time.monotonic() >= self.deadline:
                # Refuse the primitive, not the answer: the model still gets
                # a turn to report what it has, and the iteration cap ends
                # the loop if it asks for more anyway. Not silent — a
                # truncated survey the caller believes is complete is worse
                # than a short one that says so.
                logger.warning(
                    f"{self.label}: time budget spent at iter {i+1}; "
                    f"refusing further work")
                obs = self.budget_exhausted_observation()
            else:
                handler = prims.get(tool)
                if handler is None:
                    obs = (f"ERROR: unknown tool {tool!r}; "
                           f"available: {available}")
                else:
                    obs = handler(action)

            iter_rec['observation'] = obs
            log_lines.append(f"ACTION {i+1}: {json.dumps(action)}")
            log_lines.append(f"{binding}:")
            log_lines.append(obs)
            log_lines.append('')

    # Per-observation and total caps on salvaged evidence. Sized so grep hits
    # survive whole — they are short, one file:line per row, and they are what
    # a caller most needs — while a long file read is trimmed. The caller can
    # always read a file again; it cannot re-run a search it never saw.
        if exit_reason == 'max_iters' and not answer and self.last_word:
            # THE LAST WORD. One more emission, no tool: report what was
            # found and what was not reached. Reporting only — a model in
            # extraction mode will spend an ambiguous free step on one more
            # read, so the note says no tool will run. A non-respond falls
            # through to the machine salvage below. Not counted against a
            # continuation's steps: the synthesis becomes the last log item.
            harness_marks = {'note': len(log_lines)}
            log_lines.append(self.last_word_note())
            # The shape is constrained, not just requested: on the first
            # live check the model answered the note with one more read.
            last_word_schema = {
                "type": "object",
                "properties": {
                    "thought": {"type": "string", "maxLength": 4000},
                    "tool": {"type": "string", "enum": ["respond"]},
                    "text": {"type": "string"},
                },
                "required": ["thought", "tool", "text"],
                "additionalProperties": False,
            } if self.response_schema is not None else None
            try:
                raw = self.llm_backend.chat(
                    [{'role': 'system', 'content': sys_prompt},
                     {'role': 'user', 'content': _user_content()}],
                    max_tokens=self.max_tokens, temperature=self.temperature,
                    reasoning_effort=self.reasoning_effort,
                    response_schema=last_word_schema,
                    **self._budget_kw())
            except Exception as e:                               # noqa: BLE001
                logger.warning(f"{self.label}: last-word call failed: {e}")
                raw = ''
            action = repair_json_string(raw or '')
            action = action if isinstance(action, dict) else None
            iters.append({'raw': raw, 'action': action,
                          'observation': '(last word)'})
            text = (str(action.get('text', '') or '').strip()
                    if action and action.get('tool') == 'respond' else '')
            if text:
                answer = (f"({self.label}: hit the step cap; reporting what "
                          f"was found)\n" + text)
                harness_marks['last_word'] = len(log_lines)
                log_lines.append(f"LAST WORD: {text}")
            else:
                answer = (f"({self.label}: hit max iterations without responding; "
                          f"consider narrowing the query)"
                          + self._salvage(iters))
            if resume is None:
                cid = self._persist_continuation(query, log_lines, harness_marks)
                if cid:
                    carried = len(self.continuation_state().get('cited') or [])
                    answer += (f"\n\n(stopped at step {self.max_iters} with "
                               f"{carried} span(s) carried; to continue this "
                               f"request for {self.max_iters} more steps, call "
                               f"this tool again with `continue: \"{cid}\"`. "
                               f"Once only.)")
        elif exit_reason == 'max_iters' and not answer:
            answer = (f"({self.label}: hit max iterations without responding; "
                      f"consider narrowing the query)"
                      + self._salvage(iters))
        elif exit_reason == 'format_failed' and not answer:
            cause = ("the answer was too large to emit — ask for a summary or "
                     "a narrower line range rather than raw content"
                     if last_unparseable_truncated
                     else "it could not emit valid JSON")
            answer = (f"({self.label}: gave up after "
                      f"{self.max_consecutive_unparseable} consecutive "
                      f"unparseable emissions; {cause}.)"
                      + self._salvage(iters))

        suffix = self.answer_suffix()
        if suffix:
            answer = (answer or '') + suffix
        #: Where this call's trace was written; None if the write failed.
        self.trace_path = write_subagent_trace(
            self.trace_dir, self.label, query, iters, answer, exit_reason)
        #: How the loop ended ('respond', 'max_iters', ...) and how many
        #: model emissions it made, for a caller that runs several legs.
        self.exit_reason = exit_reason
        self.steps = len(iters)
        return answer

    _SALVAGE_PER_OBS = 600
    _SALVAGE_TOTAL = 5000

    def _salvage(self, iters: List[Dict[str, Any]]) -> str:
        """Return what the loop actually found, for the paths that end without
        an answer.

        WHY THIS EXISTS. A subagent that runs out of iterations used to return
        only a diagnostic and discard its working log. Observed 2026-08-23 on
        the first real engagement: an `inspect_external` call searching for a
        sentiment module hit the grep result

            repositories/chat.py:36: from app.services.sentiment import ...

        at iteration 3 of 12, kept working, exhausted its budget, and reported
        "hit max iterations without responding". The parent — hearing nothing
        from that call and nothing contradicting it from the others — published
        a finding that no sentiment scorer existed. One did.

        The search was not the failure. The failure was that a loop which
        found the answer threw it away on the way out, which is the same shape
        as procedure dying in a capped observation and a report dying in an
        unsaved canvas render.

        Chronological, not most-recent-first: the useful hit was iteration 3 of
        12, so recency is the wrong heuristic for which evidence mattered.
        """
        rows: List[str] = []
        used = 0
        for n, it in enumerate(iters, 1):
            obs = str(it.get('observation') or '').strip()
            if not obs or obs.startswith('ERROR:') or obs == '(last word)':
                continue
            if len(obs) > self._SALVAGE_PER_OBS:
                obs = obs[:self._SALVAGE_PER_OBS].rstrip() + ' …[trimmed]'
            if used + len(obs) > self._SALVAGE_TOTAL:
                rows.append(f"…[{len(iters) - n + 1} further observations "
                            f"omitted for length]")
                break
            rows.append(f"  step {n}: {obs}")
            used += len(obs)
        if not rows:
            return ''
        return ("\n\nPARTIAL — what this call did find before it ran out, "
                "unsummarised:\n" + "\n".join(rows))

