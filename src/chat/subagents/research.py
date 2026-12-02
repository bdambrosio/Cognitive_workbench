"""The research worker: one question, a fixed step count, tools that only
read or compute.

Reached through `dispatch` with `run: "research"` (chat/background.py), so
it runs on a thread while the dispatching turn carries on. It is a
`Subagent` like recall and inspect; what differs is that its primitives are
not written here. The caller hands it a map of tools, and background.py
builds that map from the discovered tools that declare `read_only: true` in
their Skill.md, plus the vault tool and the two read-only subagents, recall
and inspect.

The worker has no persona, no memory of the conversation and no way to
send, display or dispatch: none of those tools is in the map, and a tool
that is not in the map is refused by the loop in `Subagent.run`. The one
thing it can store is a vault note under its own name (see background.py).

Why it exists (trial of 2026-11-27): three `search-web` dispatches found
about thirteen papers on one question, and no figure in the synthesis had
been checked against the paper it came from, because `search-web` returns a
model's summary of its sources and cannot read a page. This worker can call
a search tool and then read the page, and its report format separates what
it read from what it was only told.
"""

import re
from pathlib import Path
from typing import Any, Callable, Dict, Optional, Tuple

from chat.subagents.subagent import Subagent

#: Characters of one observation kept in the worker's log when there is no
#: workspace to hold the rest.
MAX_OBSERVATION_CHARS = 12000
#: With a workspace, a result up to this size is shown whole in the log; a
#: longer one is shown up to SHOWN_CHARS and the worker reads the rest from
#: its Note.
INLINE_CHARS = 6000
SHOWN_CHARS = 3000
#: Most that one `read` returns.
READ_CHARS = 8000

#: A research worker on a task (not an inline dispatch) is not held to the
#: subagent ceiling: it runs at the effort it is given or, under
#: `reasoning_levels: model`, the model's main level. Its thinking is capped
#: at THINK_BUDGET tokens per call and THINK_NOTE goes in its system prompt.
#: The cap is vLLM's `thinking_token_budget`, sent on the local route only;
#: on another server or a cloud route the note describes a cap that may not
#: exist. "Set to high" is deliberate: the note is what was measured, at
#: medium, which on the Qwen template adds no sentence of its own.
#: Measured 2026-12-01 on replays of one worker's final report: at the
#: ceiling (low) it misreported a figure 5 times in 5; at medium with this
#: note and cap, 1 in 12. The note must name the cap: a shorter note
#: ("Think for 3000 tokens maximum...") cut thinking to a few hundred
#: tokens and the error returned in 8 of 10.
THINK_BUDGET = 3072
THINK_NOTE = ("Reasoning effort is set to high. Your thinking is limited to "
              "about 3,000 tokens per step, and thinking past that is cut "
              "off. Spend it on the decisions that matter, check each claim "
              "against the evidence, and stop thinking once the next action "
              "is clear.")


class ResearchSubagent(Subagent):
    label = 'research'
    max_iters = 12
    # At the cap the worker gets one more emission to report what it has,
    # in place of the machine salvage of trimmed observations.
    last_word = True

    def __init__(self, tools: Dict[str, Tuple[str, Callable[[Dict[str, Any]], str]]],
                 llm_backend, trace_dir: Path, *,
                 reasoning_effort: Optional[str] = None,
                 name: Optional[str] = None,
                 workspace=None,
                 deadline: Optional[float] = None,
                 legs_left: int = 0,
                 can_ask: bool = True,
                 bench: bool = False,
                 think: bool = False):
        """`tools` maps a tool name to (catalog entry, handler). The handler
        takes the emitted action and returns an OK:/EMPTY:/ERROR: observation.
        `name` is the worker's name in the vault, given only when the vault
        tool is among its tools. `workspace` is the worker's private Notes
        store (chat/subagents/workspace.py). `legs_left` is how many further
        legs the task may run after this one. `bench` gives the method and
        answer form for work judged by a measure (chat/background.py).
        `think` applies THINK_BUDGET and THINK_NOTE."""
        super().__init__(llm_backend, trace_dir, reasoning_effort=reasoning_effort,
                         deadline=deadline, unclamped=think)
        if think:
            self.thinking_budget = THINK_BUDGET
            self.effort_note = THINK_NOTE
        self._tools = tools
        self._name = name
        self._ws = workspace
        self._legs_left = legs_left
        self._can_ask = can_ask
        self._bench = bench
        #: Set by the `ask` primitive: a question for the dispatching agent.
        self.question: Optional[str] = None
        #: True once the worker was refused a tool because its time was up.
        self.hit_deadline = False

    def budget_exhausted_observation(self) -> str:
        self.hit_deadline = True
        if self._legs_left:
            return ("ERROR: this leg has used its time and no further tool will "
                    "run in it. Another leg will follow from your notes. Respond "
                    "NOW with what is established, what is still to do and which "
                    "Notes matter, with the Note id of each quotation you mean "
                    "to use.")
        return super().budget_exhausted_observation()

    def precheck(self, query: str) -> Optional[str]:
        if not self._tools:
            return "(research: no tools are available to this worker)"
        return None

    def last_word_note(self) -> str:
        if self._legs_left:
            return ("NOTE: you are out of steps for this leg and no further "
                    "tool will run in it. Another leg will follow and will be "
                    "given your named notes, the index of your Notes and what "
                    "you write now, but not this log. Emit a respond action "
                    "now saying what is established, what is still to do and "
                    "which Notes matter, with the Note id of each quotation "
                    "you mean to use.")
        return ("NOTE: you are out of steps and no further tool will run. "
                "Emit a respond action now, in the answer form: the findings "
                "you verified, what you could not verify, and what you did "
                "not reach.")

    # -- primitives ----------------------------------------------------------

    def _resolve(self, action: Dict[str, Any]) -> Dict[str, Any]:
        """The action with any argument that is exactly a Note id replaced by
        that Note's text."""
        from chat.subagents.workspace import NOTE_ID
        out = dict(action)
        for k, v in action.items():
            if k in ('thought', 'tool') or not isinstance(v, str):
                continue
            if NOTE_ID.fullmatch(v.strip()):
                text = self._ws.text(v.strip())
                if text is not None:
                    # The Note holds the observation as it was returned; the
                    # tool is given the content without the status prefix.
                    out[k] = re.sub(r'^(?:OK|EMPTY): ', '', text, count=1)
        return out

    def _kept(self, tool: str, action: Dict[str, Any], obs: str) -> str:
        """Store one tool result as a Note and return what the log shows."""
        asked = next((str(action[k]) for k in ('query', 'url', 'path', 'expression')
                      if isinstance(action.get(k), str)), '')
        try:
            nid = self._ws.store(obs, tool, asked)
        except Exception as e:                                   # noqa: BLE001
            return obs[:MAX_OBSERVATION_CHARS] + f"\n[not stored as a Note: {e}]"
        if len(obs) <= INLINE_CHARS:
            return f"{obs}\n[{nid}]"
        return (obs[:SHOWN_CHARS].rstrip()
                + f"\n[{nid}: {len(obs):,} chars in all; the first "
                  f"{SHOWN_CHARS:,} are shown. Read more with "
                  f'{{"tool": "read", "note": "{nid}", "start": {SHOWN_CHARS}}}]')

    def _read(self, action: Dict[str, Any]) -> str:
        text = self._ws.text(str(action.get('note') or '').strip())
        if text is None:
            return (f"ERROR: no Note {action.get('note')!r} in your workspace; give a "
                    f"Note id, or the name of a note you wrote")
        try:
            start = max(0, int(action.get('start') or 0))
        except (TypeError, ValueError):
            return "ERROR: `start` must be a whole number of characters"
        part = text[start:start + READ_CHARS]
        if not part:
            return f"EMPTY: that Note has {len(text):,} chars; nothing at {start:,}"
        more = len(text) - (start + len(part))
        return (f"OK: [{action.get('note')} chars {start:,} to {start + len(part):,} "
                f"of {len(text):,}]\n{part}"
                + (f"\n[{more:,} more; continue with start {start + len(part)}]"
                   if more > 0 else ''))

    def _search(self, action: Dict[str, Any]) -> str:
        query = str(action.get('query') or '').strip()
        if not query:
            return "ERROR: search needs a `query`"
        try:
            hits = self._ws.search(query)
        except Exception as e:                                   # noqa: BLE001
            return f"ERROR: search failed: {e}"
        if not hits:
            return "EMPTY: nothing in your workspace matches"
        return "OK: " + "\n\n".join(
            f"[{nid}, similarity {score:.2f}]\n{passage}" for nid, score, passage in hits)

    def _write(self, action: Dict[str, Any]) -> str:
        name = str(action.get('name') or '').strip()
        content = str(action.get('content') or '').strip()
        if not name or not content:
            return "ERROR: write needs a `name` and `content`"
        try:
            self._ws.write(name, content)
        except Exception as e:                                   # noqa: BLE001
            return f"ERROR: note not written: {e}"
        return f"OK: your note {name!r} now holds {len(content):,} chars"

    def _ask(self, action: Dict[str, Any]) -> str:
        question = str(action.get('question') or '').strip()
        if not question:
            return "ERROR: ask needs a `question`"
        self.question = question
        return ("OK: your question is recorded and will be put to the agent "
                "that dispatched you when this leg ends. End the leg now: emit "
                "respond with what is established so far, with the Note id of "
                "each quotation you mean to use, and what you will do if no "
                "answer comes.")

    def primitives(self) -> Dict[str, Callable[[Dict[str, Any]], str]]:
        if self._ws is None:
            def capped(handler):
                def run(action: Dict[str, Any]) -> str:
                    obs = handler(action)
                    if len(obs) > MAX_OBSERVATION_CHARS:
                        obs = (obs[:MAX_OBSERVATION_CHARS].rstrip()
                               + f"\n[cut at {MAX_OBSERVATION_CHARS} characters of "
                                 f"{len(obs)}; ask for a narrower part if the tool "
                                 f"allows it]")
                    return obs
                return run
            return {name: capped(handler) for name, (_, handler) in self._tools.items()}

        def kept(name, handler):
            def run(action: Dict[str, Any]) -> str:
                return self._kept(name, action, handler(self._resolve(action)))
            return run
        prims = {name: kept(name, handler) for name, (_, handler) in self._tools.items()}
        prims.update({'read': self._read, 'search': self._search,
                      'write': self._write})
        if self._can_ask:
            prims['ask'] = self._ask
        return prims

    def system_prompt(self) -> str:
        catalog = "\n".join(f"- {entry}" for entry, _ in self._tools.values())
        vault = "" if not self._name else f"""

## Your name and the vault

Your name is {self._name}. You can read and search the whole vault. A note you write is stored under `CW/{self._name}/`, and the result of the write gives its full path. Other workers have their own names and areas, so a note under another worker's name was written by that worker. Write a note only for material the dispatching agent should keep in full. After GAPS in your answer, add a heading NOTES WRITTEN with the path of every note you wrote, or "none"."""
        return self._prompt(catalog) + vault + self._workspace_prompt()

    def _workspace_prompt(self) -> str:
        if self._ws is None:
            return ""
        text = """

## Your workspace

Every tool result is kept whole as a Note in a workspace that only you can see. The result shown to you ends with its Note id in square brackets. A long result is shown only in part; the rest is in its Note.

- `{"thought": "<one terse sentence>", "tool": "read", "note": "<Note id, or the name of a note you wrote>", "start": <character position, optional>}` — read a Note, up to 8,000 characters from `start`.
- `{"thought": "<one terse sentence>", "tool": "search", "query": <string>}` — find passages by meaning across all your Notes and your own notes.
- `{"thought": "<one terse sentence>", "tool": "write", "name": <short name>, "content": <string>}` — keep a note of your own: a plan, or findings so far. Writing a name again replaces that note.
- `{"thought": "<one terse sentence>", "tool": "ask", "question": <string>}` — put a question to the agent that dispatched you, when you cannot go on without its answer. The leg ends and you are started again with the answer.

Where a tool takes text as an argument, you may give a Note id in place of the text and the tool receives that Note's text.

A quotation in your answer must come from a Note. After you answer, a program compares each QUOTE line with your Notes and reports any that is not found in them.

The workspace is deleted when your task ends. What is to be kept goes in your answer."""
        if not self._can_ask:
            # A worker run inside a turn has nobody waiting to answer.
            text = "\n".join(ln for ln in text.split("\n")
                             if '"tool": "ask"' not in ln)
        return text

    def _prompt(self, catalog: str) -> str:
        if self._legs_left:
            steps = (f"You have {self.max_iters} steps in this leg. Each step is one "
                     f"action. If the question needs more than that, do not cut the "
                     f"work short: when the steps run out you are asked for an interim "
                     f"report and another leg starts from your own notes. `respond` "
                     f"ends the whole task, so use it when the answer is complete or "
                     f"you can get no further. The exceptions are a `respond` you "
                     f"are told to give because steps or time ran out, and one "
                     f"that follows `ask`: those end only the leg.")
        else:
            steps = (f"You have {self.max_iters} steps. Each step is one action. Keep "
                     f"the last step for `respond`.")
        alone = ("You have no memory of earlier conversations. Work from the query "
                 "alone" + ("; if you cannot go on without a decision from the agent "
                            "that dispatched you, use `ask`." if self._can_ask and self._ws is not None
                            else ", and there is nobody to ask."))
        method, form = (_BENCH_METHOD, _BENCH_FORM) if self._bench else (_METHOD, _FORM)
        return f"""You are a research worker. Another agent has given you one question and will combine your answer with the answers of other workers. {alone}

{steps}

{method}## Tools

Every emission is one JSON object: `{{"thought": "<one terse sentence>", "tool": "<name>", ...arguments}}`.

{catalog}
- `{{"thought": "<one terse sentence>", "tool": "respond", "text": "<your answer>"}}` — deliver the answer and stop.

## Observation format

Each result starts with `OK:` (the tool worked; content follows), `EMPTY:` (the tool ran and found nothing) or `ERROR:` (the tool failed; do not repeat the same call). A result is shown as `$stepN`. That name is a label only. Where a tool's description says an argument may be a `$stepN` binding, that does not apply to you: pass the text itself.

{form}Write "none" under a heading that has no entries."""

# The method and answer form of a worker that reads sources.
_METHOD = "## Method\n\n- Find sources that bear on the question. Read a source before you rely on it. A tool that returns a model's summary of what it found does not count as reading the source: confirm a figure or a quotation from such a summary by reading the page or document with a tool that returns its own text.\n- Report a claim as a finding only with a quotation copied exactly from text that one of your tools returned from the source. Do not quote from memory. Do not correct or shorten a quotation.\n- A figure or claim given in the query, including anything under \"Unverified leads:\", is not a source: confirm it by reading a source, or put it under UNVERIFIED.\n- A claim whose source you could not read goes under UNVERIFIED, with where the claim came from and why you could not confirm it.\n- When few steps are left, stop searching and report. Do not repeat a call that returned ERROR.\n\n"
_FORM = '## Answer form\n\nPut this in the `text` of `respond`:\n\nFINDINGS\n1. CLAIM: <one sentence>\n   QUOTE: "<exact words from the source>"\n   SOURCE: <URL, file path or memory file>\n\nUNVERIFIED\n- <claim> — <where it came from, and why it is not confirmed>\n\nGAPS\n- <a part of the question you did not answer, and why>\n\n'

# The method and answer form of a worker whose result is judged by a measure:
# a command run on its copy of the files, and perhaps a rubric. The harness
# runs the measure again when the task ends (MEASURE CHECK), so the RESULT
# here is the worker's word until then.
_BENCH_METHOD = """## Method

- The folder you were given is the original, and you cannot change it. First copy the whole folder into `$SCRATCH` (`cp -r . "$SCRATCH"/ 2>/dev/null; true`; files hidden from you are not copied) and change only the copy.
- The measure reads the files in the directory named by `$TARGET`. Run it on the original first, with `TARGET` set to the folder (`"$PWD"`), and record what it says: that is the baseline. Run it on your version with `TARGET` set to `$SCRATCH`.
- Change only what the query allows. If a change reaches code outside that, say so under CHANGES.
- Run the measure after each change. Keep the version the measure rates best; undo a change that makes it worse.
- Stop when the condition you were given is met, or when few steps are left, and report. Do not repeat a call that returned ERROR.
- Report what the measure printed, as it printed it. Do not describe a result the measure did not show.

"""
_BENCH_FORM = """## Answer form

Put this in the `text` of `respond`:

BASELINE
<what the measure printed for the original>

RESULT
<what the measure printed for your best version>

FILES
- <each changed file, by its path under $SCRATCH>

CHANGES
- <what you changed and why, including anything outside what the query allowed>

GAPS
- <what you did not try or could not finish, and why>

"""
