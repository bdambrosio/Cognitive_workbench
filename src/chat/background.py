"""Background results and Bruce's schedule (agreed with Jill, 2026-10-01).

BACKGROUND RESULTS. The `dispatch` action runs `inspect`, `search-web` or a
`research` worker on a thread and returns at once with the label the agent
gave it; her turn continues. A research worker (chat/subagents/research.py,
2026-11-27) is a separate subagent with 12 steps. Its tools are the
discovered tools whose Skill.md declares `read_only: true`, plus recall and
inspect, and `obsidian`. `obsidian` is the one tool a worker has that
writes: each worker is named `<character>-worker-<label>` and the vault tool
places its notes in `CW/<that name>/`, so a note shows which worker wrote it.
`tools` on the dispatch narrows the list for one worker. Each finished
result, or its failure, is held until no dispatch is still running
(2026-11-27), so results dispatched together arrive together. A dispatch
still running after MAX_JOB_SECONDS is delivered as a failure and no longer
holds the others back; what its thread returns later is discarded. The held
results are then added to the input of her next turn of any kind (a user
turn, a sensor turn, a peer message, a concern fire, a scheduled item), each
tagged with its label and what was asked, and delivered exactly once: they
are taken out of the holding list when that turn starts, whether the turn
then speaks or stays silent.
The last finish also wakes her (2026-10-01, Bruce's question, Jill agreed): it
puts one `background` message in her inbox unless one is already waiting there,
and when the loop reaches it, with autonomy on and results still held, she
gets an autonomous turn on them, addressed to whoever the dispatching turn
was with (for a concern fire, that fire's counterpart), free to stay silent.
If another turn took the results first, the wake-up does nothing.
A worker gets a backend of its own, so its calls never overwrite the main
backend's per-call state (`last_finish_reason`) while a turn reads it.

THE SCHEDULE. Bruce writes `<memory>/schedule.yaml`, a list of items:

    - text: Weekly outreach figures
      at: 2026-10-08 15:00          # local time
      every_hours: 168              # optional; omit for once
      instruction: Report the week's sends and replies from the outreach page.

An item fires at its time, not after an interval since its last fire. The
tick reads the file each pass, so an edit needs no restart. A due
occurrence fires once, with autonomy on; one that came due while she was
down fires late, once, and says so. Each fired occurrence is recorded in
`<memory>/schedule_fired.json` before its turn runs. Her prompt lists the
upcoming items under a heading saying Bruce wrote them, apart from the
concerns she or reflection create.

A QUIET-PERIOD ITEM (Bruce's design, agreed with Jill, 2026-10-04) has
`after_quiet_hours` in place of `at` and `every_hours`:

    - text: Check-in
      after_quiet_hours: 1
      instruction: ...

Its turn comes due when no person (HUMAN_SOURCES) has spoken to her for that
long and its last turn was at least that long ago; this holds from startup.
A turn in which she stays silent changes nothing else, so the next comes one
quiet period later. Once she speaks in one of its turns, the item gives no
further turns until a person speaks to her. "Spoken to her" is a turn from a
person; activity elsewhere on the machine is not seen. The time of its last
turn and of her last remark in one are kept in `schedule_fired.json`.

A TOOL LIMIT (Bruce, 2026-11-19). An item of either kind may carry `tools`,
a list of tool names:

    - text: Morning summary
      at: 2026-10-04 07:00
      every_hours: 24
      tools: [check-email, check-calendar]
      instruction: ...

The turn that item fires can use only the tools listed, and `respond`. Every
other tool, built-in or discovered, is left out of that turn's catalog and
refused if she emits it. `yield` and `dispatch` are refused even when listed,
because each hands work to something that runs after the turn. Her reply in a
limited turn is not copied to the canvas, which would render an image tag in
it. An item without `tools` is not limited. An item whose `tools` is not a list of names is left out, not
run without a limit. The limit is for a turn that reads content written by
strangers, such as mail: it removes the tools that could carry what was read
to anyone but Bruce. It does not cover later turns. Her reply in a limited
turn, and that turn's working log, are in the prompts of later turns, which
are not limited.
"""
from __future__ import annotations

import json
import logging
import re
import threading
import uuid
from datetime import datetime, timedelta
from typing import Any, Dict, List, Optional, Tuple

logger = logging.getLogger(__name__)

#: The tools `dispatch` may run. Each is an existing tool; dispatch changes
#: only when its result arrives.
DISPATCHABLE = ('inspect', 'search-web', 'research')
#: The one tool a research worker has that writes. It is not declared
#: `read_only`; it is given because the vault tool confines every write to
#: `CW/<caller's name>/`, and each worker calls it under its own name.
RESEARCH_VAULT_TOOL = 'obsidian'
#: Built-in tools a research worker also gets. Both are subagents that only
#: read: recall reads her memory directory, inspect reads the repository.
RESEARCH_BUILTINS = {
    'recall': ('`{"thought": "<one terse sentence>", "tool": "recall", "query": <string>}` — '
               "ask a question of the dispatching agent's own memory (conversation "
               "history, reasoning trace, stored memories). Read-only. Returns a "
               "synthesized answer naming the files it read."),
    'inspect': ('`{"thought": "<one terse sentence>", "tool": "inspect", "query": <string>}` — '
                "ask a question of the dispatching agent's own code repository. "
                "Read-only. Returns a synthesized answer with file:line citations."),
}
#: Dispatches running at once. A further dispatch is refused until one ends.
MAX_RUNNING = 3
#: Longest a dispatch may run. Past it the job is delivered as a failure and
#: stops holding back the other results (Jill's amendment, 2026-11-27). Its
#: thread cannot be stopped; whatever it returns later is discarded.
MAX_JOB_SECONDS = 900
SCHEDULE_FILE = 'schedule.yaml'
SCHEDULE_FIRED_FILE = 'schedule_fired.json'
DISPATCH_LOG = 'background_dispatch.jsonl'
#: How many upcoming schedule items the prompt lists.
SCHEDULE_PROMPT_ITEMS = 5
#: The turn sources that are a person talking to her. A scheduled item is told
#: when one of them last spoke (Jill's request, 2026-10-03).
HUMAN_SOURCES = ('User', 'Voice')
#: How many stored turns per source are searched for the last one from a
#: person. Her own messages to that person are stored in the same list.
HUMAN_TURN_LOOKBACK = 200


def _now() -> datetime:
    """Local wall-clock time, naive, as Bruce writes it in the schedule."""
    return datetime.now()


def _parse_at(value: Any) -> Optional[datetime]:
    if isinstance(value, datetime):
        return value.replace(tzinfo=None)
    try:
        return datetime.fromisoformat(str(value).strip())
    except ValueError:
        return None


def _parse_tools(value: Any) -> Tuple[bool, Optional[Tuple[str, ...]]]:
    """An item's `tools` value as (readable, names). Absent is readable and
    means no limit (None). Anything but a list of non-empty strings is not
    readable."""
    if value is None:
        return True, None
    if not isinstance(value, list) or not all(
            isinstance(t, str) and t.strip() for t in value):
        return False, None
    return True, tuple(t.strip() for t in value)


def occurrence_due(at: datetime, every_hours: Optional[float],
                   now: datetime) -> Optional[datetime]:
    """The latest occurrence at or before `now`, or None when none is."""
    if at > now:
        return None
    if not every_hours:
        return at
    step = timedelta(hours=float(every_hours))
    return at + step * int((now - at) / step)


def next_occurrence(at: datetime, every_hours: Optional[float],
                    now: datetime) -> Optional[datetime]:
    """The first occurrence after `now`, or None for a single item past."""
    if at > now:
        return at
    if not every_hours:
        return None
    return occurrence_due(at, every_hours, now) + timedelta(hours=float(every_hours))


class BackgroundMixin:

    # ---- dispatch ---------------------------------------------------------

    def _init_background(self) -> None:
        self._bg_lock = threading.Lock()
        self._bg_running: Dict[str, Dict[str, Any]] = {}
        self._bg_done: List[Dict[str, Any]] = []
        # A `background` message is in the inbox and not yet handled; no
        # second one is queued until it is (state, not a time window).
        self._bg_wake_pending = False
        # Results taken at the start of the current turn; rendered into its
        # input by _build_react_user_prefix.
        self._background_turn_results: List[Dict[str, Any]] = []

    def _bg_log(self, event: Dict[str, Any]) -> None:
        from utils.file_utils import append_jsonl
        try:
            append_jsonl(self._memory_dir() / DISPATCH_LOG,
                         {'at': datetime.now().isoformat(timespec='seconds'), **event})
        except Exception as e:
            logger.warning(f"[{self.character_name}] background log write failed: {e}")

    def _research_tool_names(self) -> List[str]:
        """Every tool a research worker may be given: the discovered tools
        that declare `read_only: true`, then the vault tool, then recall and
        inspect. A tool the scenario omits is left out, built-in or
        discovered."""
        omitted = set(getattr(self, '_omitted_tools', None) or [])
        vault = ([RESEARCH_VAULT_TOOL]
                 if RESEARCH_VAULT_TOOL in self._discovered_tools else [])
        return self._read_only_tools() + [
            t for t in vault + list(RESEARCH_BUILTINS) if t not in omitted]

    def _research_worker_name(self, label: str) -> str:
        """The name a worker has in the vault: its notes go to `CW/<name>/`."""
        return f"{self.character_name}-worker-{label}"

    def _run_dispatch(self, label: str, tool: str, query: str,
                      tools: Any = None) -> str:
        label = str(label or '').strip()
        tool = str(tool or '').strip()
        query = str(query or '').strip()
        if not label:
            return "ERROR: dispatch needs a `label` to tag its result with"
        if tool not in DISPATCHABLE:
            return (f"ERROR: dispatch runs {' or '.join(DISPATCHABLE)}, "
                    f"not {tool!r}")
        if not query:
            return "ERROR: dispatch needs a `query` for the tool"
        worker_tools: Optional[List[str]] = None
        if tool == 'research':
            # The label becomes part of the worker's name and of a vault path.
            if not re.fullmatch(r'[A-Za-z0-9_-]+', label):
                return ("ERROR: the label of a research dispatch may contain only "
                        "letters, digits, hyphens and underscores; it becomes the "
                        "worker's name")
            allowed = self._research_tool_names()
            if tools is None:
                worker_tools = allowed
            elif (not isinstance(tools, list) or not tools
                  or not all(isinstance(t, str) for t in tools)):
                return "ERROR: `tools` must be a list of tool names, or be left out"
            else:
                refused = [t for t in tools if t not in allowed]
                if refused:
                    return (f"ERROR: a research worker cannot be given "
                            f"{', '.join(refused)}; it can be given: "
                            f"{', '.join(allowed)}")
                worker_tools = [t for t in allowed if t in tools]
        elif tools is not None:
            return "ERROR: `tools` applies only to a research dispatch"
        with self._bg_lock:
            if label in self._bg_running:
                return f"ERROR: a dispatch labelled {label!r} is still running"
            if len(self._bg_running) >= MAX_RUNNING:
                return (f"ERROR: {MAX_RUNNING} dispatches are running "
                        f"({', '.join(self._bg_running)}); wait for one to finish")
            turn = getattr(self, '_current_turn', None) or {}
            job = {'id': uuid.uuid4().hex[:8], 'label': label, 'tool': tool,
                   **({'tools': worker_tools, 'narrowed': tools is not None}
                      if worker_tools is not None else {}),
                   'query': query, 'started_at': datetime.now().isoformat(timespec='seconds'),
                   # Whom the dispatching turn was with; the woken turn answers them.
                   'counterpart': (self._counterpart_for_turn(turn['source'])
                                   if turn.get('source') else 'User')}
            self._bg_running[label] = job
        threading.Thread(target=self._bg_worker, args=(job,), daemon=True,
                         name=f"dispatch-{label}").start()
        timer = threading.Timer(
            MAX_JOB_SECONDS, self._bg_finish,
            args=(job, f"ERROR: {tool} did not finish within "
                       f"{MAX_JOB_SECONDS // 60} minutes and was abandoned"))
        timer.daemon = True
        timer.start()
        self._bg_log({'event': 'dispatched', **job})
        return (f"OK: dispatched {label!r} ({tool}); it runs in the background. Its "
                f"result, or its failure, will be in the input of the first turn "
                f"that starts after every dispatch you have running has finished")

    def _bg_run_tool(self, tool: str, query: str, backend) -> str:
        """The tool itself, on its own backend. Returns an OK:/EMPTY:/ERROR:
        observation, as the tool would inside a turn."""
        if tool == 'inspect':
            from pathlib import Path
            from chat.react import _REPO_ROOT
            from chat.subagents.code_subagent import inspect as _inspect
            answer = _inspect(
                query=query,
                repo_root=Path(getattr(self, '_inspect_root', None) or _REPO_ROOT),
                llm_backend=backend,
                trace_dir=self._inspect_traces_dir(),
                reasoning_effort=self._reasoning_effort,
                map_enabled=getattr(self, '_subagent_map', True),
                continue_id=None)
            text = str(answer or '').strip()
            return ('OK: ' + text) if text else 'EMPTY: inspect subagent produced no answer'
        return self._invoke_tool_outside_turn(tool, {'query': query}, backend)

    def _research_traces_dir(self):
        """Where a research worker writes its per-call trace. Beside memory/,
        not under it, so recall does not read worker traces as memory."""
        return self._memory_dir().parent / 'research_traces'

    def _bg_run_research(self, job: Dict[str, Any], backend) -> str:
        """One research worker over the tools named in the job. Every tool
        call the worker makes uses the worker's backend."""
        from chat.subagents.recall import recall as _recall
        from chat.subagents.research import ResearchSubagent

        def args_of(action: Dict[str, Any]) -> Dict[str, Any]:
            return {k: v for k, v in action.items() if k not in ('thought', 'tool')}

        def run_recall(action: Dict[str, Any]) -> str:
            text = str(_recall(
                query=str(action.get('query') or ''),
                memory_dir=self._memory_dir(), llm_backend=backend,
                trace_dir=self._subagent_traces_dir(),
                reasoning_effort=self._reasoning_effort) or '').strip()
            return ('OK: ' + text) if text else 'EMPTY: recall produced no answer'

        builtin = {
            'recall': run_recall,
            'inspect': lambda a: self._bg_run_tool(
                'inspect', str(a.get('query') or ''), backend),
        }
        worker_name = self._research_worker_name(job['label'])
        tools: Dict[str, Any] = {}
        for name in job['tools']:
            if name in RESEARCH_BUILTINS:
                tools[name] = (RESEARCH_BUILTINS[name], builtin[name])
            else:
                tools[name] = (
                    self._render_discovered_tool_entry(name, self._discovered_tools[name]),
                    lambda a, _n=name: self._invoke_tool_outside_turn(
                        _n, args_of(a), backend, character_name=worker_name))
        worker = ResearchSubagent(
            tools, backend, self._research_traces_dir(),
            reasoning_effort=self._reasoning_effort,
            name=worker_name if RESEARCH_VAULT_TOOL in tools else None)
        answer = worker.run(job['query'])
        if worker.trace_path:
            # Delivered with the result, so each quotation in the report can
            # be checked against what the worker's tools returned.
            job['trace'] = str(worker.trace_path)
        text = str(answer or '').strip()
        return ('OK: ' + text) if text else 'EMPTY: research worker produced no answer'

    def _bg_worker(self, job: Dict[str, Any]) -> None:
        try:
            backend = self._make_backend()
            if job['tool'] == 'research':
                obs = self._bg_run_research(job, backend)
            else:
                obs = self._bg_run_tool(job['tool'], job['query'], backend)
        except Exception as e:
            logger.warning(f"[{self.character_name}] dispatch {job['label']!r} raised: {e}")
            obs = f"ERROR: {job['tool']} raised: {e}"
        self._bg_finish(job, obs)

    def _bg_finish(self, job: Dict[str, Any], obs: str) -> None:
        """Move a job from running to held, with its result. Called by the
        job's worker when it ends and by the job's timer at MAX_JOB_SECONDS;
        whichever comes second finds the job gone and does nothing."""
        done = {**job, 'finished_at': datetime.now().isoformat(timespec='seconds'),
                'result': obs}
        with self._bg_lock:
            if self._bg_running.get(job['label']) is not job:
                return
            del self._bg_running[job['label']]
            self._bg_done.append(done)
            # Results are held while any dispatch runs, so only the last
            # finish wakes her.
            wake = not self._bg_running and not self._bg_wake_pending
            if wake:
                self._bg_wake_pending = True
        if wake:
            self._inbox.put({'kind': 'background'})
        self._bg_log({'event': 'finished', 'id': job['id'], 'label': job['label'],
                      'status': obs.split(':', 1)[0], 'chars': len(obs)})

    def _take_background_results(self) -> List[Dict[str, Any]]:
        """Every finished result not yet delivered, removed from the holding
        list: a result reaches exactly one turn. Nothing is delivered while a
        dispatch is still running."""
        with self._bg_lock:
            if self._bg_running:
                return []
            taken, self._bg_done = self._bg_done, []
        for r in taken:
            self._bg_log({'event': 'delivered', 'id': r['id'], 'label': r['label']})
        return taken

    def _running_dispatches(self) -> List[Dict[str, Any]]:
        """Label, tool and start time of each dispatch still running."""
        with self._bg_lock:
            return [{'label': j['label'], 'tool': j['tool'],
                     'started_at': j['started_at']}
                    for j in self._bg_running.values()]

    def _return_background_results(self, results: List[Dict[str, Any]]) -> None:
        """Put results back in the holding list, ahead of any that finished
        since, when the turn they were given to stopped before it ended. A
        wake-up is queued for them unless one is waiting."""
        if not results:
            return
        with self._bg_lock:
            self._bg_done = list(results) + self._bg_done
            wake = not self._bg_running and not self._bg_wake_pending
            if wake:
                self._bg_wake_pending = True
        for r in results:
            self._bg_log({'event': 'returned', 'id': r['id'], 'label': r['label']})
        if wake:
            self._inbox.put({'kind': 'background'})

    def _handle_background_wake(self) -> None:
        """The inbox reached a `background` message. Run a turn on the held
        results unless autonomy is off or another turn already took them."""
        with self._bg_lock:
            self._bg_wake_pending = False
            # A dispatch started since the wake was queued: its finish wakes her.
            held = [] if self._bg_running else list(self._bg_done)
        if not held or not getattr(self, '_autonomy_enabled', False):
            return
        labels = ", ".join(r['label'] for r in held)
        counterpart = held[0].get('counterpart') or 'User'
        text = (f"A task I dispatched has finished: {labels}\n"
                f"Mode: autonomous\n\n"
                f"Its result is under 'Background results' above. Act on it, tell "
                f"{counterpart} if it is worth telling, or stay silent.")
        self._process_user_turn(source=self.character_name, text=text, close=False,
                                autonomous=True, counterpart=counterpart,
                                trigger=f'dispatch: {labels}')

    def _render_background_results(self, results: List[Dict[str, Any]]) -> str:
        lines = ["## Background results (tasks I dispatched; each is shown to me once, here)"]
        for r in results:
            given = (f" (tools: {', '.join(r['tools'])})" if r.get('narrowed') else "")
            lines.append(f"### {r['label']} — {r['tool']}{given}: {r['query']}")
            lines.append(f"(dispatched {r['started_at']}, finished {r['finished_at']}, local "
                         f"time; dispatched in a turn with {r.get('counterpart') or 'User'})")
            if r.get('trace'):
                lines.append(f"(the worker's trace, every tool call and what it "
                             f"returned: {r['trace']})")
            lines.append(r['result'])
            lines.append("")
        return "\n".join(lines)

    # ---- the schedule -----------------------------------------------------

    def _schedule_items(self) -> List[Dict[str, Any]]:
        """Bruce's schedule, parsed; an item that cannot be read is logged and
        left out."""
        f = self._memory_dir() / SCHEDULE_FILE
        if not f.is_file():
            return []
        import yaml
        try:
            raw = yaml.safe_load(f.read_text(encoding='utf-8')) or []
        except Exception as e:
            logger.warning(f"[{self.character_name}] {SCHEDULE_FILE} unreadable: {e}")
            return []
        if not isinstance(raw, list):
            logger.warning(f"[{self.character_name}] {SCHEDULE_FILE} is not a list of items")
            return []
        items = []
        for n, it in enumerate(raw, 1):
            at = _parse_at((it or {}).get('at')) if isinstance(it, dict) else None
            text = str((it or {}).get('text') or '').strip() if isinstance(it, dict) else ''
            every = (it or {}).get('every_hours') if isinstance(it, dict) else None
            try:
                every = float(every) if every not in (None, '') else None
            except (TypeError, ValueError):
                every = -1
            quiet = (it or {}).get('after_quiet_hours') if isinstance(it, dict) else None
            tools_ok, tools = _parse_tools(it.get('tools') if isinstance(it, dict) else None)
            if not tools_ok:
                logger.warning(f"[{self.character_name}] {SCHEDULE_FILE} item {n} left out: "
                               f"`tools` must be a list of tool names")
                continue
            if quiet not in (None, ''):
                try:
                    quiet = float(quiet)
                except (TypeError, ValueError):
                    quiet = -1
                if not text or quiet <= 0 or at is not None or every is not None:
                    logger.warning(f"[{self.character_name}] {SCHEDULE_FILE} item {n} left out: "
                                   f"a quiet-period item needs `text` and a positive "
                                   f"`after_quiet_hours`, and no `at` or `every_hours`")
                    continue
                items.append({'text': text, 'at': None, 'every_hours': None,
                              'after_quiet_hours': quiet, 'tools': tools,
                              'instruction': str(it.get('instruction') or '').strip()})
                continue
            if at is None or not text or (every is not None and every <= 0):
                logger.warning(f"[{self.character_name}] {SCHEDULE_FILE} item {n} left out: "
                               f"it needs `text`, an `at` time, and a positive "
                               f"`every_hours` if any")
                continue
            items.append({'text': text, 'at': at, 'every_hours': every,
                          'after_quiet_hours': None, 'tools': tools,
                          'instruction': str(it.get('instruction') or '').strip()})
        return items

    def _schedule_fired(self) -> Dict[str, str]:
        f = self._memory_dir() / SCHEDULE_FIRED_FILE
        if not f.is_file():
            return {}
        try:
            return json.loads(f.read_text(encoding='utf-8'))
        except Exception as e:
            logger.warning(f"[{self.character_name}] {SCHEDULE_FIRED_FILE} unreadable: {e}")
            return {}

    @staticmethod
    def _schedule_key(item: Dict[str, Any], occurrence: datetime) -> str:
        return f"{item['text']}|{item['at'].isoformat()}|{occurrence.isoformat()}"

    def _due_schedule_item(self, now: Optional[datetime] = None
                           ) -> Optional[Tuple[Dict[str, Any], datetime]]:
        """The earliest due occurrence not yet fired, or None."""
        now = now or _now()
        fired = self._schedule_fired()
        due = []
        for it in self._schedule_items():
            if it['after_quiet_hours']:
                continue
            occ = occurrence_due(it['at'], it['every_hours'], now)
            if occ is not None and self._schedule_key(it, occ) not in fired:
                due.append((occ, it))
        if not due:
            return None
        occ, it = min(due, key=lambda x: x[0])
        return it, occ

    def _due_quiet_item(self, now: datetime) -> Optional[Dict[str, Any]]:
        """The first quiet-period item whose turn is due, or None. See the
        module docstring for the rule."""
        items = [it for it in self._schedule_items() if it['after_quiet_hours']]
        if not items:
            return None
        last_human = self._last_human_turn()
        fired = self._schedule_fired()
        for it in items:
            quiet = timedelta(hours=it['after_quiet_hours'])
            if last_human is not None and now - last_human < quiet:
                continue
            spoke = _parse_at(fired.get(self._quiet_key(it, 'spoke'), ''))
            if spoke is not None and (last_human is None or spoke > last_human):
                continue
            last_turn = _parse_at(fired.get(self._quiet_key(it, 'turn'), ''))
            if last_turn is not None and now - last_turn < quiet:
                continue
            return it
        return None

    @staticmethod
    def _quiet_key(item: Dict[str, Any], what: str) -> str:
        """Key in schedule_fired.json for a quiet-period item's last turn
        (`turn`) or her last remark in one (`spoke`)."""
        return f"{item['text']}|quiet|{what}"

    def _last_human_turn(self) -> Optional[datetime]:
        """When a person last spoke to her, or None with none on record."""
        latest: Optional[datetime] = None
        for source in HUMAN_SOURCES:
            for t in self.store.get_recent_turns(source, limit=HUMAN_TURN_LOOKBACK,
                                                 scope='all'):
                if t.get('direction') != 'in' or not t.get('timestamp'):
                    continue
                at = datetime.fromisoformat(t['timestamp'])
                if latest is None or at > latest:
                    latest = at
        return latest

    def _last_human_turn_line(self, now: datetime) -> str:
        """One line for a scheduled turn: when a person last spoke to her.
        Her prompt's conversation history carries no dates, so without this
        she cannot tell whether Bruce has spoken today."""
        latest = self._last_human_turn()
        head = "Last human turn (User or Voice): "
        if latest is None:
            return head + "none on record."
        return (head + f"{latest:%Y-%m-%d %H:%M}"
                + ("." if latest.date() == now.date() else "; none today."))

    def _run_scheduled_turn(self, item: Dict[str, Any], text: str) -> None:
        """Run the item's turn. With `tools` on the item, the turn is told
        its limit and runs under it; the limit is lifted when the turn ends,
        however it ends."""
        tools = item.get('tools')
        if tools is not None:
            text += ("\n\nBruce limited this turn's tools to: "
                     + ", ".join(tuple(t for t in tools if t not in ('yield', 'dispatch'))
                                 + ('respond',))
                     + ". No other tool is available in this turn.")
        self._turn_allowed_tools = None if tools is None else frozenset(tools)
        try:
            self._process_user_turn(source=self.character_name, text=text, close=False,
                                    autonomous=True,
                                    trigger=f"schedule: {item['text']}")
        finally:
            self._turn_allowed_tools = None

    def _fire_due_schedule(self) -> bool:
        """Fire one due scheduled item as an autonomous turn. Returns True
        when one fired. The occurrence is recorded before the turn runs, so a
        crash inside the turn cannot make it fire again."""
        hit = self._due_schedule_item()
        if hit is None:
            return self._fire_due_quiet_item()
        item, occ = hit
        now = _now()
        fired = self._schedule_fired()
        fired[self._schedule_key(item, occ)] = now.isoformat(timespec='seconds')
        from utils.file_utils import atomic_write_json
        atomic_write_json(self._memory_dir() / SCHEDULE_FIRED_FILE, fired)
        late = now - occ
        when = (f"Due {occ:%Y-%m-%d %H:%M}"
                + (f"; it is now {now:%Y-%m-%d %H:%M}, so this runs late"
                   if late > timedelta(minutes=10) else ""))
        text = (f"An item Bruce scheduled has come due: {item['text']}\n"
                f"{when}\n{self._last_human_turn_line(now)}\nMode: autonomous\n\n"
                f"Execute the following procedure now and produce the appropriate "
                f"output. If the procedure specifies silence under some condition, "
                f"stay silent.\n\n{item['instruction'] or item['text']}")
        logger.info(f"[{self.character_name}] scheduled item fired: {item['text']!r} ({when})")
        self._run_scheduled_turn(item, text)
        return True

    def _fire_due_quiet_item(self) -> bool:
        """Fire one due quiet-period item as an autonomous turn. Returns True
        when one fired. The turn's time is recorded before it runs, and her
        remark, if she makes one, after."""
        now = _now()
        item = self._due_quiet_item(now)
        if item is None:
            return False
        from utils.file_utils import atomic_write_json
        fired = self._schedule_fired()
        fired[self._quiet_key(item, 'turn')] = now.isoformat(timespec='seconds')
        atomic_write_json(self._memory_dir() / SCHEDULE_FIRED_FILE, fired)
        text = (f"An item Bruce scheduled has come due: {item['text']}\n"
                f"Due because no person has spoken to you for "
                f"{item['after_quiet_hours']:g} hour(s). "
                f"It is now {now:%A %Y-%m-%d %H:%M}.\n"
                f"{self._last_human_turn_line(now)}\nMode: autonomous\n\n"
                f"Execute the following procedure now and produce the appropriate "
                f"output. If the procedure specifies silence under some condition, "
                f"stay silent.\n\n{item['instruction'] or item['text']}")
        logger.info(f"[{self.character_name}] quiet-period item fired: {item['text']!r}")
        self._turn_spoke = False
        self._run_scheduled_turn(item, text)
        if self._turn_spoke:
            fired = self._schedule_fired()
            fired[self._quiet_key(item, 'spoke')] = _now().isoformat(timespec='seconds')
            atomic_write_json(self._memory_dir() / SCHEDULE_FIRED_FILE, fired)
        return True

    def _render_schedule_block(self, now: Optional[datetime] = None) -> str:
        """Bruce's upcoming items for the prompt; empty when there are none."""
        now = now or _now()
        rows = []
        quiet_items = []
        for it in self._schedule_items():
            if it['after_quiet_hours']:
                quiet_items.append(it)
                continue
            nxt = next_occurrence(it['at'], it['every_hours'], now)
            if nxt is not None:
                rows.append((nxt, it))
        if not rows and not quiet_items:
            return ''
        rows.sort(key=lambda x: x[0])
        lines = ["## Scheduled by Bruce (he wrote these; each fires at its time, "
                 "or when its row says, apart from my concerns)"]
        for nxt, it in rows[:SCHEDULE_PROMPT_ITEMS]:
            rep = (f", then every {it['every_hours']:g}h" if it['every_hours'] else "")
            lines.append(f"- next {nxt:%a %Y-%m-%d %H:%M}{rep}: {it['text']}")
        for it in quiet_items:
            lines.append(f"- when no person has spoken to me for "
                         f"{it['after_quiet_hours']:g}h, and not again after I speak "
                         f"in it until a person speaks: {it['text']}")
        return "\n".join(lines)
