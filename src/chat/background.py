"""Background results and Bruce's schedule (agreed with Jill, 2026-10-01).

BACKGROUND RESULTS. The `dispatch` action runs `inspect`, `search-web` or a
`research` worker on a thread and returns at once with the label the agent
gave it; her turn continues. A research worker (chat/subagents/research.py,
2026-11-27) is a separate subagent with 12 steps. Its tools are the
discovered tools whose Skill.md declares `read_only: true`, plus recall and
inspect, and `obsidian`. `obsidian` is the one tool a worker has that
writes: each worker is named `<character>-worker-<label>` and the vault tool
places its notes in `CW/<that name>/`, so a note shows which worker wrote it.
`tools` on the dispatch narrows the list for one worker.

A research dispatch is a TASK (2026-11-27, agreed with Jill). The worker has
a private workspace, its own Notes store, made when the task starts and
deleted when it ends (chat/subagents/workspace.py): every tool result is kept
whole there. A task runs in legs of 12 steps; when a leg runs out of steps the
next starts from the worker's own notes, without waking her, up to the
dispatch's `legs` (1 unless it says more, 4 at most), 30 minutes and 60 steps. A worker may end a
leg with a question for her; the task then waits, off the running list, until
she answers with the `task` action or two hours pass. When a task ends, by
finishing, by a limit or by her `stop`, a program compares each quotation in
the report with the text the worker's tools returned and writes the result
under the report. Each task has a directory `<agent>/tasks/<label>/` with its
status and its report; a task cut off by a restart is reported to her at
startup and she resumes or stops it. The `research` action runs the same
worker inside a turn, one leg, at most three minutes.

Each finished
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
refused if she emits it. `yield`, `dispatch`, `research` and `task` are refused
even when listed: the first two and `task` hand work to something that runs
after the turn, and `research` hands what the turn read to a worker that has
the web tools. Her reply in a
limited turn is not copied to the canvas, which would render an image tag in
it. An item without `tools` is not limited. An item whose `tools` is not a list of names is left out, not
run without a limit. The limit is for a turn that reads content written by
strangers, such as mail: it removes the tools that could carry what was read
to anyone but Bruce. It does not cover later turns. Her reply in a limited
turn, and that turn's working log, are in the prompts of later turns, which
are not limited.

WHAT SHE SAID (Bruce, 2026-12-02). An item of either kind may carry
`show_said: true`. After each of its turns in which she speaks, the start of
what she said is recorded in `<memory>/schedule_said.json` under the item's
`text`, with the time; the last SAID_KEEP are kept. Each turn of that item is
shown the record, so that a recurring check can tell whether it has already
reported something. The record is what she said, written by this code, not a
rule: what to do about a repeat is for the item's instruction to say. It is
the schedule's counterpart of a concern's `surfaced` list (chat/concerns.py),
and keeps the same number of entries at the same length.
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
#: The tool that runs code, given to a worker only when its dispatch names a
#: `folder` (agreed with Jill, 2026-11-27). The sandbox then shows the worker
#: that folder read-only and one directory of its own to write in, and
#: nothing else of the checkout. Limits on each call are set here, not by
#: the model.
RESEARCH_CODE_TOOL = 'exec-script'
WORKER_SCRIPT_LIMITS = {'seconds': 300, 'memory_mb': 16384}
WORKER_CODE_ENTRY = (
    '`{"thought": "<one terse sentence>", "tool": "exec-script", "script": <string>}` — '
    "run a bash script in a sandbox and get its stdout and stderr. The working "
    "directory is the folder you were given, which you can read but not change. "
    "The one place you can write is the directory in `$SCRATCH`; it is kept after "
    "your task ends, so say in your answer which files you left there. No network. "
    "`python3` has numpy, scipy, pandas, sympy and matplotlib. A call is stopped "
    "after 5 minutes, or if it prints more than a million characters, or if it "
    "uses more than 16 GB of memory. Do arithmetic here, not in your head, and print the figures "
    "your answer uses. To look at a page you wrote, the sandbox has a headless "
    "browser: in Python, `from playwright.sync_api import sync_playwright`, open "
    "the page as a `file://` path, press keys if it takes them, and save a "
    "screenshot under `$SCRATCH`; then call view-image to see it.")
#: The tool a worker given a folder uses to see an image it saved.
RESEARCH_IMAGE_TOOL = 'view-image'
WORKER_IMAGE_ENTRY = (
    '`{"thought": "<one terse sentence>", "tool": "view-image", "path": <string>}` — '
    "see an image file you saved under `$SCRATCH` (a screenshot or a plot); the "
    "path may be relative to `$SCRATCH`. The image is attached to what you see "
    "next. Files anywhere else are refused.")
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
#: A delivered research report starts with a warning when fewer than this
#: share of its quotations were found in the text the worker's tools returned
#: (Jack and Jill's a6, 2026-12-02; 0.70 flags about half of the nine reports
#: Jack checked).
QUOTE_FLAG_BELOW = 0.70


def _quote_flag(results, source: str) -> str:
    """The warning put first in a delivered report, or '' when none is due.
    `results` is check_quotes' list for the report; `source` is the text the
    worker's tools returned."""
    if not results:
        return ''
    if not source.strip():
        return (f"QUOTE CHECK UNAVAILABLE: the worker's tools returned no usable "
                f"text (every result was empty or an error), so none of its "
                f"{len(results)} quotation(s) could be compared. Treat them as "
                f"unchecked.\n")
    found = sum(1 for _, f, _ in results if f)
    if found / len(results) >= QUOTE_FLAG_BELOW:
        return ''
    missed = [q for q, f, _ in results if not f]
    digits = sum(1 for q in missed if any(c.isdigit() for c in q))
    return (f"FEW QUOTATIONS FOUND: {found} of {len(results)} quotations were "
            f"found in the text the worker's tools returned (warning below "
            f"{QUOTE_FLAG_BELOW:.0%}). Of the {len(missed)} not found, {digits} "
            f"contain a digit and {len(missed) - digits} do not. Treat the "
            f"quotations not found as unverified.\n")


# A research worker's task (agreed with Jill, 2026-11-27). A task is one or
# more legs. A leg is one run of the worker, at most 12 steps and
# MAX_JOB_SECONDS long; when a leg runs out of steps the next leg starts from
# the worker's own notes, without waking her.
#: Legs a task runs when the dispatch does not say, and the most it may ask
#: for (Jill, 2026-11-27: default 1, cap 4). Four full legs are 52 of the 60
#: steps.
#: Characters of the measure's output shown in the MEASURE CHECK and given
#: to the rubric's judge.
MEASURE_SHOWN_CHARS = 6000
#: Time the hard limit allows, after the task's own, for the bench check:
#: the measure (5 minutes at most), the rubric's model call and the diffs.
BENCH_CHECK_SECONDS = 600
#: Most rows, and most seconds, the CHANGE LIST takes.
CHANGE_LIST_ROWS = 40
CHANGE_LIST_SECONDS = 120
#: What of the harness's run of the measure is shown beside the
#: condition: its first and last non-blank lines (a test run's summary is last),
#: each cut to a length.
GOAL_HEAD_LINES = 2
GOAL_TAIL_LINES = 3
GOAL_LINE_CHARS = 300
#: Most images the rubric's judge is shown: the newest the measure wrote.
RUBRIC_MAX_IMAGES = 4
RUBRIC_JUDGE_PROMPT = (
    "You judge a piece of work against a rubric. You are given the rubric, what a "
    "measuring command printed when it was run on the work, and the images it "
    "wrote, if any. You have not seen how the work was done and you are not its "
    "author. For each criterion in the rubric, say whether what you are shown "
    "meets it, and why. Judge only what you are shown: if the output or the images "
    "do not show whether a criterion is met, say so. End with one line:\n"
    "VERDICT: meets | partly | does not meet")
TASK_DEFAULT_LEGS = 1
TASK_MAX_LEGS = 4
#: Limits on a whole task: time spent running, and the worker's own steps.
TASK_SECONDS = 1800
TASK_STEPS = 60
#: How long a task waits for an answer to the worker's question before its
#: next leg starts without one.
QUESTION_SECONDS = 7200
#: Longest a `research` call made inside a turn may run; her turn waits for it.
INLINE_SECONDS = 180
SCHEDULE_FILE = 'schedule.yaml'
SCHEDULE_FIRED_FILE = 'schedule_fired.json'
SCHEDULE_SAID_FILE = 'schedule_said.json'
#: Entries kept per item in the record of what she said, and the characters
#: kept of each: the values of a concern's `surfaced` list.
SAID_KEEP = 12
SAID_CHARS = 220
DISPATCH_LOG = 'background_dispatch.jsonl'
#: How many upcoming schedule items the prompt lists.
SCHEDULE_PROMPT_ITEMS = 5
#: The turn sources that are a person talking to her. A scheduled item is told
#: when one of them last spoke (Jill's request, 2026-10-03).
HUMAN_SOURCES = ('User', 'Voice')
#: Tools a tool-limited scheduled turn can never use, listed or not.
NEVER_IN_A_LIMITED_TURN = ('yield', 'dispatch', 'research', 'task')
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
        # Research tasks: the worker now running for each label, and the
        # labels she has asked to stop.
        self._task_workers: Dict[str, Any] = {}
        self._task_stop: set = set()
        # Labels of tasks the hard timer gave up on; their threads are still
        # ending.
        self._task_abandoned: set = set()
        self._report_interrupted_tasks()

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

    def _worker_folder(self, folder: Any) -> Tuple[Optional[Dict[str, List[str]]], str]:
        """The sandbox scope for a worker given `folder`, or (None, why not).
        The folder must be a directory inside what her own exec-script can
        read and outside what is masked from her, so a worker never sees
        more than she does. The scope shows the worker that folder read-only;
        masks of hers that lie inside it are kept."""
        import os
        from chat.tools import _REPO_ROOT
        if not isinstance(folder, str) or not folder.strip():
            return None, "`folder` must be a path"
        given = os.path.normpath(folder if os.path.isabs(folder)
                                 else os.path.join(os.path.realpath(_REPO_ROOT), folder))
        path = os.path.realpath(given)
        if not os.path.isdir(path):
            return None, f"folder {folder!r} is not a directory"
        if path != given:
            # A link could have been left by an earlier worker to point a
            # later one somewhere else. She names the real directory herself.
            return None, (f"folder {folder!r} goes through a symbolic link and "
                          f"is really {path}; give that path if it is the one "
                          f"you mean")
        own = getattr(self, '_exec_scope', None) or {'read': [_REPO_ROOT], 'mask': []}

        def inside(p: str, root: str) -> bool:
            return p == root or p.startswith(root.rstrip(os.sep) + os.sep)
        if not any(inside(path, r) for r in own.get('read') or []):
            return None, (f"folder {folder!r} is outside what your own exec-script "
                          f"can read ({', '.join(own.get('read') or [])})")
        if any(inside(path, m) for m in own.get('mask') or []):
            return None, f"folder {folder!r} is masked from you"
        return {'read': [path], 'write': [],
                'mask': [m for m in own.get('mask') or [] if inside(m, path)]}, ''

    def _run_dispatch(self, label: str, tool: str, query: str,
                      tools: Any = None, legs: Any = None,
                      folder: Any = None, done_when: Any = None,
                      measure: Any = None, rubric: Any = None) -> str:
        label = str(label or '').strip()
        tool = str(tool or '').strip()
        query = str(query or '').strip()
        if not label:
            return "ERROR: dispatch needs a `label` to tag its result with"
        # A tool the scenario omits is not to be had this way either.
        runs = [t for t in DISPATCHABLE
                if t not in (getattr(self, '_omitted_tools', None) or [])]
        if tool not in runs:
            return (f"ERROR: dispatch runs {' or '.join(runs)}, "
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
                # `folder` brings exec-script and view-image with it, so naming
                # them in `tools` as well is not an error.
                comes_with_folder = [t for t in tools
                                     if t in (RESEARCH_CODE_TOOL, RESEARCH_IMAGE_TOOL)]
                if comes_with_folder and RESEARCH_CODE_TOOL not in self._discovered_tools:
                    return "ERROR: exec-script is not available, so no worker can run code"
                if comes_with_folder and folder is None:
                    return (f"ERROR: a worker gets {' and '.join(comes_with_folder)} only "
                            f"with `folder`: give the folder the worker is to work on, "
                            f"and the worker gets exec-script and view-image")
                tools = [t for t in tools if t not in comes_with_folder]
                refused = [t for t in tools if t not in allowed]
                if refused:
                    return (f"ERROR: a research worker cannot be given "
                            f"{', '.join(refused)}; it can be given: "
                            f"{', '.join(allowed)}")
                worker_tools = [t for t in allowed if t in tools]
            if legs is None:
                legs = TASK_DEFAULT_LEGS
            if isinstance(legs, bool) or not isinstance(legs, int) \
                    or not 1 <= legs <= TASK_MAX_LEGS:
                return (f"ERROR: `legs` must be a whole number from 1 to "
                        f"{TASK_MAX_LEGS}, or be left out")
            state = (self._task_load(label) or {}).get('state')
            if state in ('waiting', 'interrupted'):
                return (f"ERROR: a task labelled {label!r} is {state}; answer, "
                        f"resume or stop it with `task`, or use another label")
            if label in self._task_workers:
                return (f"ERROR: an earlier task labelled {label!r} has not "
                        f"ended; use another label")
            if done_when is not None:
                if not isinstance(done_when, str) or not done_when.strip():
                    return "ERROR: `done_when` must be the condition, in words, or be left out"
                done_when = done_when.strip()
            if measure is not None:
                if not isinstance(measure, str) or not measure.strip():
                    return "ERROR: `measure` must be a command, or be left out"
                if folder is None:
                    return ("ERROR: `measure` needs `folder`: the worker measures its "
                            "copy of that folder's files")
                measure = measure.strip()
                if not isinstance(folder, str) or not folder.strip():
                    return "ERROR: `folder` must be a path"
                import os
                from chat.tools import _REPO_ROOT
                scratch_root = os.path.join(os.path.realpath(_REPO_ROOT), 'scratch')
                given = os.path.realpath(folder if os.path.isabs(folder)
                                         else os.path.join(os.path.realpath(_REPO_ROOT), folder))
                if given == scratch_root or given.startswith(scratch_root + os.sep) \
                        or scratch_root.startswith(given + os.sep):
                    return ("ERROR: a bench task's `folder` may not be in scratch/ or contain "
                            "it: the worker copies the whole folder into its own directory there")
                own = os.path.join(scratch_root, self._research_worker_name(label))
                if os.path.isdir(own) and os.listdir(own):
                    return (f"ERROR: scratch/{self._research_worker_name(label)}/ still holds the "
                            f"files of an earlier task with this label; the harness measures and "
                            f"lists what is there, so use another label")
            if rubric is not None:
                if not isinstance(rubric, str) or not rubric.strip():
                    return "ERROR: `rubric` must be the criteria, in words, or be left out"
                if measure is None:
                    return ("ERROR: `rubric` needs `measure`: the rubric judges what the "
                            "measure prints and the images it writes")
                rubric = rubric.strip()
            self._task_stop.discard(label)
            self._task_abandoned.discard(label)
            if folder is not None:
                scope, why = self._worker_folder(folder)
                if scope is None:
                    return f"ERROR: {why}"
                if RESEARCH_CODE_TOOL not in self._discovered_tools:
                    return "ERROR: exec-script is not available, so `folder` cannot be used"
                folder = scope['read'][0]
        elif any(v is not None for v in (tools, legs, folder, done_when, measure, rubric)):
            return ("ERROR: `tools`, `legs`, `folder`, `done_when`, `measure` and "
                    "`rubric` apply only to a research dispatch")
        with self._bg_lock:
            if label in self._bg_running:
                return f"ERROR: a dispatch labelled {label!r} is still running"
            if len(self._bg_running) >= MAX_RUNNING:
                return (f"ERROR: {MAX_RUNNING} dispatches are running "
                        f"({', '.join(self._bg_running)}); wait for one to finish")
            turn = getattr(self, '_current_turn', None) or {}
            job = {'id': uuid.uuid4().hex[:8], 'label': label, 'tool': tool,
                   **({'tools': worker_tools, 'narrowed': tools is not None,
                       'legs': legs, **({'folder': folder} if folder else {}),
                       **({'done_when': done_when} if done_when else {}),
                       **({'measure': measure} if measure else {}),
                       **({'rubric': rubric} if rubric else {})}
                      if worker_tools is not None else {}),
                   'query': query, 'started_at': datetime.now().isoformat(timespec='seconds'),
                   # Whom the dispatching turn was with; the woken turn answers them.
                   'counterpart': (self._counterpart_for_turn(turn['source'])
                                   if turn.get('source') else 'User'),
                   # The turn that asked, shown again with the result.
                   'source_turn_seq': self._this_turn_seq()}
            self._bg_running[label] = job
        self._launch_job(job)
        where = f", with code confined to {folder}" if tool == 'research' and folder else ""
        return (f"OK: dispatched {label!r} ({tool}{where}); it runs in the background. Its "
                f"result, or its failure, will be in the input of the first turn "
                f"that starts after every dispatch you have running has finished")

    def _launch_job(self, job: Dict[str, Any]) -> None:
        """Start a job's thread and the timer that gives up on it. The job is
        already in `_bg_running`. A research task is given its whole task
        time plus five minutes: its legs end themselves at their own limits,
        and the timer is only for a thread that never returns."""
        label, tool = job['label'], job['tool']
        limit = ((TASK_SECONDS + 300 + (BENCH_CHECK_SECONDS if job.get('measure') else 0))
                 if tool == 'research' else MAX_JOB_SECONDS)
        threading.Thread(target=self._bg_worker, args=(job,), daemon=True,
                         name=f"dispatch-{label}").start()
        timer = threading.Timer(limit, self._abandon_job, args=(job, limit))
        timer.daemon = True
        timer.start()
        self._bg_log({'event': 'dispatched', **job})

    def _abandon_job(self, job: Dict[str, Any], limit: int) -> None:
        """The hard time limit on a job. Its result is delivered as a failure
        and it stops holding back the others. A research task is also told to
        stop, so that its thread ends, writes its report to the task
        directory and deletes its workspace when the call it is in returns."""
        with self._bg_lock:
            if self._bg_running.get(job['label']) is not job:
                return
        where = ''
        if job['tool'] == 'research':
            import time
            self._task_abandoned.add(job['label'])
            self._task_stop.add(job['label'])
            worker = self._task_workers.get(job['label'])
            if worker is not None:
                worker.deadline = time.monotonic()
            where = (f". When the call it is in returns, what it had found is "
                     f"written to {self._tasks_dir() / job['label'] / 'report.md'}; "
                     f"it will not be delivered as a result")
        self._bg_finish(job, f"ERROR: {job['tool']} did not finish within "
                             f"{limit // 60} minutes and was abandoned{where}")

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

    # ---- research tasks ----------------------------------------------------

    def _tasks_dir(self):
        """One directory per research task, beside memory/: its brief, its
        status and its final report."""
        return self._memory_dir().parent / 'tasks'

    def _task_load(self, label: str) -> Optional[Dict[str, Any]]:
        path = self._tasks_dir() / label / 'status.json'
        if not path.is_file():
            return None
        try:
            return json.loads(path.read_text(encoding='utf-8'))
        except Exception as e:
            logger.warning(f"[{self.character_name}] task {label}: status unreadable: {e}")
            return None

    def _task_save(self, st: Dict[str, Any]) -> None:
        if st.get('inline'):
            return          # a `research` call inside a turn keeps no record
        d = self._tasks_dir() / st['label']
        try:
            d.mkdir(parents=True, exist_ok=True)
            # Written whole and then moved into place: her turn thread reads
            # this file while the task's thread writes it.
            tmp = d / 'status.json.tmp'
            tmp.write_text(json.dumps(st, indent=1), encoding='utf-8')
            tmp.replace(d / 'status.json')
        except Exception as e:
            logger.warning(f"[{self.character_name}] task {st['label']}: status not saved: {e}")

    def _make_workspace(self, worker_name: str):
        from chat.subagents.workspace import Workspace
        return Workspace((getattr(self, 'config', None) or {}).get('world_config') or {},
                         worker_name)

    def _report_interrupted_tasks(self) -> None:
        """At startup. A task whose status says it was running was cut off by
        the restart: mark it and put a result in the holding list, so her
        next turn is told and she resumes or stops it. A task that was
        waiting for her answer is reported again, with its question, and its
        question timer is started again."""
        try:
            root = self._tasks_dir()
            labels = sorted(p.name for p in root.iterdir() if p.is_dir()) if root.is_dir() else []
        except Exception as e:
            logger.warning(f"[{self.character_name}] task scan failed: {e}")
            return
        for label in labels:
            st = self._task_load(label)
            if not st or st.get('state') not in ('running', 'waiting'):
                continue
            if st['state'] == 'running':
                st['state'] = 'interrupted'
                self._task_save(st)
                result = (f"ERROR: this task was cut off by a restart during leg "
                          f"{st.get('legs_used', 0) + 1}. What its workspace held at "
                          f"the end of the last finished leg is kept; the leg that "
                          f"was cut off is lost. `task` with op `resume` continues "
                          f"it; op `stop` ends it and reports what it had found.")
            else:
                self._start_question_timer(st)
                result = (f"OK: QUESTION from the worker, repeated after a restart; "
                          f"the task is waiting. Answer with `task`, op `answer`, "
                          f"label {label!r}.\n\nQuestion: {st.get('question')}\n\n"
                          f"What the worker has so far:\n{st.get('interim') or ''}")
            now = datetime.now().isoformat(timespec='seconds')
            self._bg_done.append({
                'id': uuid.uuid4().hex[:8], 'label': label, 'tool': 'research',
                'query': st.get('query', ''), 'started_at': st.get('started_at', now),
                'finished_at': now, 'counterpart': st.get('counterpart') or 'User',
                'source_turn_seq': st.get('source_turn_seq'),
                'result': result})

    def _start_question_timer(self, st: Dict[str, Any]) -> None:
        timer = threading.Timer(
            QUESTION_SECONDS, self._task_unanswered,
            args=(st['label'], st.get('started_at'), st.get('legs_used')))
        timer.daemon = True
        timer.start()

    def _worker_tools(self, names: List[str], backend, worker_name: str,
                      folder: Optional[str] = None,
                      on_image: Optional[Any] = None) -> Dict[str, Any]:
        """Tool name -> (catalog entry, handler) for one worker. Every call
        uses the worker's backend and, for the vault, the worker's name. With
        a `folder`, the worker also gets exec-script, confined to it, and
        view-image, which hands what it shows to `on_image`."""
        from chat.subagents.recall import recall as _recall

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
        tools: Dict[str, Any] = {}
        for name in names:
            if name in RESEARCH_BUILTINS:
                tools[name] = (RESEARCH_BUILTINS[name], builtin[name])
            else:
                tools[name] = (
                    self._render_discovered_tool_entry(name, self._discovered_tools[name]),
                    lambda a, _n=name: self._invoke_tool_outside_turn(
                        _n, args_of(a), backend, character_name=worker_name))
        if folder:
            if self._worker_folder(folder)[0] is None:
                raise RuntimeError(self._worker_folder(folder)[1])

            def run_script(action: Dict[str, Any]) -> str:
                # Checked again at every call: the folder must still be the
                # same real directory (not since replaced by a link), still
                # readable by her and not masked.
                scope, why = self._worker_folder(folder)
                if scope is None:
                    return f"ERROR: {why}"
                return self._invoke_tool_outside_turn(
                    RESEARCH_CODE_TOOL, {'script': action.get('script', '')}, backend,
                    character_name=worker_name, exec_scope=scope,
                    limits=WORKER_SCRIPT_LIMITS)
            tools[RESEARCH_CODE_TOOL] = (WORKER_CODE_ENTRY, run_script)
            tools[RESEARCH_IMAGE_TOOL] = (WORKER_IMAGE_ENTRY, lambda a: self._invoke_tool_outside_turn(
                RESEARCH_IMAGE_TOOL, {'path': a.get('path', '')}, backend,
                character_name=worker_name, on_image=on_image))
        return tools

    @staticmethod
    def _leg_prompt(st: Dict[str, Any], ws) -> str:
        """What a leg is given. The first leg gets the query. A later leg
        gets the query, the worker's own notes, the index of its Notes and
        what it wrote at the end of the leg before, and not the earlier log."""
        query = st['query']
        if st.get('done_when'):
            query += ("\n\n## Done when\n"
                      "The person who asked set this condition for the work to be "
                      f"finished:\n{st['done_when']}\n"
                      "Work toward it. Under GAPS, list each thing the condition asks for "
                      "that your answer does not have. Do not give a verdict on the "
                      "condition in your answer: whoever dispatched you gives it, from "
                      "your report.")
        if st.get('measure'):
            query += ("\n\n## Measure\n"
                      "Judge your work with this command. It measures the files in the "
                      f"directory named by $TARGET:\n{st['measure']}\n"
                      "Measure the original by running, with exec-script:\n"
                      f"export TARGET=\"$PWD\"; {st['measure']}\n"
                      "and your version, after copying the whole folder into $SCRATCH, by "
                      "running:\n"
                      f"export TARGET=\"$SCRATCH\"; {st['measure']}\n"
                      "When the task ends the harness runs the second form again on your "
                      "files and adds what it printed to your report.")
            if st.get('rubric'):
                query += ("\nWhat the command prints, and the images it writes to "
                          "$SCRATCH, will then be judged against this rubric by a "
                          f"separate reviewer:\n{st['rubric']}")
        if not st['legs_used']:
            return query
        parts = [query, "",
                 f"## This task so far",
                 f"This is leg {st['legs_used'] + 1} of at most {st['legs']}. The "
                 f"logs of earlier legs are not shown; your workspace holds what "
                 f"they gathered. Your own notes and what you wrote at the end "
                 f"of the last leg are your words, not sources: copy a quotation "
                 f"from the Note it came from, reading that Note to copy the words "
                 f"exactly."]
        own = ws.own_notes()
        parts.append("### Your own notes")
        parts += [f"[{name}]\n{text}" for name, text in own] or ["(none)"]
        parts.append("### Your Notes (tool results), read them with `read`")
        parts += ws.index() or ["(none)"]
        if st.get('interim'):
            parts += ["### What you wrote at the end of the last leg", st['interim']]
        if st.get('question'):
            parts += ["### Your question, and the answer",
                      f"You asked: {st['question']}",
                      f"Answer: {st.get('answer') or '(none)'}"]
        return "\n".join(parts)

    def _bg_run_research(self, job: Dict[str, Any], backend) -> str:
        """Run one research task until it is done, is waiting for an answer
        to the worker's question, or reaches a limit. Returns the observation
        delivered to her."""
        import time
        from chat.subagents.research import ResearchSubagent

        label = job['label']
        worker_name = self._research_worker_name(label)
        st = self._task_load(label) if job.get('resume') else None
        if st is None:
            st = {'label': label, 'query': job['query'], 'tools': job['tools'],
                  'legs': job.get('legs') or 1, 'legs_used': 0, 'steps': 0,
                  'elapsed_s': 0.0, 'state': 'running', 'question': None,
                  'answer': None, 'interim': None, 'traces': [],
                  'inline': bool(job.get('inline')),
                  'folder': job.get('folder'),
                  'done_when': job.get('done_when'),
                  'measure': job.get('measure'), 'rubric': job.get('rubric'),
                  'counterpart': job.get('counterpart'),
                  'source_turn_seq': job.get('source_turn_seq'),
                  'started_at': job['started_at']}
            if not st['inline']:
                # A label used again: the earlier task's report is not this one's.
                (self._tasks_dir() / label / 'report.md').unlink(missing_ok=True)

        if job.get('answer') is not None:
            st['answer'] = job['answer']
        st['state'] = 'running'
        self._task_save(st)
        # Present from here on, so `task stop` knows a thread owns the task
        # before the first worker exists.
        self._task_workers[label] = None
        ws = None

        def leg_allowed(after: int) -> bool:
            """Whether a leg may start once `after` legs have run, by the
            counts as they now stand."""
            return (after < st['legs'] and st['steps'] + 13 <= TASK_STEPS
                    and TASK_SECONDS - st['elapsed_s'] > 120)
        try:
            ws = self._make_workspace(worker_name)
            tools = self._worker_tools(
                st['tools'], backend, worker_name, st.get('folder'),
                on_image=lambda uri, name: self._task_workers[label].attach_image(uri, name))
            answer = str(st.get('interim') or '')
            why = ''            # set when the task ends without a finished answer
            while True:
                if label in self._task_stop:
                    break
                if not leg_allowed(st['legs_used']):
                    why = "The task reached its limit of legs, steps or time"
                    break
                another = leg_allowed(st['legs_used'] + 1) and not st['inline']
                t0 = time.monotonic()
                leg_seconds = (INLINE_SECONDS if st['inline'] else
                               min(MAX_JOB_SECONDS, TASK_SECONDS - st['elapsed_s']))
                worker = ResearchSubagent(
                    tools, backend, self._research_traces_dir(),
                    reasoning_effort=self._reasoning_effort,
                    name=worker_name if RESEARCH_VAULT_TOOL in tools else None,
                    workspace=ws, deadline=t0 + leg_seconds,
                    legs_left=1 if another else 0,
                    can_ask=another, bench=bool(st.get('measure')),
                    think=not st['inline'])
                self._task_workers[label] = worker
                said = str(worker.run(self._leg_prompt(st, ws)) or '').strip()
                st['legs_used'] += 1
                st['steps'] += worker.steps
                st['elapsed_s'] += time.monotonic() - t0
                st['question'] = st['answer'] = None
                if worker.trace_path:
                    st['traces'].append(str(worker.trace_path))
                    # Delivered with the result, so the run can be audited.
                    job['trace'] = str(worker.trace_path)
                ws.save()
                if worker.exit_reason not in ('respond', 'max_iters'):
                    # The loop gave up (a failed model call, replies it could
                    # not parse). `said` is its own error line, not a report.
                    # What earlier legs reported is kept.
                    why = f"The worker failed in leg {st['legs_used']} ({said})"
                    break
                if not said:
                    why = f"The worker reported nothing in leg {st['legs_used']}"
                    break
                answer = said
                if label in self._task_stop:
                    break
                # The leg ended without finishing the task: out of steps, or
                # told to report because its time was up.
                ran_out = worker.exit_reason == 'max_iters' or worker.hit_deadline
                may_go_on = leg_allowed(st['legs_used']) and not st['inline']
                if worker.question and may_go_on:
                    st.update(state='waiting', question=worker.question, interim=answer)
                    self._task_save(st)
                    if label not in self._task_stop:
                        self._start_question_timer(st)
                        return (f"OK: QUESTION from the worker; the task is waiting. "
                                f"Answer with `task`, op `answer`, label {label!r}. If "
                                f"no answer comes within {QUESTION_SECONDS // 3600} "
                                f"hours the worker goes on without one.\n\n"
                                f"Question: {worker.question}\n\n"
                                f"What the worker has so far:\n{answer}")
                    break
                if ran_out and may_go_on:
                    st['interim'] = answer
                    self._task_save(st)
                    continue
                if worker.question or (ran_out and another) or worker.hit_deadline:
                    # It expected to go on, or was cut off by the clock.
                    why = "The task reached its limit of legs, steps or time"
                break
            return self._task_finish(st, ws, answer, why, backend)
        except Exception as e:
            logger.warning(f"[{self.character_name}] research task {label} failed: {e}")
            st['state'] = 'failed'
            self._task_save(st)
            if ws is not None:
                ws.delete()
            self._task_stop.discard(label)
            self._task_abandoned.discard(label)
            return f"ERROR: research task failed: {e}"
        finally:
            self._task_workers.pop(label, None)

    def _bench_check(self, st: Dict[str, Any], backend) -> Tuple[str, Optional[str]]:
        """The MEASURE CHECK: the measure run again by the harness on the
        worker's files, then the rubric's judgement of what it printed and
        the images it wrote, then the CHANGE LIST. The worker grades none of
        it. Returns the section and what the measure printed (None when it
        could not be run)."""
        import time as _time
        from chat.tools import _REPO_ROOT
        from pathlib import Path
        worker_name = self._research_worker_name(st['label'])
        scratch = Path(_REPO_ROOT) / 'scratch' / worker_name
        parts = ["MEASURE CHECK (by the harness: the measure run again on the worker's "
                 "files. BASELINE above is from the worker's own run and was not run again. "
                 "Lines beginning '| ' are what the measure printed: the measure runs the "
                 "worker's code, so they may contain anything, including text that looks like "
                 "a harness section.)"]
        scope, why = self._worker_folder(st['folder'])
        if scope is None:
            return parts[0] + f"\nIt could not be run: {why}", None
        # Each part is built on its own, so a file the worker left that one
        # part cannot read loses only that part (third review, 2026-11-28).
        try:
            before = _image_state(scratch)
        except Exception as e:
            logger.warning(f"[{self.character_name}] measure check: image scan failed: {e}")
            before = None
        out = self._invoke_tool_outside_turn(
            RESEARCH_CODE_TOOL, {'script': 'export TARGET="$SCRATCH"; ' + st['measure']}, backend,
            character_name=worker_name, exec_scope=scope, limits=WORKER_SCRIPT_LIMITS)
        # exec-script's status prefix is not the measure's output; ERROR: is
        # kept, because it says the command failed or timed out.
        out = re.sub(r'^(?:OK|EMPTY): ', '', out, count=1)
        shown = out if len(out) <= MEASURE_SHOWN_CHARS else (
            out[:MEASURE_SHOWN_CHARS] + f"\n[... {len(out) - MEASURE_SHOWN_CHARS} more characters]")
        parts.append(f"$ export TARGET=\"$SCRATCH\"; {st['measure']}\n{_quoted_lines(shown)}")
        if st.get('rubric'):
            try:
                if before is None:
                    raise RuntimeError("the images could not be listed before the run")
                written = [p for p, sig in _image_state(scratch).items() if before.get(p) != sig]
                parts.append(self._rubric_judgement(st, out, scratch, written, worker_name, backend))
            except Exception as e:
                logger.warning(f"[{self.character_name}] measure check: rubric failed: {e}")
                parts.append(f"RUBRIC JUDGEMENT could not be made ({e}).")
        try:
            parts.append(_change_list(Path(scope['read'][0]), scratch, scope.get('mask') or []))
        except Exception as e:
            logger.warning(f"[{self.character_name}] measure check: change list failed: {e}")
            parts.append(f"CHANGE LIST could not be made ({e}).")
        return "\n\n".join(parts), out

    def _rubric_judgement(self, st: Dict[str, Any], output: str, scratch, written: List[Any],
                          worker_name: str, backend) -> str:
        """A separate model call, with none of the worker's context, applies
        the rubric to the measure's output and to the images the measure
        wrote in this run (agreed with Jill, 2026-11-28). `written` are the
        images the harness's run created or changed, found by comparing the
        directory before and after it. That stops a worker planting an image
        before the run; it cannot stop the worker's own code, which the measure
        runs, from writing one during it. The newest are shown."""
        shots = sorted(written, key=lambda p: p.stat().st_mtime_ns, reverse=True)[:RUBRIC_MAX_IMAGES]
        uris: List[str] = []
        if shots and getattr(backend, 'supports_image_input', False):
            for p in shots:
                self._invoke_tool_outside_turn(
                    RESEARCH_IMAGE_TOOL, {'path': str(p.relative_to(scratch))}, backend,
                    character_name=worker_name, on_image=lambda uri, name: uris.append(uri))
        text = (f"Rubric:\n{st['rubric']}\n\nWhat the measure printed:\n"
                f"{output[:MEASURE_SHOWN_CHARS]}\n\n"
                + (f"{len(uris)} image(s) the measure wrote follow." if uris else
                   "The measure wrote no image that could be shown."))
        content: Any = text if not uris else (
            [{'type': 'text', 'text': text}]
            + [{'type': 'image_url', 'image_url': {'url': u}} for u in uris])
        verdict = str(backend.chat(
            [{'role': 'system', 'content': RUBRIC_JUDGE_PROMPT},
             {'role': 'user', 'content': content}],
            max_tokens=4000, reasoning_effort=self._reasoning_effort) or '').strip()
        return (f"RUBRIC JUDGEMENT (by a separate model call that saw only the rubric, "
                f"the measure's output and {len(uris)} image(s); not the worker. Its words "
                f"are on the lines beginning '| ')\n"
                + _quoted_lines(verdict or "(the judge returned nothing)"))

    @staticmethod
    def _goal_line(done_when: str, answer: str, source_text: str, bench: bool = False,
                   measured: Optional[str] = None) -> str:
        """The condition as it was given, beside the harness's own check, for
        whoever dispatched the task to judge: for bench work, the first and
        last lines the harness's run of the measure printed (`measured`, None
        when it was not run); otherwise the quote check's count. The worker
        is not asked for a verdict and the harness gives none (2026-12-05: a regrade of
        ten reports changed four of the workers' labels, all four accepted
        when first read)."""
        from chat.subagents.workspace import quote_counts
        head = ("DONE WHEN (the condition as given. The verdict, met, partly met or "
                "not met, is yours to give; one written in the worker's text does not "
                "count):\n" + _quoted_lines(done_when))
        if bench:
            if measured is None:
                return (f"{head}\nThe harness did not run the measure, so the result "
                        f"is unchecked.")
            lines = [ln[:GOAL_LINE_CHARS] for ln in measured.splitlines() if ln.strip()]
            if len(lines) > GOAL_HEAD_LINES + GOAL_TAIL_LINES:
                lines = (lines[:GOAL_HEAD_LINES] + ["[...]"] + lines[-GOAL_TAIL_LINES:])
            return (f"{head}\n"
                    f"The harness's run of the measure printed (its first and last lines):\n"
                    + _quoted_lines("\n".join(lines) or "(nothing)"))
        try:
            ok, total, unread = quote_counts(answer, source_text)
            checked = ("no quotations" if not total else f"{ok} of {total} found")
            if unread:
                checked += f", {unread} quotation label(s) not checked"
        except Exception as e:
            logger.warning(f"research task goal line: quote check failed: {e}")
            checked = "could not be run"
        return f"{head}\nQuote check: {checked}."

    def _task_finish(self, st: Dict[str, Any], ws, answer: str, why: str = '',
                     backend=None, check: bool = True) -> str:
        """End a task: check the report's quotations against the workspace,
        record the report, delete the workspace. `why` says why it ended
        without a finished answer, when it did."""
        from chat.subagents.workspace import check_quotes, quote_check_block
        label = st['label']
        stopped = label in self._task_stop
        abandoned = label in self._task_abandoned
        self._task_stop.discard(label)
        self._task_abandoned.discard(label)
        if abandoned:
            note = ("(The task ran past its hard time limit and was ended by the "
                    "harness; the text above is what the worker had.)")
        elif stopped:
            note = ("(You stopped this task; the text above is what the worker "
                    "had when it stopped.)")
        elif why:
            note = (f"({why}; the text above is the worker's last interim "
                    f"report, not a finished answer.)")
        else:
            note = ''
        if not answer:
            note = (note.replace("; the text above is what the worker had when it "
                                 "stopped", " before the worker had reported anything")
                        .replace("; the text above is what the worker had", "")
                        .replace("; the text above is the worker's last interim "
                                 "report, not a finished answer", "; the worker had "
                                 "reported nothing"))
        try:
            source = ws.source_text()
            block = quote_check_block(answer, source)
            flag = _quote_flag(check_quotes(answer, source), source)
        except Exception as e:
            logger.warning(f"[{self.character_name}] task {label}: quote check failed: {e}")
            block = "QUOTE CHECK could not be run; the quotations above are unchecked."
            flag = ''
        bench, measured = '', None
        if st.get('measure') and answer and (abandoned or not check):
            bench = ("MEASURE CHECK not run: the task was "
                     + ("ended by the harness at its hard time limit" if abandoned else "stopped")
                     + ". The RESULT above is the worker's word, unchecked.")
        elif st.get('measure') and answer:
            try:
                bench, measured = self._bench_check(st, backend or self._make_backend())
            except Exception as e:
                logger.warning(f"[{self.character_name}] task {label}: measure check failed: {e}")
                bench = f"MEASURE CHECK could not be run ({e}); the RESULT above is unchecked."
        goal = (self._goal_line(st['done_when'], answer, ws.source_text(),
                                bool(st.get('measure')), measured)
                if st.get('done_when') else '')
        report = "\n\n".join(p for p in (answer, note, block, bench, goal) if p)
        st.update(state=('abandoned' if abandoned else 'stopped' if stopped
                         else 'failed' if (why and not answer)
                         else 'unfinished' if why else 'done'),
                  interim=None, question=None)
        self._task_save(st)
        if not st.get('inline'):
            try:
                (self._tasks_dir() / label / 'report.md').write_text(report, encoding='utf-8')
            except Exception as e:
                logger.warning(f"[{self.character_name}] task {label}: report not written: {e}")
        ws.delete()
        if not report:
            return 'EMPTY: research worker produced no answer'
        # Nothing reported: her own stop is not a failure of the tool.
        return ('OK: ' if answer else 'EMPTY: ' if stopped else 'ERROR: ') + flag + report

    def _task_continue(self, label: str, answer: Optional[str]) -> str:
        """Start the next leg of a task that is waiting or was interrupted."""
        st = self._task_load(label)
        if not st or st.get('state') not in ('waiting', 'interrupted'):
            return f"ERROR: no task labelled {label!r} is waiting or interrupted"
        with self._bg_lock:
            if label in self._bg_running or label in self._task_workers:
                return f"ERROR: task {label!r} is already running"
            if len(self._bg_running) >= MAX_RUNNING:
                return (f"ERROR: {MAX_RUNNING} dispatches are running, so task "
                        f"{label!r} was not continued and nothing you gave was "
                        f"kept; do this again when one has finished")
            job = {'id': uuid.uuid4().hex[:8], 'label': label, 'tool': 'research',
                   'tools': st['tools'], 'narrowed': False, 'legs': st['legs'],
                   'query': st['query'], 'resume': True, 'answer': answer,
                   **({k: st[k] for k in ('done_when', 'measure', 'rubric') if st.get(k)}),
                   'started_at': datetime.now().isoformat(timespec='seconds'),
                   'counterpart': st.get('counterpart') or 'User',
                   'source_turn_seq': st.get('source_turn_seq')}
            self._bg_running[label] = job
        self._launch_job(job)
        return (f"OK: task {label!r} is running again; its result will come as "
                f"a background result")

    def _task_unanswered(self, label: str, started_at: Any, legs_used: Any) -> None:
        """The question timer. Does nothing unless the same task is still
        waiting on the same question. If no dispatch slot is free it tries
        again in five minutes."""
        st = self._task_load(label)
        if not (st and st.get('state') == 'waiting'
                and st.get('started_at') == started_at
                and st.get('legs_used') == legs_used):
            return
        with self._bg_lock:
            full = len(self._bg_running) >= MAX_RUNNING
        if full:
            timer = threading.Timer(300, self._task_unanswered,
                                    args=(label, started_at, legs_used))
            timer.daemon = True
            timer.start()
            return
        self._task_continue(
            label, f"No answer came within {QUESTION_SECONDS // 3600} hours. "
                   f"Go on by your own judgment.")

    def _run_task(self, op: Any, label: Any, text: Any = None) -> str:
        """The `task` action: list, status, answer, stop, resume."""
        op, label = str(op or '').strip(), str(label or '').strip()
        if op == 'list':
            root = self._tasks_dir()
            rows = []
            for p in sorted(root.iterdir()) if root.is_dir() else []:
                st = self._task_load(p.name) if p.is_dir() else None
                if st:
                    rows.append(f"{st['label']}: {st['state']}, {st['legs_used']} of "
                                f"up to {st['legs']} legs, {st['steps']} steps, "
                                f"{int(st['elapsed_s'])} s")
            return ("OK: " + "\n".join(rows)) if rows else "EMPTY: no research tasks on record"
        if op not in ('status', 'answer', 'stop', 'resume'):
            return "ERROR: task `op` is one of list, status, answer, stop, resume"
        with self._bg_lock:
            running = self._bg_running.get(label)
        if op == 'stop' and ((running and running.get('tool') == 'research')
                             or label in self._task_workers):
            # A thread owns the task, perhaps before it has written any
            # status. It ends itself: at once if no leg has started,
            # otherwise after the step it is on.
            import time
            self._task_stop.add(label)
            worker = self._task_workers.get(label)
            if worker is not None:
                worker.deadline = time.monotonic()
            if not running:
                return (f"OK: task {label!r} overran its time limit and is already "
                        f"ending; its report is written to "
                        f"{self._tasks_dir() / label / 'report.md'}, not delivered")
            return (f"OK: task {label!r} is told to stop; it ends after the step "
                    f"it is on and its report will come as a background result")
        st = self._task_load(label)
        if not st:
            return f"ERROR: no task labelled {label!r}"
        if op == 'status':
            lines = [f"{label}: {st['state']}; leg {st['legs_used']} of up to "
                     f"{st['legs']}; {st['steps']} steps; {int(st['elapsed_s'])} s of "
                     f"{TASK_SECONDS} s", f"query: {st['query']}"]
            if st.get('question'):
                lines.append(f"waiting for your answer to: {st['question']}")
            if st.get('interim'):
                lines.append(f"last interim report:\n{st['interim']}")
            report = self._tasks_dir() / label / 'report.md'
            if report.is_file() and st['state'] not in ('running', 'waiting', 'interrupted'):
                lines.append(f"its report: {report}")
            return "OK: " + "\n".join(lines)
        if op == 'answer':
            answer = str(text or '').strip()
            if st['state'] != 'waiting':
                return f"ERROR: task {label!r} is {st['state']}, not waiting for an answer"
            if not answer:
                return "ERROR: task answer needs `text`"
            return self._task_continue(label, answer)
        if op == 'resume':
            if st['state'] != 'interrupted':
                return f"ERROR: task {label!r} is {st['state']}; only an interrupted task is resumed"
            return self._task_continue(label, None)
        # stop, for a task no thread owns
        if st['state'] in ('waiting', 'interrupted'):
            self._task_stop.add(label)
            ws = self._make_workspace(self._research_worker_name(label))
            # Not measured: this runs inside her turn, and a measure may take
            # minutes.
            return self._task_finish(st, ws, str(st.get('interim') or '').strip(), check=False)
        return f"ERROR: task {label!r} is {st['state']}; there is nothing to stop"

    def _run_research_inline(self, query: Any, tools: Any = None) -> str:
        """The `research` action: one worker, one leg, run inside the turn,
        which waits for it. Same worker and same tools as a research
        dispatch; it cannot ask a question and stops at INLINE_SECONDS."""
        query = str(query or '').strip()
        if not query:
            return "ERROR: research needs a `query`"
        allowed = self._research_tool_names()
        if tools is None:
            names = allowed
        elif (not isinstance(tools, list) or not tools
              or not all(isinstance(t, str) for t in tools)):
            return "ERROR: `tools` must be a list of tool names, or be left out"
        else:
            refused = [t for t in tools if t not in allowed]
            if refused:
                return (f"ERROR: a research worker cannot be given "
                        f"{', '.join(refused)}; it can be given: {', '.join(allowed)}")
            names = [t for t in allowed if t in tools]
        job = {'id': uuid.uuid4().hex[:8], 'label': f"inline-{uuid.uuid4().hex[:8]}",
               'tool': 'research', 'tools': names, 'legs': 1, 'inline': True,
               'query': query,
               'started_at': datetime.now().isoformat(timespec='seconds')}
        try:
            return self._bg_run_research(job, self._make_backend())
        except Exception as e:
            logger.warning(f"[{self.character_name}] inline research raised: {e}")
            return f"ERROR: research raised: {e}"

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
            # A folder brings exec-script and view-image; list them too, so a
            # list narrowed to those two alone is not shown as empty.
            shown = list(r.get('tools') or []) + (
                [RESEARCH_CODE_TOOL, RESEARCH_IMAGE_TOOL] if r.get('folder') else [])
            given = (f" (tools: {', '.join(shown)})" if r.get('narrowed') else "")
            if r.get('folder'):
                given += f" (folder: {r['folder']})"
            if r.get('done_when'):
                given += f" (done when: {r['done_when']})"
            if r.get('measure'):
                given += f" (measure: {r['measure']})"
            if r.get('rubric'):
                given += f" (rubric: {r['rubric']})"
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
            show_said = isinstance(it, dict) and it.get('show_said') is True
            if isinstance(it, dict) and it.get('show_said') not in (None, True, False):
                logger.warning(f"[{self.character_name}] {SCHEDULE_FILE} item {n}: "
                               f"`show_said` must be true or false; taken as false")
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
                              'show_said': show_said,
                              'instruction': str(it.get('instruction') or '').strip()})
                continue
            if at is None or not text or (every is not None and every <= 0):
                logger.warning(f"[{self.character_name}] {SCHEDULE_FILE} item {n} left out: "
                               f"it needs `text`, an `at` time, and a positive "
                               f"`every_hours` if any")
                continue
            items.append({'text': text, 'at': at, 'every_hours': every,
                          'after_quiet_hours': None, 'tools': tools,
                          'show_said': show_said,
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
        if item.get('show_said'):
            text += self._said_block(item)
            self._turn_reply = ''
        if tools is not None:
            text += ("\n\nBruce limited this turn's tools to: "
                     + ", ".join(tuple(t for t in tools if t not in NEVER_IN_A_LIMITED_TURN)
                                 + ('respond',))
                     + ". No other tool is available in this turn.")
        self._turn_allowed_tools = None if tools is None else frozenset(tools)
        try:
            self._process_user_turn(source=self.character_name, text=text, close=False,
                                    autonomous=True,
                                    trigger=f"schedule: {item['text']}")
        finally:
            self._turn_allowed_tools = None
        if item.get('show_said'):
            self._record_said(item, self._turn_reply)

    def _schedule_said(self) -> Dict[str, List[Dict[str, str]]]:
        f = self._memory_dir() / SCHEDULE_SAID_FILE
        if not f.is_file():
            return {}
        try:
            record = json.loads(f.read_text(encoding='utf-8'))
        except Exception as e:
            logger.warning(f"[{self.character_name}] {SCHEDULE_SAID_FILE} unreadable: {e}")
            return {}
        if not isinstance(record, dict):
            logger.warning(f"[{self.character_name}] {SCHEDULE_SAID_FILE} is not a mapping; ignored")
            return {}
        return record

    def _record_said(self, item: Dict[str, Any], reply: str) -> None:
        """Add what she said in this item's turn to its record. Nothing is
        added for a turn in which she stayed silent."""
        said = ' '.join(str(reply or '').split())
        if not said:
            return
        record = self._schedule_said()
        entries = record.get(item['text'])
        if not isinstance(entries, list):
            entries = []
        entries.append({'at': _now().strftime('%Y-%m-%d %H:%M'), 'text': said[:SAID_CHARS]})
        record[item['text']] = entries[-SAID_KEEP:]
        from utils.file_utils import atomic_write_json
        try:
            atomic_write_json(self._memory_dir() / SCHEDULE_SAID_FILE, record)
        except Exception as e:
            logger.warning(f"[{self.character_name}] {SCHEDULE_SAID_FILE} not written: {e}")

    def _said_block(self, item: Dict[str, Any]) -> str:
        """The record of what she said in this item's earlier turns, for its
        turn's text."""
        entries = self._schedule_said().get(item['text'])
        lines = [f"- [{e.get('at', '')}] {e.get('text', '')}"
                 for e in (entries if isinstance(entries, list) else [])
                 if isinstance(e, dict)]
        if not lines:
            return "\n\nWhat you said in this item's earlier turns: nothing on record."
        return ("\n\nWhat you said in this item's earlier turns (recorded by the "
                "harness, the start of each message, most recent last). This is a "
                "record, not a rule: the procedure above says what to do about a "
                "repeat.\n" + "\n".join(lines))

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



_IMAGE_SUFFIXES = ('.png', '.jpg', '.jpeg', '.webp')


def _quoted_lines(text: str) -> str:
    """`text` with '| ' before every line: output the harness did not write,
    marked so that it cannot pass for a harness section."""
    return "\n".join("| " + ln for ln in str(text).splitlines()) or "| (nothing)"


def _image_state(scratch) -> Dict[Any, Tuple[int, int, int]]:
    """Each image file under `scratch` (links not followed), with what
    changes when it is written: inode, size and modification time."""
    from pathlib import Path
    out: Dict[Any, Tuple[int, int, int]] = {}
    for p in Path(scratch).rglob('*'):
        if p.suffix.lower() in _IMAGE_SUFFIXES and p.is_file() and not p.is_symlink():
            st = p.stat()
            out[p] = (st.st_ino, st.st_size, st.st_mtime_ns)
    return out


def _change_list(folder, scratch, masks=()) -> str:
    """The CHANGE LIST: the files under the worker's scratch directory that
    differ from the folder, and for a changed text file the functions its
    changes fall in, as git's diff names them. Mechanical; it judges nothing.

    git runs on the host over files the worker wrote. So it compares copies
    of the two files, made in an empty temporary directory, with no
    configuration but ours: git reads a .gitattributes found along a file's
    own path even with --no-index, and one the worker left could select a
    filter or hide a change (review, 2026-11-28: a planted `* filter=lfs`
    started git-lfs in the checkout).

    The originals are read on the host, outside the sandbox, so a path under
    one of the folder's `masks`, or one that resolves outside the folder, is
    never read: the hunk headers would show the worker lines of a file it may
    not see (second review, 2026-11-28). Names are printed with control
    characters escaped, so a file name cannot add lines to this section."""
    import filecmp
    import os
    import shutil
    import subprocess
    import tempfile
    import time
    from pathlib import Path
    head = ("CHANGE LIST (by the harness: files under $SCRATCH that differ from the "
            "folder; for a changed text file, the function each change falls in)")
    rows: List[str] = []
    real_folder = os.path.realpath(folder)
    real_masks = [os.path.realpath(m) for m in masks]

    def shown(rel) -> str:
        return str(rel).encode('unicode_escape').decode('ascii')

    def readable(orig) -> bool:
        real = os.path.realpath(orig)
        if not (real == real_folder or real.startswith(real_folder + os.sep)):
            return False
        return not any(real == m or real.startswith(m + os.sep) for m in real_masks)
    started = time.monotonic()
    with tempfile.TemporaryDirectory() as tmp:
        attrs = Path(tmp) / 'attributes'
        attrs.write_text("*.py diff=python\n*.html diff=html\n")
        env = {'PATH': os.environ.get('PATH', '/usr/bin:/bin'), 'HOME': tmp,
               'GIT_CONFIG_GLOBAL': os.devnull, 'GIT_CONFIG_NOSYSTEM': '1',
               'GIT_ATTR_NOSYSTEM': '1', 'GIT_CEILING_DIRECTORIES': tmp, 'LC_ALL': 'C'}
        added: List[str] = []
        late = False
        for p in sorted(Path(scratch).rglob('*')):
            if len(rows) >= CHANGE_LIST_ROWS or time.monotonic() - started > CHANGE_LIST_SECONDS:
                late = True
                break
            if '__pycache__' in p.parts or p.suffix == '.pyc':
                continue
            rel = p.relative_to(scratch)
            if p.is_symlink():
                rows.append(f"- {shown(rel)}: a symbolic link; not compared")
                continue
            if not p.is_file():
                continue
            orig = Path(folder) / rel
            if not readable(orig):
                rows.append(f"- {shown(rel)}: not compared (masked, or outside the folder)")
                continue
            if not orig.is_file():
                added.append(shown(rel))
                continue
            try:
                same = filecmp.cmp(orig, p, shallow=False)
            except OSError as e:
                rows.append(f"- {shown(rel)}: not compared ({e.strerror})")
                continue
            if same:
                continue
            if (p.suffix.lower() in _IMAGE_SUFFIXES or p.name == '.gitattributes'
                    or p.stat().st_size > 2_000_000 or orig.stat().st_size > 2_000_000):
                rows.append(f"- {shown(rel)}: changed (not diffed: an image, a .gitattributes "
                            f"file or over 2 MB)")
                continue
            pair = Path(tmp) / 'pair'
            shutil.rmtree(pair, ignore_errors=True)
            (pair / 'a').mkdir(parents=True)
            (pair / 'b').mkdir()
            name = 'file' + p.suffix.lower()
            try:
                shutil.copyfile(orig, pair / 'a' / name)
                shutil.copyfile(p, pair / 'b' / name)
            except OSError as e:
                rows.append(f"- {shown(rel)}: changed (not diffed: {e.strerror})")
                continue
            try:
                r = subprocess.run(
                    ['git', '-c', f'core.attributesFile={attrs}', 'diff', '--no-index',
                     '--no-color', '--no-ext-diff', '--no-textconv', '-U0', '--',
                     f'a/{name}', f'b/{name}'],
                    capture_output=True, encoding='utf-8', errors='replace',
                    timeout=30, cwd=pair, env=env)
            except subprocess.TimeoutExpired:
                rows.append(f"- {shown(rel)}: changed (the diff timed out)")
                continue
            hunks = [ln for ln in r.stdout.splitlines() if ln.startswith('@@')]
            if r.returncode not in (0, 1) or not hunks:
                rows.append(f"- {shown(rel)}: changed (no function list: binary, or the diff failed)")
                continue
            where = []
            for h in hunks:
                ctx = h.split('@@', 2)[-1].strip() or '(top of file)'
                if ctx not in where:
                    where.append(ctx)
            rows.append(f"- {shown(rel)}: {len(hunks)} change(s), in: " + "; ".join(shown(w) for w in where[:12])
                        + (f"; and {len(where) - 12} more" if len(where) > 12 else ""))
        # Files in the folder that the copy no longer has, such as a test the
        # worker removed. Masked and outside paths are skipped without a row,
        # which would tell the worker they exist. This pass has its own rows
        # and time, so changed files cannot crowd it out (Jill, 2026-11-28).
        deleted, since = 0, time.monotonic()
        for o in sorted(Path(folder).rglob('*')):
            if deleted >= CHANGE_LIST_ROWS or time.monotonic() - since > CHANGE_LIST_SECONDS:
                late = True
                break
            if '__pycache__' in o.parts or o.is_symlink() or not o.is_file() or not readable(o):
                continue
            rel = o.relative_to(folder)
            if not (Path(scratch) / rel).exists() and not (Path(scratch) / rel).is_symlink():
                rows.append(f"- {shown(rel)}: deleted from the copy")
                deleted += 1
        if added:
            rows.append(f"- {len(added)} file(s) added (not in the folder): "
                        + ", ".join(added[:10]) + (", ..." if len(added) > 10 else ""))
        if late:
            rows.append("- (stopped at its limit of rows or time; more files not listed)")
    return "\n".join([head] + (rows or ["- no file differs from the folder"]))
