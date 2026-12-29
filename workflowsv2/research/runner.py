#!/usr/bin/env python3
"""Run a research project as a series of sessions.

    runner.py new NAME                 make the project directory
    runner.py run NAME [--sessions N]  start or continue it, in this terminal
    runner.py run --all                continue every active project (the service)
    runner.py status [NAME]
    runner.py answer NAME "TEXT"       answer its question, or give it a message
    runner.py pause NAME               stop it before its next session

Jill starts and steers projects with her `research-project` tool
(src/tools_projects/), which uses the functions here.

Design: docs/proposals/2026-12-26-research-projects.md. A session is one
`Subagent` loop over the tools below. It starts from the project's files, so
a stopped process loses at most the session it was in.
"""
from __future__ import annotations

import argparse
import copy
import difflib
import fcntl
import importlib.util
import json
import logging
import os
import re
import sys
import time
from concurrent.futures import ThreadPoolExecutor
from datetime import datetime
from pathlib import Path
from typing import Any, Callable, Dict, List, Optional

import yaml

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]
for p in (str(REPO), str(REPO / "src")):
    if p not in sys.path:
        sys.path.insert(0, p)

from chat.backend import backend_from_llm_config              # noqa: E402
from chat.subagents.research import THINK_BUDGET, THINK_NOTE  # noqa: E402
from chat.subagents.subagent import Subagent                  # noqa: E402
from chat.workflow import load_workflow                       # noqa: E402
from utils.hosted_models import hosted_models                 # noqa: E402
from utils.job_report import write_report                     # noqa: E402
from workflowsv2.research import checks, figures, trace       # noqa: E402
from workflowsv2.research.download import (                   # noqa: E402
    Refused, check_public, download, guard_urllib)

logger = logging.getLogger("research")

PROJECTS = HERE / "projects"
#: Python packages for project scripts, beside the sandbox's own. Kept apart
#: because that sandbox is also Jill's.
PACKAGES = HERE / "packages"

STEPS = 40
#: A review is told how many steps are left once this few are.
VERDICT_WARNING = 10
VERDICT_WARNING_SECONDS = 10 * 60
#: Heads what the last checks found, at the end of a delivered report.
LAST_CHECKS = "## The last checks of this report"
APPROACH_WORDS = 700
SESSION_SECONDS = 45 * 60
SCRIPT_LIMITS = {"seconds": 600, "memory_mb": 16384}
#: Characters of one result shown to the model: the start and the end. The
#: whole result is in its run file.
SHOWN_HEAD, SHOWN_TAIL = 6000, 2000
#: The notebook is given whole up to this size, then its latest part.
NOTEBOOK_CHARS = 60_000
DOWNLOAD_TOTAL = 5 * 1024 ** 3
PROJECT_TOTAL = 20 * 1024 ** 3
ASK_FILES, ASK_CHARS, ASK_PARALLEL, ASK_TOKENS = 20, 200_000, 4, 8192
#: Sessions in a row without a result before the project stops, and failed
#: model calls in a row before the process gives up and leaves the restart
#: to the service.
NO_RESULT_SESSIONS = 3
FAILED_SESSIONS = 5

KINDS = ("result", "negative", "method", "problem")
#: Runs an entry may not rest on: a search returns a model's summary.
NOT_EVIDENCE = ("search-web",)

LOCAL_MODEL = {"server": "local", "model": "", "vllm_url": "http://127.0.0.1:5000",
               "is_reasoning_model": False, "reasoning_levels": "model"}

TEMPLATE = """---
# `local`, or the name of a file under measure/models/. A hosted model costs
# money and is sent everything in this project.
model: local
# The model that reviews the report. Leave it out to use `model`.
# reviewer: fw_deepseek_v41flash1214_medium
sessions: 12
hours: 8
web_searches: 40
# A folder that gets a short report when the project has a question, after a
# review, and when it ends (the inbox of an agent's job-reports sensor).
# inbox: scenarios/jill_chat/Jill/inbox
---
# {name}

## Question

## What the answer is for

## What answer would change that decision

## What would make this work pointless

## What counts as done

## Background and data
"""


def now() -> str:
    return datetime.now().astimezone().isoformat(timespec="seconds")


class Project:
    def __init__(self, name: str):
        if not re.fullmatch(r"[\w-]+", name):
            raise SystemExit("a project name has only letters, digits, hyphens and underscores")
        self.name = name
        self.dir = PROJECTS / name
        self.workspace, self.runs, self.downloads, self.sessions = (
            self.dir / d for d in ("workspace", "runs", "downloads", "sessions"))
        self.notebook, self.plan = self.dir / "NOTEBOOK.md", self.dir / "PLAN.md"
        self.approach, self.approach_doubts, self.report_doubts = (
            self.dir / f for f in ("APPROACH.md", "APPROACH_DOUBTS.md", "REPORT_DOUBTS.md"))
        self._state = self.dir / "state.json"
        # Written by a person's command while a session may be running, so
        # they are not in state.json, which the session keeps rewriting.
        self.pause_file, self._messages = self.dir / "PAUSE", self.dir / "messages.jsonl"

    def create(self, assignment: str = "") -> None:
        self.dir.mkdir(parents=True)
        for d in (self.workspace, self.runs, self.downloads, self.sessions):
            d.mkdir()
        (self.dir / "PROJECT.md").write_text(
            assignment or TEMPLATE.format(name=self.name))
        self.notebook.write_text("")
        self.save({"status": "new", "sessions": 0, "seconds": 0.0, "without_result": 0,
                   "entries": 0, "runs": 0, "web_searches": 0, "handoff": "",
                   "messages_read": 0, "review_due": False, "reviews": 0,
                   # `approach`: due, then doubted (sent back once with the
                   # checks' doubts), asked (the person has it), answered.
                   # Projects made before 2026-12-28 have none and need none.
                   "approach": "due",
                   # The full review is done, and corrections are due or made.
                   "correcting": False,
                   "open_problems": [], "question": "", "reason": "", "open_session": None,
                   "tokens": {"calls": 0, "prompt": 0, "cached": 0, "completion": 0}})

    def load(self) -> Dict[str, Any]:
        if not self._state.is_file():
            raise SystemExit(f"no project {self.name!r} under {PROJECTS}")
        return json.loads(self._state.read_text())

    def save(self, state: Dict[str, Any]) -> None:
        self._replace(self._state, json.dumps(state, indent=1))

    @staticmethod
    def _replace(path: Path, text: str) -> None:
        """Another process may read the file at any moment."""
        tmp = path.with_suffix(".tmp")
        tmp.write_text(text)
        os.replace(tmp, path)

    def assignment(self) -> tuple:
        """(limits, text) from PROJECT.md."""
        raw = (self.dir / "PROJECT.md").read_text()
        m = re.match(r"---\n(.*?)\n---\n(.*)", raw, re.S)
        if not m:
            raise SystemExit("PROJECT.md must begin with its limits between two --- lines")
        limits = yaml.safe_load(m[1])
        lacking = [k for k in ("model", "sessions", "hours", "web_searches")
                   if (limits or {}).get(k) is None]
        if lacking:
            raise SystemExit(f"PROJECT.md does not give: {', '.join(lacking)}")
        return limits, m[2].strip()

    def messages(self) -> List[str]:
        if not self._messages.is_file():
            return []
        return [json.loads(ln) for ln in self._messages.read_text().splitlines() if ln.strip()]

    def add_message(self, text: str) -> None:
        """Give the project an answer or an instruction. It also becomes part
        of the assignment: later sessions and the reviewer read only that."""
        state = self.load()
        if state["status"] == "waiting" and state["question"]:
            text = f"The project asked: {state['question']}\nAnswer: {text}"
        with open(self._messages, "a") as f:
            f.write(json.dumps(f"[{now()}] {text}") + "\n")
        path = self.dir / "PROJECT.md"
        heading = "\n## Added after the start\n\nWhere this differs from the text above, this applies.\n"
        with open(path, "a") as f:
            f.write(("" if heading in path.read_text() else "\n" + heading)
                    + f"\n[{now()}] {text}\n")

    def add_hours(self, hours: int) -> None:
        """Allow this many more hours, and two sessions for each."""
        limits, text = self.assignment()
        limits["hours"] += hours
        limits["sessions"] += 2 * hours
        self._replace(self.dir / "PROJECT.md",
                      f"---\n{yaml.safe_dump(limits, sort_keys=False)}---\n{text}\n")

    def index(self) -> List[Dict[str, Any]]:
        path = self.runs / "index.jsonl"
        if not path.is_file():
            return []
        return [json.loads(ln) for ln in path.read_text().splitlines() if ln.strip()]

    def size(self, *dirs: Path) -> int:
        return sum(f.lstat().st_size for d in dirs for f in d.rglob("*")
                   if f.is_file() and not f.is_symlink())

    def review_dir(self, n: int) -> Path:
        return self.dir / f"review-{n:02d}"

    def lock(self):
        """Held by the process that runs the project, until it is closed."""
        f = open(self.dir / "lock", "w")
        try:
            fcntl.flock(f, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            f.close()
            return None
        return f


def load_tool(name: str):
    spec = importlib.util.spec_from_file_location(
        "research_tool_" + name.replace("-", "_"), REPO / "src/tools" / name / "tool.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


class Usage(logging.Handler):
    """Adds up the token counts the backend logs for each model call."""

    def __init__(self, tokens: Dict[str, int]):
        super().__init__()
        self.tokens = tokens

    def emit(self, record: logging.LogRecord) -> None:
        if not str(record.msg).startswith("<llm-usage>"):
            return
        _, prompt, cached, completion = record.args[:4]
        self.tokens["calls"] += 1
        for key, n in (("prompt", prompt), ("cached", cached), ("completion", completion)):
            self.tokens[key] += int(n or 0)


CATALOG = """- `{"thought": ..., "tool": "run", "purpose": <one line>, "script": <bash>}`: run a bash script. The working directory is `workspace/`, the only place it can write; `../downloads/`, `../runs/` and `../NOTEBOOK.md` can be read. There is no network. For Python use `python3 - <<'EOF'`, or write a file first and run it. pandas, numpy, scikit-learn and pyarrow are installed. A script is stopped after 10 minutes or at 16 GB of memory.
- `{"thought": ..., "tool": "download", "url": <string>, "name": <file name, optional>}`: fetch one public file into `downloads/`. At most 1 GB a file and 5 GB in all. For a Hugging Face dataset, `https://huggingface.co/api/datasets/<owner>/<name>/tree/main?recursive=true` lists the files and `https://huggingface.co/datasets/<owner>/<name>/resolve/main/<path>` is one of them.
- `{"thought": ..., "tool": "fetch-text", "url": <string>, "section": <optional>, "part": <number, optional>}`: read a web page or a PDF. A research PDF comes back as a list of sections: call again with `section`. Another long page comes back in numbered parts: call again with `part`.
- `{"thought": ..., "tool": "search-web", "query": <string>}`: a model searches the web and summarises what it found, with its sources.
- `{"thought": ..., "tool": "semantic-scholar", "query": <string>}`: search for papers. With `"paper_id"` in place of `query`, list that paper's references.
- `{"thought": ..., "tool": "ask-model", "purpose": <one line>, "prompt": <string>, "files": [<path>, ...]}`: give the prompt and one file to a model that sees nothing else, once for each file. At most 20 files a call, each at most 200,000 characters. Paths are relative to the project, for example `workspace/case1.txt`. The model is given each file's text and not its name; the names in the saved answers are added afterwards. State in the prompt everything the model needs and the form of answer you want. The answers are saved together in one run.
- `{"thought": ..., "tool": "plan", "text": <string>}`: replace PLAN.md.
- `{"thought": ..., "tool": "record", "kind": "result"|"negative"|"method"|"problem", "title": <string>, "text": <string>, "runs": [<run number>, ...], "unchecked": {<number as written>: <reason>} (optional)}`: add a notebook entry.
- `{"thought": ..., "tool": "approach", "text": <string>}`: hand in the approach page, at most 700 words. The first time, a model checks it, and you get its doubts and revise the page. The second time, or when it has no doubts, the page goes to the person and the session ends.
- `{"thought": ..., "tool": "ask-person", "question": <string>}`: ask the person who set the project, and end the session.
- `{"thought": ..., "tool": "finish", "unchecked": {<number as written>: <reason>} (optional)}`: hand in `workspace/REPORT.md` for review, and end the session.
- `{"thought": ..., "tool": "respond", "text": <string>}`: end this session. The text is the handoff: what you did, what you now believe and on which entries, and exactly what the next session should do first."""

#: The reviewer's tools: those that read and compute, and the verdict.
REVIEW_CATALOG = "\n".join(
    ln for ln in CATALOG.replace(
        "The working directory is `workspace/`, the only place it can write; `../downloads/`,",
        "The working directory is a new one of your own, the only place it can write; "
        "`../workspace/` (the worker's files), `../downloads/`,").split("\n")
    if any(f'"tool": "{t}"' in ln for t in
           ("run", "fetch-text", "search-web", "semantic-scholar", "ask-model"))) + """
- `{"thought": ..., "tool": "verdict", "checked": <string>, "problems": [{"serious": true|false, "claim": <what the report says>, "problem": <what is wrong>, "evidence": <what you read and what it shows>, "quotes": [{"source": <run number, or a path such as "workspace/table.csv", "PROJECT.md", "NOTEBOOK.md" or "REPORT.md" (the report under review)>, "text": <exact words>}, ...]}, ...]}`: give your verdict and end the review. `checked` says which findings you tested and how, and what you could not check. `problems` may be an empty list."""


class Session(Subagent):
    label = "session"
    max_iters = STEPS
    last_word = True

    def __init__(self, project: Project, state: Dict[str, Any], number: int,
                 backend, limits: Dict[str, Any], assignment: str, local: bool,
                 messages: List[str]):
        super().__init__(backend, project.sessions / f"{number:03d}",
                         deadline=time.monotonic() + SESSION_SECONDS, unclamped=True)
        if local:
            # The cap exists only on the local server; see research.py.
            self.thinking_budget, self.effort_note = THINK_BUDGET, THINK_NOTE
        self.p, self.state, self.number = project, state, number
        self.limits, self.assignment, self.messages = limits, assignment, messages
        self.log_path = project.sessions / f"{number:03d}.jsonl"
        self.ended = ""          # what ended the session early
        self.work = project.workspace       # where its scripts run and write
        self.results = 0
        self._tools: Dict[str, Any] = {}

    # -- prompt ------------------------------------------------------------

    method, catalog = "METHOD.md", CATALOG
    after = "Another session follows, so do not hurry the work to fit it into this one."

    def system_prompt(self) -> str:
        return (load_workflow(HERE / "method" / self.method)
                + "\n# The assignment (PROJECT.md)\n\n" + self.assignment
                + "\n\n# Tools\n\nEvery reply is one JSON object that names one tool. "
                  "`thought` is one or two sentences.\n\n" + self.catalog
                + "\n\nA result starts with `OK:`, `EMPTY:` (it worked and found nothing) or "
                  "`ERROR:` (it failed; do not repeat the same call). A long result is shown "
                  "in part, and its run file holds all of it.\n\n"
                  f"You have {STEPS} steps in this session and one action a step. "
                + self.after)

    def last_word_note(self) -> str:
        return ("NOTE: this session is out of steps and no further tool will run. Emit "
                "`respond` now with the handoff: what you did, what you now believe and on "
                "which entries, what was not recorded, and what the next session should do "
                "first.")

    def budget_exhausted_observation(self) -> str:
        return ("ERROR: this session is out of time and no further tool will run in it. "
                "Emit `respond` now with the handoff.")

    def briefing(self) -> str:
        s, lim = self.state, self.limits
        notebook = self.p.notebook.read_text()
        if len(notebook) > NOTEBOOK_CHARS:
            cut = notebook.find("\n## Entry ", len(notebook) - NOTEBOOK_CHARS)
            notebook = ("[Earlier entries are not shown. Read them in ../NOTEBOOK.md with "
                        "`run`.]\n" + notebook[cut if cut > 0 else -NOTEBOOK_CHARS:])
        runs = self.p.index()
        parts = [
            f"This is session {self.number}. {now()}. Remaining: "
            f"{lim['sessions'] - self.number + 1} session(s) counting this one, "
            f"{lim['hours'] - s['seconds'] / 3600:.1f} hours, "
            f"{lim['web_searches'] - s['web_searches']} web searches.",
            "# PLAN.md\n\n" + (self.p.plan.read_text() if self.p.plan.is_file()
                               else "(none yet)"),
            "# NOTEBOOK.md\n\n" + (notebook.strip() or "(empty)"),
            "# Latest runs\n\n" + ("\n".join(
                f"- run {r['id']} ({r['kind']}, session {r['session']}): {r['purpose']}"
                for r in runs[-40:]) or "(none)"),
            "# Handoff from the last session\n\n" + (s["handoff"] or "(none)")]
        if self.p.approach.is_file():
            parts.append("# The approach page\n\n" + self.p.approach.read_text())
        if s.get("approach") == "due":
            parts.append("The approach page has not been handed in yet.")
        elif s.get("approach") == "doubted":
            parts.append("# Doubts about the approach page\n\n" + self.p.approach_doubts.read_text()
                         + "\n\nRevise the page and hand it in again with `approach`.")
        elif s.get("approach") == "answered" and self.p.approach_doubts.is_file():
            parts.append("# Doubts that were shown to the person with the page\n\n"
                         + self.p.approach_doubts.read_text()
                         + "\n\nThe person's answer is in the assignment. A doubt it does not "
                           "mention is still open: take it as a question while you work.")
        if s.get("reviews"):
            folder = self.p.review_dir(s["reviews"])
            parts.append("# Review of the last report you handed in\n\n"
                         + (folder / "REVIEW.md").read_text())
            if (folder / "DOUBTS.md").is_file():
                parts.append("# Doubts of the local model about that report\n\n"
                             + (folder / "DOUBTS.md").read_text())
        if self.messages:
            parts.append("# New from the person who set the project\n\n"
                         + "\n\n".join(self.messages))
        return "\n\n".join(parts) + "\n\nContinue the project."

    # -- runs --------------------------------------------------------------

    def _open_run(self, kind: str, purpose: str) -> int:
        self.state["runs"] += 1
        self.p.save(self.state)
        n = self.state["runs"]
        with open(self.p.runs / "index.jsonl", "a") as f:
            f.write(json.dumps({"id": n, "kind": kind, "session": self.number,
                                "purpose": " ".join(purpose.split())[:200], "at": now()}) + "\n")
        return n

    def _close_run(self, n: int, status: str, text: str) -> str:
        (self.p.runs / f"{n:04d}.txt").write_text(text)
        shown = text
        if len(text) > SHOWN_HEAD + SHOWN_TAIL:
            shown = (text[:SHOWN_HEAD] + f"\n[... {len(text) - SHOWN_HEAD - SHOWN_TAIL:,} "
                     f"characters not shown; the whole result is ../runs/{n:04d}.txt ...]\n"
                     + text[-SHOWN_TAIL:])
        return f"{status}: [run {n}]\n{shown}"

    def _tool(self, name: str):
        if name not in self._tools:
            self._tools[name] = load_tool(name)
            if name == "fetch-text":
                # A page rendered in a browser can contact the home network.
                self._tools[name].HAS_PLAYWRIGHT = False
        return self._tools[name]

    def _shared(self, name: str, args: Dict[str, Any], purpose: str) -> str:
        """Call one of the shared tools and keep what it returned."""
        n = self._open_run(name, purpose)
        try:
            out = self._tool(name).react_invoke(args, character_name=f"research-{self.p.name}",
                                                backend=self.llm_backend)
        except Exception as e:                                   # noqa: BLE001
            logger.warning("%s failed: %s", name, e)
            out = {"status": "error", "text": f"{type(e).__name__}: {e}"}
        return self._close_run(n, str(out.get("status", "error")).upper(), out.get("text") or "")

    # -- tools -------------------------------------------------------------

    def _run(self, a: Dict[str, Any]) -> str:
        script, purpose = a.get("script"), str(a.get("purpose") or "").strip()
        if not isinstance(script, str) or not script.strip() or not purpose:
            return "ERROR: run needs a `script` and a `purpose`"
        if self.p.size(self.p.dir) > PROJECT_TOTAL:
            return (f"ERROR: the project holds more than {PROJECT_TOTAL:,} bytes. "
                    f"Nothing was run. Use ask-person.")
        n = self._open_run("run", purpose)
        path = self.p.runs / f"{n:04d}.sh"
        path.write_text(script)
        wrapped = (f"export PYTHONPATH={PACKAGES}\nbash {path} 2>&1\n"
                   'code=$?; [ $code -eq 0 ] || echo "[exit code $code]"')
        p = self.p
        out = self._tool("exec-script").react_invoke(
            {"script": wrapped}, character_name=f"research-{p.name}",
            # The first is the working directory.
            exec_scope={"read": [str(x) for x in (self.work, p.workspace, p.runs,
                                                  p.downloads, p.notebook, PACKAGES)],
                        "write": [str(self.work)]},
            limits=SCRIPT_LIMITS)
        return self._close_run(n, str(out["status"]).upper(), out["text"])

    def _download(self, a: Dict[str, Any]) -> str:
        url = str(a.get("url") or "").strip()
        room = DOWNLOAD_TOTAL - self.p.size(self.p.downloads)
        try:
            path = download(url, self.p.downloads, str(a.get("name") or ""), room=room)
        except Refused as e:
            return f"ERROR: not downloaded: {e}"
        except Exception as e:                                   # noqa: BLE001
            logger.warning("download of %s failed: %s", url, e)
            return f"ERROR: not downloaded: {type(e).__name__}: {e}"
        n = self._open_run("download", url)
        return self._close_run(n, "OK", f"downloads/{path.name}, "
                                        f"{path.stat().st_size:,} bytes, from {url}")

    def _fetch(self, a: Dict[str, Any]) -> str:
        url = str(a.get("url") or "").strip()
        try:
            check_public(url)
        except Refused as e:
            return f"ERROR: not read: {e}"
        args = {k: a[k] for k in ("section", "part") if a.get(k) is not None}
        return self._shared("fetch-text", {"url": url, **args},
                            " ".join([url, *(f"{k}={v}" for k, v in args.items())]))

    def _search(self, a: Dict[str, Any]) -> str:
        if self.state["web_searches"] >= self.limits["web_searches"]:
            return "ERROR: the project has used all its web searches"
        self.state["web_searches"] += 1
        return self._shared("search-web", {"query": a.get("query")}, str(a.get("query")))

    def _papers(self, a: Dict[str, Any]) -> str:
        args = {k: a[k] for k in ("query", "paper_id", "limit") if a.get(k) is not None}
        return self._shared("semantic-scholar", args,
                            str(args.get("paper_id") or args.get("query")))

    def _project_file(self, name: Any) -> Path:
        """A readable file of this project. A script can leave a symbolic
        link in the workspace, so the resolved path is what is checked."""
        path = (self.p.dir / str(name)).resolve()
        allowed = [d.resolve() for d in (self.work, self.p.workspace, self.p.runs,
                                         self.p.downloads)]
        if not any(d in path.parents for d in allowed):
            raise Refused(f"{name}: not in workspace/, runs/ or downloads/")
        if not path.is_file():
            raise Refused(f"{name}: no such file")
        return path

    def _ask_model(self, a: Dict[str, Any]) -> str:
        prompt, names = str(a.get("prompt") or "").strip(), a.get("files")
        purpose = str(a.get("purpose") or "").strip()
        if not prompt or not purpose or not isinstance(names, list) or not names:
            return "ERROR: ask-model needs a `purpose`, a `prompt` and a list of `files`"
        if len(names) > ASK_FILES:
            return f"ERROR: at most {ASK_FILES} files a call"
        texts = []
        try:
            for name in names:
                text = self._project_file(name).read_text(errors="replace")
                if len(text) > ASK_CHARS:
                    raise Refused(f"{name}: {len(text):,} characters; at most {ASK_CHARS:,}")
                texts.append(text)
        except Refused as e:
            return f"ERROR: {e}. Nothing was asked."

        def ask(text: str) -> str:
            backend = copy.copy(self.llm_backend)
            try:
                return backend.chat([{"role": "user", "content": f"{prompt}\n\n---\n\n{text}"}],
                                    max_tokens=ASK_TOKENS,
                                    reasoning_effort=self.reasoning_effort,
                                    **self._budget_kw()).strip() or "[no answer]"
            except Exception as e:                               # noqa: BLE001
                logger.warning("ask-model call failed: %s", e)
                return f"[failed: {type(e).__name__}: {e}]"

        n = self._open_run("ask-model", purpose)
        with ThreadPoolExecutor(ASK_PARALLEL) as pool:
            answers = list(pool.map(ask, texts))
        (self.p.runs / f"{n:04d}.prompt").write_text(prompt)
        return self._close_run(n, "OK", "\n\n".join(
            f"=== {name}\n{answer}" for name, answer in zip(names, answers)))

    def _plan(self, a: Dict[str, Any]) -> str:
        text = str(a.get("text") or "").strip()
        if not text:
            return "ERROR: plan needs `text`"
        self.p.plan.write_text(text + "\n")
        return "OK: PLAN.md replaced"

    @staticmethod
    def _unchecked(a: Dict[str, Any]) -> Dict[str, str]:
        given = a.get("unchecked")
        return ({str(k).strip(): str(v).strip() for k, v in given.items() if str(v).strip()}
                if isinstance(given, dict) else {})

    def _record(self, a: Dict[str, Any]) -> str:
        kind = a.get("kind")
        title, text = (" ".join(str(a.get("title") or "").split()),
                       str(a.get("text") or "").strip())
        if kind not in KINDS or not title or not text:
            return f"ERROR: record needs a `title`, a `text` and a `kind`: {', '.join(KINDS)}"
        known = {r["id"]: r["kind"] for r in self.p.index()}
        try:
            runs = [int(r) for r in (a.get("runs") or [])]
        except (TypeError, ValueError):
            return "ERROR: `runs` is a list of run numbers"
        bad = [r for r in runs if r not in known]
        if bad:
            return f"ERROR: no such run: {bad}"
        weak = [r for r in runs if known[r] in NOT_EVIDENCE]
        if weak:
            return (f"ERROR: not recorded. Run {weak} is a web search, which is a model's "
                    f"summary. Read the source and name that run.")
        if kind in ("result", "negative") and not runs:
            return f"ERROR: a {kind} names the runs it rests on"
        unchecked = self._unchecked(a)
        # An interrupted run has a number and no output.
        outputs = [f.read_text(errors="replace") for f in
                   (self.p.runs / f"{r:04d}.txt" for r in runs) if f.is_file()]
        lost = [m for m in figures.missing(f"{title}\n{text}", outputs) if m not in unchecked]
        if lost:
            return (f"ERROR: not recorded. These numbers are not in the output of the runs you "
                    f"named: {', '.join(lost)}. Correct them, name the run that shows them, or "
                    f"print them with a script. If that cannot be done, list each in "
                    f"`unchecked`, exactly as written here, with the reason.")
        self.state["entries"] += 1
        n = self.state["entries"]
        lines = [f"\n## Entry {n} ({kind}): {title}", "", text, "",
                 f"Runs: {', '.join(f'{r} ({known[r]})' for r in runs) or 'none'}. "
                 f"Session {self.number}, {now()}."]
        lines += [f"Not checked: {k} ({v})" for k, v in unchecked.items()]
        with open(self.p.notebook, "a") as f:
            f.write("\n".join(lines) + "\n")
        self.results += kind in ("result", "negative")
        self.p.save(self.state)
        return f"OK: entry {n} recorded"

    def _doubts(self, text: str, to: Path) -> bool:
        """Have the local model check an approach or a report, whatever model
        does the work, and keep what it says. True if it named a problem."""
        found, said = checks.doubts(self.assignment, text, make_backend("local"))
        to.write_text(said + "\n")
        return found

    def _approach(self, a: Dict[str, Any]) -> str:
        text = str(a.get("text") or "").strip()
        if not text:
            return "ERROR: approach needs `text`"
        if len(text.split()) > APPROACH_WORDS:
            return (f"ERROR: not handed in. The page has {len(text.split()):,} words, and the "
                    f"person is to read one page: at most {APPROACH_WORDS}. Keep what they need "
                    "in order to see whether you understood them. Leave out figures and methods; "
                    "those belong in the plan or the notebook.")
        if self.state.get("approach") not in ("due", "doubted"):
            return ("ERROR: the approach page has been answered. If the approach must change "
                    "in a way the person would want to know, use ask-person.")
        self.p.approach.write_text(text + "\n")
        found = self._doubts(text, self.p.approach_doubts)
        if found and self.state["approach"] == "due":
            self.state["approach"] = "doubted"
            return ("OK: the page was checked and has not gone to the person yet. Take each "
                    "doubt below as a question. Change the page where it is right, and say on "
                    "the page why not where it is wrong. Then hand the page in again.\n\n"
                    + self.p.approach_doubts.read_text())
        self.state["approach"], self.ended = "asked", "question"
        # Set by Jill's tool. A revised page has not been shown yet.
        self.state.pop("approach_shown_at", None)
        self.state["question"] = ("Is the case followed on the approach page what you meant, "
                                  "and may the work go on as the page says?")
        return "OK: the page goes to the person. Emit `respond` now with the handoff."

    def _ask_person(self, a: Dict[str, Any]) -> str:
        question = str(a.get("question") or "").strip()
        if not question:
            return "ERROR: ask-person needs a `question`"
        self.state["question"], self.ended = question, "question"
        return "OK: the question is recorded. Emit `respond` now with the handoff."

    def _finish(self, a: Dict[str, Any]) -> str:
        if self.state.get("approach", "answered") != "answered":
            return "ERROR: the person has not answered the approach page. Hand it in first."
        try:
            report = self._project_file("workspace/REPORT.md").read_text(errors="replace")
        except Refused as e:
            return f"ERROR: {e}"
        if not re.search(r"(?m)^## Entry \d+ \((?:result|negative)\)", self.p.notebook.read_text()):
            return "ERROR: the notebook has no result and no negative result to report"
        unchecked = self._unchecked(a)
        lost = [m for m in figures.missing(report, [self.p.notebook.read_text()])
                if m not in unchecked]
        if lost:
            return (f"ERROR: not accepted. These numbers in the report are not in the "
                    f"notebook: {', '.join(lost)}. Correct them, or record what they rest on "
                    f"first. If that cannot be done, list each in `unchecked`, exactly as "
                    f"written here, with the reason.")
        if unchecked:
            report += ("\n\n## Numbers the program did not find in the notebook\n\n"
                       + "\n".join(f"- {k}: {v}" for k, v in unchecked.items()) + "\n")
        (self.p.dir / "REPORT_UNDER_REVIEW.md").write_text(report)
        self.state["doubted"] = self._doubts(report, self.p.report_doubts)
        self.ended = "review"
        return "OK: the report goes to review. Emit `respond` now with the handoff."

    def _handlers(self) -> Dict[str, Callable[[Dict[str, Any]], str]]:
        return {"run": self._run, "download": self._download, "fetch-text": self._fetch,
                 "search-web": self._search, "semantic-scholar": self._papers,
                 "ask-model": self._ask_model, "plan": self._plan, "record": self._record,
                 "approach": self._approach, "ask-person": self._ask_person,
                 "finish": self._finish}

    def step_note(self) -> str:
        """Added to each tool result."""
        return ""

    def primitives(self) -> Dict[str, Callable[[Dict[str, Any]], str]]:
        def logged(name: str, handler):
            def call(action: Dict[str, Any]) -> str:
                # Read before the tool runs: it may call the model itself.
                reasoning = getattr(self.llm_backend, "last_reasoning", None)
                obs = (handler(action) if not self.ended else
                       "ERROR: this session has ended. Emit `respond` now.")
                obs += self.step_note()
                with open(self.log_path, "a") as f:
                    f.write(json.dumps({"at": now(), "reasoning": reasoning, "action": action,
                                        "result": obs}) + "\n")
                self.p.save(self.state)
                logger.info("%s session %d: %s: %s", self.p.name, self.number, name,
                            obs.split("\n", 1)[0][:160])
                return obs
            return call
        return {name: logged(name, h) for name, h in self._handlers().items()}


class Review(Session):
    """One session that tries to show the handed-in report is wrong. It is
    given the assignment and the report, not the plan, the handoff or the
    local model's doubts."""
    method, catalog = "REVIEW.md", REVIEW_CATALOG
    # A review of 2026-12-28 had 11 of its 40 steps cut off at the default of
    # 16384 and ended without a verdict.
    max_tokens = 32768
    after = "There is no later session for this review: give your verdict in this one."

    def __init__(self, *args, **kw):
        super().__init__(*args, **kw)
        self.work = self.p.review_dir(self.state.get("reviews", 0) + 1)
        self.work.mkdir(exist_ok=True)
        self.serious: List[str] = []

    def step_note(self) -> str:
        seconds = self.deadline - time.monotonic()
        if self.ended or (self.steps_left > VERDICT_WARNING
                          and seconds > VERDICT_WARNING_SECONDS):
            return ""
        return (f"\n\nNOTE: {self.steps_left} step(s) and {max(0, seconds) / 60:.0f} minute(s) "
                "are left. A review that ends without "
                "`verdict` is lost. Give your verdict on what you have checked, and say in "
                "`checked` what you could not.")

    def last_word_note(self) -> str:
        return ("NOTE: this review is out of steps and no further tool will run. Emit "
                "`respond` now with what you checked and what you found.")

    def budget_exhausted_observation(self) -> str:
        return ("ERROR: this review is out of time and no further tool will run. Emit "
                "`respond` now with what you checked and what you found.")

    def briefing(self) -> str:
        runs = "\n".join(f"- run {r['id']} ({r['kind']}): {r['purpose']}" for r in self.p.index())
        return ("# The report\n\n" + (self.p.dir / "REPORT_UNDER_REVIEW.md").read_text()
                + "\n\n# The worker's runs\n\n" + runs
                + "\n\nReview the report. End with `verdict`.")

    def _quote_found(self, quote: Any) -> bool:
        """Whether the quoted words are in the named run or file, ignoring
        differences in spacing and line breaks."""
        if not isinstance(quote, dict):
            return False
        def flat(text: str) -> str:
            return " ".join(text.split())
        source, text = str(quote.get("source") or "").strip(), flat(str(quote.get("text") or ""))
        run = re.fullmatch(r"(?:run )?0*(\d+)", source, re.I)
        named = {"PROJECT.md": self.p.dir / "PROJECT.md", "NOTEBOOK.md": self.p.notebook,
                 "REPORT.md": self.p.dir / "REPORT_UNDER_REVIEW.md"}
        if run:
            files = list(self.p.runs.glob(f"{int(run[1]):04d}.*"))
        elif source in named:
            files = [named[source]]
        else:
            try:
                files = [self._project_file(source)]
            except Refused:
                return False
        return bool(text) and any(text in flat(f.read_text(errors="replace")) for f in files)

    def _verdict(self, a: Dict[str, Any]) -> str:
        checked, problems = str(a.get("checked") or "").strip(), a.get("problems")
        if not checked or not isinstance(problems, list):
            return "ERROR: verdict needs `checked` and a list of `problems`"
        for x in problems:
            if not isinstance(x, dict) or not isinstance(x.get("serious"), bool) or not all(
                    str(x.get(k) or "").strip() for k in ("claim", "problem", "evidence")):
                return ("ERROR: each problem needs `serious` (true or false), `claim`, "
                        "`problem` and `evidence`")
            if not isinstance(x.get("quotes"), list) or not x["quotes"]:
                return f"ERROR: this problem has no `quotes`: {x['problem'][:200]}"
        lost = [q for x in problems for q in x["quotes"] if not self._quote_found(q)]
        if lost:
            return ("ERROR: the verdict is not recorded. These quotations are not in the source "
                    "named for them:\n" + "\n".join(json.dumps(q)[:400] for q in lost)
                    + "\nOpen each source again and quote it exactly, or drop the problem.")
        lines = [f"Session {self.number}, {now()}.", "", f"Checked: {checked}"]
        for n, x in enumerate(sorted(problems, key=lambda x: not x["serious"]), 1):
            lines += ["", f"### Problem {n} ({'serious' if x['serious'] else 'minor'})", "",
                      f"The report says: {x['claim']}", "", f"Problem: {x['problem']}", "",
                      f"Evidence: {x['evidence']}", ""]
            lines += [f"Quoted from {q['source']}: {q['text']}" for q in x["quotes"]]
        if not problems:
            lines += ["", "No problem found."]
        (self.work / "REVIEW.md").write_text("\n".join(lines) + "\n")
        self.serious = [str(x["problem"]).strip() for x in problems if x["serious"]]
        self.ended = "reviewed"
        return "OK: the verdict is recorded. Emit `respond` now."

    def _handlers(self) -> Dict[str, Callable[[Dict[str, Any]], str]]:
        return {"run": self._run, "fetch-text": self._fetch, "search-web": self._search,
                "semantic-scholar": self._papers, "ask-model": self._ask_model,
                "verdict": self._verdict}


class Closing(Review):
    """The last check of a corrected report. It looks at the corrections and
    what they changed, not at the whole report again."""
    method = "CLOSING.md"

    def briefing(self) -> str:
        last = self.p.review_dir(self.state["reviews"])
        old, new = ((f.read_text().splitlines()) for f in
                    (last / "REPORT.md", self.p.dir / "REPORT_UNDER_REVIEW.md"))
        changes = "\n".join(list(difflib.unified_diff(old, new, lineterm="", n=0))[2:])
        doubts = last / "DOUBTS.md"
        return ("# The review that asked for corrections\n\n" + (last / "REVIEW.md").read_text()
                + ("\n\n# Doubts of another model about the same report\n\n" + doubts.read_text()
                   if doubts.is_file() else "")
                + "\n\n# What changed in the report (- before, + after)\n\n"
                + (changes or "(nothing)") + "\n\n" + super().briefing())


def unread(p: Project, state: Dict[str, Any]) -> bool:
    return len(p.messages()) > state["messages_read"]


def after_review(p: Project, state: Dict[str, Any], review: Review, model: str) -> None:
    """Apply a review. One that ended without a verdict is due again. After
    the full review the worker corrects the report once, if there is anything
    to correct. After the closing check the report is delivered, with what is
    left as limits on it. If the person has sent something the worker has not
    read, the work goes on and a new full review follows."""
    if not review.ended:
        return
    state["reviews"] = state.get("reviews", 0) + 1
    state["review_due"] = False
    state["open_problems"] = review.serious
    folder = p.review_dir(state["reviews"])
    report = (p.dir / "REPORT_UNDER_REVIEW.md").read_text()
    (folder / "REPORT.md").write_text(report)
    doubts = p.report_doubts.read_text() if p.report_doubts.is_file() else ""
    if doubts:
        (folder / "DOUBTS.md").write_text(doubts)
    if unread(p, state):
        state["correcting"] = False
        return
    if not isinstance(review, Closing) and (review.serious or state.get("doubted")):
        state["correcting"] = True
        return
    state["correcting"] = False
    (p.dir / "REPORT.md").write_text(
        report.rstrip() + f"\n\n{LAST_CHECKS}\n\nWhat they found has not "
        "been corrected in the text above.\n\n"
        f"### The reviewer ({model})\n\n" + (folder / "REVIEW.md").read_text()
        + (f"\n### Doubts of the model on this machine, which nobody has checked\n\n{doubts}" if doubts else ""))
    state.update(status="finished", reason=(
        f"delivered; the last check lists {len(review.serious)} serious problem(s)"
        if review.serious else "delivered; the reviewer's last check found no serious problem")
        + ("; the local model has doubts, which are listed too" if state.get("doubted") else ""))


def notify(p: Project, state: Dict[str, Any], limits: Dict[str, Any], started: datetime,
           failure: str = "") -> None:
    """Leave a short report in the project's inbox, if it has one, when there
    is something to answer or to read."""
    if not limits.get("inbox"):
        return
    problems = "\n".join(f"- {' '.join(x.split())[:400]}" for x in state.get("open_problems", []))
    if failure:
        body = (f"has failed {FAILED_SESSIONS} times in a row to get an answer from its model. "
                f"It keeps trying, and this is the only report of it.\n\n{failure}")
    elif state["status"] == "waiting" and state.get("approach") == "asked":
        body = ("has written a one-page approach and does no work until Bruce has answered it. "
                "Show him the page with `report`, which puts it on his canvas, and ask whether "
                "the case it follows is what he meant and whether the work may go on. If it does "
                "not match the case in your draft, point out the difference. Send his answer with "
                "`message` and `go_ahead`; it is accepted only in a turn he begins after the "
                "page was shown.")
    elif state["status"] == "waiting":
        body = (f"has a question and does no work until it is answered:\n\n{state['question']}"
                f"\n\nAnswer it with `message` if the answer lies within what you and Bruce "
                f"agreed. If it touches the scope, the limits or the purpose, or shows that the "
                f"assignment missed something, it waits on Bruce: ask him.")
    elif state["status"] == "finished":
        body = (f"has finished: {state['reason']}. Bruce is waiting for this one, so tell him. "
                f"First read it with `report`. Then give him the answer, how sure it is, what it "
                f"means for the decision he named, and which of the limits listed at its end "
                f"could change that decision."
                + (f"\n\nSerious problems left:\n{problems}" if problems else ""))
    elif state["status"] == "stopped":
        body = (f"has stopped without a finished report: {state['reason']}. It waits on Bruce: "
                f"tell him, and what it had found (`status`)."
                + (" The last instruction sent to it was not read." if unread(p, state) else ""))
    else:
        body = ("was reviewed, and is correcting the report once. Bruce need not be told."
                + (f"\n\nSerious problems found:\n{problems}" if problems else ""))
    try:
        write_report(REPO / limits["inbox"], f"research-{p.name}",
                     "failed" if failure or state["status"] == "stopped" else "ok",
                     started, f"The research project `{p.name}` {body}\n\nThe whole project has "
                     f"used {state['seconds'] / 3600:.1f} of its {limits['hours']} hours, in "
                     f"{state['sessions']} session(s). The times above are the last session's. Every "
                     f"step, with its reasoning, is at file://{p.dir / 'TRACE.html'}. Give Bruce "
                     f"that link when you tell him about this.")
    except OSError as e:
        logger.error("%s: the report to %s was not written: %s", p.name, limits["inbox"], e)


def interrupted_note(p: Project, number: int) -> str:
    runs = [str(r["id"]) for r in p.index() if r["session"] == number]
    return (f"Session {number} was interrupted and left no handoff. "
            + (f"Its runs are {', '.join(runs)}. " if runs else "It made no runs. ")
            + "The plan and the notebook hold whatever it recorded. A run it was making "
              "when it stopped may have no output file.")


def limit_reached(state: Dict[str, Any], limits: Dict[str, Any]) -> str:
    if state["sessions"] >= limits["sessions"]:
        return f"all {limits['sessions']} sessions are used"
    if state["seconds"] >= limits["hours"] * 3600:
        return f"all {limits['hours']} hours are used"
    if state["without_result"] >= NO_RESULT_SESSIONS:
        return f"{NO_RESULT_SESSIONS} sessions in a row recorded no result"
    return ""


def make_backend(name: str):
    if name == "local":
        return backend_from_llm_config(LOCAL_MODEL)
    models = hosted_models()
    if name not in models:
        raise SystemExit(f"no hosted model {name!r}; known: {', '.join(models)}")
    return backend_from_llm_config(models[name], session_affinity=f"research-{os.getpid()}")


def run_project(p: Project, sessions: Optional[int] = None) -> str:
    """Run sessions until the project stops or `sessions` have been run.
    Returns the project's status; raises RuntimeError when the model keeps
    failing."""
    for _ in range(10):
        # Another process may hold it for an instant, to look at the project.
        held = p.lock()
        if held is not None:
            break
        time.sleep(0.5)
    else:
        raise SystemExit(f"{p.name} is already being run by another process")
    done = failed = 0
    try:
        state = p.load()
        while state["status"] == "active" and (sessions is None or done < sessions):
            limits, assignment = p.assignment()
            begun = datetime.now()
            if state["open_session"]:
                # A review leaves no handoff, so the worker's last one is kept.
                if not state.get("review_due"):
                    state["handoff"] = interrupted_note(p, state["open_session"])
                state.update(sessions=state["open_session"], open_session=None)
            stop = limit_reached(state, limits)
            if p.pause_file.exists():
                p.pause_file.unlink()
                state["status"] = "paused"
            elif stop:
                state.update(status="stopped", reason=stop + (
                    "; the last report was not reviewed" if state.get("review_due") else ""))
            if state["status"] != "active":
                p.save(state)
                if stop and state["status"] == "stopped":
                    notify(p, state, limits, begun)
                break
            if state.get("approach") == "asked" and not unread(p, state):
                # The page was handed in and the session then failed, or the
                # project was restarted: the person has still to answer.
                state["status"] = "waiting"
                p.save(state)
                notify(p, state, limits, begun)
                break
            if state.get("approach") == "asked":
                state["approach"] = "doubted"
            number = state["open_session"] = state["sessions"] + 1
            p.save(state)
            messages = p.messages()

            usage = Usage(state["tokens"])
            usage_log = logging.getLogger("chat.backend.usage")
            usage_log.addHandler(usage)
            started = time.monotonic()
            try:
                kind = (Session if not state.get("review_due") else
                        Closing if state.get("correcting") else Review)
                model = limits.get("reviewer") if kind is not Session else None
                model = model or limits["model"]
                session = kind(p, state, number, make_backend(model), limits, assignment,
                               model == "local", messages[state["messages_read"]:])
                briefing = session.briefing()
                handoff = session.run(briefing)
                session.log_path.with_suffix(".json").write_text(json.dumps({
                    "kind": {Session: "work", Review: "review", Closing: "closing check"}[kind],
                    "model": model,
                    "briefing": briefing, "ending": handoff}))
            finally:
                usage_log.removeHandler(usage)
            state["seconds"] += time.monotonic() - started
            if session.exit_reason == "llm_error":
                failed += 1
                logger.warning("%s session %d: %s", p.name, number, handoff[:300])
                if session.steps:
                    # Some work was done: the session counts, as interrupted.
                    state["sessions"] = number
                    if not state.get("review_due"):
                        state["handoff"] = interrupted_note(p, number)
                state["open_session"] = None
                p.save(state)
                if failed >= FAILED_SESSIONS:
                    # The service starts this again every few minutes.
                    if not state.get("failing"):
                        state["failing"] = True
                        p.save(state)
                        notify(p, state, limits, begun, failure=handoff[:300])
                    raise RuntimeError(f"{failed} sessions in a row failed: {handoff[:300]}")
                time.sleep(60)
                continue
            failed, done = 0, done + 1
            state.update(sessions=number, open_session=None, failing=False)
            if kind is not Session:
                after_review(p, state, session, model)
            else:
                if len(messages) > max(state["messages_read"], state.get("answers_to", 0)):
                    # A new instruction, not the answer to a question of the
                    # worker's: the whole report is reviewed.
                    state["correcting"] = False
                state.update(handoff=handoff, messages_read=len(messages))
                # A report is reviewed once the worker has read everything
                # the person sent.
                state["review_due"] = session.ended == "review" and not unread(p, state)
                state["without_result"] = 0 if session.results else state["without_result"] + 1
                if session.ended == "question" and not unread(p, state):
                    state["status"] = "waiting"
                else:
                    state["question"] = ""
                    if state.get("approach") == "asked":
                        # The person wrote before seeing the page: it is
                        # handed in again once that has been read.
                        state["approach"] = "doubted"
            p.save(state)
            try:
                trace.write(p.dir)
            except (OSError, ValueError, KeyError) as e:
                logger.error("%s: TRACE.html was not written: %s", p.name, e)
            if state["status"] != "active" or (kind is not Session and state.get("correcting")):
                notify(p, state, limits, begun)
            logger.info("%s session %d ended (%s%s), %d result(s)", p.name, number,
                        session.exit_reason, session.ended and f", {session.ended}",
                        session.results)
        return state["status"]
    finally:
        held.close()


def set_active(p: Project, go_ahead: Optional[bool] = None) -> bool:
    """Mark a project that nothing is running as active. False when a
    process holds it: it is active already. A project whose approach page
    waits for the person stays so without `go_ahead`: True lets the work go
    on, False has the worker revise the page and hand it in again."""
    held = p.lock()
    if held is None:
        return False
    try:
        state = p.load()
        p.pause_file.unlink(missing_ok=True)
        if state["status"] in ("finished", "stopped"):
            state["correcting"] = False
        if state["status"] == "waiting":
            if state.get("approach") == "asked":
                if go_ahead is None:
                    return True
                state["approach"] = "answered" if go_ahead else "doubted"
            state["answers_to"] = len(p.messages())
        state.update(status="active", reason="", without_result=0)
        p.save(state)
    finally:
        held.close()
    return True


def project_names() -> List[str]:
    return sorted(d.name for d in PROJECTS.glob("*") if (d / "state.json").is_file())


def describe(p: Project) -> str:
    s = p.load()
    t = s["tokens"]
    text = (f"{p.name}: {s['status']}" + (f" ({s['reason']})" if s["reason"] else "")
            + f"; {s['sessions']} session(s), {s['seconds'] / 3600:.1f} h, {s['entries']} "
              f"entries, {s['runs']} runs, {s['web_searches']} web searches, "
              f"{t['calls']} model calls ({t['prompt']:,} tokens in, {t['completion']:,} out)")
    if s["open_session"]:
        text += f"\n  in session {s['open_session']}, or interrupted in it"
    if s["status"] == "waiting":
        text += f"\n  asks: {s['question']}"
    return text


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    for cmd in ("new", "run", "status", "answer", "pause"):
        c = sub.add_parser(cmd)
        c.add_argument("name", nargs="?" if cmd in ("run", "status") else None)
        if cmd == "run":
            c.add_argument("--all", action="store_true")
            c.add_argument("--sessions", type=int, help="stop after this many")
        if cmd == "answer":
            c.add_argument("text")
            c.add_argument("--revise", action="store_true",
                           help="the approach page is wrong: have it revised and shown again")
    a = ap.parse_args()
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(message)s")
    logging.getLogger("chat_loop").setLevel(logging.WARNING)
    logging.getLogger("chat.backend").setLevel(logging.WARNING)
    logging.getLogger("chat.backend.usage").setLevel(logging.INFO)
    logging.getLogger("chat.backend.usage").propagate = False

    if a.cmd == "new":
        p = Project(a.name)
        if p.dir.exists():
            raise SystemExit(f"{p.dir} exists already")
        p.create()
        print(f"Write the assignment in {p.dir / 'PROJECT.md'}, then: runner.py run {a.name}")
    elif a.cmd == "status":
        for name in [a.name] if a.name else project_names():
            print(describe(Project(name)))
    elif a.cmd == "answer":
        p = Project(a.name)
        p.load()
        p.add_message(a.text)
        print("Saved; the next session reads it." if not set_active(p, not a.revise) else
              f"Saved, and {a.name} is active. Continue it with: runner.py run {a.name}, or "
              f"systemctl --user start research-projects")
    elif a.cmd == "pause":
        p = Project(a.name)
        p.load()
        p.pause_file.touch()
        print("It will stop before its next session.")
    else:
        if bool(a.name) == a.all:
            raise SystemExit("give one project name, or --all")
        guard_urllib()
        # fetch-text sends the Hugging Face token to any address that
        # contains "huggingface.co". Public datasets do not need it.
        for key in ("HF_TOKEN", "HUGGINGFACE_TOKEN"):
            os.environ.pop(key, None)
        if a.name:
            p = Project(a.name)
            p.load()
            # Also clears a pause asked for earlier.
            set_active(p)
            print(f"{a.name}: {run_project(p, a.sessions)}")
            return 0
        # One session of each active project in turn, until none is active.
        # The list is read again each round: a person may answer a question
        # or add a project while another one runs.
        while True:
            active = [p for p in map(Project, project_names())
                      if p.load()["status"] == "active"]
            if not active:
                return 0
            failures = 0
            for p in active:
                try:
                    logger.info("%s: %s", p.name, run_project(p, 1))
                except (RuntimeError, SystemExit) as e:
                    # The others still get their turn.
                    logger.error("%s: %s", p.name, e)
                    failures += 1
            if failures == len(active):
                return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
