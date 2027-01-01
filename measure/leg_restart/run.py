#!/usr/bin/env python3
"""Compare three ways for one leg of a research task to hand over to the next.

    zenoh_venv/bin/python3 measure/leg_restart/run.py OUT_DIR
        [--only W1,O2] [--runs 3] [--first-leg-only]
    zenoh_venv/bin/python3 measure/leg_restart/run.py OUT_DIR --blind

Arms:
  now    the live code: the next leg gets the question, the worker's own notes,
         the index of its tool results and its closing report.
  doubt  as `now`, but the closing report also lists dead ends and unchecked
         assumptions, and the next leg checks the plan against the question first.
  fresh  the next leg gets the question, the index of tool results and the list
         of dead ends. The worker's own notes and conclusions are withheld.

For each question and run, leg 1 is run once and shared: its steps are the same
for all arms, and only the closing report is asked for again in each arm's words.
Three legs at most. If leg 1 finishes the task the run compares nothing and is
recorded as such. Everything runs one call at a time.

The worker is the live ResearchSubagent on the model in scenarios/jill-chat.yaml,
under a throwaway character and world. It has the public reading tools and no
recall, inspect or vault. The throwaway world is removed at the end.

Results go to OUT_DIR/results.jsonl, one line per arm; a rerun skips finished
ones. --blind writes blind.jsonl (reports in random order, without the arm) and
blind_key.json (which is which) for scoring.
"""
import argparse
import json
import random
import shutil
import sys
import time
from pathlib import Path

import yaml

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / "src"))

from chat.background import (BackgroundMixin, MAX_JOB_SECONDS, TASK_SECONDS)  # noqa: E402
from chat.subagents.research import ResearchSubagent                           # noqa: E402
from chat.subagents.workspace import Workspace                                 # noqa: E402
from chat.tools import ToolsMixin                                              # noqa: E402

ARMS = ("now", "doubt", "fresh")
LEGS = 3
WORLD = "_leg_restart"
TOOLS = ("search-web", "fetch-text", "semantic-scholar", "tavily", "calculate", "text-find")

CLOSING = {
    "doubt": (" Then add two headings. DEAD ENDS: each search or line of enquiry that "
              "gave nothing useful, and why. ASSUMPTIONS: each thing your work so far "
              "takes for granted, including anything the question itself states, that "
              "you have not read in a source."),
    "fresh": ("NOTE: you are out of steps for this leg and no further tool will run in "
              "it. Another leg will follow. It will start again from the question and "
              "will be given the index of your Notes and what you write now, but not "
              "this log and not your own notes. Emit a respond action now containing "
              "only a list headed DEAD ENDS: each search or line of enquiry that gave "
              "nothing useful, and why. Do not write findings, conclusions or a plan."),
}
OPENING = {
    "doubt": ("### Before you go on\nRead the question again. For each entry under "
              "ASSUMPTIONS, decide whether the answer depends on it; if it does, check "
              "it in a source before building on it. If the plan so far does not answer "
              "the question, or rests on something that proves wrong, make a new plan."),
    "fresh": ("### Start again\nMake your own plan from the question. The dead ends "
              "below were met in earlier legs; do not repeat them without a new reason."),
}


class Store(Workspace):
    """The live workspace, able to withhold the worker's earlier own notes."""

    def withhold_own_notes(self):
        for _, props in self._notes("own_note"):
            props["kind"] = "withheld"

    def search(self, query, limit=5):
        return [h for h in super().search(query, limit) if self.text(h[0]) is not None]


class Worker(ResearchSubagent):
    arm = "now"

    def last_word_note(self):
        note = super().last_word_note()
        if not self._legs_left or self.arm == "now":
            return note
        return note + CLOSING["doubt"] if self.arm == "doubt" else CLOSING["fresh"]

    def _prompt(self, catalog):
        text = super()._prompt(catalog)
        if self.arm == "fresh" and self._legs_left:
            old = "another leg starts from your own notes"
            assert old in text, "the live prompt changed; update this script"
            text = text.replace(old, "another leg starts again from the question and your Notes")
        return text


class Recorder:
    """The backend, keeping the messages of the last call."""

    def __init__(self, backend):
        self._b, self.last = backend, None

    def chat(self, messages, **kw):
        self.last = (messages, kw)
        return self._b.chat(messages, **kw)

    def __getattr__(self, name):
        return getattr(self._b, name)


class Host(ToolsMixin, BackgroundMixin):
    character_name = "LegTest"
    _omitted_tools = ()
    _reasoning_effort = None
    config = {"world_config": {"world_name": WORLD}}

    def __init__(self):
        self._discovered_tools = self._discover_tools()


def live_backend():
    from chat.backend import backend_from_llm_config
    cfg = yaml.safe_load((REPO / "scenarios/jill-chat.yaml").read_text())
    llm = cfg["characters"]["Jill"].get("llm_config") or cfg["llm_config"]
    return backend_from_llm_config(llm, session_affinity="leg_restart/LegTest")


def leg_prompt(arm, st, ws):
    text = BackgroundMixin._leg_prompt(st, ws)
    if arm == "now" or not st["legs_used"]:
        return text
    if arm == "doubt":
        return text + "\n" + OPENING["doubt"]
    return "\n".join([
        st["query"], "", "## This task so far",
        f"This is leg {st['legs_used'] + 1} of at most {st['legs']}. The logs of earlier "
        f"legs are not shown; your workspace holds what they gathered. Copy a quotation "
        f"from the Note it came from, reading that Note to copy the words exactly.",
        OPENING["fresh"], st["interim"],
        "### Your Notes (tool results), read them with `read`"] + (ws.index() or ["(none)"]))


def run_leg(arm, st, ws, tools, backend, traces):
    left = st["legs"] - st["legs_used"] - 1
    seconds = min(MAX_JOB_SECONDS, TASK_SECONDS - st["elapsed_s"])
    w = Worker(tools, backend, traces, workspace=ws, deadline=time.monotonic() + seconds,
               legs_left=1 if left else 0, can_ask=False, think=True)
    w.arm = arm
    t0 = time.monotonic()
    said = (w.run(leg_prompt(arm, st, ws)) or "").strip()
    st["elapsed_s"] += time.monotonic() - t0
    st["legs_used"] += 1
    st["steps"] += w.steps
    st["traces"].append(str(w.trace_path))
    ws.save()
    return w, said


def closing_again(arm, w, backend, recorded):
    """Leg 1's closing report, asked for in another arm's words: the same
    messages, with only the note and the arm's one changed prompt line."""
    messages, kw = recorded
    now_note = w.last_word_note()
    other = Worker(w._tools, backend, w.trace_dir, workspace=w._ws, legs_left=1,
                   can_ask=False, think=True)
    other.arm = arm
    system = (other.effort_note + "\n\n" if other.effort_note else "") + other.system_prompt()
    user = messages[1]["content"]
    assert user.count(now_note) == 1, "the closing note was not found once in the call"
    from utils.json_utils import repair_json_string
    raw = backend.chat([{"role": "system", "content": system},
                        {"role": "user", "content": user.replace(now_note, other.last_word_note())}], **kw)
    action = repair_json_string(raw or "")
    text = str(action.get("text") or "").strip() if isinstance(action, dict) else ""
    if not text:
        raise RuntimeError("the closing report was empty or unreadable")
    return "(research: hit the step cap; reporting what was found)\n" + text


def one_run(q, n, host, backend, out, arms, done, first_only=False):
    name = f"LegTest-worker-{q['id']}-{n}"
    traces = out / "traces"
    ws = Store(host.config["world_config"], name)
    tools = host._worker_tools([t for t in TOOLS if t in host._discovered_tools], backend, name)
    st = {"query": " ".join(q["ask"].split()), "legs": LEGS, "legs_used": 0, "steps": 0,
          "elapsed_s": 0.0, "interim": None, "traces": []}
    w, said = run_leg("now", st, ws, tools, backend, traces)
    base = {"question": q["id"], "run": n, "leg1_exit": w.exit_reason, "leg1_said": said}
    rows = []
    if w.exit_reason != "max_iters" or first_only:
        rows.append({**base, "arm": "leg1_only", "report": said, **{k: st[k] for k in
                     ("legs_used", "steps", "elapsed_s", "traces")}})
    else:
        recorded, kept = backend.last, out / "kept" / name
        shutil.rmtree(kept, ignore_errors=True)
        shutil.copytree(ws.dir, kept)
        for arm in arms:
            if (q["id"], n, arm) in done:
                continue
            shutil.rmtree(ws.dir)
            shutil.copytree(kept, ws.dir)
            a_ws = Store(host.config["world_config"], name)
            a = json.loads(json.dumps(st))
            report = a["interim"] = said if arm == "now" else closing_again(arm, w, backend, recorded)
            while a["legs_used"] < LEGS and TASK_SECONDS - a["elapsed_s"] > 120:
                if arm == "fresh":
                    a_ws.withhold_own_notes()
                aw, report = run_leg(arm, a, a_ws, tools, backend, traces)
                if aw.exit_reason not in ("max_iters",) and not aw.hit_deadline:
                    break
                a["interim"] = report
            rows.append({**base, "arm": arm, "report": report, "last_exit": aw.exit_reason,
                         **{k: a[k] for k in ("legs_used", "steps", "elapsed_s", "traces")}})
        shutil.rmtree(kept)
    ws.delete()
    with (out / "results.jsonl").open("a") as fh:
        for r in rows:
            fh.write(json.dumps(r) + "\n")
            print(f"{r['question']} run {r['run']} {r['arm']:9s} legs {r['legs_used']} "
                  f"steps {r['steps']} {r['elapsed_s']:.0f}s", flush=True)


def blind(out):
    rows = [json.loads(ln) for ln in (out / "results.jsonl").open()]
    rows = [r for r in rows if r["arm"] in ARMS]
    random.SystemRandom().shuffle(rows)
    with (out / "blind.jsonl").open("w") as fh:
        for i, r in enumerate(rows):
            fh.write(json.dumps({"n": i, "question": r["question"], "report": r["report"]}) + "\n")
    (out / "blind_key.json").write_text(json.dumps(
        [{k: r[k] for k in ("question", "run", "arm")} for r in rows], indent=1))


def main(backend=None, argv=None):
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("out", type=Path)
    ap.add_argument("--only", default="")
    ap.add_argument("--runs", type=int, default=3)
    ap.add_argument("--first-leg-only", action="store_true")
    ap.add_argument("--blind", action="store_true")
    a = ap.parse_args(argv)
    if a.blind:
        return blind(a.out)
    a.out.mkdir(parents=True, exist_ok=True)
    qs = yaml.safe_load((Path(__file__).parent / "questions.yaml").read_text())
    if a.only:
        qs = [q for q in qs if q["id"] in a.only.split(",")]
    res = a.out / "results.jsonl"
    done = {(r["question"], r["run"], r["arm"])
            for r in map(json.loads, res.open())} if res.is_file() else set()
    host, backend = Host(), Recorder(backend or live_backend())
    try:
        for n in range(1, a.runs + 1):
            for q in qs:
                if (q["id"], n, "leg1_only") in done or all((q["id"], n, x) in done for x in ARMS):
                    continue
                one_run(q, n, host, backend, a.out, ARMS, done, a.first_leg_only)
    finally:
        shutil.rmtree(REPO / "scenarios" / WORLD, ignore_errors=True)


if __name__ == "__main__":
    main()
