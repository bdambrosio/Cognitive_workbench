"""research-project — start, steer and read the projects that
workflowsv2/research/runner.py runs in its own process.

In its own tool folder, which only scenarios/jill-chat.yaml lists, because a
project's reports go to Jill's inbox. Agreed by Bruce and Jill, 2026-12-26.

Two agreed rules are enforced here and not left to her instructions, because
in a trial conversation (2026-12-26) the model broke both: it drafted and
started a project in one turn, and put a relative's name and health into the
assignment. So a start needs a turn that Bruce began after the draft was
shown, and a model on this machine reads each text for private details.
"""
import html
import logging
import math
import re
import subprocess
import sys
from datetime import datetime, timezone
from pathlib import Path

import yaml

# The chat process has only src/ on its path.
_REPO = str(Path(__file__).resolve().parents[3])
if _REPO not in sys.path:
    sys.path.append(_REPO)

from workflowsv2.research import runner  # noqa: E402
from chat.background import HUMAN_SOURCES  # noqa: E402

logger = logging.getLogger(__name__)

#: The folder her job-reports sensor reads (scenarios/jill-chat.yaml).
INBOX = "scenarios/jill_chat/Jill/inbox"
REVIEWER = "fw_deepseek_v41flash1214_medium"
MAX_HOURS = 40
#: Characters of a report shown; the rest is in the file it names.
REPORT_CHARS = 40_000

PARTS = {"question": "Question",
         "decision": "What the answer is for",
         "threshold": "What answer would change that decision",
         "pointless_if": "What would make this work pointless",
         "done_when": "What counts as done",
         "example": "One made-up case, from start to finish"}


PRIVATE_CHECK = """The text below will be sent to an outside company. Find what it says about
the private life of a person who is not a public figure: a name, a family relation, health,
sleep, money, address, contact details, or something said in confidence. "The person" is
whoever asked for the work: calling them that, and saying what they will decide, is not a private
detail. Neither are technical requirements, measurements, a budget for the work, or the kind of
room or building.

Reply with one line for each such detail: the words, then how to write the passage without
them. Reply with only the word NONE if there is no such detail.

---

"""


def _private_details(text: str, backend) -> str:
    """A warning that `text` holds, or may hold, something that should not
    leave this machine, or an empty string."""
    unchecked = "The check for private details could not be made ({}), so read the text for them."
    if backend is None or backend.is_cloud:
        return unchecked.format("no model on this machine is available")
    try:
        # With no reasoning it flagged 4 of 6 texts that held nothing private;
        # at medium, none of 6, and both found all 6 that did (2026-12-26).
        found = backend.chat([{"role": "user", "content": PRIVATE_CHECK + text}],
                             max_tokens=8192, reasoning_effort="medium").strip()
    except Exception as e:                                       # noqa: BLE001
        logger.warning(f"research-project: private-detail check failed: {e}")
        return unchecked.format(e)
    if not found:
        return unchecked.format("the model gave no answer")
    return "" if found.strip(".").upper() == "NONE" else (
        f"Private details found, which would go to a hosted model:\n{found}")


def _need_bruce(turn, what: str) -> None:
    """Refuse unless Bruce began this turn, by typing or by voice. A Telegram
    turn does not count: the bridge can admit other people, and the canvas
    that shows the draft is not visible there."""
    turn = turn or {}
    if turn.get("kind") != "user" or turn.get("source") not in HUMAN_SOURCES:
        raise ValueError(f"{what} needs Bruce's yes, typed in the CLI or spoken. This turn was "
                         f"begun by {turn.get('source') or 'no one'}. If he said yes by another "
                         f"route, ask him to repeat it there")


def _start_service() -> str:
    """Start the process that runs active projects. It does nothing when that
    process is running already: it looks for active projects by itself."""
    try:
        done = subprocess.run(["systemctl", "--user", "start", "research-projects"],
                              capture_output=True, text=True, timeout=30)
        fault = done.stderr.strip() or "no reason given" if done.returncode else ""
    except (OSError, subprocess.TimeoutExpired) as e:
        fault = str(e)
    if not fault:
        return ""
    logger.warning(f"research-projects did not start: {fault}")
    return (f" But the process that runs projects did not start, so nothing is working on "
            f"it: {fault}. Tell Bruce.")


def _nameless(text: str) -> str:
    """The hosted reviewer has no use for Bruce's name."""
    return re.sub(r"\bBruce\b", "the person", text)


def _hours(value, default=None):
    if value is None:
        return default
    if isinstance(value, bool) or not isinstance(value, int) or not 1 <= value <= MAX_HOURS:
        raise ValueError(f"`hours` must be a whole number from 1 to {MAX_HOURS}")
    return value


def _limits(hours: int) -> dict:
    # A session may last 45 minutes; most have ended sooner.
    return {"hours": hours, "sessions": max(8, math.ceil(hours * 2))}


def _draft(p, args, turn, backend) -> dict:
    missing = [k for k in PARTS if not str(args.get(k) or "").strip()]
    if missing:
        raise ValueError(f"the draft lacks {', '.join(missing)}. Settle each with Bruce")
    if p.dir.exists() and (p.load()["status"] != "new" or not p.load().get("drafted_at")):
        raise ValueError(f"{p.name} exists already, and is not a draft of yours that waits to "
                         f"start. Use another name, or `message` to change that project")
    head = {"model": "local", "reviewer": REVIEWER, **_limits(_hours(args.get("hours"), 8)),
            "web_searches": 40, "inbox": INBOX}
    sections = [f"## {title}\n\n{str(args[k]).strip()}" for k, title in PARTS.items()]
    if str(args.get("background") or "").strip():
        sections.append(f"## Background and data\n\n{str(args['background']).strip()}")
    body = _nameless(f"# {p.name}\n\n" + "\n\n".join(sections) + "\n")
    private = _private_details(body, backend)
    text = f"---\n{yaml.safe_dump(head, sort_keys=False)}---\n{body}"
    if p.dir.exists():
        (p.dir / "PROJECT.md").write_text(text)
    else:
        p.create(text)
    p.save({**p.load(), "drafted_at": datetime.now(timezone.utc).isoformat()})
    warning = f"{private}\n\n" if private else ""
    return {"text": ("Drafted, not started. " + warning
                     + ("If it holds private details, draft it again without them. " if private else "")
                     + "The text below is exactly what the project will be given. End this turn "
                       "by asking Bruce to read it and say yes or what to change; if it was not "
                       "shown on his canvas, put it in your reply. It can be started only in a "
                       "turn he begins after this one.\n\n"
                     + text),
            "display": ('<pre style="white-space:pre-wrap;font-family:inherit">'
                        + html.escape(f"DRAFT, NOT STARTED\n\n{warning}{text}") + "</pre>")}


def _start(p, args, turn, backend) -> str:
    state = p.load()
    if state["status"] != "new":
        raise ValueError(f"{p.name} has been started already")
    if not state.get("drafted_at"):
        raise ValueError(f"{p.name} was not drafted with this tool")
    _need_bruce(turn, "a start")
    if turn["started_at"] <= state["drafted_at"]:
        raise ValueError("Bruce has not answered since the draft was shown. Ask him to read it, "
                         "and end this turn")
    runner.set_active(p)
    return f"{p.name} is started." + _start_service()


def _status(p, args, turn, backend) -> str:
    state = p.load()
    lock = p.lock()
    if lock is not None:
        lock.close()
    entries = [ln[3:] for ln in p.notebook.read_text().splitlines() if ln.startswith("## Entry ")]
    parts = [runner.describe(p)]
    if state["status"] == "active":
        parts.append("A session is running now." if lock is None else
                     "No session is running at this moment. Projects take turns, and a failed "
                     "one is tried again after some minutes." + _start_service())
    if state["status"] == "active" and p.pause_file.exists():
        parts.append("It will pause when this session ends.")
    if entries:
        parts.append("Latest notebook entries:\n" + "\n".join(f"- {e}" for e in entries[-8:]))
    if (p.dir / "TRACE.html").is_file():
        parts.append(f"Every step so far, for Bruce to read: file://{p.dir / 'TRACE.html'}")
    if state["handoff"]:
        parts.append("The last session's own account, not checked:\n" + state["handoff"][:3000])
    return "\n\n".join(parts)


def _page_waits(p) -> bool:
    state = p.load()
    return state["status"] == "waiting" and state.get("approach") == "asked"


def _message(p, args, turn, backend) -> str:
    text, hours = _nameless(str(args.get("text") or "").strip()), _hours(args.get("hours"))
    if not text:
        raise ValueError("`message` needs `text`")
    status = p.load()["status"]
    if status == "new":
        raise ValueError(f"{p.name} is a draft. Draft it again to change it")
    go_ahead = args.get("go_ahead")
    page_waits = _page_waits(p)
    if page_waits:
        if not isinstance(go_ahead, bool):
            raise ValueError("the approach page waits for Bruce's answer. Give `go_ahead`: true if "
                             "he said the work may go on, with or without changes; false if he "
                             "said the page is wrong and he wants to see a new one. If he has a "
                             "doubt to talk over first, send nothing yet and talk with him")
        _need_bruce(turn, "the answer to the approach page")
        shown = p.load().get("approach_shown_at")
        if not shown or turn["started_at"] <= shown:
            raise ValueError("Bruce has not answered since the approach page was shown. Show it "
                             "with `report`, ask him, and end this turn")
    if hours or status not in ("active", "waiting"):
        _need_bruce(turn, f"{p.name} is {status}: starting it again, or giving it more hours,")
    private = _private_details(text, backend)
    if private:
        raise ValueError(f"the message was not sent. {private}")
    if _page_waits(p) and not page_waits:
        raise ValueError("the message was not sent: the approach page has just become ready, and "
                         "the next message must be Bruce's answer to it. Show it with `report`")
    if hours:
        if p.assignment()[0]["hours"] + hours > MAX_HOURS:
            raise ValueError(f"a project may have at most {MAX_HOURS} hours in all")
        p.add_hours(hours)
    p.add_message(text)
    p.pause_file.unlink(missing_ok=True)
    if not runner.set_active(p, go_ahead if page_waits else None):
        return "Saved. A session is running, and the next one reads it."
    return f"Saved. {p.name} is active and its next session reads it." + _start_service()


def _pause(p, args, turn, backend) -> str:
    if p.load()["status"] != "active":
        raise ValueError(f"{p.name} is not active")
    p.pause_file.touch()
    return "It will pause when the current session ends, usually within 45 minutes."


def _approach_page(p, state) -> dict:
    page = (f"{p.approach.read_text()}\n\nWHAT THE MODEL ON THIS MACHINE SAID ABOUT THE "
            f"PAGE\n\n{p.approach_doubts.read_text()}")
    p.save({**state, "approach_shown_at": datetime.now(timezone.utc).isoformat()})
    return {"text": "The approach page, which waits for Bruce. End this turn by asking him whether "
                    "the case it follows is what he meant and whether the work may go on; if the "
                    "page was not shown on his canvas, put it in your reply. Say which doubts "
                    "matter for his decision. Until he answers, no work is done; if he wants the "
                    "project dropped, send nothing.\n\n" + page,
            "display": ('<pre style="white-space:pre-wrap;font-family:inherit">'
                        + html.escape(f"APPROACH OF {p.name}, WAITING FOR YOUR ANSWER\n\n{page}")
                        + "</pre>")}


def _report(p, args, turn, backend):
    state = p.load()
    if _page_waits(p):
        return _approach_page(p, state)
    final, handed_in = p.dir / "REPORT.md", p.dir / "REPORT_UNDER_REVIEW.md"
    if state["status"] == "finished" and final.is_file():
        path, note = final, f"The finished report ({state['reason']})."
    elif handed_in.is_file():
        path = handed_in
        review = p.review_dir(state.get("reviews", 0)) / "REVIEW.md"
        note = f"The project is {state['status']}. This is the last report it handed in"
        note += (", which has not been reviewed." if state.get("review_due")
                 or not review.is_file() else
                 f", and its last review was this:\n\n{review.read_text()}\n\nThe report:")
    else:
        raise ValueError(f"{p.name} has not handed in a report yet")
    text = path.read_text()
    checks = ""
    if len(text) > REPORT_CHARS:
        # What is still wrong stands at the end, and is always shown.
        text, heading, checks = text.partition(runner.LAST_CHECKS)
        checks = f"\n\n[...]\n\n{heading}{checks}" if heading else ""
        note += f" It is cut here at {REPORT_CHARS:,} characters; the whole of it is {path}."
    note += (f"\nGive Bruce this link to every step and its reasoning: "
             f"file://{p.dir / 'TRACE.html'}")
    return f"{note}\n\n{text[:REPORT_CHARS]}{checks}"


OPERATIONS = {"draft": _draft, "start": _start, "status": _status, "message": _message,
              "pause": _pause, "report": _report}


def react_invoke(args, *, character_name=None, backend=None, logger=logger, turn=None):
    """ReAct entry-point — see Skill.md for the args contract."""
    operation, name = args.get("operation"), str(args.get("name") or "").strip()
    if not isinstance(operation, str) or operation not in OPERATIONS:
        return {"status": "error",
                "text": f"research-project: `operation` must be one of {', '.join(OPERATIONS)}"}
    if not name:
        if operation != "status":
            return {"status": "error", "text": f"research-project: {operation} needs a `name`"}
    try:
        if not name:
            lines = [runner.describe(runner.Project(n)) for n in runner.project_names()]
            return {"status": "ok" if lines else "empty",
                    "text": "\n".join(lines) or "no projects"}
        out = OPERATIONS[operation](runner.Project(name), args, turn, backend)
        return {"status": "ok", **(out if isinstance(out, dict) else {"text": out})}
    except (ValueError, OSError, yaml.YAMLError, SystemExit) as e:
        # The runner's own functions report a bad name or file by SystemExit.
        logger.warning(f"research-project {operation} {name!r}: {e}")
        return {"status": "error", "text": f"research-project: {e}."}
