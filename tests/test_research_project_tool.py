"""Jill's research-project tool, on real project files. Only the service that
runs projects is replaced."""
import importlib.util
from datetime import datetime, timezone
from pathlib import Path

import pytest

PATH = Path(__file__).resolve().parents[1] / "src/tools_projects/research-project/tool.py"
PARTS = {"question": "How loud?", "decision": "Where to put it", "threshold": "Above 45 dBA",
         "pointless_if": "No measurements", "done_when": "A table",
         "example": "A made-up unit gives 47 dBA at night"}


@pytest.fixture
def call(tmp_path, monkeypatch):
    spec = importlib.util.spec_from_file_location("research_project_tool", PATH)
    tool = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(tool)
    monkeypatch.setattr(tool.runner, "PROJECTS", tmp_path)
    started = []
    monkeypatch.setattr(tool, "_start_service", lambda: started.append(1) or "")

    monkeypatch.setattr(tool, "_private_details", lambda text, backend: "")

    def turn(source="User"):
        return {"kind": "user", "source": source,
                "started_at": datetime.now(timezone.utc).isoformat()}

    def call(operation, name="pump", during=None, **args):
        out = tool.react_invoke({"operation": operation, "name": name, **args},
                                turn=during or turn())
        return out["status"], out["text"]
    call.turn, call.started = turn, started
    call.project = lambda: tool.runner.Project("pump")
    return call


def test_a_draft_without_the_threshold_is_refused_and_leaves_nothing(call):
    status, text = call("draft", **{**PARTS, "threshold": " "})
    assert status == "error" and "threshold" in text
    assert not call.project().dir.exists()


def test_what_is_shown_is_what_runs_and_a_started_project_cannot_be_redrafted(call):
    call("draft", **PARTS)
    _, shown = call("draft", **{**PARTS, "question": "How loud at 3 metres?"}, hours=4)
    assert call.project().load()["status"] == "new"
    assert call("start")[0] == "ok"
    assert shown.endswith((call.project().dir / "PROJECT.md").read_text())
    assert call.project().load()["status"] == "active"
    assert call("draft", **PARTS)[0] == "error"
    limits, text = call.project().assignment()
    assert limits["hours"] == 4 and limits["inbox"] and call.started and "How loud at 3 metres?" in text


def test_a_message_restarts_a_stopped_project_with_more_hours(call):
    call("draft", **PARTS, hours=4)
    call("start")
    p = call.project()
    p.save({**p.load(), "status": "stopped", "reason": "all 4 hours are used"})
    call.started.clear()
    assert call("message", text="Go on.", hours=2)[0] == "ok"
    assert call.started
    limits, text = p.assignment()
    assert p.load()["status"] == "active" and limits["hours"] == 6 and "Go on." in text


@pytest.mark.parametrize("name", ["../jill", "a b"])
def test_a_name_that_is_not_a_plain_name_is_refused(call, name):
    assert call("draft", name=name, **PARTS)[0] == "error"


def test_a_draft_starts_only_in_a_later_turn_that_bruce_began(call):
    drafting = call.turn()
    call("draft", during=drafting, **PARTS)
    assert call("start", during=drafting)[0] == "error"
    assert call("start", during=call.turn("sensor:job-reports"))[0] == "error"
    assert call.project().load()["status"] == "new"
    assert call("start", during=call.turn("User@telegram:x"))[0] == "error"
    assert call("start", during=call.turn("Voice"))[0] == "ok"


def test_a_stopped_project_is_not_restarted_by_a_sensor_turn(call):
    call("draft", **PARTS)
    call("start")
    p = call.project()
    p.save({**p.load(), "status": "stopped"})
    assert call("message", during=call.turn("sensor:job-reports"), text="Go on.")[0] == "error"
    assert p.load()["status"] == "stopped"


def test_a_pause_stops_the_next_session_and_a_message_cancels_it(call, monkeypatch):
    call("draft", **PARTS)
    call("start")
    call("pause")
    call("message", text="Carry on.")
    assert not call.project().pause_file.exists()
    call("pause")
    p = call.project()
    import workflowsv2.research.runner as runner
    assert runner.run_project(p, 1) == "paused" and p.load()["sessions"] == 0


def test_a_report_comes_with_its_last_review_while_work_goes_on(call):
    call("draft", **PARTS)
    call("start")
    p = call.project()
    assert call("report")[0] == "error"
    (p.dir / "REPORT_UNDER_REVIEW.md").write_text("It is 43 dBA.")
    p.review_dir(1).mkdir()
    (p.review_dir(1) / "REVIEW.md").write_text("The distance was 1 metre.")
    p.save({**p.load(), "reviews": 1})
    text = call("report")[1]
    assert "43 dBA" in text and "The distance was 1 metre." in text


def test_the_approach_page_is_answered_only_in_a_later_turn_that_bruce_began(call):
    call("draft", **PARTS)
    call("start")
    p = call.project()
    p.approach.write_text("I will read brochures.")
    p.approach_doubts.write_text("Brochures are not measurements.")
    p.save({**p.load(), "status": "waiting", "approach": "asked", "question": "Is it right?"})
    assert call("message", text="Yes.")[0] == "error"          # he has not been shown it
    showing = call.turn()
    page = call("report", during=showing)[1]
    assert "I will read brochures." in page and "Brochures are not measurements." in page
    assert call("message", during=showing, text="Yes.")[0] == "error"
    assert call("message", during=call.turn("sensor:job-reports"), text="Yes.")[0] == "error"
    assert p.load()["status"] == "waiting"
    assert call("message", text="No, measurements only.")[0] == "ok"
    assert p.load()["status"] == "active" and p.load()["approach"] == "answered"
    assert "measurements only" in p.assignment()[1]
