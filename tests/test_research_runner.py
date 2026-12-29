"""The research project runner (workflowsv2/research), with a scripted model.

The model is replaced; the files, the sandbox and the checks are real.
"""
import http.server
import json
import shutil
import threading

import pytest

from workflowsv2.research import download as dl
from workflowsv2.research import checks, figures, runner


class Scripted:
    """Gives the session a fixed list of actions, then a handoff."""
    last_finish_reason = "stop"

    def __init__(self, actions):
        self.actions, self.prompts = list(actions), []

    def chat(self, messages, **kw):
        self.prompts.append(messages[-1]["content"])
        action = (self.actions.pop(0) if self.actions
                  else {"tool": "respond", "text": "handoff"})
        if isinstance(action, BaseException):
            raise action
        return json.dumps({"thought": "", **action})


@pytest.fixture
def project(tmp_path, monkeypatch):
    monkeypatch.setattr(runner, "PROJECTS", tmp_path)
    monkeypatch.setattr(runner.time, "sleep", lambda s: None)
    p = runner.Project("trial")
    p.create()
    # Most tests begin after the approach page has been answered.
    p.save({**p.load(), "approach": "answered"})
    p.doubts = []                    # what the local model names, one per check
    monkeypatch.setattr(runner.checks, "doubts", lambda assignment, text, backend: (
        (True, p.doubts.pop(0)) if p.doubts else (False, "No problem named.")))

    def play(*actions, sessions=1, go_ahead=None):
        model = Scripted(actions)
        monkeypatch.setattr(runner, "make_backend", lambda name: model)
        runner.set_active(p, go_ahead)
        status = runner.run_project(p, sessions)
        return status, model
    p.play = play
    return p


needs_sandbox = pytest.mark.skipif(shutil.which("bwrap") is None, reason="needs bwrap")
RUN = {"tool": "run", "purpose": "count", "script": "echo 221 rows, 0.4246 mean"}


def entry(text, **kw):
    return {"tool": "record", "kind": "result", "title": "Counts", "text": text,
            "runs": [1], **kw}


@needs_sandbox
def test_an_entry_with_a_number_its_run_does_not_show_is_refused(project):
    project.play(RUN, entry("There are 231 rows."))
    assert project.notebook.read_text() == ""
    project.play(entry("There are 221 rows, mean 0.42."))
    assert "221 rows, mean 0.42" in project.notebook.read_text()


@needs_sandbox
def test_an_unchecked_number_is_accepted_and_shown_as_unchecked(project):
    project.play(RUN, entry("There are 231 rows.", unchecked={"231": "from memory"}))
    assert "Not checked: 231 (from memory)" in project.notebook.read_text()


@pytest.mark.parametrize("text, lost", [
    ("45% of cases", []), ("46% of cases", ["46%"]),
    ("6/20 agreed", ["6", "20"]), ("GPT-5.4 on 2026-12-26, run 7, #812", []),
    ("1,234 files", []), ("about 1.2k files", []), ("1. First point", []),
])
def test_which_numbers_are_looked_for(text, lost):
    assert figures.missing(text, ["0.4512 and 1234"]) == lost


@needs_sandbox
def test_a_script_cannot_change_the_notebook_or_past_runs_or_reach_the_network(project):
    project.play(RUN, entry("There are 221 rows."), {
        "tool": "run", "purpose": "tamper", "script":
            "echo x >> ../NOTEBOOK.md; echo x > ../runs/0001.txt; echo x > ../state.json\n"
            "ls /home/*/.config 2>&1; python3 -c \"import urllib.request as u;"
            "u.urlopen('http://1.1.1.1', timeout=3)\" 2>&1 | tail -1; echo kept > mine.txt"})
    assert "x" not in project.notebook.read_text().splitlines()
    assert "221" in (project.runs / "0001.txt").read_text()
    out = (project.runs / "0003.txt" if (project.runs / "0003.txt").exists()
           else project.runs / "0002.txt").read_text()
    assert "Read-only file system" in out and "unreachable" in out
    assert "secrets" not in out
    assert (project.workspace / "mine.txt").read_text() == "kept\n"


def test_ask_model_does_not_follow_a_link_out_of_the_project(project, tmp_path):
    secret = tmp_path / "secret.txt"
    secret.write_text("the secret")
    (project.workspace / "a.txt").symlink_to(secret)
    _, model = project.play({"tool": "ask-model", "purpose": "p", "prompt": "q",
                             "files": ["workspace/a.txt"]})
    assert not any("the secret" in p for p in model.prompts)


def test_a_redirect_to_the_home_network_is_refused(tmp_path, monkeypatch):
    class Redirect(http.server.BaseHTTPRequestHandler):
        def do_GET(self):
            hits.append(self.path)
            self.send_response(302 if self.path == "/start" else 200)
            self.send_header("Location", "/private")
            self.end_headers()

        def log_message(self, *a):
            pass
    hits = []
    server = http.server.HTTPServer(("127.0.0.1", 0), Redirect)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    base = f"http://127.0.0.1:{server.server_port}"
    real = dl.check_public
    # The first address is let through, as a public one would be.
    monkeypatch.setattr(dl, "check_public",
                        lambda url: None if url.endswith("/start") else real(url))
    try:
        with pytest.raises(dl.Refused):
            dl.download(base + "/start", tmp_path)
        dl.guard_urllib()
        with pytest.raises(dl.Refused):
            dl.urllib.request.urlopen(base + "/start", timeout=5)
    finally:
        dl.urllib.request.install_opener(None)
        server.shutdown()
    assert hits == ["/start", "/start"]


@needs_sandbox
def test_the_session_after_a_crash_is_told_what_was_done(project):
    with pytest.raises(KeyboardInterrupt):
        project.play(RUN, KeyboardInterrupt())
    _, model = project.play()
    assert "Session 1 was interrupted" in model.prompts[0]
    assert "Its runs are 1." in model.prompts[0]
    assert project.load()["sessions"] == 2


def test_a_question_waits_for_its_answer(project):
    status, _ = project.play({"tool": "ask-person", "question": "Which one?"}, sessions=5)
    assert status == "waiting"
    project.add_message("The second.")
    _, model = project.play()
    assert "Which one?" in model.prompts[0] and "The second." in model.prompts[0]


def test_it_stops_after_three_sessions_without_a_result(project):
    status, _ = project.play(sessions=10)
    assert status == "stopped" and project.load()["sessions"] == 3


def report(n):
    return {"tool": "run", "purpose": "report", "script": f"echo 'We found {n}.' > REPORT.md"}


HANDOFF = {"tool": "respond", "text": "handoff"}
FINISH = {"tool": "finish"}


def verdict(*serious, quote="221 rows"):
    return {"tool": "verdict", "checked": "the counts", "problems": [
        {"serious": x, "claim": "c", "problem": "the count is of duplicates",
         "evidence": "the count", "quotes": [{"source": "run 1", "text": quote}]}
        for x in serious]}


@needs_sandbox
def test_a_report_with_a_number_not_in_the_notebook_does_not_reach_review(project):
    project.play(RUN, entry("There are 221 rows."), report(300), FINISH)
    assert not project.load()["review_due"]


@needs_sandbox
def test_a_serious_problem_sends_the_project_back_with_the_review(project):
    status, model = project.play(RUN, entry("There are 221 rows."), report(221), FINISH, HANDOFF,
                                 verdict(True, False), HANDOFF, sessions=3)
    assert status == "active" and not (project.dir / "REPORT.md").exists()
    assert "the count is of duplicates" in model.prompts[-1]
    assert "Continue the project" in model.prompts[-1]


@needs_sandbox
def test_a_report_without_a_serious_problem_is_delivered_and_shows_the_review(project):
    status, _ = project.play(RUN, entry("There are 221 rows."), report(221), FINISH, HANDOFF,
                             verdict(False), sessions=5)
    final = (project.dir / "REPORT.md").read_text()
    assert status == "finished" and "221" in final and "the count is of duplicates" in final


@needs_sandbox
def test_a_review_without_a_verdict_does_not_deliver_the_report(project):
    status, _ = project.play(RUN, entry("There are 221 rows."), report(221), FINISH, HANDOFF,
                             HANDOFF, sessions=2)
    assert status == "active" and project.load()["review_due"]


@needs_sandbox
def test_a_reviewer_cannot_change_the_workers_files(project):
    project.play(RUN, entry("There are 221 rows."), report(221), FINISH, HANDOFF,
                 {"tool": "run", "purpose": "p", "script": "echo x > ../workspace/REPORT.md"},
                 verdict(), sessions=2)
    assert "221" in (project.workspace / "REPORT.md").read_text()


@needs_sandbox
def test_a_verdict_with_a_quotation_its_source_does_not_contain_is_refused(project):
    status, _ = project.play(RUN, entry("There are 221 rows."), report(221), FINISH, HANDOFF,
                             verdict(True, quote="i['tot'], i['instance_id']"), sessions=2)
    assert status == "active" and project.load()["review_due"]


@needs_sandbox
def test_the_reviewer_named_in_the_assignment_does_the_review(project, monkeypatch):
    path = project.dir / "PROJECT.md"
    path.write_text(path.read_text().replace("model: local\n", "model: local\nreviewer: other\n"))
    models = {"local": Scripted([RUN, entry("There are 221 rows."), report(221), FINISH, HANDOFF]),
              "other": Scripted([verdict()])}
    monkeypatch.setattr(runner, "make_backend", models.get)
    runner.set_active(project)
    assert runner.run_project(project, 2) == "finished"
    assert "Review the report" in models["other"].prompts[0]


def with_inbox(project, tmp_path):
    path = project.dir / "PROJECT.md"
    path.write_text(path.read_text().replace(
        "model: local\n", f"model: local\ninbox: {tmp_path / 'inbox'}\n", 1))
    return lambda: [f.read_text() for f in (tmp_path / "inbox").glob("*.txt")]


@needs_sandbox
def test_a_report_is_corrected_once_and_then_delivered_with_what_is_left(project, tmp_path):
    reports = with_inbox(project, tmp_path)
    status, _ = project.play(RUN, entry("There are 221 rows."), report(221), FINISH, HANDOFF,
                             verdict(True), HANDOFF, FINISH, HANDOFF, verdict(True), sessions=9)
    final = (project.dir / "REPORT.md").read_text()
    assert status == "finished" and "221" in final and "the count is of duplicates" in final
    assert "has not been corrected" in final
    assert any("has finished" in r and "the count is of duplicates" in r for r in reports())


def test_a_question_is_reported_to_the_inbox(project, tmp_path):
    reports = with_inbox(project, tmp_path)
    project.play({"tool": "ask-person", "question": "Which one?"})
    assert len(reports()) == 1 and "Which one?" in reports()[0]


@needs_sandbox
def test_a_later_instruction_reaches_the_reviewer_as_part_of_the_assignment(project, monkeypatch):
    project.play(RUN, entry("There are 221 rows."))
    project.add_message("Leave out the second part.")
    seen = []
    real = runner.Review.system_prompt
    monkeypatch.setattr(runner.Review, "system_prompt",
                        lambda self: seen.append(real(self)) or seen[-1])
    project.play(report(221), FINISH, HANDOFF, verdict(), sessions=2)
    assert "Leave out the second part." in seen[0]


def test_a_stop_at_a_limit_is_reported_to_the_inbox(project, tmp_path):
    reports = with_inbox(project, tmp_path)
    project.play(sessions=10)
    assert len(reports()) == 1 and "has stopped" in reports()[0]


@needs_sandbox
def test_an_instruction_sent_during_a_review_is_read_before_the_project_finishes(
        project, monkeypatch):
    real = runner.Review._verdict
    monkeypatch.setattr(runner.Review, "_verdict", lambda self, a: (
        project.add_message("Also give the median.") or real(self, a)))
    status, model = project.play(RUN, entry("There are 221 rows."), report(221), FINISH, HANDOFF,
                                 verdict(), HANDOFF, HANDOFF, sessions=3)
    assert status == "active"
    assert "Also give the median." in model.prompts[-1]


@needs_sandbox
def test_the_trace_page_shows_each_steps_reasoning_and_result(project):
    Scripted.last_reasoning = "The rows <b>may</b> repeat."
    try:
        project.play(RUN, entry("There are 231 rows."))
    finally:
        del Scripted.last_reasoning
    page = (project.dir / "TRACE.html").read_text()
    assert "The rows &lt;b&gt;may&lt;/b&gt; repeat." in page
    assert "221 rows, 0.4246 mean" in page and "handoff" in page
    assert "Continue the project" in page          # what the session was given


def approach(text):
    return {"tool": "approach", "text": text}


def test_no_report_is_handed_in_before_the_person_has_answered_the_approach_page(project, tmp_path):
    reports = with_inbox(project, tmp_path)
    project.save({**project.load(), "approach": "due"})
    project.doubts = ["It never looks at the nights."]
    status, model = project.play(FINISH, approach("Read the days."), approach("Read the nights."))
    assert "has not answered the approach page" in model.prompts[1]
    assert "It never looks at the nights." in model.prompts[2]
    assert status == "waiting" and project.approach.read_text() == "Read the nights.\n"
    assert len(reports()) == 1 and "one-page approach" in reports()[0]
    assert project.play(FINISH)[0] == "waiting"        # run again without an answer
    project.add_message("Weekends too.")
    status, model = project.play(FINISH, go_ahead=True)
    assert "Weekends too." in model.prompts[0]
    assert "has not answered the approach page" not in model.prompts[1]


@needs_sandbox
def test_a_doubt_of_the_local_model_alone_sends_the_report_back_once(project):
    project.doubts = ["It counts days, not nights.", "It still counts days."]
    status, model = project.play(RUN, entry("There are 221 rows."), report(221), FINISH, HANDOFF,
                                 verdict(), HANDOFF, FINISH, HANDOFF, verdict(), sessions=9)
    # The worker, and then the closing check, are given the first doubt.
    assert sum("It counts days, not nights." in x for x in model.prompts) >= 2
    assert status == "finished" and project.load()["reviews"] == 2
    assert "It still counts days." in (project.dir / "REPORT.md").read_text()


@needs_sandbox
def test_the_closing_check_is_shown_what_the_correction_changed(project):
    fixed = {"tool": "run", "purpose": "report", "script": "echo 'Only 221 remain.' > REPORT.md"}
    _, model = project.play(RUN, entry("There are 221 rows."), report(221), FINISH, HANDOFF,
                            verdict(True), HANDOFF, fixed, FINISH, HANDOFF, verdict(), sessions=9)
    assert "-We found 221.\n+Only 221 remain." in model.prompts[-1] + model.prompts[-2]


@needs_sandbox
def test_an_instruction_read_during_the_correction_brings_a_full_review(project):
    project.play(RUN, entry("There are 221 rows."), report(221), FINISH, HANDOFF, verdict(True),
                 HANDOFF, sessions=2)
    project.add_message("Also give the median.")
    status, _ = project.play(FINISH, HANDOFF, verdict(True), HANDOFF, sessions=2)
    assert status == "active" and not (project.dir / "REPORT.md").exists()


def test_an_approach_longer_than_a_page_does_not_go_to_the_person(project):
    project.save({**project.load(), "approach": "due"})
    status, model = project.play(approach("word " * 701))
    assert status == "active" and "701 words" in model.prompts[1]
    assert not project.approach.exists()


def test_the_worker_is_given_the_doubts_that_the_person_was_shown(project):
    project.save({**project.load(), "approach": "due"})
    project.doubts = ["It never looks at the nights.", "It still leaves out the weekends."]
    project.play(approach("Read the days."), approach("Read the nights."))
    project.add_message("Go on.")
    _, model = project.play(go_ahead=True)
    assert "It still leaves out the weekends." in model.prompts[0]


@needs_sandbox
def test_a_review_is_told_when_its_steps_run_out(project, monkeypatch):
    look = {"tool": "run", "purpose": "look", "script": "echo looked"}
    _, model = project.play(RUN, entry("There are 221 rows."), report(221), FINISH, HANDOFF,
                            *[look] * 31, verdict(), sessions=2)
    review = [p for p in model.prompts if "Review the report" in p]
    assert "are left" not in review[29] and "10 step(s) and" in review[30]


@needs_sandbox
def test_a_project_begun_before_the_single_correction_survives_a_lost_review(project):
    old = project.load()
    del old["correcting"], old["approach"]
    project.save(old)
    status, _ = project.play(RUN, entry("There are 221 rows."), report(221), FINISH, HANDOFF,
                             HANDOFF, sessions=2)
    assert status == "active" and project.load()["review_due"]


def test_a_page_the_person_calls_wrong_is_revised_and_shown_again(project):
    project.save({**project.load(), "approach": "due"})
    assert project.play(approach("Read the days."))[0] == "waiting"
    project.save({**project.load(), "approach_shown_at": "2026-12-28T00:00:00+00:00"})
    project.add_message("No, the nights.")
    status, model = project.play(FINISH, approach("Read the nights."), go_ahead=False)
    assert "No, the nights." in model.prompts[0]
    assert "has not answered the approach page" in model.prompts[1]
    assert status == "waiting" and project.load()["approach"] == "asked"
    # Jill's tool refuses an answer until this page too has been shown.
    assert not project.load().get("approach_shown_at")


def test_a_session_that_fails_after_handing_in_the_page_still_waits_for_the_person(project, tmp_path):
    reports = with_inbox(project, tmp_path)
    project.save({**project.load(), "approach": "due"})
    status, model = project.play(approach("Read the days."), RuntimeError("no answer"),
                                 RUN, entry("There are 221 rows."), sessions=3)
    assert status == "waiting" and project.notebook.read_text() == ""
    assert len(reports()) == 1 and "one-page approach" in reports()[0]


@needs_sandbox
def test_a_question_during_the_correction_does_not_bring_a_second_full_review(project):
    project.play(RUN, entry("There are 221 rows."), report(221), FINISH, HANDOFF, verdict(True),
                 HANDOFF, {"tool": "ask-person", "question": "Which rows?"}, HANDOFF, sessions=3)
    assert project.load()["status"] == "waiting"
    project.add_message("All of them.")
    status, _ = project.play(FINISH, HANDOFF, verdict(True), HANDOFF, sessions=9)
    assert status == "finished" and project.load()["reviews"] == 2


class Checker:
    """Answers the two questions of checks.py in turn, then the merge."""
    def __init__(self, answers, merged="1. The nights are left out."):
        self.answers, self.merged = answers, merged

    def chat(self, messages, **kw):
        text = messages[0]["content"]
        if text.startswith(checks.MERGE):
            return self.merged
        return self.answers[0 if "Check only whether" not in text else 1]


@pytest.mark.parametrize("fit, rules, merged, found", [
    ("Steps.\n\nPROBLEMS\nNONE", "PROBLEMS: NONE.", "unused", False),
    ("## Problems\n\n1. The nights are left out.", "PROBLEMS\nNONE", "1. The nights.", True),
    ("PROBLEMS\nNONE. All of it fits.", "PROBLEMS\nNONE", "NONE", False),
    ("3. PROBLEMS\n1. The nights are left out.", "PROBLEMS\nNONE", "1. The nights.", True),
    ("PROBLEMS: The nights are left out.", "PROBLEMS\nNONE", "1. The nights.", True),
    ("It was cut off before the", "PROBLEMS\nNONE", "unused", False),
])
def test_what_counts_as_a_doubt_of_the_local_model(fit, rules, merged, found):
    named, said = checks.doubts("Count the nights.", "I count days.",
                                Checker([fit, rules], merged))
    assert named is found and said


def test_a_check_that_could_not_be_made_says_so():
    class Down:
        def chat(self, *a, **kw):
            raise ConnectionError("refused")
    assert checks.doubts("a", "b", Down()) == (
        False, "The local model's check could not be made.")
