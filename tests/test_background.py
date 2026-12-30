"""`dispatch` results and Bruce's schedule (chat/background.py), agreed with
Jill 2026-10-01: a dispatch returns at once; its result or failure reaches
exactly one later turn, tagged; a scheduled item fires at its time, once
per occurrence, and is listed in her prompt as Bruce's."""
import queue
import sys
import threading
from datetime import datetime, timedelta
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from chat.background import BackgroundMixin, occurrence_due, next_occurrence  # noqa: E402


class _Store:
    """Stored turns by source, as the conversation store returns them."""

    def __init__(self):
        self.by_source = {}

    def get_recent_turns(self, entity, limit=20, scope='all'):
        return self.by_source.get(entity, [])[-limit:]


class _Host(BackgroundMixin):
    character_name = "TestJill"

    def __init__(self, tmp: Path, tool=None, autonomy=True):
        self._mem = tmp
        self._tool = tool
        self.turns = []
        self._inbox = queue.Queue()
        self._autonomy_enabled = autonomy
        self._current_turn = {'source': 'Claude'}
        self.store = _Store()
        self._init_background()

    def _this_turn_seq(self):
        return 1

    def _counterpart_for_turn(self, source):
        return source

    def _memory_dir(self):
        return self._mem

    def _make_backend(self):
        return None

    def _bg_run_tool(self, tool, query, backend):
        return self._tool(tool, query)

    def _process_user_turn(self, **kw):
        self.turns.append(kw)


def _wait_for_results(host, n=1, timeout=5.0):
    end = datetime.now() + timedelta(seconds=timeout)
    while datetime.now() < end:
        with host._bg_lock:
            if len(host._bg_done) >= n:
                return
        threading.Event().wait(0.01)
    raise AssertionError("background work did not finish")


def test_a_tool_left_out_for_a_character_cannot_be_run_in_the_background(tmp_path):
    host = _Host(tmp_path, lambda tool, query: "OK: the code says so")
    host._omitted_tools = ["inspect"]
    assert host._run_dispatch("a", "inspect", "how do I work?").startswith("ERROR:")
    assert host._run_dispatch("b", "search-web", "herbals").startswith("OK:")


def test_dispatch_returns_before_the_work_ends_and_the_result_reaches_one_turn(tmp_path):
    release = threading.Event()

    def slow(tool, query):
        release.wait(5)
        return f"OK: answer to {query}"
    host = _Host(tmp_path, slow)
    obs = host._run_dispatch("lockfile", "inspect", "is Cargo.lock committed?")
    assert obs.startswith("OK: dispatched 'lockfile'")
    assert host._take_background_results() == []          # still running: nothing yet
    release.set()
    _wait_for_results(host)
    first = host._take_background_results()
    assert [(r["label"], r["result"]) for r in first] == [
        ("lockfile", "OK: answer to is Cargo.lock committed?")]
    assert host._take_background_results() == []          # delivered once only
    block = host._render_background_results(first)
    assert "lockfile — inspect: is Cargo.lock committed?" in block


def test_a_failed_dispatch_is_delivered_as_its_failure(tmp_path):
    def broken(tool, query):
        raise RuntimeError("server down")
    host = _Host(tmp_path, broken)
    host._run_dispatch("web", "search-web", "chhoto url")
    _wait_for_results(host)
    [r] = host._take_background_results()
    assert r["result"].startswith("ERROR: search-web raised: server down")


def test_dispatch_refuses_an_unknown_tool_a_running_label_and_a_fourth_job(tmp_path):
    release = threading.Event()
    host = _Host(tmp_path, lambda t, q: (release.wait(5), "OK: x")[1])
    assert host._run_dispatch("a", "security", "q").startswith("ERROR:")
    for label in ("a", "b", "c"):
        assert host._run_dispatch(label, "inspect", "q").startswith("OK:")
    assert "still running" in host._run_dispatch("a", "inspect", "q")
    assert host._run_dispatch("d", "inspect", "q").startswith("ERROR: 3 dispatches")
    release.set()


def test_occurrences_are_anchored_to_the_clock_not_to_the_last_fire():
    at = datetime(2026, 10, 1, 15, 0)
    now = datetime(2026, 10, 3, 9, 30)
    assert occurrence_due(at, 24, now) == datetime(2026, 10, 2, 15, 0)
    assert next_occurrence(at, 24, now) == datetime(2026, 10, 3, 15, 0)
    assert occurrence_due(at, None, now) == at and next_occurrence(at, None, now) is None
    assert occurrence_due(datetime(2026, 10, 4, 8, 0), None, now) is None


def test_a_due_item_fires_once_says_it_is_late_and_is_listed_as_bruces(tmp_path):
    past = (datetime.now() - timedelta(hours=3)).strftime("%Y-%m-%d %H:%M")
    future = (datetime.now() + timedelta(days=2)).strftime("%Y-%m-%d %H:%M")
    (tmp_path / "schedule.yaml").write_text(
        f"- text: Outreach figures\n  at: '{past}'\n  instruction: Report the week's sends.\n"
        f"- text: Renewal reminder\n  at: '{future}'\n  every_hours: 168\n"
        f"- text: broken item with no time\n")
    host = _Host(tmp_path)
    assert host._fire_due_schedule() is True
    [turn] = host.turns
    assert turn["autonomous"] is True and turn["source"] == "TestJill"
    assert "An item Bruce scheduled has come due: Outreach figures" in turn["text"]
    assert "runs late" in turn["text"] and "Report the week's sends." in turn["text"]
    assert host._fire_due_schedule() is False               # once per occurrence
    block = host._render_schedule_block()
    assert block.startswith("## Scheduled by Bruce")
    assert "Renewal reminder" in block and "every 168h" in block
    assert "Outreach figures" not in block                  # single item, past


def test_a_finish_wakes_her_once_and_the_woken_turn_answers_the_dispatcher(tmp_path):
    """Two finishes before the loop drains the queue make one wake-up; the
    woken turn takes both results and is addressed to whoever the
    dispatching turn was with."""
    host = _Host(tmp_path, lambda t, q: f"OK: {q}")
    host._run_dispatch("a", "inspect", "first")
    host._run_dispatch("b", "inspect", "second")
    _wait_for_results(host, n=2)
    assert host._inbox.qsize() == 1 and host._inbox.get() == {'kind': 'background'}
    host._handle_background_wake()
    [turn] = host.turns
    assert turn["autonomous"] is True and turn["counterpart"] == "Claude"
    assert "has finished: a, b" in turn["text"] or "has finished: b, a" in turn["text"]


def test_no_woken_turn_when_results_were_taken_or_autonomy_is_off(tmp_path):
    host = _Host(tmp_path, lambda t, q: "OK: x")
    host._run_dispatch("a", "inspect", "q")
    _wait_for_results(host)
    host._take_background_results()                 # another turn got there first
    host._handle_background_wake()
    assert host.turns == []
    off = _Host(tmp_path, lambda t, q: "OK: x", autonomy=False)
    off._run_dispatch("a", "inspect", "q")
    _wait_for_results(off)
    off._handle_background_wake()
    assert off.turns == [] and len(off._bg_done) == 1   # waits for the next turn


def test_a_scheduled_turn_is_told_when_a_person_last_spoke(tmp_path):
    host = _Host(tmp_path)
    now = datetime(2026, 10, 3, 16, 30)
    assert host._last_human_turn_line(now).endswith("none on record.")
    host.store.by_source['User'] = [
        {'direction': 'in', 'timestamp': '2026-10-02T18:42:00'},
        # Her own later message to him is not him speaking.
        {'direction': 'out', 'timestamp': '2026-10-03T09:00:00'}]
    assert host._last_human_turn_line(now).endswith("2026-10-02 18:42; none today.")
    host.store.by_source['Voice'] = [{'direction': 'in', 'timestamp': '2026-10-03T11:05:00'}]
    assert host._last_human_turn_line(now).endswith("2026-10-03 11:05.")
    (tmp_path / "schedule.yaml").write_text(
        "- text: Check in\n  at: 2020-01-01 16:30\n  every_hours: 24\n", encoding="utf-8")
    assert host._fire_due_schedule()
    assert "Last human turn (User or Voice): 2026-10-03 11:05" in host.turns[0]['text']


def test_a_quiet_period_item_waits_for_quiet_and_stops_once_she_has_spoken(tmp_path, monkeypatch):
    import chat.background as bg
    clock = {'now': datetime(2026, 10, 4, 10, 30)}
    monkeypatch.setattr(bg, '_now', lambda: clock['now'])
    host = _Host(tmp_path)
    speaks = {'next': False}

    def turn(**kw):
        host.turns.append(kw)
        host._turn_spoke = speaks['next']
    host._process_user_turn = turn
    (tmp_path / "schedule.yaml").write_text(
        "- text: Check-in\n  after_quiet_hours: 1\n  instruction: Say one thing.\n",
        encoding="utf-8")
    host.store.by_source['User'] = [{'direction': 'in', 'timestamp': '2026-10-04T10:00:00'}]

    assert host._fire_due_schedule() is False               # he spoke 30 minutes ago
    clock['now'] = datetime(2026, 10, 4, 11, 0)
    assert host._fire_due_schedule() is True                # an hour of quiet
    assert "It is now Sunday 2026-10-04 11:00." in host.turns[0]['text']
    assert host.turns[0]['text'].endswith("Say one thing.")
    clock['now'] = datetime(2026, 10, 4, 11, 30)
    assert host._fire_due_schedule() is False               # she stayed silent: wait an hour
    clock['now'] = datetime(2026, 10, 4, 12, 0)
    speaks['next'] = True
    assert host._fire_due_schedule() is True                # and this time she speaks
    clock['now'] = datetime(2026, 10, 4, 18, 0)
    assert host._fire_due_schedule() is False               # no more until he speaks
    host.store.by_source['User'].append({'direction': 'in', 'timestamp': '2026-10-04T18:10:00'})
    clock['now'] = datetime(2026, 10, 4, 18, 40)
    assert host._fire_due_schedule() is False
    clock['now'] = datetime(2026, 10, 4, 19, 10)
    assert host._fire_due_schedule() is True                # he spoke, then an hour of quiet
    assert len(host.turns) == 3
    assert "when no person has spoken to me for 1h" in host._render_schedule_block()


def test_an_item_with_show_said_is_shown_what_she_said_in_its_earlier_turns(tmp_path, monkeypatch):
    import chat.background as bg
    clock = {'now': datetime(2026, 12, 3, 9, 5)}
    monkeypatch.setattr(bg, '_now', lambda: clock['now'])
    host = _Host(tmp_path)
    pv_replies = iter(["PV flag: input 51.30 V, below the 51.5 V floor.", "", ""])

    def turn(**kw):
        host.turns.append(kw)
        host._turn_reply = (next(pv_replies) if "PV battery check" in kw['text']
                            else "Other said this.")
    host._process_user_turn = turn
    (tmp_path / "schedule.yaml").write_text(
        "- text: PV battery check\n  at: 2026-12-01 09:05\n  every_hours: 1\n"
        "  show_said: true\n  instruction: Check the battery.\n"
        "- text: Other\n  at: 2026-12-03 09:30\n  every_hours: 1\n  instruction: Other work.\n",
        encoding="utf-8")

    assert host._fire_due_schedule()                          # 09:05, first turn
    assert host.turns[0]['text'].endswith("earlier turns: nothing on record.")
    clock['now'] = datetime(2026, 12, 3, 10, 5)
    assert host._fire_due_schedule()                          # 09:30 Other: no record shown
    assert "earlier turns" not in host.turns[1]['text']
    assert host._fire_due_schedule()                          # 10:05; she stays silent
    assert "[2026-12-03 09:05] PV flag: input 51.30 V" in host.turns[2]['text']
    clock['now'] = datetime(2026, 12, 3, 11, 5)
    host._fire_due_schedule()                                 # 10:30 Other
    assert host._fire_due_schedule()                          # 11:05
    shown = host.turns[4]['text']
    assert shown.count("PV flag") == 1                        # the silent turn added nothing
    assert "Other said this" not in shown                     # only this item's own turns


def test_an_item_whose_tools_cannot_be_read_does_not_run_without_a_limit(tmp_path):
    past = (datetime.now() - timedelta(hours=1)).strftime("%Y-%m-%d %H:%M")
    (tmp_path / "schedule.yaml").write_text(
        f"- text: Morning summary\n  at: '{past}'\n  tools: check-email\n")
    host = _Host(tmp_path)
    assert host._fire_due_schedule() is False and host.turns == []


def test_results_are_held_until_every_dispatch_has_finished_then_wake_once(tmp_path):
    release = {"fast": threading.Event(), "slow": threading.Event()}

    def work(tool, query):
        release[query].wait(5)
        return f"OK: {query}"
    host = _Host(tmp_path, work)
    host._run_dispatch("fast", "inspect", "fast")
    host._run_dispatch("slow", "inspect", "slow")
    release["fast"].set()
    _wait_for_results(host, 1)
    assert host._take_background_results() == []          # one is still running
    assert host._inbox.empty()
    release["slow"].set()
    _wait_for_results(host, 2)
    assert host._inbox.get(timeout=5) == {'kind': 'background'}
    assert host._inbox.empty()
    assert sorted(r["label"] for r in host._take_background_results()) == ["fast", "slow"]


def test_a_dispatch_past_its_time_limit_is_delivered_as_a_failure_and_releases_the_rest(tmp_path, monkeypatch):
    import chat.background as background
    monkeypatch.setattr(background, "MAX_JOB_SECONDS", 0.2)
    stuck = threading.Event()

    def work(tool, query):
        if query == "stuck":
            stuck.wait(5)
        return f"OK: {query}"
    host = _Host(tmp_path, work)
    host._run_dispatch("good", "inspect", "good")
    host._run_dispatch("stuck", "inspect", "stuck")
    _wait_for_results(host, 2)
    got = {r["label"]: r["result"] for r in host._take_background_results()}
    assert got["good"] == "OK: good"
    assert got["stuck"].startswith("ERROR: inspect did not finish")
    stuck.set()                                       # the late return is discarded
    threading.Event().wait(0.1)
    assert host._take_background_results() == []
