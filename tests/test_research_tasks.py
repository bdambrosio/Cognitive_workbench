"""A research task (agreed with Jill, 2026-11-27): the worker's private
workspace, legs, the quote check, questions, stopping and resuming, and the
`research` call made inside a turn. Real tool discovery, a real workspace in
a throwaway world; only the model is scripted."""
import json
import queue
import shutil
import sys
import threading
import time
from pathlib import Path

import pytest

SRC = Path(__file__).resolve().parents[1] / "src"
sys.path.insert(0, str(SRC))

from chat.background import BackgroundMixin  # noqa: E402
from chat.tools import ToolsMixin  # noqa: E402

WORLD = "_test_research_tasks"
LONG = ("The measured gain was 80.8 percent on the finance benchmark. " * 200
        + "TAIL-MARKER the loss was 70.0 percent on planning.")
_SKILL = "---\nname: {name}\nread_only: true\ndescription: test tool\nargs:\n  query: required string\n---\nbody\n"
_PAGE = ("def react_invoke(args, *, character_name=None, backend=None, logger=None):\n"
         f"    return {{'status': 'ok', 'text': {LONG!r}}}\n")
_ECHO = ("def react_invoke(args, *, character_name=None, backend=None, logger=None):\n"
         "    return {'status': 'ok', 'text': 'got ' + str(len(args.get('query', ''))) + ' chars ending ' + args.get('query', '')[-20:]}\n")


@pytest.fixture(autouse=True)
def _remove_test_world():
    yield
    shutil.rmtree(SRC.parent / "scenarios" / WORLD, ignore_errors=True)


class _Backend:
    last_finish_reason = None

    def __init__(self, emissions):
        self.emissions = list(emissions)
        self.seen = []
        self.gate = None            # a threading.Event the first call waits on

    def chat(self, messages, **kw):
        if self.gate is not None and not self.seen:
            self.gate.wait(10)
        self.seen.append(messages[-1]['content'])
        nxt = self.emissions.pop(0)
        if isinstance(nxt, Exception):
            raise nxt
        return nxt if isinstance(nxt, str) else json.dumps(nxt)


class _Host(ToolsMixin, BackgroundMixin):
    character_name = "TestJill"
    _omitted_tools = ()
    _reasoning_effort = None
    config = {"world_config": {"world_name": WORLD}}

    def __init__(self, tmp: Path, emissions=()):
        self._mem = tmp / 'memory'
        self._mem.mkdir(exist_ok=True)
        self._tool_dirs = [str(tmp / 'tools')]
        for name, src in (('page', _PAGE), ('echo', _ECHO)):
            d = tmp / 'tools' / name
            d.mkdir(parents=True, exist_ok=True)
            (d / 'Skill.md').write_text(_SKILL.format(name=name))
            (d / 'tool.py').write_text(src)
        self._discovered_tools = self._discover_tools()
        self.backend = _Backend(emissions)
        self._inbox = queue.Queue()
        self._current_turn = {'source': 'User'}
        self._init_background()

    def _counterpart_for_turn(self, source):
        return source

    def _memory_dir(self):
        return self._mem

    def _subagent_traces_dir(self):
        return self._mem.parent / 'subagent_traces'

    def _make_backend(self):
        return self.backend

    def store_dir(self, label):
        return SRC.parent / "scenarios" / WORLD / "resources" / f"TestJill-worker-{label}"


def _result(host, timeout=20.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        with host._bg_lock:
            if host._bg_done and not host._bg_running:
                return host._bg_done.pop(0)['result']
        time.sleep(0.02)
    raise AssertionError("the research task did not finish")


def _wait_until(condition, timeout=10.0):
    end = time.monotonic() + timeout
    while not condition():
        assert time.monotonic() < end, "timed out"
        time.sleep(0.01)


def act(tool, **kw):
    return {'thought': 't', 'tool': tool, **kw}


def test_a_long_result_is_kept_whole_and_its_end_can_be_read(tmp_path):
    host = _Host(tmp_path, [
        act('page', query='q'),
        act('read', note='Note_1', start=len(LONG) - 200),
        act('respond', text='done'),
    ])
    host._run_dispatch('a', 'research', 'a question')
    _result(host)
    assert 'TAIL-MARKER' not in host.backend.seen[1]       # only its start is shown
    assert 'Note_1' in host.backend.seen[1]
    assert 'TAIL-MARKER' in host.backend.seen[2]           # read from the Note


def test_a_note_id_given_as_an_argument_reaches_the_tool_as_the_notes_text(tmp_path):
    host = _Host(tmp_path, [
        act('page', query='q'),
        act('echo', query='Note_1'),
        act('respond', text='done'),
    ])
    host._run_dispatch('a', 'research', 'a question')
    _result(host)
    assert f"got {len(LONG)} chars ending " in host.backend.seen[2]


def test_the_report_carries_a_check_of_each_quotation_against_what_was_read(tmp_path):
    report = ('FINDINGS\n1. CLAIM: gain\n   QUOTE: "The measured gain was 80.8 percent on the finance benchmark."\n'
              '2. CLAIM: invented\n   QUOTE: "The measured gain was 91.3 percent on every benchmark tested."\n')
    host = _Host(tmp_path, [act('page', query='q'), act('respond', text=report)])
    host._run_dispatch('a', 'research', 'a question')
    result = _result(host)
    assert '1. found' in result and '2. NOT FOUND' in result and '1 of 2 found' in result


def test_a_report_with_few_quotations_found_is_delivered_under_a_warning(tmp_path):
    report = ('FINDINGS\n1. CLAIM: gain\n   QUOTE: "The measured gain was 80.8 percent on the finance benchmark."\n'
              '2. CLAIM: invented\n   QUOTE: "The measured gain was 91.3 percent on every benchmark tested."\n'
              '3. CLAIM: invented\n   QUOTE: "Nobody measured anything at all."\n')
    host = _Host(tmp_path, [act('page', query='q'), act('respond', text=report)])
    host._run_dispatch('a', 'research', 'a question')
    first = _result(host).splitlines()[0]
    assert first.startswith('OK: FEW QUOTATIONS FOUND: 1 of 3')
    assert '1 contain a digit and 1 do not' in first


def test_a_report_with_most_quotations_found_gets_no_warning(tmp_path):
    report = ('FINDINGS\n1. CLAIM: gain\n   QUOTE: "The measured gain was 80.8 percent on the finance benchmark."\n'
              '2. CLAIM: loss\n   QUOTE: "the loss was 70.0 percent on planning."\n'
              '3. CLAIM: finance\n   QUOTE: "gain was 80.8 percent on the finance benchmark"\n'
              '4. CLAIM: invented\n   QUOTE: "Nobody measured anything at all."\n')
    host = _Host(tmp_path, [act('page', query='q'), act('respond', text=report)])
    host._run_dispatch('a', 'research', 'a question')
    assert _result(host).startswith('OK: FINDINGS')


def test_a_report_whose_worker_read_nothing_is_flagged_as_unchecked_not_as_misquoted(tmp_path):
    report = 'FINDINGS\n1. CLAIM: gain\n   QUOTE: "The measured gain was 80.8 percent."\n'
    host = _Host(tmp_path, [act('respond', text=report)])
    host._run_dispatch('a', 'research', 'a question')
    first = _result(host).splitlines()[0]
    assert first.startswith('OK: QUOTE CHECK UNAVAILABLE')


def test_a_finished_task_leaves_no_workspace(tmp_path):
    host = _Host(tmp_path, [act('page', query='q'), act('respond', text='done')])
    host._run_dispatch('a', 'research', 'a question')
    _result(host)
    assert not host.store_dir('a').exists()
    assert host._task_load('a')['state'] == 'done'


def test_a_second_leg_starts_from_the_workers_notes_and_not_from_the_first_log(tmp_path):
    leg1 = ([act('write', name='plan', content='PLAN-TEXT read the appendix next')]
            + [act('page', query=f'LEG-ONE-QUERY-{n}') for n in range(11)]
            + [act('respond', text='INTERIM established the gain; appendix still to read')])
    host = _Host(tmp_path, leg1 + [act('respond', text='final answer')])
    host._run_dispatch('a', 'research', 'a question', None, 2)
    assert _result(host).startswith('OK: final answer')
    second = host.backend.seen[13]
    assert 'PLAN-TEXT' in second and 'INTERIM established' in second and 'Note_' in second
    assert 'ACTION 3:' not in second and 'ACTION 1:' not in second    # no log of leg one
    st = host._task_load('a')
    assert (st['legs_used'], st['state']) == (2, 'done')


def test_a_question_waits_and_the_answer_reaches_the_next_leg(tmp_path):
    host = _Host(tmp_path, [
        act('page', query='q'),
        act('ask', question='Which year do you mean?'),
        act('respond', text='so far: the gain figure'),
        act('respond', text='final for 2026'),
    ])
    host._run_dispatch('a', 'research', 'a question', None, 2)
    first = _result(host)
    assert 'QUESTION' in first and 'Which year do you mean?' in first
    assert host._task_load('a')['state'] == 'waiting' and host.store_dir('a').exists()
    assert host._run_task('answer', 'a', 'The year 2026.').startswith('OK:')
    assert _result(host).startswith('OK: final for 2026')
    assert 'The year 2026.' in host.backend.seen[3]
    assert not host.store_dir('a').exists()


def test_questions_do_not_buy_legs_beyond_the_tasks_limit(tmp_path):
    host = _Host(tmp_path, [
        act('ask', question='first?'), act('respond', text='interim one'),
        act('ask', question='second?'), act('respond', text='the end'),
    ])
    host._run_dispatch('a', 'research', 'a question', None, 2)
    assert 'first?' in _result(host)
    host._run_task('answer', 'a', 'yes')
    last = _result(host)                         # leg 2 is the last: it cannot ask
    assert last.startswith('OK: the end') and 'QUESTION' not in last
    st = host._task_load('a')
    assert (st['legs_used'], st['state']) == (2, 'done')


def test_stopping_a_waiting_task_still_reports_what_it_had(tmp_path):
    host = _Host(tmp_path, [
        act('page', query='q'),
        act('ask', question='Which year?'),
        act('respond', text='QUOTE: "The measured gain was 80.8 percent on the finance benchmark."'),
    ])
    host._run_dispatch('a', 'research', 'a question', None, 2)
    _result(host)
    stopped = host._run_task('stop', 'a')
    assert '80.8 percent' in stopped and '1 of 1 found' in stopped
    assert host._task_load('a')['state'] == 'stopped' and not host.store_dir('a').exists()


def test_stopping_a_running_task_ends_it_with_what_the_worker_had(tmp_path):
    host = _Host(tmp_path, [act('page', query='q'), act('respond', text='partial findings')])
    host.backend.gate = threading.Event()
    host._run_dispatch('a', 'research', 'a question')
    _wait_until(lambda: host._task_workers.get('a') is not None)     # a leg is under way
    assert host._run_task('stop', 'a').startswith('OK:')
    host.backend.gate.set()
    result = _result(host)
    assert 'partial findings' in result and 'You stopped this task' in result
    assert host._task_load('a')['state'] == 'stopped' and not host.store_dir('a').exists()


def test_a_task_past_its_hard_limit_is_reported_once_and_its_report_is_filed(tmp_path):
    host = _Host(tmp_path, [act('page', query='q'), act('respond', text='late findings')])
    host.backend.gate = threading.Event()
    host._run_dispatch('a', 'research', 'a question')
    _wait_until(lambda: host._task_workers.get('a') is not None)     # a leg is under way
    with host._bg_lock:
        job = host._bg_running['a']
    host._abandon_job(job, 2100)
    failure = _result(host)
    assert failure.startswith('ERROR:') and 'report.md' in failure
    host.backend.gate.set()
    _wait_until(lambda: not any(t.name == 'dispatch-a' and t.is_alive()
                                for t in threading.enumerate()))       # its thread has ended
    assert not host._bg_done                              # nothing delivered a second time
    report = (tmp_path / 'tasks' / 'a' / 'report.md').read_text()
    assert 'late findings' in report and 'ended by the harness' in report
    assert host._task_load('a')['state'] == 'abandoned' and not host.store_dir('a').exists()


def test_a_model_failure_in_a_later_leg_keeps_what_earlier_legs_reported(tmp_path):
    leg1 = [act('page', query=f'q{n}') for n in range(12)] + [act('respond', text='INTERIM from leg one')]
    host = _Host(tmp_path, leg1 + [RuntimeError('server down')])
    host._run_dispatch('a', 'research', 'a question', None, 2)
    result = _result(host)
    assert result.startswith('OK:') and 'INTERIM from leg one' in result
    assert "The worker failed in leg 2" in result and 'not a finished answer' in result


def test_a_stop_before_any_leg_ends_the_task_and_says_so(tmp_path):
    host = _Host(tmp_path, [act('respond', text='never asked for')])
    with host._bg_lock:                       # the thread cannot start a leg before the stop
        host._task_stop.add('a')
    job = {'id': 'x', 'label': 'a', 'tool': 'research', 'tools': ['page'], 'legs': 1,
           'query': 'a question', 'started_at': 'now'}
    result = host._bg_run_research(job, host.backend)
    assert result.startswith('EMPTY:') and 'You stopped this task before the worker had reported anything' in result
    assert host._task_load('a')['state'] == 'stopped' and not host.backend.seen


def test_replies_the_loop_cannot_parse_in_a_later_leg_keep_what_earlier_legs_reported(tmp_path):
    leg1 = [act('page', query=f'q{n}') for n in range(12)] + [act('respond', text='INTERIM from leg one')]
    host = _Host(tmp_path, leg1 + ['not json', 'still not', 'nor this'])
    host._run_dispatch('a', 'research', 'a question', None, 2)
    result = _result(host)
    assert result.startswith('OK:') and 'INTERIM from leg one' in result
    assert 'The worker failed in leg 2' in result and 'not a finished answer' in result
    assert host._task_load('a')['state'] == 'unfinished'


def test_a_label_is_clean_again_after_its_task_was_abandoned(tmp_path):
    host = _Host(tmp_path, [act('respond', text='first')])
    host.backend.gate = threading.Event()
    host._run_dispatch('a', 'research', 'a question')
    _wait_until(lambda: host._task_workers.get('a') is not None)
    with host._bg_lock:
        job = host._bg_running['a']
    host._abandon_job(job, 2100)
    _result(host)
    host.backend.gate.set()
    _wait_until(lambda: not any(t.name == 'dispatch-a' and t.is_alive()
                                for t in threading.enumerate()))
    host.backend.gate = None
    host.backend.emissions = [act('respond', text='second task fine')]
    host._run_dispatch('a', 'research', 'another question')
    assert _result(host) == 'OK: second task fine'
    assert host._task_load('a')['state'] == 'done'


def test_a_model_failure_with_nothing_reported_is_delivered_as_an_error(tmp_path):
    host = _Host(tmp_path, [RuntimeError('server down')])
    host._run_dispatch('a', 'research', 'a question')
    assert _result(host).startswith('ERROR:')
    assert host._task_load('a')['state'] == 'failed' and not host.store_dir('a').exists()


def test_a_leg_that_runs_out_of_time_is_followed_by_another_and_the_last_is_marked(tmp_path, monkeypatch):
    import chat.background as background
    monkeypatch.setattr(background, 'MAX_JOB_SECONDS', 0)      # every leg is out of time at once
    host = _Host(tmp_path, [act('page', query='q'), act('respond', text='interim A'),
                            act('page', query='q'), act('respond', text='interim B')])
    host._run_dispatch('a', 'research', 'a question', None, 2)
    result = _result(host)
    assert result.startswith('OK: interim B') and 'not a finished answer' in result
    assert 'interim A' in host.backend.seen[2]                 # leg two was given leg one's report
    assert host._task_load('a')['legs_used'] == 2


def test_an_unanswered_question_is_passed_over_and_a_stale_timer_does_nothing(tmp_path):
    host = _Host(tmp_path, [act('ask', question='Which year?'), act('respond', text='interim'),
                            act('respond', text='went on without an answer')])
    host._run_dispatch('a', 'research', 'a question', None, 2)
    _result(host)
    st = host._task_load('a')
    host._task_unanswered('a', st['started_at'], st['legs_used'])
    assert _result(host).startswith('OK: went on without an answer')
    assert 'No answer came' in host.backend.seen[2]
    host._task_unanswered('a', st['started_at'], st['legs_used'])     # the task has ended
    assert not host._bg_running


def test_a_label_cannot_be_dispatched_again_while_its_task_waits(tmp_path):
    host = _Host(tmp_path, [act('ask', question='Which year?'), act('respond', text='interim')])
    host._run_dispatch('a', 'research', 'a question', None, 2)
    _result(host)
    assert host._run_dispatch('a', 'research', 'another question').startswith('ERROR:')
    assert host._task_load('a')['query'] == 'a question'


def test_a_task_cut_off_by_a_restart_is_reported_and_resumes_from_its_workspace(tmp_path):
    host = _Host(tmp_path, [
        act('page', query='q'),
        act('ask', question='pause here'),
        act('respond', text='interim'),
    ])
    host._run_dispatch('a', 'research', 'a question', None, 2)
    _result(host)
    st = host._task_load('a')
    st['state'] = 'running'                      # as a restart during the next leg leaves it
    host._task_save(st)
    after = _Host(tmp_path, [act('read', note='Note_1'), act('respond', text='resumed and done')])
    [held] = after._bg_done
    assert held['label'] == 'a' and 'cut off by a restart' in held['result']
    after._bg_done.clear()
    assert after._run_task('resume', 'a').startswith('OK:')
    assert _result(after).startswith('OK: resumed and done')
    assert 'The measured gain was 80.8 percent' in after.backend.seen[1]


def test_a_waiting_tasks_question_is_put_again_after_a_restart(tmp_path):
    host = _Host(tmp_path, [act('ask', question='Which year?'), act('respond', text='interim')])
    host._run_dispatch('a', 'research', 'a question', None, 2)
    _result(host)
    after = _Host(tmp_path, [act('respond', text='answered and done')])
    [held] = after._bg_done
    assert 'Which year?' in held['result'] and after._task_load('a')['state'] == 'waiting'
    after._bg_done.clear()
    assert after._run_task('answer', 'a', '2026').startswith('OK:')
    assert _result(after).startswith('OK: answered and done')


def test_research_inside_a_turn_returns_its_report_and_keeps_no_record(tmp_path):
    host = _Host(tmp_path, [act('ask', question='x?'), act('respond', text='inline done')])
    obs = host._run_research_inline('a question')
    assert obs.startswith('OK: inline done')
    assert "unknown tool 'ask'" in host.backend.seen[1]        # nobody is waiting to answer
    assert not host._bg_running and not host._bg_done
    assert host._run_task('list', '').startswith('EMPTY:')


@pytest.mark.parametrize('legs', [0, 5, '2', True])
def test_legs_outside_one_to_four_are_refused(tmp_path, legs):
    host = _Host(tmp_path)
    assert host._run_dispatch('a', 'research', 'q', None, legs).startswith('ERROR:')
    assert not host._bg_running


def test_a_dispatch_that_names_no_legs_runs_one_leg_and_cannot_ask(tmp_path):
    leg = [act('ask', question='x?')] + [act('page', query=f'q{n}') for n in range(11)] \
          + [act('respond', text='what one leg found')]
    host = _Host(tmp_path, leg)
    host._run_dispatch('a', 'research', 'a question')
    result = _result(host)
    assert result.startswith('OK:') and 'what one leg found' in result and 'QUESTION' not in result
    assert "unknown tool 'ask'" in host.backend.seen[1]        # it was not offered `ask`
    assert host._task_load('a')['legs_used'] == 1


SOURCE = ("The measured gain was 80.8 percent on the finance benchmark. The loss was 70.0 "
          "percent on planning. Revenue was $1,250 million. A non-significant improvement "
          "was seen. It ended at 80. The steps are: collect, sort, merge. Critically, PlanCraft "
          "exhibits universal degradation. Later: foo_bar is 2*3 and **bold claim** here. "
          "It\u2019s a \u201cfine\u201d day. \u8fd9\u4e2a\u65b9\u6cd5\u63d0\u9ad8\u4e86\u6027\u80fd\u5e76\u964d\u4f4e\u4e86\u6210\u672c\u3002")


@pytest.mark.parametrize('report, found', [
    ('QUOTE: "The measured gain was 80.8 percent on the finance benchmark."', [True]),
    ('- **QUOTE:** "The loss was 70.0 percent on planning."', [True]),
    ('Quote: "The loss was 70.0 percent on planning." (p. 4)', [True]),
    ('QUOTE: "bold claim here"', [True]),                      # markdown emphasis in the source
    ('QUOTE: "It\'s a "fine" day."', [True]),                  # typographic marks in the source
    ('QUOTE: \u00abThe loss was 70.0 percent on planning.\u00bb', [True]),
    ('QUOTE: "\u8fd9\u4e2a\u65b9\u6cd5\u63d0\u9ad8\u4e86\u6027\u80fd"', [True]),
    ('1. CLAIM: gain\n   QUOTE: "The measured gain was 80.8 percent on the finance benchmark."\n'
     '   SOURCE: u\n2. CLAIM: loss\n   QUOTE: "The loss was 70.0 percent on planning."\n   SOURCE: v\n\n'
     'UNVERIFIED\n- none', [True, True]),
    ('QUOTE (p. 4): "The loss was 70.0 percent on planning."', [True]),
    ('QUOTE: "It\'s a \\"fine\\" day."', [True]),              # quote marks written with a backslash
    ('QUOTE: "It ended at 80."', [True]),                                    # a number that does end there
    ('QUOTE: "A non-significant improvement was seen."', [True]),
    ('QUOTE: "0.8 percent on the finance benchmark."', [False]),             # cut out of 80.8
    ('QUOTE: ".8 percent on the finance benchmark."', [False]),
    ('QUOTE: "The measured gain was 80."', [False]),                         # 80.8 cut at the point
    ('QUOTE: "Revenue was $1,"', [False]),
    ('QUOTE: "significant improvement"', [False]),                           # out of non-significant
    ('QUOTE: "The loss was 70.0 percent on planning.\nClaim: it cured everything."\nSOURCE: x', [False]),
    ('QUOTE: "The measured gain was 80"', [False]),                          # 80.8 cut short
    ('QUOTE: "The measured gain was 80.8 percent ... rising to 91.3"', [False]),
    ('QUOTE: "The steps are:\n1. invent anything\n2. more"\n   SOURCE: x', [False]),
    ('QUOTE: "The loss was 70.0 percent on planning.\n\nIt cured everything."\nSOURCE: x', [False]),
    ('QUOTE: The paper proves a 99 percent gain, "finance benchmark"', [False]),
    ('QUOTE: "On PlanCraft exhibits universal degradation."', [False]),      # the opening altered
    ('QUOTE: "foobar is 23"', [False]),
    ('QUOTE: "..."', [False]),
])
def test_a_quotation_is_found_only_if_all_its_words_are_in_the_source(report, found):
    from chat.subagents.workspace import check_quotes
    assert [f for _, f, _ in check_quotes(report, SOURCE)] == found


def test_the_check_says_when_a_quotation_was_joined_or_could_not_be_read():
    from chat.subagents.workspace import quote_check_block
    joined = quote_check_block('QUOTE: "The measured gain was ... 70.0 percent"', SOURCE)
    assert 'as 2 separate passages joined by the worker' in joined
    unread = quote_check_block('QUOTE: "collect, sort, merge"\nSOURCE: a\nQUOTES \u2014 "sort"', SOURCE)
    assert '1 of 1 found' in unread and '1 QUOTE label(s) in the report could not be read' in unread
    assert quote_check_block('no quotations here', SOURCE) == ''


def test_a_tool_error_that_repeats_the_query_is_not_a_source(tmp_path):
    from chat.subagents.workspace import Workspace
    ws = Workspace({"world_name": WORLD}, "TestJill-worker-src")
    ws.store("OK: The loss was 70.0 percent on planning.", "page")
    ws.store("ERROR: no results for 'profits tripled in a year'", "page")
    assert "70.0 percent" in ws.source_text() and "profits tripled" not in ws.source_text()
    ws.delete()


# ── done_when: the condition for the work to be finished (2026-11-28) ──

_GOAL_REPORT = ('FINDINGS\n1. CLAIM: gain\n   QUOTE: "The measured gain was 80.8 percent on the finance benchmark."\n'
                '   SOURCE: p\n2. CLAIM: invented\n   QUOTE: "The gain was 91.3 percent everywhere."\n   SOURCE: p\n\n'
                'UNVERIFIED\n- none\n\nGAPS\n- none\n\nGOAL\nmet: both studies are covered')


def test_the_worker_is_given_the_condition_and_the_report_sets_its_goal_beside_the_check(tmp_path):
    host = _Host(tmp_path, [act('page', query='q'), act('respond', text=_GOAL_REPORT)])
    obs = host._run_dispatch('a', 'research', 'a question', None, None, None,
                             'two independent studies, each quoted')
    assert obs.startswith('OK:'), obs
    result = _result(host)
    assert 'two independent studies, each quoted' in host.backend.seen[0]
    assert ("GOAL as the worker reported it: met: both studies are covered; "
            "quote check: 1 of 2 found.") in result


def test_a_later_leg_is_given_the_condition_too(tmp_path):
    leg1 = [act('page', query=f'q{n}') for n in range(12)]
    host = _Host(tmp_path, leg1 + [act('respond', text=_GOAL_REPORT)])
    host._run_dispatch('a', 'research', 'a question', None, 2, None, 'COND-XYZ')
    _result(host)
    assert host._task_load('a')['legs_used'] == 2
    later = [p for p in host.backend.seen if 'This is leg 2' in p]
    assert later and 'COND-XYZ' in later[0]


def test_a_report_without_a_goal_section_is_said_to_have_none(tmp_path):
    host = _Host(tmp_path, [act('page', query='q'), act('respond', text='FINDINGS\n- none')])
    host._run_dispatch('a', 'research', 'a question', None, None, None, 'a condition')
    assert ("GOAL as the worker reported it: (the report has no GOAL section); "
            "quote check: no quotations.") in _result(host)


def test_without_a_condition_the_report_has_no_goal_line(tmp_path):
    host = _Host(tmp_path, [act('page', query='q'), act('respond', text=_GOAL_REPORT)])
    host._run_dispatch('a', 'research', 'a question')
    assert 'GOAL as the worker reported it' not in _result(host)
    assert '## Done when' not in host.backend.seen[0]


@pytest.mark.parametrize('run, cond', [('inspect', 'x'), ('research', ''), ('research', 3)])
def test_a_condition_is_refused_on_another_tool_or_when_it_is_not_words(tmp_path, run, cond):
    host = _Host(tmp_path)
    assert host._run_dispatch('a', run, 'q', None, None, None, cond).startswith('ERROR:')
    assert not host._bg_running


def test_the_background_result_header_shows_the_condition(tmp_path):
    host = _Host(tmp_path, [act('page', query='q'), act('respond', text=_GOAL_REPORT)])
    host._run_dispatch('a', 'research', 'a question', None, None, None, 'COND-XYZ')
    _wait_until(lambda: host._bg_done and not host._bg_running, 20)
    assert '(done when: COND-XYZ)' in host._render_background_results(host._bg_done)


def test_the_goal_section_is_found_after_a_blank_line_and_not_in_a_quoted_source_line(tmp_path):
    report = ('FINDINGS\n1. CLAIM: targets\n   QUOTE: "The targets are:\nGOAL 3: ensure healthy lives"\n'
              '   SOURCE: p\n\nGAPS\n- none\n\n## GOAL\n\npartly: one track is missing')
    host = _Host(tmp_path, [act('page', query='q'), act('respond', text=report)])
    host._run_dispatch('a', 'research', 'a question', None, None, None, 'three tracks')
    result = _result(host)
    assert "GOAL as the worker reported it: partly: one track is missing" in result
    # The quotation is checked whole, so its invented second line is NOT FOUND.
    assert "quote check: 0 of 1 found" in result


def test_a_quotation_label_the_check_could_not_read_is_counted_in_the_goal_line(tmp_path):
    report = 'FINDINGS\n- Quote — "abc"\n\nGOAL\nmet: all done'
    host = _Host(tmp_path, [act('page', query='q'), act('respond', text=report)])
    host._run_dispatch('a', 'research', 'a question', None, None, None, 'a condition')
    assert ("GOAL as the worker reported it: met: all done; quote check: no quotations, "
            "1 quotation label(s) not checked.") in _result(host)


def test_a_resumed_task_keeps_its_condition_in_the_result_header(tmp_path):
    host = _Host(tmp_path, [act('page', query='q'), act('ask', question='pause here'),
                            act('respond', text='interim')])
    host._run_dispatch('a', 'research', 'a question', None, 2, None, 'COND-XYZ')
    _result(host)
    st = host._task_load('a')
    st['state'] = 'running'                      # as a restart during the next leg leaves it
    host._task_save(st)
    after = _Host(tmp_path, [act('respond', text=_GOAL_REPORT)])
    after._bg_done.clear()
    assert after._run_task('resume', 'a').startswith('OK:')
    _wait_until(lambda: after._bg_done and not after._bg_running, 20)
    assert '(done when: COND-XYZ)' in after._render_background_results(after._bg_done)
    assert 'COND-XYZ' in after.backend.seen[0]


def test_a_quoted_source_line_beginning_goal_does_not_end_the_quotation():
    from chat.subagents.workspace import check_quotes
    report = 'QUOTE: "The targets are:\nGOAL 3: an invented line"\nSOURCE: x'
    [(quote, found, _)] = check_quotes(report, "The targets are: GOAL 1: end poverty.")
    assert 'an invented line' in quote and not found


@pytest.mark.parametrize('section, verdict', [
    ('GOAL\nmet: a', 'met: a'),
    ('**GOAL**\nmet: a', 'met: a'),
    ('## GOAL\n\npartly: b', 'partly: b'),
    ('GOAL: met: c', 'met: c'),
    ('**GOAL:** not met: d', 'not met: d'),
    ('**GOAL:**\nmet: e', 'met: e'),
    ('GOAL:\nmet: f', 'met: f'),
    ('GOAL\r\nmet: g', 'met: g'),
])
def test_the_goal_verdict_is_read_from_the_forms_a_worker_writes(section, verdict):
    line = BackgroundMixin._goal_line(f'GAPS\n- none\n\n{section}', '')
    assert line.startswith(f'GOAL as the worker reported it: {verdict};'), line
