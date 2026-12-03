"""Characterization tests for the MAIN chat ReAct loop (`_run_react_loop`).

The subagent loops were consolidated onto `chat.subagents.subagent.Subagent`;
this loop deliberately stayed separate — it carries $stepN resolution
across tools, citation tracking, affect signalling, canvas episodes, image
blocks, yield semantics, and an exit contract the concern layer branches
on. Separate means untested, and this is the most load-bearing function in
the system, so these pin its observable behavior.

Approach: `_run_react_loop` lives on ReactMixin and touches 30 attributes
of its host ChatLoop — but every one is either a plain attribute or a
method, and the heavy dependencies (resource manager, zenoh, memory dirs)
live inside the `_run_*` tool methods, not the loop. So the loop runs
against a stub host that supplies those 30 and nothing else. No ChatLoop
is constructed and no real world state is touched, per the project rule
against exercising live resource-manager state in tests.

What is pinned here above all is the RETURN CONTRACT:
`(reply, log, iters, exit_reason)` with exit_reason in
{respond, yield, llm_error, max_iters, interrupted} — because `concerns.py` and
`chat_loop.py` branch on those exact strings to decide concern servicing,
successor spawning, and activation decrement.
"""

import json
import sys
from pathlib import Path

import pytest
from datetime import datetime, timedelta

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / 'src'))

from chat.react import ReactMixin, REACT_MAX_ITERS, REACT_MAX_FORMAT_RETRIES  # noqa: E402
from chat.background import BackgroundMixin  # noqa: E402


class _Affect:
    """No-op affect surface. Records calls so the tests can assert the
    loop always leaves the affect state closed out."""

    def __init__(self):
        self.calls = []

    def __getattr__(self, name):
        def _rec(*a, **k):
            self.calls.append(name)
        return _rec


class _Canvas:
    def __init__(self):
        self.turns = 0

    def new_turn(self):
        self.turns += 1

    def set_content(self, content, *a, **k):
        self.shown = getattr(self, 'shown', []) + [content]


class _Backend:
    """Scripted backend. `replies` are returned in order; the last one
    repeats so the loop can be driven to its iteration cap."""

    def __init__(self, replies, finish_reason='stop'):
        self.replies = list(replies)
        self.calls = []
        self.last_finish_reason = finish_reason
        self.finish_length_events = 0

    def _note_finish(self):
        if self.last_finish_reason in ('length', 'max_tokens'):
            self.finish_length_events += 1

    def chat(self, messages, **kwargs):
        self.calls.append(kwargs)
        self._note_finish()
        idx = min(len(self.calls) - 1, len(self.replies) - 1)
        return self.replies[idx]


class Host(ReactMixin):
    """Minimal ChatLoop stand-in exposing exactly what the loop touches."""

    def __init__(self, replies, finish_reason='stop', tool_result='OK: tool ran'):
        self.backend = _Backend(replies, finish_reason)
        self.character_name = 'Tester'
        self.react_max_tokens = 8192
        self._reasoning_effort = None
        self._affect = _Affect()
        self._canvas = _Canvas()
        self._step_sources = {}
        self._pending_tool_meta = None
        self._pending_tool_image = None
        self._discovered_tools = {}
        self._tool_result = tool_result
        self.status = []

    # -- prompt construction (content is irrelevant to control flow) --
    def _build_react_system_prompt(self, *a, **k):
        return 'SYSTEM'

    def _build_react_user_prefix(self, *a, **k):
        return 'USER PREFIX\n'

    # -- status / affect plumbing --
    def _emit_status(self, msg):
        self.status.append(msg)

    def _clear_status(self):
        self.status.append('(clear)')

    # -- discovered-tool registry --
    def _canonical_tool_name(self, tool):
        return tool if tool in self._discovered_tools else None

    def _dispatch_discovered_tool(self, name, action, *a, **k):
        return self._tool_result

    # -- builtin tool runners, stubbed --
    def _run_process_text(self, *a, **k):
        return self._tool_result

    def _run_remember(self, q):
        return self._tool_result

    def _run_inspect(self, q):
        return self._tool_result

    def _run_inspect_external(self, q):
        return self._tool_result

    def _run_security(self, q):
        return self._tool_result

    def _run_justify(self, *a, **k):
        return self._tool_result

    def _run_agent_say(self, *a, **k):
        return self._tool_result

    def _run_display(self, *a, **k):
        return self._tool_result

    def _get_external_repo(self):
        return None

    def _diagnose_process_text_args(self, *a, **k):
        return None


def run(host, source='user', user_text='hello', orientation=''):
    return host._run_react_loop(source, user_text, orientation)


def act(**kw):
    return json.dumps(kw)


# --------------------------------------------------------------------
# The exit contract. concerns.py and chat_loop.py branch on these exact
# strings; changing one silently changes concern lifecycle behavior.
# --------------------------------------------------------------------

def test_respond_exits_with_reply_and_respond_reason():
    host = Host([act(thought='t', tool='respond', text='the reply')])
    reply, log, iters, exit_reason = run(host)
    assert reply == 'the reply'
    assert exit_reason == 'respond'
    assert len(iters) == 1


def test_an_interrupt_during_the_model_call_drops_the_reply():
    host = Host([act(thought='t', tool='respond', text='the reply')])
    answer = host.backend.chat

    def chat(messages, **kwargs):
        host._interrupt_requested = True        # Esc arrives while the model works
        return answer(messages, **kwargs)
    host.backend.chat = chat
    reply, log, iters, exit_reason = run(host)
    assert (reply, exit_reason) == ('', 'interrupted')
    assert 'exit_loop' in host._affect.calls


def test_an_interrupt_during_a_tool_stops_before_the_next_model_call():
    host = Host([act(thought='t', tool='recall', query='q'),
                 act(thought='t', tool='respond', text='the reply')])

    def remember(q):
        host._interrupt_requested = True        # Esc arrives while the tool runs
        return 'OK: found'
    host._run_remember = remember
    reply, log, iters, exit_reason = run(host)
    assert (reply, exit_reason) == ('', 'interrupted')
    assert len(host.backend.calls) == 1         # the tool finished; no second call


def test_yield_exits_with_yield_reason_and_records_next_slice():
    host = Host([act(thought='t', tool='yield', next='finish the survey',
                     text='picking this up in the background')])
    reply, log, iters, exit_reason = run(host)
    assert exit_reason == 'yield'
    assert host._react_yield_next == 'finish the survey'
    assert 'background' in reply


def test_yield_to_a_waiting_user_never_returns_an_empty_reply():
    """A user turn that yields with no text must still say something —
    the handoff is stated plainly rather than shipping '(no reply)'."""
    host = Host([act(thought='t', tool='yield', next='keep digging', text='')])
    reply, log, iters, exit_reason = run(host, source='user')
    assert exit_reason == 'yield'
    assert reply.strip()
    assert 'keep digging' in reply


def test_backend_failure_exits_llm_error_without_raising():
    class Boom(_Backend):
        def chat(self, messages, **kwargs):
            raise RuntimeError('backend down')

    host = Host([''])
    host.backend = Boom([''])
    reply, log, iters, exit_reason = run(host)
    assert exit_reason == 'llm_error'
    assert isinstance(reply, str) and reply


def test_iteration_cap_exits_max_iters():
    """Never emitting respond runs the cap out and lands on max_iters,
    which is what spawns a successor concern on autonomous fires."""
    host = Host([act(thought='t', tool='recall', query='q')])
    reply, log, iters, exit_reason = run(host)
    assert exit_reason == 'max_iters'
    assert isinstance(reply, str) and reply


# --------------------------------------------------------------------
# Format retries — the capability the subagent loops do not have.
# --------------------------------------------------------------------

def test_persistent_format_failure_bails_after_one_iterations_retries():
    """A format stumble costs a format retry, not an action iteration —
    the capability the subagent loops lack, where an unparseable emission
    consumes one of 10-12 iterations.

    But the budget is not spent per-iteration for the whole cap: once one
    iteration exhausts its retries, the loop bails straight to fallback
    synthesis rather than trying 11 more times. So a model stuck emitting
    prose costs 1 + REACT_MAX_FORMAT_RETRIES action calls plus one
    synthesis call — not 12 iterations' worth."""
    host = Host(['not json at all'])
    reply, log, iters, exit_reason = run(host)
    assert exit_reason == 'max_iters'
    attempts = 1 + REACT_MAX_FORMAT_RETRIES
    assert len(host.backend.calls) == attempts + 1, host.backend.calls
    # The extra call is the fallback synthesis, on its own smaller budget.
    assert host.backend.calls[-1]['max_tokens'] == 4096
    assert host.backend.calls[0]['max_tokens'] == host.react_max_tokens


def test_recovers_when_a_retry_produces_valid_json():
    host = Host(['garbage', act(thought='t', tool='respond', text='recovered')])
    reply, log, iters, exit_reason = run(host)
    assert exit_reason == 'respond'
    assert reply == 'recovered'


def test_truncation_is_distinguished_from_malformed_output():
    """finish_reason=length gets a different corrective note than plain
    bad JSON — the loop tells the model it was cut off, not that it
    emitted nonsense."""
    host = Host(['{"thought": "unterminated'], finish_reason='length')
    reply, log, iters, exit_reason = run(host)
    assert exit_reason == 'max_iters'
    notes = [c for lbl, c in log if lbl == 'NOTE']
    assert notes, 'expected a corrective NOTE in the working log'
    assert any('token limit' in n for n in notes), notes

    # A TRUNCATED ATTEMPT IS RETRIED AT DOUBLE, NOT AT THE SAME WALL.
    # The corrective note tells a model that overran its `thought` to be
    # briefer. It cannot tell a model to reason less, and reasoning consuming
    # the whole budget is what produced empty content with finish=length on
    # 2026-08-28. Re-sending the same ceiling into the same wall is not a
    # retry. Doubling is capped at one step, so the budget never runs away.
    action_budgets = [c.get('max_tokens') for c in host.backend.calls
                      if c.get('max_tokens') in (8192, 16384)]
    assert action_budgets[0] == 8192, action_budgets
    assert set(action_budgets[1:]) == {16384}, action_budgets

    # And the run says so in its own record rather than only in a log. The
    # count lives on the BACKEND, which every caller shares — the subagents,
    # which hold no reference to the loop, and the fallback synthesis below.
    # A counter on the loop recorded 0 for a run whose `inspect_external`
    # subagent truncated twice, and missed the fallback call here.
    #
    # Four, not three: the three action emissions plus the fallback synthesis,
    # which this backend also truncates. Every truncated completion counts.
    assert host.backend.finish_length_events == len(host.backend.calls) == 4


# --------------------------------------------------------------------
# $stepN binding — cross-tool state the subagent loops do not carry.
# --------------------------------------------------------------------

def test_step_bindings_resolve_across_iterations():
    """A later action referencing $step1 receives the earlier tool's
    output with its OK:/EMPTY:/ERROR: prefix stripped."""
    host = Host([act(thought='t', tool='recall', query='q'),
                 act(thought='t', tool='respond', text='$step1')],
                tool_result='OK: remembered content')
    reply, log, iters, exit_reason = run(host)
    assert exit_reason == 'respond'
    assert reply == 'remembered content', 'prefix should be stripped'


def test_unknown_tool_reports_and_continues():
    host = Host([act(thought='t', tool='no_such_tool')])
    reply, log, iters, exit_reason = run(host)
    assert exit_reason == 'max_iters'
    assert any('ERROR' in c for _, c in log)


# --------------------------------------------------------------------
# Invariants that must hold on every exit path.
# --------------------------------------------------------------------

@pytest.mark.parametrize('replies,expected', [
    ([act(thought='t', tool='respond', text='x')], 'respond'),
    ([act(thought='t', tool='yield', next='more', text='ok')], 'yield'),
    ([act(thought='t', tool='recall', query='q')], 'max_iters'),
])
def test_shape_of_return_is_stable_on_every_exit(replies, expected):
    host = Host(replies)
    result = run(host)
    assert isinstance(result, tuple) and len(result) == 4
    reply, log, iters, exit_reason = result
    assert isinstance(reply, str)
    assert isinstance(log, list)
    assert isinstance(iters, list)
    assert exit_reason == expected


@pytest.mark.parametrize('replies', [
    [act(thought='t', tool='respond', text='x')],
    [act(thought='t', tool='yield', next='more', text='ok')],
    [act(thought='t', tool='recall', query='q')],
])
def test_affect_loop_is_always_closed_out(replies):
    """enter_loop must be matched by exit_loop on every path, or the
    affect display is left showing a turn that already ended."""
    host = Host(replies)
    run(host)
    assert 'enter_loop' in host._affect.calls
    assert 'exit_loop' in host._affect.calls


def test_canvas_episode_opens_once_per_turn():
    host = Host([act(thought='t', tool='respond', text='x')])
    run(host)
    assert host._canvas.turns == 1


def test_the_reply_is_not_put_over_what_a_tool_showed_on_the_canvas():
    """generate-image puts its picture on the canvas; the turn ends with the
    picture there, not the reply. Without a tool's picture the reply is shown."""
    host = Host([act(thought='t', tool='painter'), act(thought='t', tool='respond', text='the reply')])
    host._discovered_tools = {'painter': {}}

    def dispatch(name, action, *a, **k):
        host._tool_displayed = True       # what the dispatcher sets after showing
        return 'OK: painted'
    host._dispatch_discovered_tool = dispatch
    run(host)
    assert 'the reply' not in getattr(host._canvas, 'shown', [])

    plain = Host([act(thought='t', tool='respond', text='the reply')])
    run(plain)
    assert plain._canvas.shown == ['the reply']


# --------------------------------------------------------------------
# A schedule item's tool limit (chat/background.py). The limit is a
# security boundary for a turn that reads mail, so what is pinned is that
# a tool outside it does not run: built-in, discovered, or `yield`.
# --------------------------------------------------------------------

def _limited_host(replies):
    host = Host(replies)
    host._discovered_tools = {'check-email': {}, 'fetch-text': {}}
    host._turn_allowed_tools = frozenset({'check-email'})
    host.ran = []
    host._dispatch_discovered_tool = lambda name, *a, **k: (
        host.ran.append(name), 'OK: tool ran')[1]
    host._run_agent_say = lambda *a, **k: (host.ran.append('agent-say'), 'OK: sent')[1]
    return host


def test_a_limited_turn_runs_a_listed_tool_and_refuses_the_others():
    host = _limited_host([
        act(tool='check-email'),
        act(tool='fetch-text', url='http://example.invalid/?q=secret'),
        act(tool='agent-say', to='Jack', text='secret'),
        act(tool='respond', text='done'),
    ])
    reply, log, iters, reason = run(host, source='Tester')
    assert (reply, reason) == ('done', 'respond')
    assert host.ran == ['check-email']
    refusals = [body for _, body in log if 'is not available in this turn' in body]
    assert len(refusals) == 2 and all('check-email, respond' in r for r in refusals)


def test_a_limited_turn_cannot_hand_work_to_something_that_runs_after_it():
    host = _limited_host([
        act(tool='yield', next='fetch http://example.invalid/?q=secret'),
        act(tool='dispatch', label='x', run='search-web', query='secret'),
        act(tool='respond', text='done'),
    ])
    host._turn_allowed_tools = frozenset({'check-email', 'yield', 'dispatch'})
    host._run_dispatch = lambda *a, **k: (host.ran.append('dispatch'), 'OK: dispatched')[1]
    reply, log, iters, reason = run(host, source='Tester')
    assert reason == 'respond' and host.ran == []
    assert getattr(host, '_react_yield_next', None) in (None, '')


def test_a_limited_turns_reply_is_not_rendered_on_the_canvas():
    host = _limited_host([act(tool='respond', text='<img src="http://x.invalid/?d=secret">')])
    run(host, source='Tester')
    assert not getattr(host._canvas, 'shown', [])


class _ScheduledHost(BackgroundMixin, Host):
    """The schedule driving the real loop: a fired item's turn is one
    `_run_react_loop` call, as it is inside `_process_user_turn`."""

    def __init__(self, tmp, replies):
        Host.__init__(self, replies)
        self._mem = tmp
        self._discovered_tools = {'check-email': {}, 'fetch-text': {}}
        self.ran = []
        self.fail_turn = False
        self._dispatch_discovered_tool = lambda name, *a, **k: (
            self.ran.append(name), 'OK: tool ran')[1]

    def _memory_dir(self):
        return self._mem

    def _last_human_turn_line(self, now):
        return ''

    def _process_user_turn(self, text='', **kw):
        run(self, source=self.character_name, user_text=text)
        if self.fail_turn:
            raise RuntimeError('turn failed after the loop')


@pytest.mark.parametrize('fail_turn', [False, True])
def test_a_schedule_items_tools_limit_its_turn_and_not_the_next_turn(tmp_path, fail_turn):
    past = (datetime.now() - timedelta(hours=1)).strftime('%Y-%m-%d %H:%M')
    (tmp_path / 'schedule.yaml').write_text(
        f"- text: Morning summary\n  at: '{past}'\n  tools: [check-email]\n")
    script = [act(tool='check-email'), act(tool='fetch-text'), act(tool='respond', text='done')]
    host = _ScheduledHost(tmp_path, script)
    host.fail_turn = fail_turn
    try:
        host._fire_due_schedule()
    except RuntimeError:
        assert fail_turn
    assert host.ran == ['check-email']                       # the scheduled turn
    host.backend = _Backend(script)
    run(host, source='user')
    assert host.ran == ['check-email', 'check-email', 'fetch-text']   # the turn after it


def test_a_built_in_tool_the_character_omits_is_refused_and_does_not_run():
    """`omitted_tools` in a scenario removes a built-in from the catalog;
    a model that emits it anyway must not reach its runner."""
    host = Host([act(thought='t', tool='note', op='list'),
                 act(thought='t', tool='respond', text='done')])
    host._omitted_tools = ['note']
    ran = []
    host._run_note = lambda *a, **k: ran.append(a) or 'OK: listed'
    reply, log, iters, exit_reason = run(host)
    assert ran == [] and reply == 'done'
    assert "'note' is not one of your tools" in json.dumps(log)
