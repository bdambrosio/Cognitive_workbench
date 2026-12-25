"""A concern whose work is done is put to the agent to close."""

import pytest

from test_concern_dynamics import loop, make_concern  # noqa: F401


@pytest.fixture
def tick(loop):  # noqa: F811
    """Run one tick with the check answering 'finished'. Returns the turns
    that were started and the prompts the check was given."""
    turns, prompts = [], []

    class Backend:
        def chat(self, messages, **kwargs):
            prompts.append(messages[0]['content'])
            return '{"verdict": "finished", "reason": "the diff was read"}'

    loop.backend = Backend()
    loop._autonomy_enabled = True
    loop._sweep_stale_agent_concerns = lambda: None
    loop._fire_due_reminder = loop._fire_due_schedule = lambda: False
    loop._grow_agent_concerns_per_tick = lambda: None
    loop._capture_disposition_state = lambda *a: None
    loop._log_disposition_state = lambda *a: None
    loop._world_position_line = lambda: ''
    loop._load_reasoning_records = lambda: []
    loop._process_user_turn = lambda **kw: turns.append(kw)

    def run(nid):
        loop._check_and_fire_agent_concerns = lambda: [
            (nid, 'Read the diff.', 'Read it and flag problems.')]
        loop._handle_tick()
        return turns, prompts
    return run


def test_finished_concern_is_put_to_the_agent_and_not_closed_by_the_check(loop, tick):  # noqa: F811
    nid = make_concern(loop)

    turns, _ = tick(nid)

    assert len(turns) == 1
    assert 'retire the concern' in turns[0]['text']
    assert 'Read it and flag problems.' in turns[0]['text']
    props = loop.resource_manager.get_resource(nid)['properties']
    assert props['status'] == 'active'


def test_closure_is_told_to_the_user_when_the_concern_is_with_someone_else(loop, tick):  # noqa: F811
    turns, _ = tick(make_concern(loop, extra={'entity': 'Claude'}))

    assert turns[0]['counterpart'] == 'User'


@pytest.mark.parametrize('kind', ['seed', 'system_spawned'])
def test_agent_is_not_asked_to_close_a_concern_it_may_not_retire(loop, tick, kind):  # noqa: F811
    turns, prompts = tick(make_concern(loop, extra={kind: True}))

    assert 'finished' not in prompts[0]
    assert all('retire the concern' not in t['text'] for t in turns)
