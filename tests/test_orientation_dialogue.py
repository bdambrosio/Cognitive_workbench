"""What recent dialogue the orientation model is shown before a turn."""

import logging
import sys
from pathlib import Path
from types import SimpleNamespace

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / 'src'))

from chat.chat_loop import ChatLoop  # noqa: E402
from conversation_store import ConversationStore  # noqa: E402


class ListStore(ConversationStore):
    """The real store with its Notes replaced by a list."""

    def __init__(self):
        super().__init__(None, 'Jill', logging.getLogger(__name__))
        self.turns = []

    def _append_turn(self, turn):
        self.turns.append(turn)
        return True

    def _get_all_entity_turns(self, entity):
        return [t for t in self.turns if t['entity'] == entity]


def _loop_and_prompts():
    prompts = []
    her = object.__new__(ChatLoop)
    her.__dict__.update(
        character_name='Jill', orientation_enabled=True, store=ListStore(),
        persona='', self_model='', _reasoning_effort=None, _companion_state={},
        _iter_active_agent_concerns=lambda: [],
        _user_concerns_for_evaluator=lambda: [],
        _make_llm_callable=lambda *a, **k: lambda messages, **kw: (
            prompts.append(messages[-1])
            or SimpleNamespace(success=True, text={'posture': 'p'})))
    return her, prompts


def test_orientation_model_is_shown_the_last_exchange_whole_and_nothing_older():
    """It was shown the oldest 1,200 characters of five messages, so it took
    an answer to Jill's question for a remark from nowhere."""
    her, prompts = _loop_and_prompts()
    padding = 'More about wrapping. ' * 100
    her.store.record_outgoing('User', 'An older reply. ' + padding)
    her.store.record_incoming('User', 'We have huge boxes of paper. ' + padding)
    her.store.record_outgoing('User', padding + 'Which boxes keep refilling?')
    her.store.record_incoming('User', 'The plastic tub in the closet.')

    assert her._orientation_summary('User', 'The plastic tub in the closet.')

    assert 'We have huge boxes of paper.' in prompts[0]
    assert 'Which boxes keep refilling?' in prompts[0]
    assert 'An older reply.' not in prompts[0]
    assert prompts[0].count('The plastic tub in the closet.') == 1


def test_orientation_model_is_not_told_that_a_turn_jill_started_is_chat_only():
    """It was told there was no autonomous activity on every turn, and advised
    her not to run checks that Bruce had scheduled."""
    her, prompts = _loop_and_prompts()

    assert her._orientation_summary('Jill', 'A scheduled item has come due.')
    assert her._orientation_summary('User', 'Good morning.')

    assert 'no autonomous activity' not in prompts[0]
    assert 'It can act and call tools on this turn.' in prompts[0]
    assert 'It can act and call tools on this turn.' not in prompts[1]


def test_a_character_in_a_world_is_oriented_by_the_world_and_its_body_carries_over(tmp_path, monkeypatch):
    """After a rehearsed ball the orientation model, told nothing of the world,
    said there had been no ball; and it knew no body but system status."""
    import json
    from datetime import datetime
    (tmp_path / 'people.json').write_text(json.dumps({'Ron': 'the great hall'}))
    (tmp_path / 'record.jsonl').write_text(json.dumps(
        {'id': 1, 'time': datetime.now().isoformat(timespec='seconds'), 'by': '', 'place': '', 'who': ['Ron'], 'what': 'The ball began.'}))
    (tmp_path / 'seen').mkdir()
    (tmp_path / 'seen' / 'Ron.json').write_text(json.dumps({'told': 1, 'closed': 1}))
    monkeypatch.setenv('CW_PLACES', str(tmp_path))
    prompts = []

    def ron(saved):
        r, _ = _loop_and_prompts()
        r.__dict__.update(
            character_name='Ron', _lived_sensors={'sensor:surroundings': 'recall'}, _load_reasoning_records=lambda: saved,
            _make_llm_callable=lambda *a, **k: lambda messages, **kw: (prompts.append(messages[0]) or SimpleNamespace(
                success=True, text={'body': 'Your feet ache; you last ate at 18:10.'})))
        return r
    first = ron([])
    said = first._orientation_summary('User', 'How was the ball?')
    first._orientation_summary('sensor:surroundings', 'The band played on.')
    after_restart = ron([{'ts': '2026-12-27T20:00:00+00:00', 'orientation': said}])
    after_restart._orientation_summary('User', 'Hello.')

    assert all('The ball began.' in p for p in prompts)
    assert 'you last ate at 18:10' not in prompts[0]
    assert 'you last ate at 18:10' in prompts[1] and 'you last ate at 18:10' in prompts[2]


def test_what_a_character_ate_is_not_lost_in_company_and_a_broken_answer_is_asked_for_again(tmp_path, monkeypatch):
    """Six minutes after he ate, a rehearsed Potter was told he had eaten
    nothing: forty newer entries had followed. One broken answer left a turn
    with no orientation."""
    import json
    from datetime import datetime
    (tmp_path / 'people.json').write_text(json.dumps({'Ron': 'the great hall', 'Pansy': 'the great hall'}))
    now = datetime.now().isoformat(timespec='seconds')
    did = [('Ron', 'Ron ate two pies.'), ('Ron', 'Ron: "Lovely pies."')] + [('Pansy', f'Pansy laughed, {i}.') for i in range(60)]
    (tmp_path / 'record.jsonl').write_text(''.join(json.dumps(
        {'id': i, 'time': now, 'by': by, 'place': 'the great hall', 'who': ['Ron', 'Pansy'], 'what': what}) + '\n'
        for i, (by, what) in enumerate(did, 1)))
    (tmp_path / 'seen').mkdir()
    (tmp_path / 'seen' / 'Ron.json').write_text(json.dumps({'told': len(did), 'closed': 0}))
    monkeypatch.setenv('CW_PLACES', str(tmp_path))
    prompts, answers = [], ['no json here', {'body': 'You are fed.'}]
    ron, _ = _loop_and_prompts()
    ron.__dict__.update(
        character_name='Ron', _lived_sensors={'sensor:surroundings': 'recall'}, _load_reasoning_records=lambda: [],
        _make_llm_callable=lambda *a, **k: lambda messages, **kw: (
            prompts.append(messages[0]) or SimpleNamespace(success=True, text=answers.pop(0))))

    said = ron._orientation_summary('sensor:surroundings', 'Pansy laughed again.')

    assert 'You are fed.' in said
    assert 'Ron ate two pies.' in prompts[0]
