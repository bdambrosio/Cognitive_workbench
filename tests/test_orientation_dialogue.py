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
