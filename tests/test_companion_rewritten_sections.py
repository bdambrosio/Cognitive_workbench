"""What the companion update is shown of the previous companion model."""

import sys
from pathlib import Path
from types import SimpleNamespace

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / 'src'))

from discourse import DiscourseTracker  # noqa: E402

PREVIOUS = """COMPANION MODEL: User

STATE OF MIND:
Tired after the restart.

WHAT MATTERS TO THEM:
Plain speech.

ON THEIR MIND:
- A reply still owed.

HOW TO BE USEFUL RIGHT NOW:
Keep to status answers.

OBSERVED DEFAULTS:
Depth: short first."""


def _update(previous):
    prompts = []
    tracker = DiscourseTracker(
        lambda messages, **kw: (prompts.append(messages[0])
                                or SimpleNamespace(success=True, text='new model')),
        'Jill', 'User')
    result = tracker.update_companion_from_discourse_segment(
        [{'source': 'User', 'text': 'How do AIs think about code?'}], 'User',
        previous_companion_state=previous)
    return prompts[0], result


def test_update_is_not_shown_the_text_it_must_write_afresh():
    """Shown it, the model repeated it: one passing state of mind stood for
    16 turns."""
    prompt, _ = _update(PREVIOUS)

    assert 'Tired after the restart.' not in prompt
    assert 'Keep to status answers.' not in prompt
    for kept in ('Plain speech.', 'A reply still owed.', 'Depth: short first.'):
        assert kept in prompt


def test_first_update_needs_no_previous_model():
    assert _update('')[1] == 'new model'
