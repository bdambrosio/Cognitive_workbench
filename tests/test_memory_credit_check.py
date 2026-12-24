"""The who-said-it check between extracting memories and storing them
(2026-12-23). The model is a stand-in; how well a real one judges is measured
in docs/proposals/2026-12-23-memory-credit-check.md, not here."""
import logging
import sys
from pathlib import Path
from types import SimpleNamespace

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / 'src'))

from chat.reflection import ReflectionMixin  # noqa: E402

MEMORIES = ['User has two dogs.', 'User thinks the plan is unsound.',
            'User rejects the second plan.']


def _run(reflection, check=None, source='User'):
    """Reflect over one exchange. Returns what was stored, and the rows
    written to the memory log."""
    stored, rows, replies = [], [], [reflection, check]

    class _Loop(ReflectionMixin):
        _memories_collection_id = 'Collection_1'
        _companion_state = {}
        character_name = 'Jill'
        _build_dialog = lambda self, source, limit=4: [
            {'source': 'User', 'text': 'Is the plan sound?'}]
        _top_active_agent_concerns = lambda self, n=10: []
        _top_active_user_concerns = lambda self, n=10: []
        _recall = lambda self, q, k=3, threshold=0.5: []
        _load_pending_fire_outcomes = lambda self: []
        _turn_thoughts = lambda self, source: ''
        _near_miss_recurrent = lambda self: []
        _write_memory_event = lambda self, event: rows.append(event)

        def _llm_generate(self, *a, **k):
            reply = replies.pop(0)
            return SimpleNamespace(success=reply is not None, text=reply)

        def _remember(self, text, entity=None, category=None, polarity=None):
            stored.append((text, category, polarity))
            return True

    _Loop()._reflect_and_remember(source, entity='User' if ':' in source else source)
    return stored, rows


def _reflection():
    return {'frame': 'none', 'memories': [
        {'text': t, 'category': 'preference', 'polarity': 'negative'}
        for t in MEMORIES]}


def test_a_wrong_credit_is_corrected_or_left_out_and_the_first_wording_is_logged():
    stored, rows = _run(_reflection(), {'checks': [
        {'n': 1, 'basis': 'two dogs', 'verdict': 'keep', 'text': ''},
        {'n': 2, 'basis': 'Is the plan sound?', 'verdict': 'rewrite',
         'text': 'Jill thinks the plan is unsound.'},
        {'n': 3, 'basis': 'nothing', 'verdict': 'drop', 'text': ''}]})
    assert stored == [('User has two dogs.', 'preference', 'negative'),
                      ('Jill thinks the plan is unsound.', 'preference', 'negative')]
    assert [(r['event'], r['verdict'], r['text'], r['new_text']) for r in rows] == [
        ('credit_check', 'rewrite', MEMORIES[1], 'Jill thinks the plan is unsound.'),
        ('credit_check', 'drop', MEMORIES[2], '')]


def test_only_the_humans_own_turns_are_checked():
    drop_all = {'checks': [{'n': n, 'verdict': 'drop'} for n in (1, 2, 3)]}
    for source in ('Claude', 'sensor:mail-watcher'):
        stored, rows = _run(_reflection(), drop_all, source)
        assert [t for t, _c, _p in stored] == MEMORIES and rows == []


def test_memories_are_stored_as_written_when_the_check_gives_no_usable_verdict(caplog):
    for check in (None, 'not json', {'checks': None}, {'checks': [
            {'n': 1, 'verdict': 'keep'}, {'n': 2, 'verdict': 'rewrite', 'text': ''},
            {'n': 3, 'verdict': 'perhaps'}]}):
        caplog.clear()
        with caplog.at_level(logging.WARNING, logger='chat_loop'):
            stored, rows = _run(_reflection(), check)
        assert [t for t, _c, _p in stored] == MEMORIES and rows == []
        assert 'no usable verdict' in caplog.text


def test_an_unreadable_reply_is_logged(caplog):
    """The reply of 2026-12-23: EXPECT as a loose string beside `context`."""
    reply = ('{"frame": "none", "memories": [{"text": "User has two dogs."}], '
             '"user_concerns": [{"text": "dogs", "context": "Two of them.", '
             '"EXPECT: still two."}]}')
    with caplog.at_level(logging.WARNING, logger='chat_loop'):
        stored, _rows = _run(reply)
    assert stored == []
    assert 'User has two dogs.' in caplog.text
