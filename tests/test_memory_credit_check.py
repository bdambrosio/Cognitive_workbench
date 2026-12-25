"""The who-said-it check between extracting memories and storing them
(2026-12-23). The model is a stand-in; how well a real one judges is measured
in docs/proposals/2026-12-23-memory-credit-check.md, not here."""
import json
import logging
import sys
import tempfile
from pathlib import Path
from types import SimpleNamespace

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / 'src'))

from chat.reflection import ReflectionMixin  # noqa: E402

MEMORIES = ['User has two dogs.', 'User thinks the plan is unsound.',
            'User rejects the second plan.']


def _run(reflection, check=None, source='User', prompts=None):
    """Reflect over one exchange. Returns what was stored, and the rows the
    check logged (outside the memory folder, which the recall worker reads)."""
    stored, replies = [], [reflection, check]
    home = Path(tempfile.mkdtemp())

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
        _memory_dir = lambda self: home / 'memory'

        def _llm_generate(self, messages, **k):
            if prompts is not None:
                prompts.append(messages[0]['content'])
            reply = replies.pop(0)
            return SimpleNamespace(success=reply is not None, text=reply)

        def _remember(self, text, entity=None, category=None, polarity=None):
            stored.append((text, category, polarity))
            return True

    _Loop()._reflect_and_remember(source, entity='User' if ':' in source else source)
    log = home / 'credit_checks.jsonl'
    return stored, [json.loads(l) for l in log.read_text().splitlines()
                    ] if log.exists() else []


def _reflection():
    return {'frame': 'none', 'memories': [
        {'text': t, 'category': 'preference', 'polarity': 'negative'}
        for t in MEMORIES]}


def test_a_wrong_credit_is_corrected_or_left_out_and_the_first_wording_is_logged():
    """The corrected memory is Jill's view, so it must not keep the marks of a
    preference that was rejected: a negative memory is shown as [avoid]."""
    stored, rows = _run(_reflection(), {'checks': [
        {'n': 1, 'basis': 'two dogs', 'verdict': 'keep'},
        {'n': 2, 'basis': 'Is the plan sound?', 'verdict': 'rewrite',
         'text': 'Jill recommends the first plan.',
         'category': 'fact', 'polarity': 'positive'},
        {'n': 3, 'basis': 'nothing', 'verdict': 'drop'}]})
    assert stored == [('User has two dogs.', 'preference', 'negative'),
                      ('Jill recommends the first plan.', 'fact', 'positive')]
    assert [(r['verdict'], r['before'][0], r['after']) for r in rows] == [
        ('rewrite', MEMORIES[1], ['Jill recommends the first plan.', 'fact', 'positive']),
        ('drop', MEMORIES[2], None)]


def test_a_rewrite_never_adds_the_negative_mark():
    memory = {'text': 'User thinks the plan is broken.', 'category': 'fact',
              'polarity': 'positive'}
    stored, _rows = _run({'frame': 'none', 'memories': [memory]}, {'checks': [
        {'n': 1, 'verdict': 'rewrite', 'text': 'Jill thinks the plan is broken.',
         'category': 'fact', 'polarity': 'negative'}]})
    assert stored == [('Jill thinks the plan is broken.', 'fact', 'positive')]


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


def test_an_unreadable_reply_is_asked_for_once_more():
    stored, _rows = _run('{"frame": "none", "memories": [', _reflection(), 'Claude')
    assert [t for t, _c, _p in stored] == MEMORIES


def test_only_the_humans_own_turns_ask_for_stated_feelings():
    """On other turns the who-said-it check does not run, and the feelings
    would be another agent's (docs/proposals/2026-12-25-keep-the-meaning.md)."""
    for source, asked in (('User', True), ('Claude', False),
                          ('sensor:mail-watcher', False)):
        prompts = []
        _run(_reflection(), {'checks': []}, source, prompts)
        assert ('What something means to User' in prompts[0]) == asked
        assert 'What something means to Claude' not in prompts[0]
