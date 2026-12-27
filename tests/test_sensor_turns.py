"""A sensor turn is neither a user turn nor an autonomous fire.

Every gate in _process_user_turn used to key on `autonomous` alone, so a
sensor push ran the full user-turn machinery. Live evidence in Jill's store
before this split: 21 memories, 2 user_concerns and 2 discourse segments
filed under entity `sensor:factorio-telemetry`, among them standing
instructions the user had actually given — and 99 of 99 sensor turns
published a reply, because "stay silent" was not representable.
"""

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / 'src'))

from chat.chat_loop import HUMAN_COUNTERPART, is_sensor_source


def test_sensor_sources_are_recognized_structurally():
    assert is_sensor_source('sensor:rss-watcher')
    assert is_sensor_source('sensor:factorio-telemetry')
    # Humans and peers are not sensors, however they are named.
    assert not is_sensor_source('User')
    assert not is_sensor_source('User@telegram:Bruce')
    assert not is_sensor_source('Voice')
    assert not is_sensor_source('Sentinel')
    assert not is_sensor_source('')
    assert not is_sensor_source(None)


def test_reflection_reads_the_sensor_dialog_but_files_under_the_human():
    """The two uses of `source` come apart: which exchange to reflect over
    vs. who the result is about. A sensor pushed the text; the user is who
    the memory concerns."""
    from chat.reflection import ReflectionMixin

    seen = {}

    class _Loop(ReflectionMixin):
        _memories_collection_id = 'Collection_1'
        _companion_state = {'User': 'companion text for Bruce',
                            'sensor:rss-watcher': 'SHOULD NOT BE READ'}
        character_name = 'Jill'

        def _build_dialog(self, source, limit=4):
            seen['dialog_source'] = source
            return [{'source': source, 'text': 'a feed item appeared'}]

        def _top_active_agent_concerns(self, n=10):
            return []

        def _top_active_user_concerns(self, n=10):
            return []

        def _recall(self, q, k=3, threshold=0.5):
            return []

        def _load_pending_fire_outcomes(self):
            return []

        def _reflect_llm(self, *a, **k):
            raise AssertionError('not reached in this test')

        # Stop after prompt construction: the LLM call is what we don't
        # need, and its absence raises inside the try/except that returns
        # three empty lists.
        def _make_llm_callable(self, *a, **k):
            raise RuntimeError('stop here')

    loop = _Loop()
    captured = {}
    orig = _Loop._REFLECT_SYS

    class _Fmt(str):
        def format(self, **kw):
            captured.update(kw)
            return orig.format(**kw)

    _Loop._REFLECT_SYS = _Fmt(orig)
    try:
        loop._reflect_and_remember('sensor:rss-watcher',
                                   entity=HUMAN_COUNTERPART)
    except Exception:
        pass
    finally:
        _Loop._REFLECT_SYS = orig

    assert seen['dialog_source'] == 'sensor:rss-watcher', \
        "must reflect over the sensor's own report"
    assert captured.get('entity') == 'User', \
        "but attribute the result to the human counterpart"


def test_entity_defaults_to_source_for_human_channels():
    """The split must not change any existing channel: omit `entity` and
    the two are the same value, as before."""
    from chat.reflection import ReflectionMixin

    seen = {}

    class _Loop(ReflectionMixin):
        _memories_collection_id = None       # returns early, cheaply
        character_name = 'Jill'

        def _build_dialog(self, source, limit=4):
            seen['dialog_source'] = source
            return []

    assert _Loop()._reflect_and_remember('User') == ([], [], [])


def _reflecting_loop(written):
    """A loop that runs the real post-turn job and the real reflection, with
    a reflection model that returns one memory and one user concern.
    `written` collects what reaches the store or the memory event log."""
    from types import SimpleNamespace
    from chat.chat_loop import ChatLoop
    from chat.reflection import ReflectionMixin

    class _Loop(ReflectionMixin):
        _memories_collection_id = 'Collection_1'
        _companion_state = {}
        character_name = 'Jill'
        attribution_enabled = False
        _post_turn_work = ChatLoop._post_turn_work

        def _update_discourse_async(self, source):
            pass

        def _update_thread_centroids(self):
            pass

        def _persist_to_disk(self):
            pass

        def _build_dialog(self, source, limit=4):
            return [{'source': source, 'text': '1 new message arrived'}]

        def _top_active_agent_concerns(self, n=10):
            return []

        def _top_active_user_concerns(self, n=10):
            return []

        def _recall(self, q, k=3, threshold=0.5):
            return []

        def _load_pending_fire_outcomes(self):
            return []

        def _turn_thoughts(self, source):
            return ''

        def _near_miss_recurrent(self):
            return []

        def _llm_generate(self, *a, **k):
            return SimpleNamespace(success=True, text={
                'frame': 'none',
                'memories': [{'text': 'An email from a shop arrived.',
                              'category': 'fact', 'polarity': 'positive'}],
                'user_concerns': [{'text': 'the shop order',
                                   'context': 'Bruce is waiting on it.'}],
                'user_concerns_updated': [], 'user_concerns_closed': [],
                'agent_concerns': []})

        def _remember(self, text, **kw):
            written.append(('memory', text))
            return True

        def _add_user_concern(self, text, **kw):
            written.append(('user_concern', text))
            return True

        def _write_memory_event(self, event):
            written.append((event['event'], event['text']))

    return _Loop()


def test_silent_sensor_turn_writes_no_memory_but_keeps_its_concerns():
    """Said nothing about a sensor report: what reflection extracted is
    recorded as withheld, not stored as a memory. The concern stages are
    not part of this rule."""
    written = []
    _reflecting_loop(written)._post_turn_work(
        'sensor:mail-watcher', False, None, True, True)
    assert written == [
        ('withheld_silent_sensor_turn', 'An email from a shop arrived.'),
        ('user_concern', 'the shop order')]


def test_sensor_turn_she_spoke_on_still_writes_its_memory():
    written = []
    _reflecting_loop(written)._post_turn_work(
        'sensor:mail-watcher', False, None, True, False)
    assert ('memory', 'An email from a shop arrived.') in written


def test_silent_turn_from_a_peer_still_writes_its_memory():
    """The rule is for sensor reports. A peer's turn she does not answer
    is an exchange with someone, and is reflected on as before."""
    written = []
    _reflecting_loop(written)._post_turn_work('Jack', False, None, False, True)
    assert ('memory', 'An email from a shop arrived.') in written


def test_what_is_lived_through_is_kept_by_its_own_step_and_not_as_facts_about_a_user():
    """chat.lived_sensors: nothing said aloud, and the memory is still kept;
    the chat reflection's user concern is not written. A lived sensor listed
    as 'recall' keeps nothing: the whole is kept once it is over."""
    from types import SimpleNamespace
    written = []
    loop = _reflecting_loop(written)
    loop._lived_sensors = {'sensor:afterwards': 'recall_and_save', 'sensor:surroundings': 'recall'}
    loop.config = {'character': 'A grown man.'}
    loop._llm_generate = lambda *a, **k: SimpleNamespace(
        success=True, text='{"memories": ["I gave her the book."]}')
    loop._post_turn_work('sensor:surroundings', False, None, True, True)
    assert written == []
    loop._post_turn_work('sensor:afterwards', False, None, True, True)
    assert written == [('memory', 'I gave her the book.')]
