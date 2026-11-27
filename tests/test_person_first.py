"""A person's message is taken before other queued work, and a concern fire
or a dispatch-result turn stops between steps while one is waiting (agreed
with Jill, 2026-11-27). Turns whose input would be lost by stopping do not."""
import queue
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from chat.background import BackgroundMixin, HUMAN_SOURCES  # noqa: E402
from chat.inbox import PersonFirstInbox  # noqa: E402
from chat.chat_loop import ChatLoop  # noqa: E402
from chat.react import ReactMixin  # noqa: E402

TICK = {'kind': 'tick'}
WAKE = {'kind': 'background'}
SENSOR = {'kind': 'user', 'source': 'sensor:mail-watcher', 'text': 'report'}
PEER = {'kind': 'user', 'source': 'Jack', 'text': 'hello'}
BRUCE = {'kind': 'user', 'source': 'User', 'text': 'are you there?'}
VOICE = {'kind': 'user', 'source': 'Voice', 'text': 'jill?'}


def _drain(inbox):
    out = []
    while not inbox.empty():
        out.append(inbox.get(timeout=0.1))
    return out


def test_a_persons_message_is_taken_before_everything_queued_ahead_of_it():
    inbox = PersonFirstInbox(HUMAN_SOURCES)
    for m in (TICK, SENSOR, WAKE, PEER, BRUCE, VOICE):
        inbox.put(m)
    assert _drain(inbox) == [BRUCE, VOICE, TICK, SENSOR, WAKE, PEER]


def test_an_empty_inbox_times_out_as_a_queue_does():
    with pytest.raises(queue.Empty):
        PersonFirstInbox(HUMAN_SOURCES).get(timeout=0.01)


class _Loop(ReactMixin):
    character_name = 'Tester'

    def __init__(self, current_turn, queued):
        self._current_turn = current_turn
        self._inbox = PersonFirstInbox(HUMAN_SOURCES)
        for m in queued:
            self._inbox.put(m)


@pytest.mark.parametrize('cuttable, queued, stops', [
    (True, [BRUCE], True),
    (True, [SENSOR, TICK], False),  # nobody is waiting
    (False, [BRUCE], False),        # the turn is not one that stops
])
def test_only_a_cuttable_turn_stops_for_a_waiting_person(cuttable, queued, stops):
    loop = _Loop({'kind': 'autonomous', 'cuttable': cuttable}, queued)
    assert loop._person_is_waiting() is stops


@pytest.mark.parametrize('what, autonomous, concern_id, counterpart, cuttable', [
    ('a concern fire', True, 'Note_7', None, True),
    ('a turn woken by finished dispatches', True, None, 'User', True),
    ('a scheduled item or a reminder', True, None, None, False),
    ("a person's turn or a sensor report", False, None, None, False),
])
def test_which_turns_stop_for_a_waiting_person(what, autonomous, concern_id,
                                               counterpart, cuttable):
    assert ChatLoop._turn_is_cuttable(autonomous, concern_id, counterpart) is cuttable


class _Bg(BackgroundMixin):
    character_name = 'Tester'

    def __init__(self, tmp):
        self._mem = tmp
        self._inbox = PersonFirstInbox(HUMAN_SOURCES)
        self._init_background()

    def _memory_dir(self):
        return self._mem


def test_results_given_to_a_turn_that_stopped_are_delivered_again_once(tmp_path):
    host = _Bg(tmp_path)
    given = [{'id': 'a1', 'label': 'first', 'result': 'OK: x'}]
    host._bg_done = [{'id': 'b2', 'label': 'later', 'result': 'OK: y'}]
    host._return_background_results(given)
    assert host._inbox.get(timeout=0.1) == WAKE
    assert [r['label'] for r in host._take_background_results()] == ['first', 'later']
    assert host._take_background_results() == []
