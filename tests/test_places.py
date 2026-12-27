"""The shared world (src/places): who is told what, when, and that the record stays sound."""
import json
import sys
import threading
from datetime import datetime, timedelta
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / 'src'))

from places import places
from places.places import NothingHappened, Places

T0 = datetime(2027, 1, 2, 15, 0)


class Model:
    """Answers with the given replies in turn."""
    def __init__(self, *replies):
        self.replies, self.asked = list(replies), []

    def chat(self, messages, **_):
        self.asked.append(messages[0]['content'])
        r = self.replies.pop(0)
        return r if isinstance(r, str) else json.dumps(r)


@pytest.fixture
def world(tmp_path):
    (tmp_path / 'people.json').write_text(json.dumps(
        {'Draconia': 'Hogsworth, the library', 'Potter': 'Hogsworth, the library',
         'Bruce': "Bruce's house"}))
    (tmp_path / 'hidden.md').write_text('Box three holds a brass key.')
    return Places(tmp_path)


def did(what, *who, at='Hogsworth, the library', said=False):
    return {'happened': [{'said': said, 'what': what, 'who': list(who)}], 'at': at}


def test_only_those_who_took_it_in_are_told(world):
    world.act(Model({'happened': [
        {'said': False, 'what': 'Potter opened the window.', 'who': ['Potter', 'Draconia']},
        {'said': False, 'what': 'Potter pocketed a letter.', 'who': ['Potter']}],
        'at': 'Hogsworth, the library'}), 'Potter', do='open the window, pocket the letter unseen', now=T0)
    assert world.news('Draconia', T0) == 'Potter opened the window.'
    assert world.news('Bruce', T0) == ''
    later = T0 + timedelta(minutes=20)
    assert 'letter' in world.over('Potter', later)
    assert 'letter' not in world.over('Draconia', later)


def test_words_are_entered_as_spoken_whatever_the_model_writes(world):
    words = 'It\'s "his", not yours — obviously.'
    told = world.act(Model(did('She says it is not his.', 'Potter', said=True)), 'Draconia', say=words, now=T0)
    assert f'Draconia: "{words}"' in told
    assert world.news('Potter', T0) == f'Draconia: "{words}"'


def test_what_is_told_once_is_not_told_again_after_a_restart(world):
    world.act(Model(did('Potter coughed.', 'Potter', 'Draconia')), 'Potter', do='cough', now=T0)
    assert world.news('Draconia', T0)
    again = Places(world.dir)
    assert again.news('Draconia', T0) == ''
    later = T0 + timedelta(minutes=16)
    assert again.over('Draconia', later)
    assert Places(world.dir).over('Draconia', later) == ''


def test_it_is_not_over_while_things_still_happen(world):
    world.act(Model(did('Potter coughed.', 'Potter')), 'Potter', do='cough', now=T0)
    world.act(Model(did('Potter sat.', 'Potter')), 'Potter', do='sit', now=T0 + timedelta(minutes=10))
    assert world.over('Potter', T0 + timedelta(minutes=16)) == ''
    assert 'coughed' in world.over('Potter', T0 + timedelta(minutes=26))


def test_an_unusable_answer_changes_nothing(world):
    stranger = did('Pansy came in.', 'Pansy')
    with pytest.raises(NothingHappened):
        world.act(Model('no idea', stranger), 'Potter', do='wait', now=T0)
    assert world.record() == []
    # Words that were said must have been heard or not heard, not lost.
    with pytest.raises(NothingHappened):
        world.act(Model(did('x', 'Potter'), did('x', 'Potter')), 'Potter', say='Hello', now=T0)
    assert world.record() == []


def test_people_acting_at_once_keep_one_record(world):
    def go(name):
        world.act(Model(did(f'{name} stood.', name)), name, do='stand', now=T0)
    threads = [threading.Thread(target=go, args=(n,)) for n in ('Draconia', 'Potter', 'Bruce') * 5]
    [t.start() for t in threads]
    [t.join() for t in threads]
    record = world.record()
    assert [ln['id'] for ln in record if ln['what']] and len({ln['id'] for ln in record}) == len(record)
    assert sum(1 for ln in record if ln['what']) == 15


def test_beyond_the_hourly_limit_news_waits_and_then_comes_together(world, monkeypatch):
    monkeypatch.setattr(places, 'TURNS_PER_HOUR', 2)
    for i in range(4):
        world.act(Model(did(f'Potter knocked {i}.', 'Potter', 'Draconia')), 'Potter', do='knock', now=T0)
        got = world.news('Draconia', T0 + timedelta(minutes=i))
        assert bool(got) == (i < 2)
    assert world.news('Draconia', T0 + timedelta(minutes=62)) == 'Potter knocked 2.\nPotter knocked 3.'


def test_a_set_event_happens_once_to_those_at_the_place(world):
    (world.dir / 'due.json').write_text(json.dumps(
        [{'at': '2027-01-05T17:00', 'in': 'Hogsworth', 'what': 'The music began.'}]))
    ball = datetime(2027, 1, 5, 17, 0)
    assert world.news('Potter', ball - timedelta(minutes=1)) == ''
    assert world.news('Potter', ball) == 'The music began.'
    assert world.news('Potter', ball + timedelta(minutes=1)) == ''
    assert world.news('Bruce', ball + timedelta(minutes=1)) == ''


def test_going_somewhere_changes_who_is_with_whom(world):
    assert 'Here with you: Draconia' in world.here('Potter')
    world.act(Model(did('Potter left.', 'Potter', 'Draconia', at='London, his front room')),
              'Potter', do='go home', now=T0)
    assert 'None of the people' in world.here('Draconia')
    assert 'London, his front room' in world.here('Potter')


def test_a_shared_silence_gives_each_one_more_turn_and_a_lone_one_none(world):
    world.act(Model(did('Potter sat down.', 'Potter', 'Draconia')), 'Potter', do='sit', now=T0)
    assert world.news('Draconia', T0)
    def told(name, seconds):
        return world.news(name, T0 + timedelta(seconds=seconds))
    assert told('Draconia', 30) == told('Potter', 30) == ''
    # Draconia has done nothing yet, so she is asked first.
    assert told('Potter', 70) == '' and 'Potter sat down.' in told('Draconia', 70)
    assert told('Potter', 130) and not told('Draconia', 130)
    assert not told('Potter', 600) and not told('Draconia', 600)
    world.act(Model(did('Potter went.', 'Potter', at='London')), 'Potter', do='go', now=T0)
    assert not told('Potter', 600)


def test_a_person_sees_what_they_do_even_if_the_model_forgets_them(world):
    told = world.act(Model(did('Potter sat down.', 'Draconia')), 'Potter', do='sit', now=T0)
    assert 'Potter sat down.' in told
