"""The shared world (src/places): who is told what, when, and that the record stays sound."""
import json
import sys
import threading
import time
from datetime import datetime, timedelta
from pathlib import Path

import pytest
import requests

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


def befell(*who, moved=()):
    return {'who': list(who),
            'moved': [{'name': n, 'place': p, 'at': 'the hall', 'near': list(near)} for n, p, near in moved]}


@pytest.fixture
def world(tmp_path):
    (tmp_path / 'people.json').write_text(json.dumps(
        {'Draconia': 'Hogsworth, the library', 'Potter': 'Hogsworth, the library',
         'Bruce': "Bruce's house"}))
    (tmp_path / 'hidden.md').write_text('Box three holds a brass key.')
    return Places(tmp_path)


def did(what, *who, at='Hogsworth, the library', near=(), heard_by=(), after=1):
    place, _, spot = at.partition(', ')
    return {'happened': [{'what': what, 'who': list(who)}] if what else [],
            'words': {'heard_by': list(heard_by), 'after': after},
            'place': place, 'at': spot or 'the hall', 'near': list(near)}


def test_only_those_who_took_it_in_are_told(world):
    world.act(Model({'happened': [
        {'what': 'Potter opened the window.', 'who': ['Potter', 'Draconia']},
        {'what': 'Potter pocketed a letter.', 'who': ['Potter']}],
        'place': 'Hogsworth', 'at': 'the library', 'near': ['Draconia']}), 'Potter', do='open the window, pocket the letter unseen', now=T0)
    assert world.news('Draconia', T0) == 'Potter opened the window.'
    assert world.news('Bruce', T0) == ''
    later = T0 + timedelta(minutes=20)
    assert 'letter' in world.over('Potter', later)
    assert 'letter' not in world.over('Draconia', later)


def test_words_are_entered_as_spoken_in_their_turn_and_reach_only_who_heard(world):
    words = 'It\'s "his", not yours — obviously.'
    world.act(Model(did('Draconia shut the door.', 'Draconia', 'Potter', 'Bruce', heard_by=['Potter'], after=0)),
              'Draconia', do='mutter to Potter and shut the door', say=words, now=T0)
    assert world.news('Potter', T0) == f'Draconia: "{words}"\nDraconia shut the door.'
    assert world.news('Bruce', T0) == 'Draconia shut the door.'


def test_what_is_told_once_is_not_told_again_after_a_restart(world):
    world.act(Model(did('Potter coughed.', 'Potter', 'Draconia')), 'Potter', do='cough', now=T0)
    assert world.news('Draconia', T0)
    again = Places(world.dir)
    assert again.news('Draconia', T0) == ''
    later = T0 + timedelta(minutes=16)
    assert again.over('Draconia', later)
    assert Places(world.dir).over('Draconia', later) == ''


def test_who_sees_somebody_leave_remembers_it_where_they_were_themselves(world):
    world.act(Model(did('Draconia went out on the terrace.', 'Draconia', 'Potter', at='Hogsworth, the terrace')),
              'Draconia', do='go out on the terrace', now=T0)
    world.news('Potter', T0)
    later = T0 + timedelta(minutes=20)
    assert world.over('Potter', later) == '[Saturday 2 January, 15:00, Hogsworth, the library]\nDraconia went out on the terrace.'
    assert 'the terrace]' in world.over('Draconia', later)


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
    silent = {k: v for k, v in did('x', 'Potter').items() if k != 'words'}
    with pytest.raises(NothingHappened):
        world.act(Model(silent, silent), 'Potter', say='Hello', now=T0)
    assert world.record() == []


def test_somebody_the_places_name_may_be_there_but_a_person_misnamed_is_asked_again(world):
    (world.dir / 'places.md').write_text('## Hogsworth\nUna Kerr has a room here. Professor Potter teaches.')
    world.act(Model(did('Una Kerr nodded.', 'Draconia', 'Una Kerr', 'Potter', near=['Potter', 'Una Kerr'],
                        heard_by=['Una Kerr', 'Potter'])), 'Draconia', do='turn to Una', say='Well?', now=T0)
    assert world.news('Potter', T0) == 'Una Kerr nodded.\nDraconia: "Well?"'
    assert world.with_('Draconia') == ['Potter']
    wrong = did('Draconia waved.', 'Draconia', 'Professor Potter', near=['Potter'])
    with pytest.raises(NothingHappened):
        world.act(Model(wrong, wrong), 'Draconia', do='wave', now=T0)


def test_somebody_described_in_the_places_answers_all_who_heard_and_is_shown_nothing_hidden(world):
    (world.dir / 'places.md').write_text('## Hogsworth\nUna Kerr has a room here.')
    world.act(Model(did('Potter hid the key.', 'Potter')), 'Potter', do='hide the key unseen', now=T0)
    asked = did('', near=['Potter'], heard_by=['Potter'])
    model = Model({**asked, 'spoken_to': ['Una Kerr']},
                  {'answers': [{'name': 'Una Kerr', 'does': 'Una Kerr looked up.', 'says': 'Charms.'}]})
    world.act(model, 'Draconia', say='What are you writing, Una?', now=T0)
    assert world.news('Potter', T0) == ('Draconia: "What are you writing, Una?"\n'
                                        'Una Kerr looked up.\nUna Kerr: "Charms."')
    assert 'brass key' in model.asked[0] and 'key' not in model.asked[1]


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


def test_a_set_event_happens_once_to_those_the_model_says_are_there(world):
    (world.dir / 'due.json').write_text(json.dumps(
        [{'at': '2027-06-05T17:00', 'in': 'Hogsworth', 'what': 'The music began.'},
         {'at': '2027-06-05T17:30', 'in': 'Hogsworth', 'what': 'Supper was laid.'}]))
    start = datetime(2027, 6, 5, 17, 0)
    # The second reply says nobody was there: asked once, not again.
    world = Places(world.dir, Model(befell('Potter'), befell()))
    assert world.news('Potter', start - timedelta(minutes=1)) == ''
    assert world.news('Potter', start) == 'The music began.'
    assert world.news('Bruce', start + timedelta(minutes=1)) == ''
    for minute in (30, 31):
        assert world.news('Potter', start + timedelta(minutes=minute)) == ''


def test_who_is_with_whom_is_what_was_said_last_whatever_the_places_are_called(world):
    """Seen live 2026-12-26: "the library door" and "the library" were
    compared as text, and Bruce was told that nobody was with him."""
    world.act(Model(did('Potter stood up.', 'Potter', at='the old library, by the fire', near=['Draconia'])),
              'Potter', do='stand', now=T0)
    assert 'Here with you: Draconia' in world.here('Potter')
    assert 'Here with you: Potter' in world.here('Draconia')
    world.act(Model(did('Bruce came in.', 'Bruce', at='Hogsworth library', near=['Draconia', 'Potter'])),
              'Bruce', do='go in', now=T0)
    assert 'Here with you: Potter, Bruce' in world.here('Draconia')
    world.act(Model(did('Draconia left.', 'Draconia', at='Hogsworth, the library door')),
              'Draconia', do='leave', now=T0)
    assert 'None of the people' in world.here('Draconia')
    assert 'Here with you: Bruce' in world.here('Potter')


def test_a_shared_silence_gives_each_one_more_turn_and_a_lone_one_none(world):
    world.act(Model(did('Potter sat down.', 'Potter', 'Draconia', near=['Draconia'])), 'Potter', do='sit', now=T0)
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


def test_a_person_is_told_where_the_others_are_and_where_to_go(world):
    (world.dir / 'places.md').write_text(
        "England.\n\n## Hogsworth\nA castle.\n### The start\nIn January.\n\n## Potter's rooms\nTwo chairs.")
    world.act(Model(did('Potter went.', 'Potter', at="Potter's rooms, behind the curtain")),
              'Potter', do='go home', now=T0)
    told = world.whereabouts('Draconia')
    assert "Potter is at Potter's rooms" in told and 'curtain' not in told
    assert "Places to go: Hogsworth; Potter's rooms." in told
    assert 'fair' not in told


def test_what_happened_long_ago_is_still_shown_to_the_model(world):
    world._add([{'time': T0.isoformat(), 'place': 'London', 'by': 'Potter',
                 'what': 'Potter opened box five.', 'who': ['Potter']}]
               + [{'time': T0.isoformat(), 'place': 'London', 'by': 'Potter',
                   'what': f'Potter turned page {i}.', 'who': ['Potter']} for i in range(1000)])
    model = Model(did('Potter looked.', 'Potter'))
    world.act(model, 'Potter', do='look at the boxes', now=T0)
    assert 'Potter opened box five.' in model.asked[0]


def test_the_director_is_reminded_after_three_days_without_a_meeting(world):
    from places.quiet import reminder
    assert reminder(world, T0) == ''
    world.act(Model(did('Potter bowed.', 'Potter', 'Draconia')), 'Potter', do='bow', now=T0)
    world.act(Model(did('Potter slept.', 'Potter')), 'Potter', do='sleep', now=T0 + timedelta(days=2))
    assert reminder(world, T0 + timedelta(days=2, hours=23)) == ''
    text = reminder(world, T0 + timedelta(days=4))
    assert '4 days' in text
    assert not any(w in text for w in ('Potter', 'Draconia', 'bow', 'slept'))


def test_what_befalls_somebody_can_leave_them_elsewhere(world):
    world.happens(Model(befell('Potter', moved=[('Potter', 'London', ['Bruce'])])),
                  'A coach took Potter home to London, where Bruce is.', now=T0)
    assert world.news('Potter', T0) == 'A coach took Potter home to London, where Bruce is.'
    assert 'London' in world.here('Potter') and 'Here with you: Potter' in world.here('Bruce')


def test_what_the_director_writes_is_entered_as_written_and_nothing_is_added(world):
    """In the rehearsal of 2026-12-27 the model added 17 entries to one event,
    with words that Bruce never said."""
    invented = {'happened': [{'what': 'Potter left.', 'who': ['Bruce']},
                             {'what': 'Bruce: "Tell nobody."', 'who': ['Bruce', 'Draconia']}]}
    world.happens(Model({**befell('Bruce', 'Draconia'), **invented}), 'Potter left the room.', now=T0)
    assert [ln['what'] for ln in world.record() if ln['what']] == ['Potter left the room.']
    assert world.news('Draconia', T0) == 'Potter left the room.' and world.news('Potter', T0) == ''


def test_a_person_is_told_while_another_acts_and_by_their_own_act_when_they_act(world):
    """In the rehearsal of 2026-12-27, 433 of 594 looks for news were refused
    because somebody was acting, and news took up to six minutes."""
    def entry(what):
        world._add([{'time': T0.isoformat(), 'place': '', 'by': '', 'who': ['Potter', 'Draconia'], 'what': what}])
    entry('The bell rang.')
    heard = {}

    class DuringTheAct(Model):
        def chat(self, messages, **k):
            for name in ('Draconia', 'Potter'):
                try:
                    heard.setdefault(name, Places(world.dir).news(name, T0))
                except places.Busy:
                    heard[name] = 'busy'
            return super().chat(messages, **k)
    came = world.act(DuringTheAct(did('Potter stood up.', 'Potter')), 'Potter', do='stand', now=T0)
    assert heard == {'Draconia': 'The bell rang.', 'Potter': 'busy'}
    assert 'The bell rang.\nPotter stood up.' in came
    assert world.news('Potter', T0) == ''


def test_people_are_answered_at_the_same_time(world):
    """In a queue each of five waited about 50 seconds (rehearsals, 2026-12-27)."""
    world.act(Model(did('Potter came in.', 'Potter', 'Draconia', near=['Draconia'])), 'Potter', 'come in')
    both = threading.Barrier(2, timeout=3)

    class Together(Model):
        def chat(self, messages, **k):
            both.wait()         # breaks unless the other is being answered too
            return super().chat(messages, **k)
    ts = [threading.Thread(target=Places(world.dir).act, args=(Together(did(f'{n} sat down.', n, near=[o])), n, 'sit down'))
          for n, o in (('Draconia', 'Potter'), ('Potter', 'Draconia'))]
    [t.start() for t in ts], [t.join() for t in ts]
    assert {ln['what'] for ln in world.record() if ln['what']} == {'Potter came in.', 'Draconia sat down.', 'Potter sat down.'}


class Meanwhile(Model):
    """Somebody else acts while the first answer is worked out."""
    def __init__(self, world, other, *replies):
        super().__init__(*replies)
        self.world, self.other = world, other

    def chat(self, messages, **k):
        if self.other:
            (name, reply), self.other = self.other, None
            Places(self.world.dir).act(Model(reply), name, 'go')
        return super().chat(messages, **k)


def test_who_comes_in_during_an_act_is_there_afterwards_and_did_not_hear_it(world):
    model = Meanwhile(world, ('Draconia', did('Draconia came in.', 'Draconia', 'Potter', near=['Potter'])),
                      did('Potter spoke.', 'Potter', heard_by=['Potter']))
    world.act(model, 'Potter', 'speak', 'She must never know.')
    assert world.with_('Potter') == ['Draconia'] and world.with_('Draconia') == ['Potter']
    assert [ln['who'] for ln in world.record() if 'never know' in ln['what']] == [['Potter']]


def test_who_has_left_during_an_act_did_not_hear_it(world):
    world.act(Model(did('Potter came in.', 'Potter', 'Draconia', near=['Draconia'])), 'Potter', 'come in')
    model = Meanwhile(world, ('Draconia', did('Draconia left.', 'Draconia', 'Potter', at='Hogsworth, the garden')),
                      did('Potter sat down.', 'Potter', 'Draconia', near=['Draconia'], heard_by=['Potter', 'Draconia']))
    world.act(model, 'Potter', 'sit down', 'Stay a moment.')
    assert world.with_('Potter') == []
    assert all(ln['who'] == ['Potter'] for ln in world.record() if ln['what'] in ('Potter sat down.', 'Potter: "Stay a moment."'))


def test_an_act_keeps_only_the_one_who_did_it_until_it_is_over(world):
    """A remark of twenty seconds took none, and five people did more than the
    world could keep up with (rehearsal, 2026-12-27)."""
    began, over = time.monotonic(), {}
    long = {**did('Potter crossed the hall.', 'Potter', 'Draconia'), 'takes': 1.5}

    def potter():
        over['told'] = world.act(Model(long), 'Potter', 'cross the hall', takes_time=True)
        over['Potter'] = time.monotonic() - began
    t = threading.Thread(target=potter)
    t.start()
    time.sleep(.3)
    Places(world.dir).act(Model(did('Draconia rang a bell.', 'Draconia', 'Potter')), 'Draconia', 'ring')
    over['Draconia'] = time.monotonic() - began
    t.join()
    assert over['Draconia'] < 1.2 and over['Potter'] >= 1.5
    assert over['told'].startswith('Potter crossed the hall.\nDraconia rang a bell.')


def test_a_correction_is_known_to_the_world_and_to_nobody_in_it(world):
    world.correct(Model(befell(moved=[('Bruce', 'Hogsworth', ['Draconia'])])),
                  'Bruce is with Draconia; two boxes are open.', now=T0)
    assert all(world.news(n, T0) == '' for n in world.start)
    assert 'Here with you: Bruce' in world.here('Draconia')
    model = Model(did('Potter looked.', 'Potter'))
    world.act(model, 'Potter', do='look', now=T0)
    assert 'CORRECTION] Bruce is with Draconia; two boxes are open.' in model.asked[0]
    assert 'boxes' not in world.over('Potter', T0 + timedelta(hours=1))


def test_a_damaged_line_stops_nobody_and_nothing_is_told_twice_or_lost(world):
    """Before 2026-12-27 a half-written line, left by a crash, raised in
    every sensor and every act from then on."""
    world.act(Model(did('Potter coughed.', 'Potter', 'Draconia')), 'Potter', do='cough', now=T0)
    assert world.news('Draconia', T0)
    with open(world.dir / 'record.jsonl', 'a') as f:
        f.write('{"id": 3, "what": "Potter sn')
    assert world.news('Draconia', T0) == ''
    world.act(Model(did('Potter sat.', 'Potter', 'Draconia')), 'Potter', do='sit', now=T0)
    assert world.news('Draconia', T0) == 'Potter sat.'
    assert world.news('Draconia', T0) == ''


def test_a_model_that_does_not_answer_leaves_others_able_to_act(world):
    class Stuck:
        def chat(self, *_, **__):
            raise requests.exceptions.ReadTimeout('no answer')
    with pytest.raises(NothingHappened):
        world.act(Stuck(), 'Potter', do='wait', now=T0)
    world.act(Model(did('Draconia sat.', 'Draconia')), 'Draconia', do='sit', now=T0)
    assert [ln['what'] for ln in world.record() if ln['what']] == ['Draconia sat.']


def test_a_missed_event_reaches_nobody_and_leaves_one_trace(world):
    (world.dir / 'due.json').write_text(json.dumps(
        [{'at': '2027-06-05T17:00', 'what': 'The bell rang.', 'who': ['Potter']}]))
    late = datetime(2027, 6, 5, 20, 0)
    assert world.news('Potter', late) == world.news('Potter', late) == ''
    assert [ln['due'] for ln in world.record() if ln.get('missed')] == ['2027-06-05T17:00 The bell rang.']


def test_a_message_finds_a_person_where_they_are_and_knowing_what_just_reached_them(world):
    """Seen live 2026-12-27: Potter had read a letter naming the guests, then
    asked Ron who was coming, and wrote as if he were in Ron's kitchen."""
    from chat.prompts import PromptsMixin
    from types import SimpleNamespace
    world._add([{'time': T0.isoformat(), 'place': '', 'by': '', 'who': ['Potter'],
                 'what': 'The letter said that Bruce was asked too.'}])
    assert world.news('Potter', T0)
    world._add([{'time': T0.isoformat(), 'place': '', 'by': '', 'who': ['Potter'], 'what': 'Not told yet.'},
                {'time': T0.isoformat(), 'place': '', 'by': '', 'who': ['Draconia'], 'what': 'Not his.'}])

    def prompt(hops, lived=True, source='Bruce'):
        loop = SimpleNamespace(
            character_name='Potter', _peers=['Bruce'], hop_budget=10, _current_turn_hops=hops,
            _lived_sensors={'sensor:surroundings': 'recall'} if lived else {}, history_limit=5,
            store=SimpleNamespace(get_recent_turns=lambda *a, **k: []),
            _counterpart_for_turn=lambda s: s, _get_reasoning_history_block=lambda e: '')
        return PromptsMixin._build_react_user_prefix(loop, source, 'Who is coming?')
    import os
    os.environ['CW_PLACES'] = str(world.dir)
    try:
        text = prompt(1)
        assert 'Bruce was asked too' in text and 'You are at: Hogsworth, the library' in text
        assert "Bruce is not with you. Bruce is at: Bruce's house." in text
        assert 'Not told yet' not in text and 'Not his' not in text
        assert 'is not sent' not in text and 'is not sent' in prompt(10)
        assert 'Where you are' not in prompt(1, lived=False)
        assert 'Where you are' not in prompt(1, source='sensor:surroundings')
    finally:
        del os.environ['CW_PLACES']
    # Once it is over and kept as a memory, it is shown for the rest of a day.
    assert world.news('Potter', T0) and world.over('Potter', T0 + timedelta(hours=1))
    assert 'asked too' in world.lately('Potter', now=T0 + timedelta(hours=2))
    assert 'asked too' not in world.lately('Potter', now=T0 + timedelta(days=2))


def test_after_an_evening_is_over_a_message_still_finds_a_person_knowing_what_it_was(world):
    """In the rehearsal of 2026-12-27 four of five said after a ball that
    there had been none."""
    def entry(minute, what, by):
        world._add([{'time': (T0 + timedelta(minutes=minute)).isoformat(), 'place': '', 'by': by, 'who': ['Potter'], 'what': what}])
    entry(0, 'The ball began.', '')
    for m in range(1, 61):
        entry(m, f'Draconia danced, {m}.', 'Draconia')
    assert world.news('Potter', T0 + timedelta(hours=1)) and world.over('Potter', T0 + timedelta(hours=2))
    soon = world.lately('Potter', now=T0 + timedelta(hours=3))
    assert '[Saturday 15:00] The ball began.' in soon and 'Draconia danced, 60.' in soon
    assert 'ball' not in world.lately('Potter', now=T0 + timedelta(days=2))


@pytest.mark.parametrize('lived, carried', [({'sensor:surroundings': 'recall'}, []), ({}, [('Ron', 'Cheers.')])])
def test_an_exchange_in_the_shared_world_ends_at_its_limit_and_elsewhere_is_carried_on(lived, carried):
    from chat.zenoh_io import ZenohMixin
    from types import SimpleNamespace
    spawned = []
    loop = SimpleNamespace(character_name='Potter', hop_budget=10, _lived_sensors=lived,
                           _spawn_concern_from_hop_exhaustion=lambda *a: spawned.append(a),
                           _publish_agent_message=lambda *a: pytest.fail('sent past the limit'))
    ZenohMixin._route_reply_to_peer(loop, 'Ron', 'Cheers.', 10, 'x')
    assert spawned == carried


def test_a_private_act_reaches_those_there_with_its_mark_and_going_somewhere_does_not_hide_where(world):
    model = Model(did('Potter showed Draconia the letter.', 'Potter', 'Draconia', at='Hogsworth, the library', near=['Draconia'],
                      heard_by=['Draconia']))
    world.act(model, 'Potter', 'show her the letter', 'Read it.', now=T0, private=True)
    lines = world.record()
    assert [ln.get('private', False) for ln in lines if ln['what']] == [True, True]
    assert not any(ln.get('private') for ln in lines if ln.get('moved'))
    assert 'Potter: "Read it." (marked private)' in world.news('Draconia', now=T0)


@pytest.mark.parametrize('came_private, action, screen, sent_private', [
    (False, {'text': 'I miss home.'}, 'I miss home.', False),
    (False, {'text': 'I miss home.', 'private': True}, '(something private, to Ron)', True),
    (True, {'text': 'I miss home.'}, '(something private, to Ron)', True),
    (True, {'text': 'I miss home.', 'private': False}, 'I miss home.', False),
])
def test_a_private_answer_reaches_the_other_and_no_screen(tmp_path, monkeypatch, came_private, action, screen, sent_private):
    potter, out = _character(tmp_path, monkeypatch, [{'thought': 't', 'tool': 'respond', **action}])
    potter._came_private = came_private
    potter._process_user_turn('Ron', 'How are you?', False, hops=1, xid='x')
    assert [p['text'] for k, p in out if k == 'cognitive/Potter/action'] == [screen]
    letters = [json.loads(p['content']) for k, p in out if k == 'cognitive/Ron/sense_data']
    assert [(x['text'], x.get('private', False)) for x in letters] == [('I miss home.', sent_private)]
    assert ('I miss home.' in json.dumps([p for k, p in out if k != 'cognitive/Ron/sense_data'])) is not sent_private


def test_what_is_marked_private_is_not_sent_to_bruce_and_the_character_is_told(tmp_path, monkeypatch):
    seen = []
    potter, out = _character(tmp_path, monkeypatch, [
        {'thought': 't', 'tool': 'respond', 'text': 'I miss home.', 'private': True},
        {'thought': 't', 'tool': 'respond', 'text': 'Fine, thanks.'}], seen)
    potter._process_user_turn('User', 'How are you?', False)
    assert [p['text'] for k, p in out if k == 'cognitive/Potter/action'] == ['Fine, thanks.']
    assert 'cannot be private' in seen[-1]


def test_asked_by_another_to_write_to_bruce_a_character_can_and_remembers_it(tmp_path, monkeypatch):
    potter, out = _character(tmp_path, monkeypatch, [
        {'thought': 't', 'tool': 'agent-say', 'to': 'Bruce', 'text': 'I have no objection.'},
        {'thought': 't', 'tool': 'respond', 'text': 'Sent.'}])
    potter._process_user_turn('Ron', 'Send Bruce the note.', False, hops=1, xid='x')
    assert [p['text'] for k, p in out if k == 'cognitive/Potter/action'] == ['I have no objection.', 'Sent.']
    assert [json.loads(p['content'])['text'] for k, p in out if k == 'cognitive/Ron/sense_data'] == ['Sent.']
    assert 'I have no objection.' in [t['text'] for t in potter._build_dialog('User', limit=5)]


def test_a_letter_to_bruce_marked_private_is_not_sent_and_the_character_is_told(tmp_path, monkeypatch):
    seen = []
    potter, out = _character(tmp_path, monkeypatch, [
        {'thought': 't', 'tool': 'agent-say', 'to': 'Bruce', 'text': 'I burned it.', 'private': True},
        {'thought': 't', 'tool': 'respond', 'text': ''}], seen)
    potter._process_user_turn('Ron', 'Tell Bruce.', False, hops=1, xid='x')
    assert 'I burned it.' not in json.dumps(out) and 'cannot be private' in seen[-1]


def _character(tmp_path, monkeypatch, actions, seen=None):
    """Potter with a scripted model, and all that he publishes, by topic."""
    from types import SimpleNamespace
    from chat.chat_loop import ChatLoop
    (tmp_path / 'p').mkdir()
    (tmp_path / 'p' / 'people.json').write_text(json.dumps({'Potter': 'home', 'Ron': 'home'}))
    monkeypatch.setenv('CW_PLACES', str(tmp_path / 'p'))
    monkeypatch.setattr(ChatLoop, '_memory_dir', lambda self: tmp_path)
    potter = ChatLoop('Potter', {
        'llm_config': {'server_url': 'http://127.0.0.1:9', 'model': 'nvidia/Qwen3.8-Flash-Next-FP4-Local'},
        'chat': {'lived_sensors': {'surroundings': 'recall'}}, 'peers': ['Ron'],
        **{k: {'enabled': False} for k in ('orientation', 'discourse', 'reflection', 'attribution')}})
    out, left = [], list(actions)
    pub = lambda key: SimpleNamespace(put=lambda b: out.append((key, json.loads(b))))
    potter._zenoh_session = SimpleNamespace(declare_publisher=pub)
    potter._peer_pubs = {}
    potter._action_pub = pub('cognitive/Potter/action')
    potter._canvas = SimpleNamespace(new_turn=lambda: None, set_content=lambda text, fmt='': out.append(('canvas', {'text': text})))

    def chat(messages, **k):
        if seen is not None:
            seen.append(json.dumps(messages))
        return json.dumps(left.pop(0)) if left else ''
    monkeypatch.setattr(potter.backend, 'chat', chat)
    return potter, out


@pytest.mark.parametrize('heard_by, marked, later, private', [
    (['Potter'], None, 1, True),                    # answered under the breath
    (['Potter', 'Bruce'], None, 1, False),          # said for others to hear
    (['Potter'], False, 1, False),                  # she does not mind Bruce reading it
    (['Potter'], None, 20, False),                  # another time
])
def test_an_answer_that_only_those_who_shared_a_private_thing_hear_is_private(world, heard_by, marked, later, private):
    here = ['Draconia', 'Bruce']
    world.act(Model(did('Potter leaned over.', 'Potter', 'Draconia', near=here, heard_by=['Draconia'])),
              'Potter', '', 'I kept your letter.', now=T0, private=True)
    world.act(Model(did('Draconia nodded.', 'Draconia', *heard_by, near=['Potter', 'Bruce'], heard_by=heard_by)),
              'Draconia', '', 'I know.', now=T0 + timedelta(minutes=later), private=marked)
    said = next(ln for ln in world.record() if ln['what'] == 'Draconia: "I know."')
    assert said.get('private', False) is private
