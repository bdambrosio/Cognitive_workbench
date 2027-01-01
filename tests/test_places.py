"""The shared world (src/places): what reaches whom, and copies of worlds."""
import filecmp
import json
import sys
from datetime import datetime, timedelta
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / 'src'))

from places import bruce, worlds  # noqa: E402
from places.places import Cannot, NoWorld, Places  # noqa: E402


def make(folder: Path) -> Path:
    (folder / 'world').mkdir(parents=True)
    (folder / 'world' / 'people.json').write_text(json.dumps(
        {'people': {'Potter': 'in London', 'Ron': 'in Devon', 'Bruce': 'at home'}, 'others': ['Hogsworth']}))
    return folder


@pytest.fixture
def world(tmp_path):
    return Places(make(tmp_path / 'w') / 'world')


def test_a_letter_waits_for_its_reader_through_a_restart_and_is_given_once(world):
    world.letter('Ron', ['Potter'], 'One.')
    world.letter('Potter', ['Ron'], 'Not for him.')
    world.letter('Hogsworth', ['Potter', 'Ron'], 'Two.')
    assert world.take('Potter')['text'] == 'One.'
    again = Places(world.dir)
    assert [again.take('Potter')['text'], again.take('Potter')] == ['Two.', None]
    assert again.take('Bruce') is None


def test_two_people_cannot_answer_each_other_without_end_and_nothing_is_lost(world):
    for i in range(3):
        world.letter('Ron', ['Potter'], str(i))
    assert [world.take('Potter', limit=2) and 1 for _ in range(3)] == [1, 1, None]
    assert [e['text'] for e in world.waiting('Potter', limit=0)] == ['2']


def test_a_damaged_line_stops_nobody_and_the_next_letter_is_whole(world):
    world.letter('Ron', ['Potter'], 'Before.')
    with open(world.dir / 'log.jsonl', 'a') as f:
        f.write('{"id": 2, "by": "Ron", "to": ["Pot')
    world.letter('Ron', ['Potter'], 'After.\u2028Still the same letter.')
    assert [e['text'] for e in world.log()] == ['Before.', 'After.\u2028Still the same letter.']


def test_a_letter_finds_somebody_by_any_of_their_names_and_nobody_by_two_peoples(world):
    """The sheets say Harry Potter, and a letter to "Harry" was refused."""
    file = world.dir / 'people.json'
    file.write_text(json.dumps({**json.loads(file.read_text()), 'also_called': {'Potter': ['Harry'], 'Ron': ['Weasley']}}))
    w = Places(world.dir)
    assert [w.addressee(n) for n in ('Harry', 'Harry Potter', 'Mr Weasley', 'Ron Weasley', 'Bruce')] == ['Potter', 'Potter', 'Ron', 'Ron', 'Bruce']
    assert [w.addressee(n) for n in ('Harry and Ron', 'Neville', '')] == ['', '', '']


def test_there_is_no_world_unless_one_is_named(monkeypatch):
    """The old default was the live folder, so a test run could write into it."""
    monkeypatch.delenv('CW_PLACES', raising=False)
    with pytest.raises(NoWorld):
        Places()


def test_the_school_writes_from_a_file_and_only_to_people_who_are_there(world, tmp_path):
    letter = tmp_path / 'l.txt'
    letter.write_text('From: Hogsworth\nTo: Potter, Ron\n\nDear both,\n\nCome.\n')
    bruce.post(world, letter)
    assert [(e['by'], e['to'], e['text']) for e in world.log()] == [('Hogsworth', ['Potter', 'Ron'], 'Dear both,\n\nCome.')]
    letter.write_text('From: Hogsworth\nTo: Potter, Neville\n\nCome.\n')
    with pytest.raises(ValueError):
        bruce.post(world, letter)
    assert len(world.log()) == 1


@pytest.fixture
def kept(tmp_path, monkeypatch):
    monkeypatch.setattr(worlds, 'WORLDS', tmp_path / 'scenarios')
    monkeypatch.setattr(worlds, 'KEPT', tmp_path / 'kept')
    make(tmp_path / 'scenarios' / worlds.START)
    return tmp_path


def test_a_world_brought_back_is_what_was_kept_whatever_came_after(kept):
    worlds.main(['new', 'one'])
    one = kept / 'scenarios/one'
    (one / 'Ron/memory').mkdir(parents=True)
    (one / 'Ron/memory/memories.jsonl').write_text('He kept bees.')
    worlds.main(['snapshot', 'one', 'invited'])
    (one / 'Ron/memory/memories.jsonl').write_text('Gone.')
    worlds.main(['restore', 'one-invited', 'two'])
    same = filecmp.dircmp(kept / 'kept/one-invited', kept / 'scenarios/two')
    assert not (same.left_only or same.right_only or same.diff_files)
    assert (kept / 'scenarios/two/Ron/memory/memories.jsonl').read_text() == 'He kept bees.'


def test_a_running_world_and_lives_that_are_not_test_material_are_not_copied_and_nothing_is_overwritten(kept):
    worlds.main(['new', 'one'])
    make(kept / 'scenarios/draconia_chat')
    with worlds.hold(kept / 'scenarios/one'):
        with worlds.hold(kept / 'scenarios/one'):         # the launcher and bruce.py together
            for refused in (['snapshot', 'one', 'x'], ['snapshot', 'draconia_chat', 'x'], ['new', 'jill_chat'], ['new', 'one'], ['new', '../out']):
                with pytest.raises(SystemExit):
                    worlds.main(refused)
    assert not list((kept / 'kept').glob('*'))
    worlds.main(['snapshot', 'one', 'x'])


@pytest.fixture
def castle(tmp_path):
    folder = make(tmp_path / 'c')
    home = lambda n: {'about': 'A house.', 'home_of': n, 'of': n, 'known_to': [n]}
    (folder / 'world/people.json').write_text(json.dumps({'people': {n: 'at home' for n in ('Potter', 'Ron', 'Luna', 'Bruce')}}))
    (folder / 'world/places.json').write_text(json.dumps({
        **{f"{n}'s house": home(n) for n in ('Potter', 'Ron', 'Luna', 'Bruce')},
        'the hall': {'about': 'A hall.', 'in_sight': ['the terrace']}, 'the terrace': {'about': 'Cold.'},
        "Ron's room": {'about': 'A bed.', 'of': 'Ron'}, 'the lab': {'about': 'Benches.', 'opens': '2099-01-01T00:00'}}))
    (folder / 'world/state.json').write_text(json.dumps({'things': {'the map': {'at': 'the hall', 'note': 'folded'}}}))
    return Places(folder / 'world')


def test_what_is_said_reaches_those_who_are_there_and_a_quiet_word_only_those_named(castle):
    for n in ('Potter', 'Ron', 'Luna'):
        castle.go(n, 'the hall')
    castle.say('Ron', 'Nobody here yet but us.')
    castle.say('Ron', 'She is late.', ['Potter'])
    assert castle.take('Potter')['text'].endswith('Ron: “Nobody here yet but us.”\nRon, quietly to me: “She is late.”')
    assert 'She is late.' not in castle.take('Luna')['text'] and castle.take('Bruce') is None
    with pytest.raises(Cannot):
        castle.say('Ron', 'Are you there?', ['Bruce'])
    with pytest.raises(Cannot):
        castle.say('Bruce', 'Hello?')


def test_everything_round_a_person_is_one_turn_and_a_letter_among_it_is_its_own(castle):
    castle.go('Potter', 'the hall')
    castle.go('Ron', 'the hall')
    castle.say('Ron', 'One.')
    castle.letter('Luna', ['Potter'], 'A letter.')
    castle.say('Ron', 'Two.')
    got = [castle.take('Potter') for _ in range(4)]
    assert [g and (g['kind'], g['by'], g['text']) for g in got] == [
        ('room', 'Ron', 'Ron came in.\nRon: “One.”'), ('letter', 'Luna', 'A letter.'), ('room', 'Ron', 'Ron: “Two.”'), None]


def test_looking_shows_what_is_there_now_and_nobody_elsewhere(castle):
    castle.go('Ron', 'the hall')
    castle.go('Luna', 'the hall')
    castle.say('Luna', 'The secret word.')
    castle.go('Luna', 'the terrace')
    castle.go('Potter', 'the hall')
    seen = castle.surroundings('Potter')
    assert 'Here with me: Ron.' in seen and 'in the terrace: Luna' in seen and 'the map (folded)' in seen
    assert 'secret' not in seen and 'Bruce' not in seen


def test_a_room_of_ones_own_and_a_place_that_is_not_open(castle):
    for place in ("Ron's room", 'the lab', "Ron's house", 'the moon'):
        with pytest.raises(Cannot):
            castle.go('Luna', place)
    castle.go('Ron', "Ron's room")
    castle.go('Luna', "Ron's room")
    assert castle.here('Luna') == ['Ron']


def test_a_place_can_be_added_while_people_are_about(castle):
    castle.add_place('Hogsworth, the boathouse', 'Ropes and an old boat.')
    castle.go('Luna', 'The boathouse')
    assert 'Ropes' in castle.surroundings('Luna')
    with pytest.raises(Cannot):
        castle.add_place('the hall', 'Another.')


class Says:
    """In place of the model: gives these answers, one a call."""
    def __init__(self, *answers):
        self.answers, self.asked = list(answers), []

    def chat(self, messages, **_k):
        self.asked.append(messages[0]['content'])
        return json.dumps(self.answers.pop(0))


def test_what_is_taken_goes_along_and_what_is_hidden_shows_only_where_it_is(castle):
    (castle.dir / 'hidden.json').write_text(json.dumps({'the map': 'A cross in red ink.', "Ron's room": 'A letter under the bed.'}))
    castle.go('Ron', 'the hall')
    castle.go('Potter', 'the hall')
    castle._backend = Says({'happened': [{'what': 'Ron took the map.', 'seen_by': ['Ron', 'Potter']}], 'things': [{'thing': 'the map', 'at': 'Ron', 'note': 'open'}]})
    assert castle.do('Ron', 'take the map') == 'Ron took the map.'
    assert 'red ink' in castle._backend.asked[0] and 'under the bed' not in castle._backend.asked[0]
    castle.go('Ron', 'the terrace')
    assert 'I have with me: the map (open)' in castle.surroundings('Ron') and 'the map' not in castle.surroundings('Potter')
    assert castle.take('Potter')['text'] == 'Ron took the map.\nRon left.'


def test_what_is_taken_up_on_the_way_out_goes_along(castle):
    """Boxes picked up and carried off in one act stayed behind."""
    castle.go('Ron', 'the hall')
    castle._backend = Says({'goes_to': 'the terrace', 'things': [{'thing': 'the map', 'at': 'Ron', 'note': 'folded'}]})
    castle.do('Ron', 'take the map and walk out into the cold')
    assert castle.at('Ron') == 'the terrace' and 'I have with me: the map' in castle.surroundings('Ron')


def test_those_who_stay_see_how_somebody_goes(castle):
    """All that Ron would have been shown of Luna setting off with him was
    that she left."""
    castle.go('Ron', 'the hall')
    castle.go('Luna', 'the hall')
    castle._backend = Says({'goes_to': 'the terrace', 'happened': [{'what': 'Luna held the door for Ron and went out to the terrace.', 'seen_by': ['Ron']}]})
    castle.do('Luna', 'go out with Ron')
    assert castle.take('Ron')['text'].splitlines()[-2:] == ['Luna held the door for Ron and went out to the terrace.', 'Luna left.']
    assert castle.at('Ron') == 'the hall'


def test_a_place_stays_as_it_is_when_an_act_says_nothing_of_it(castle):
    """The musicians a set event had put in the hall were gone after the next
    small thing anybody did there (rehearsal, 2026-12-29)."""
    castle.go('Ron', 'the hall')
    for note in ('Three musicians are at the far end.', ''):
        castle._backend = Says({'happened': [{'what': 'Ron sat down.', 'seen_by': ['Ron']}], 'place_note': note})
        castle.do('Ron', 'sit down')
    assert 'Three musicians' in castle.surroundings('Ron')


def test_whoever_comes_later_sees_what_somebody_has_on_and_only_there(castle):
    """Pansy changed on the train, alone; at dinner nobody could see the dress
    (rehearsal, 2026-12-29)."""
    castle.go('Ron', 'the hall')
    act = {'happened': [{'what': 'Ron did it.', 'seen_by': ['Ron']}]}
    for more in ({'seen_on': 'A red scarf.'}, {}):
        castle._backend = Says({**act, **more})
        castle.do('Ron', 'something')
    castle.go('Ron', 'the terrace')
    assert 'red scarf' not in castle.surroundings('Luna')
    castle.go('Luna', 'the terrace')
    assert 'Ron: A red scarf.' in castle.surroundings('Luna') and 'What others can see on me: A red scarf.' in castle.surroundings('Ron')


def test_a_name_that_the_model_spells_with_other_capitals_is_the_same_person(castle):
    """"McGonagall" for Mcgonagall had a quarter of what was done at dinner
    asked for twice, and some of it lost (rehearsal, 2027-01-01)."""
    castle.go('Ron', 'the hall')
    castle.go('Potter', 'the hall')
    castle.take('Potter')
    castle._backend = Says({'happened': [{'what': 'Ron took the map.', 'seen_by': ['RON', 'PotteR']}], 'things': [{'thing': 'the map', 'at': 'rON'}]})
    assert castle.do('Ron', 'take the map') == 'Ron took the map.'
    assert castle.state()['things']['the map']['at'] == 'Ron'
    assert 'Ron took the map.' in [e['text'] for e in castle.waiting('Potter')]


def test_the_world_refuses_what_breaks_its_rules(castle):
    """Nobody puts a thing in another's hands, takes what is elsewhere, or is
    seen by somebody who is not there."""
    castle.go('Ron', 'the terrace')
    ok = {'happened': [{'what': 'Ron shivered.', 'seen_by': ['Ron']}], 'things': []}
    for wrong in ({**ok, 'things': [{'thing': 'the map', 'at': 'Ron'}]}, {**ok, 'things': [{'thing': 'a coin', 'at': 'Potter'}]},
                  {**ok, 'happened': [{'what': 'Ron waved.', 'seen_by': ['Luna']}]}):
        castle._backend = Says(wrong, ok)
        assert castle.do('Ron', 'something') == 'Ron shivered.'
    castle._backend = Says(wrong, wrong)
    with pytest.raises(Cannot):
        castle.do('Ron', 'wave to Luna')
    assert castle.state()['things']['the map']['at'] == 'the hall'


def test_a_silence_in_company_gives_each_one_more_turn_and_then_ends(castle, monkeypatch):
    castle.go('Potter', 'the hall')
    castle.go('Ron', 'the hall')
    castle.take('Potter')
    assert castle.waiting('Potter') == []
    monkeypatch.setattr('places.places.LULL', timedelta(seconds=-999))
    assert [castle.take(n)['events'][0]['kind'] for n in ('Potter', 'Ron')] == ['lull', 'lull']
    assert castle.take('Potter') is None and castle.take('Ron') is None and castle.take('Luna') is None


def _due(castle, **event):
    (castle.dir / 'due.json').write_text(json.dumps([{'at': '2026-01-01T19:30', 'kind': 'happens', **event}]))


def test_a_set_event_can_reach_somebody_by_name_wherever_they_are(castle):
    _due(castle, to=['Ron'], text='It is four o’clock on Sunday.')
    assert castle.waiting('Luna') == [] and castle.waiting('Ron')
    assert castle.take('Ron')['text'] == 'It is four o’clock on Sunday.'


def test_whoever_comes_after_a_set_event_sees_how_it_left_the_place(castle):
    place = next(p for p in castle.known('Luna') if p != castle.at('Luna') and not castle.places()[p].get('of') and not castle.places()[p].get('opens'))
    _due(castle, **{'in': place}, text='Dinner was brought in.', now='Dinner is on the table.')
    castle.waiting('Luna')
    castle.go('Luna', place)
    assert 'Dinner is on the table.' in castle.surroundings('Luna')
    assert 'Dinner was brought in.' not in castle.surroundings('Luna') and castle.waiting('Luna') == []


def test_the_school_puts_something_on_the_calendars_of_those_named_and_of_nobody_else(castle):
    _due(castle, kind='calendar', to=['Ron', 'Luna'], **{'for': '2099-01-04 10:00'}, text='Seminar, in the library.')
    assert castle.waiting('Ron') == []      # no turn before its time
    on = lambda name: (castle.dir.parent / name / 'memory/calendar.yaml')
    assert all('Seminar, in the library.' in on(n).read_text() and '2099-01-04 10:00' in on(n).read_text() for n in ('Ron', 'Luna'))
    assert not on('Potter').exists()


def test_a_calendar_that_cannot_be_read_does_not_keep_anybody_else_from_what_is_due(castle):
    broken = castle.dir.parent / 'Ron/memory/calendar.yaml'
    broken.parent.mkdir(parents=True)
    broken.write_text('text: [half a')
    (castle.dir / 'due.json').write_text(json.dumps([
        {'at': '2026-01-01T19:00', 'kind': 'calendar', 'to': ['Ron', 'Luna'], 'for': '2099-01-04 10:00', 'text': 'Seminar.'},
        {'at': '2026-01-01T19:30', 'kind': 'happens', 'to': ['Potter'], 'text': 'A bell rang.'}]))
    castle.waiting('Potter')
    assert castle.take('Potter')['text'] == 'A bell rang.'
    assert 'Seminar.' in (castle.dir.parent / 'Luna/memory/calendar.yaml').read_text() and broken.read_text() == 'text: [half a'
