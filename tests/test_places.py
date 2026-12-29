"""The shared world (src/places): what reaches whom, and copies of worlds."""
import filecmp
import json
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / 'src'))

from places import bruce, worlds  # noqa: E402
from places.places import NoWorld, Places  # noqa: E402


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
