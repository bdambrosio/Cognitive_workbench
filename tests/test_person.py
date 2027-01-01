"""A character who is a person (chat.person): letters between two of them, from
one's turn to what the other makes of it, with only the model scripted."""
import json
import re
import sys
import threading
import time
from datetime import datetime, timedelta
from pathlib import Path
from types import SimpleNamespace

import pytest
import yaml

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / 'src'))

import chat.chat_loop  # noqa: E402
import core.loop  # noqa: E402
from chat.person import PersonLoop, account  # noqa: E402
from core.extensions.hogsworth import Hogsworth  # noqa: E402
from places.places import Places  # noqa: E402

SHEETS = yaml.safe_load((ROOT / 'scenarios/draconia.yaml').read_text())


@pytest.fixture
def town(tmp_path, monkeypatch):
    """`town(name)` gives a person with the sheet of draconia.yaml. Each action
    in `town.will[name]` is taken in turn; `town.read` holds every prompt."""
    (tmp_path / 'world').mkdir()
    (tmp_path / 'world' / 'people.json').write_text(json.dumps(
        {'people': {n: f'at home, {n}' for n in ('Potter', 'Ron', 'Draconia', 'Bruce')}, 'others': ['Hogsworth']}))
    monkeypatch.setenv('CW_PLACES', str(tmp_path / 'world'))
    here = SimpleNamespace(will={}, read=[], world=Places(), after={}, dir=tmp_path)

    def live(name, kind=PersonLoop):
        config = dict(SHEETS['characters'][name], setting=SHEETS['setting'], autonomy_enabled=True,
                      world_config={'world_name': str(tmp_path)})
        p = kind(name, config)
        p._post_turn_executor = SimpleNamespace(submit=lambda f, *a: f(*a))

        def chat(messages, **_k):
            text = '\n'.join(str(m['content']) for m in messages)
            here.read.append(text)
            if text.rstrip().endswith('One JSON object.'):
                will = here.will.get(name) or []
                return json.dumps({'thought': 'because', **(will.pop(0) if will else {'tool': 'respond', 'text': ''})})
            for prompt, sign in (('view', '`settled`: what the two'), ('keep', '"on_my_mind": [{'), ('calendar', '"will_be_there"')):
                if sign in text:
                    answer = here.after.get(prompt, {})
                    by_name = prompt == 'view' and not any(isinstance(v, dict) for v in answer.values())
                    return json.dumps({n: answer for n in here.world.people} if by_name else answer)
            return '{"verdict": "fire"}'
        monkeypatch.setattr(p.backend, 'chat', chat)
        return p
    here.live = live
    return here


def wake(person):
    person._process_user_turn('sensor:surroundings', 'Something has come.', False)


def test_a_letter_goes_out_is_answered_and_is_in_the_conversation_of_both(town):
    """agent-say left a letter out of the sender's own conversation."""
    potter, ron = town.live('Potter'), town.live('Ron')
    town.world.letter('Hogsworth', ['Potter'], 'Will you come?')
    town.will['Potter'] = [{'tool': 'write', 'to': 'Ron Weasley', 'text': 'Are you going?'}, {'tool': 'respond', 'text': 'I will.'}]
    wake(potter)
    town.will['Ron'] = [{'tool': 'respond', 'text': 'If you are.'}]
    wake(ron)
    wake(potter)

    words = lambda p, other: [(t['direction'], t['text']) for t in p.store.get_recent_turns(other)]
    assert words(potter, 'Ron') == [('out', 'Are you going?'), ('in', 'If you are.')]
    assert words(ron, 'Potter') == [('in', 'Are you going?'), ('out', 'If you are.')]
    assert words(potter, 'Hogsworth') == [('in', 'Will you come?'), ('out', 'I will.')]
    assert [(e['by'], e['to']) for e in town.world.log()] == [
        ('Hogsworth', ['Potter']), ('Potter', ['Ron']), ('Potter', ['Hogsworth']), ('Ron', ['Potter'])]


def test_a_letter_changes_what_its_reader_makes_of_the_writer_and_stays_with_them(town):
    """What came through the shared world used to skip the view of the other
    person and the concerns."""
    ron = town.live('Ron')
    town.after = {'view': {'view': 'He is tired, and glad of me.', 'settled': ['We meet on Sunday.']},
                  'keep': {'memories': ['Potter wrote on 29 December that he is tired.'],
                           'on_my_mind': [{'text': 'Whether Potter sleeps', 'instruction': 'Ask him.', 'rhythm_hours': 24}]}}
    town.world.letter('Potter', ['Ron'], 'I am tired. Sunday?')
    town.will['Ron'] = [{'tool': 'respond', 'text': 'Sunday.'}]
    wake(ron)
    town.world.letter('Potter', ['Ron'], 'I wrote on 29 December that I am tired. I still am.')
    town.read.clear()
    wake(ron)

    turn = next(t for t in town.read if t.rstrip().endswith('One JSON object.'))
    for there in ('He is tired, and glad of me.', 'We meet on Sunday.', 'Potter wrote on 29 December that he is tired.',
                  'Whether Potter sleeps', 'I am tired. Sunday?'):
        assert there in turn
    views = [json.loads(ln) for ln in (town.dir / 'Ron/memory/views.jsonl').read_text().splitlines()]
    assert [(v['turn_seq'], v['of'], bool(v['before'])) for v in views] == [(1, 'Potter', False), (2, 'Potter', True)]


def test_a_view_filed_under_the_full_or_first_name_is_kept(town):
    """The model answered "Harry Potter" for Potter in a quarter of letters,
    and what the reader made of him was dropped (2026-12-30)."""
    people = town.dir / 'world' / 'people.json'
    people.write_text(json.dumps({**json.loads(people.read_text()), 'also_called': {'Potter': ['Harry']}}))
    town.world = Places()
    ron = town.live('Ron')
    for called in ('Harry Potter', 'Harry'):
        town.after = {'view': {called: {'view': f'He is tired, says {called}.', 'settled': []}}}
        town.world.letter('Potter', ['Ron'], 'I am tired.')
        wake(ron)
    views = [json.loads(ln) for ln in (town.dir / 'Ron/memory/views.jsonl').read_text().splitlines()]
    assert [(v['of'], v['view']) for v in views] == [
        ('Potter', 'He is tired, says Harry Potter.'), ('Potter', 'He is tired, says Harry.')]


@pytest.mark.parametrize('kind, queue', [(PersonLoop, chat.chat_loop._PostTurnQueue), (Hogsworth, core.loop._PostTurnQueue)])
def test_two_turns_close_together_leave_the_view_of_the_later_one(town, monkeypatch, kind, queue):
    """The first turn was still being thought over when the second was done,
    and then its older view was written over the newer (Codex, 2026-12-31)."""
    ron, first_began, second_done = town.live('Ron', kind), threading.Event(), threading.Event()
    answer = ron.backend.chat

    def answers(messages, **k):
        text = '\n'.join(str(m['content']) for m in messages)
        if '`settled`: what the two' not in text:
            return answer(messages, **k)
        later = 'It is over.' in text
        if later:
            second_done.set()
        else:
            first_began.set()
            second_done.wait(1)     # longer than the second needs
            time.sleep(0.2)
        return json.dumps({'Potter': {'view': 'He is relieved.' if later else 'He is afraid.', 'settled': []}})
    monkeypatch.setattr(ron.backend, 'chat', answers)
    ron._post_turn_executor = queue('Ron')
    town.world.letter('Potter', ['Ron'], 'I am afraid.')
    wake(ron)
    assert first_began.wait(5)
    town.world.letter('Potter', ['Ron'], 'It is over.')
    wake(ron)
    ron._post_turn_executor.shutdown()
    town.will['Ron'], town.read[:] = [{'tool': 'respond', 'text': ''}], []
    town.world.letter('Potter', ['Ron'], 'Are you there?')
    ron._post_turn_executor = SimpleNamespace(submit=lambda *a: None)
    wake(ron)
    turn = next(t for t in town.read if t.rstrip().endswith('One JSON object.'))
    assert 'He is relieved.' in turn and 'He is afraid.' not in turn


def test_what_is_only_thought_reaches_nobody_and_what_is_then_written_is_remembered(town):
    """Turns a character started itself formed no memories."""
    potter = town.live('Potter')
    town.after = {'keep': {'memories': ['I wrote to Ron first.']}}
    by_himself = lambda: potter._process_user_turn('Potter', 'This is on my mind again: Ron', False, autonomous=True)
    town.will['Potter'] = [{'tool': 'respond', 'text': 'Not today.'}]
    by_himself()
    assert town.world.log() == [] and potter._recall('I wrote to Ron first.', k=3) == []
    town.will['Potter'] = [{'tool': 'write', 'to': 'Ron', 'text': 'Hello.'}, {'tool': 'respond', 'text': 'Done.'}]
    by_himself()
    assert [e['text'] for e in town.world.log()] == ['Hello.']
    assert [m[0] for m in potter._recall('I wrote to Ron first.', k=3)] == ['I wrote to Ron first.']


def test_a_turn_that_breaks_off_sends_no_letter(town, monkeypatch):
    potter = town.live('Potter')
    town.world.letter('Ron', ['Potter'], 'Hello?')
    monkeypatch.setattr(potter.backend, 'chat', lambda *a, **k: 'no json at all')
    wake(potter)
    assert [e['by'] for e in town.world.log()] == ['Ron']


def test_a_letter_can_be_got_only_to_somebody_who_is_there_and_nobody_else_is_named(town):
    potter = town.live('Potter')
    for to in ('Neville', 'Potter', ''):
        said = potter._run_write(to, 'Hello.')
        assert said.startswith('ERROR') and 'Bruce' not in said and 'Ron' not in said
    assert town.world.log() == []


def test_a_tool_of_the_assistant_is_no_tool_of_theirs(town):
    potter = town.live('Potter')
    town.will['Potter'] = [{'tool': t, 'to': 'Ron', 'text': 'Hello', 'query': 'x'} for t in ('agent-say', 'dispatch', 'inspect', 'exec-script')]
    town.world.letter('Ron', ['Potter'], 'Hello?')
    wake(potter)
    log = potter._load_reasoning_records()[-1]['working_log']
    assert log.count('there is no such thing for me to do as') == 4
    assert [e['by'] for e in town.world.log()] == ['Ron']


def test_a_persons_day_is_told_from_its_own_record():
    turn = {'ts': '2026-12-29T12:00:00+00:00', 'source': 'Ron', 'user_input': 'Coming?', 'raw_response': 'Yes.',
            'working_log': '--- iter 1 ---\nACTION: {"thought": "She knows.", "tool": "write", "to": "Luna", "text": "Is he?"}\n'
                           '$step1: OK: sent to Luna.\n--- iter 2 ---\nACTION: {"thought": "Say so.", "tool": "respond", "text": "Yes."}\n'}
    told = account(turn)
    assert re.sub(r'\[.*?\] ', '', told).splitlines() == [
        'A letter came from Ron: “Coming?”', 'I thought: She knows.', 'I wrote to Luna: “Is he?”', 'I thought: Say so.', 'I answered: “Yes.”']


def test_how_the_body_was_is_carried_to_the_next_turn_and_through_a_restart(town):
    """The body's state is written only in the account made before each turn,
    so each account has to be given the last one."""
    ron = town.live('Ron')
    plain = ron.backend.chat
    answers = lambda messages, **k: (json.dumps({'body': 'You last ate at 18:10.'}) if '"pull"' in str(messages) else '') or plain(messages, **k)
    ron.backend.chat = answers
    town.world.letter('Potter', ['Ron'], 'Hello.')
    wake(ron)
    again = town.live('Ron')
    town.world.letter('Potter', ['Ron'], 'Well?')
    town.read.clear()
    wake(again)
    assert 'You last ate at 18:10.' in next(t for t in town.read if '"pull"' in t)


def test_thinking_back_brings_memories_and_letters_and_never_the_files_of_the_programme(town):
    """The assistant's recall let a helper model search the memory folder. For
    Draconia it opened the model's own reasoning and spoke of "the user"
    (2026-12-29)."""
    ron = town.live('Ron')
    (town.dir / 'Ron/memory').mkdir(parents=True, exist_ok=True)
    (town.dir / 'Ron/memory/model_reasoning.jsonl').write_text('{"reasoning": "I play Ron, who sold the boat."}')
    town.after = {'keep': {'memories': ['Potter sold the old boat on 2 December.']}}
    for text in ('I sold the boat to a man in Exeter.', 'Mother has planted leeks.'):
        town.world.letter('Potter', ['Ron'], text)
        wake(ron)
    town.read.clear()
    found = ron._run_remember('who bought the boat')
    assert 'to a man in Exeter' in found and 'sold the old boat on 2 December' in found
    assert 'leeks' not in found and 'I play' not in found
    assert not [t for t in town.read if 'memory folder' in t or 'grep' in t]


@pytest.fixture
def hall(town):
    """The town with rooms, and Potter, Ron and Draconia in one of them."""
    w = town.dir / 'world'
    (w / 'places.json').write_text(json.dumps({**{f"{n}'s house": {'about': 'A house.', 'home_of': n} for n in ('Potter', 'Ron', 'Draconia', 'Bruce')},
                                               'the hall': {'about': 'A long hall.'}, 'the lake': {'about': 'Water.'}}))
    (w / 'state.json').write_text(json.dumps({'at': {n: 'the hall' for n in ('Potter', 'Ron', 'Draconia')}}))
    town.world = Places()
    return town


def acting(town):
    return [t for t in town.read if t.rstrip().endswith('One JSON object.')]


def test_talk_in_a_room_is_a_whole_turn_answered_aloud_and_kept_with_each_speaker(hall, monkeypatch):
    ron = hall.live('Ron')
    hall.after = {'view': {'view': 'Seen.', 'settled': []}, 'keep': {'memories': ['Potter came back to the hall on Sunday.']}}
    hall.world.say('Draconia', 'Weasley. You came.')
    hall.world.say('Potter', 'Pass the salt.')
    hall.will['Ron'] = [{'tool': 'respond', 'text': 'Here.'}]
    wake(ron)
    assert not (hall.dir / 'Ron/memory/views.jsonl').exists()       # the talk goes on
    monkeypatch.setattr('places.places.LULL', timedelta(0))
    hall.world.say('Potter', 'Thanks.')
    wake(ron)
    e = hall.world.log()[-2]
    assert (e['by'], e['kind'], e['text'], sorted(e['to'])) == ('Ron', 'say', 'Here.', ['Draconia', 'Potter'])
    assert {json.loads(ln)['of'] for ln in (hall.dir / 'Ron/memory/views.jsonl').read_text().splitlines()} == {'Draconia', 'Potter'}
    assert ron._recall('Potter came back to the hall on Sunday.', k=1)

    hall.world.letter('Draconia', ['Ron'], 'Do not sit by me.')
    hall.read.clear()
    wake(ron)
    prompt = acting(hall)[0]
    assert 'Draconia: “Weasley. You came.”' in prompt.partition('## Letters and talk between Draconia and me')[2]
    assert 'I: “Here.”' in prompt and 'Pass the salt' not in prompt.partition('## Letters and talk between Draconia and me')[2].partition('## What I have lately')[0]


def test_what_one_does_in_a_room_is_seen_there_and_remembered_as_done(hall):
    ron = hall.live('Ron')
    hall.world.say('Potter', 'Walk?')
    ron._world._backend = SimpleNamespace(chat=lambda *_a, **_k: json.dumps({'happened': [{'what': 'Ron put on his coat.', 'seen_by': ['Potter', 'Draconia']}]}))
    hall.will['Ron'] = [{'tool': 'do', 'what': 'put on my coat'}, {'tool': 'say', 'text': 'She can stay.', 'quietly_to': 'Potter'},
                        {'tool': 'go', 'to': 'the lake'}, {'tool': 'respond', 'text': 'Nobody hears this.'}]
    wake(ron)
    assert hall.world.take('Draconia')['text'].splitlines()[-2:] == ['Ron put on his coat.', 'Ron left.']
    assert hall.world.at('Ron') == 'the lake' and 'Nobody hears this.' not in str(hall.world.log())
    told = account(ron._load_reasoning_records()[-1])
    for there in ('Ron put on his coat.', 'I said, quietly to Potter: “She can stay.”', 'I went to the lake.'):
        assert there in told


def test_in_a_world_of_letters_nobody_is_told_of_rooms(town):
    potter = town.live('Potter')
    town.world.letter('Ron', ['Potter'], 'Hello?')
    town.will['Potter'] = [{'tool': 'go', 'to': 'the hall'}]
    wake(potter)
    assert '**go**' not in acting(town)[0] and 'there is no such thing for me to do' in acting(town)[1]


@pytest.fixture
def clock(monkeypatch):
    """`clock(text)` sets the time that calendars go by."""
    def at(text):
        monkeypatch.setattr('chat.own_calendar._now', lambda: datetime.fromisoformat(text))
    at('2027-01-03 12:00')
    return at


def agree(hall, person, *entries):
    """A letter from Potter, after which the model gives these entries."""
    hall.after = {'calendar': {'calendar': list(entries)}}
    hall.world.letter('Potter', [person.character_name], 'The lake at four?')
    wake(person)
    hall.after = {}
    hall.read.clear()


LAKE = {'at': '2027-01-03 16:00', 'what': 'The lake, with Potter.', 'will_be_there': ['Potter']}


def test_what_is_agreed_comes_back_at_its_time_whoever_else_has_written_since(hall, clock):
    """Ron agreed to meet Hermione at the station, and then had nothing that
    would have brought him there (first run, 2026-12-29)."""
    ron = hall.live('Ron')
    agree(hall, ron, LAKE, {'at': 'Sunday', 'what': 'No such time.'}, {'at': '2027-01-03 09:00', 'what': 'Long past.'})
    hall.after = {'calendar': {'calendar': [LAKE]}}
    hall.world.letter('Draconia', ['Ron'], 'Where is my book?')
    wake(ron)
    assert 'The lake, with Potter.' in acting(hall)[0]
    assert 'Long past.' not in acting(hall)[0] and 'No such time.' not in acting(hall)[0]
    ron._handle_tick()
    assert len(acting(hall)) == 1       # not before its time
    clock('2027-01-03 16:00')
    ron._handle_tick()
    ron._handle_tick()
    assert len(acting(hall)) == 2 and 'The lake, with Potter.\nI gave my word on this.' in acting(hall)[1]


def test_what_was_agreed_stays_on_the_calendar_until_it_is_called_off(hall, clock):
    """The model left 18 of Potter's 19 entries out of its answer, the first
    seminar among them, and he was not reminded of it (rehearsal, 2027-01-01)."""
    ron = hall.live('Ron')
    agree(hall, ron, LAKE)
    agree(hall, ron, {'at': '2027-01-04 09:00', 'what': 'Tea with Draconia.', 'will_be_there': []})
    hall.after = {'calendar': {'no_longer': [1], 'calendar': []}}
    hall.world.letter('Potter', ['Ron'], 'Not the lake, I am ill.')
    wake(ron)
    assert all(t in acting(hall)[0] for t in ('The lake, with Potter.', 'Tea with Draconia.'))
    hall.read.clear()
    hall.world.letter('Potter', ['Ron'], 'Another day.')
    wake(ron)
    assert 'The lake, with Potter.' not in acting(hall)[0] and 'Tea with Draconia.' in acting(hall)[0]


def test_what_has_reached_one_comes_before_anything_of_ones_own(hall, clock):
    """Draconia read on for nine minutes beside Ron, who was talking to her:
    an entry of her calendar had come before what he said."""
    ron = hall.live('Ron')
    agree(hall, ron, LAKE)
    hall.world.letter('Potter', ['Ron'], 'I shall be late.')
    hall.world.letter('Hermione', ['Ron'], 'Have you my book?')
    clock('2027-01-03 16:00')
    ron._handle_tick()
    came = [next(w for w in ('I gave my word on this.', 'Have you my book?', 'I shall be late.') if w in t) for t in acting(hall)]
    assert came == ['I shall be late.', 'Have you my book?', 'I gave my word on this.']


@pytest.mark.parametrize('potter_is_there', [True, False])
def test_a_quarter_of_an_hour_later_one_is_told_only_of_somebody_who_is_missing(hall, clock, potter_is_there):
    ron = hall.live('Ron')
    agree(hall, ron, LAKE)
    clock('2027-01-03 16:00')
    hall.will['Ron'] = [{'tool': 'go', 'to': 'the lake'}, {'tool': 'respond', 'text': ''}]
    ron._handle_tick()
    if potter_is_there:
        hall.world.go('Potter', 'the lake')
        wake(ron)       # he sees him come
    hall.read.clear()
    clock('2027-01-03 16:14')
    ron._handle_tick()
    assert acting(hall) == []
    clock('2027-01-03 16:15')
    ron._handle_tick()
    ron._handle_tick()
    assert ['I do not see Potter here.' in t for t in acting(hall)] == ([] if potter_is_there else [True])


def test_what_the_school_put_there_stays_the_schools_and_a_file_that_cannot_be_read_is_not_lost(hall, clock):
    from chat.own_calendar import enter
    ron, folder = hall.live('Ron'), hall.dir / 'Ron/memory'
    enter(folder, '2027-01-04 10:00', 'Seminar, in the hall.', by='Hogsworth')
    agree(hall, ron, {'at': '2027-01-04 10:00', 'what': 'Seminar, in the hall.', 'will_be_there': []}, LAKE)
    clock('2027-01-04 10:00')
    ron._handle_tick()      # the lake, late
    ron._handle_tick()
    lake, seminar = acting(hall)
    assert 'I gave my word' in lake and 'Seminar, in the hall.' in seminar and 'I gave my word' not in seminar.partition('## Now')[2]
    (folder / 'calendar.yaml').write_text('- at: 2027-01-09\n  text: [half a')
    agree(hall, ron, LAKE)
    assert (folder / 'calendar.yaml').read_text() == '- at: 2027-01-09\n  text: [half a'


def test_whoever_does_something_that_takes_them_elsewhere_is_there(hall):
    """Five of six sat down in a train and were still in the station when it
    left (rehearsal, 2026-12-29)."""
    ron = hall.live('Ron')
    hall.world.say('Potter', 'Walk?')
    ron._world._backend = SimpleNamespace(chat=lambda *_a, **_k: json.dumps({'goes_to': 'the lake', 'happened': []}))
    hall.will['Ron'] = [{'tool': 'do', 'what': 'sit down by the water'}, {'tool': 'respond', 'text': ''}]
    wake(ron)
    assert hall.world.at('Ron') == 'the lake'
    assert hall.world.take('Potter')['text'].splitlines()[-1] == 'Ron left.'
    assert 'I am here: the lake.' in acting(hall)[1]
