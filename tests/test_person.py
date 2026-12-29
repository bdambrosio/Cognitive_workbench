"""A character who is a person (chat.person): letters between two of them, from
one's turn to what the other makes of it, with only the model scripted."""
import json
import re
import sys
from datetime import timedelta
from pathlib import Path
from types import SimpleNamespace

import pytest
import yaml

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / 'src'))

from chat.person import PersonLoop, account  # noqa: E402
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

    def live(name):
        config = dict(SHEETS['characters'][name], setting=SHEETS['setting'], autonomy_enabled=True,
                      world_config={'world_name': str(tmp_path)})
        p = PersonLoop(name, config)
        p._post_turn_executor = SimpleNamespace(submit=lambda f, *a: f(*a))

        def chat(messages, **_k):
            text = '\n'.join(str(m['content']) for m in messages)
            here.read.append(text)
            if text.rstrip().endswith('One JSON object.'):
                will = here.will.get(name) or []
                return json.dumps({'thought': 'because', **(will.pop(0) if will else {'tool': 'respond', 'text': ''})})
            for prompt, sign in (('view', '"settled": ["<something'), ('keep', '"on_my_mind": [{')):
                if sign in text:
                    answer = here.after.get(prompt, {})
                    return json.dumps(answer if prompt == 'keep' else {n: answer for n in here.world.people})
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
