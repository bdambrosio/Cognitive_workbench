"""The turn viewer: what it rebuilds from the files, and what it must not show."""
import json
import subprocess
import sys
from pathlib import Path

SRC = Path(__file__).resolve().parents[1] / 'src'
sys.path.insert(0, str(SRC))

import turn_viewer as v


def _world(tmp_path):
    m = tmp_path / 'w' / 'Ann' / 'memory'
    m.mkdir(parents=True)
    turn = lambda n: {'turn_seq': n, 'ts': f'2026-12-27T10:0{n}:00+00:00', 'source': 'User', 'iters': 1,
                      'user_input': f'question {n}', 'working_log': '', 'raw_response': 'x', 'active_concerns': [],
                      'recall_hits': []}
    (m / 'reasoning_trace.jsonl').write_text('\n'.join(json.dumps(turn(n)) for n in (1, 2, 3, 4)))
    ev = lambda at, **k: json.dumps({'ts': f'2026-12-27T10:{at}+00:00', **k})
    (m / 'memories.jsonl').write_text('\n'.join([
        ev('01:10', event='write', note_id='Note_1', text='bread is on Monday', source_turn_seq=1),
        ev('02:10', event='write', note_id='Note_2', text='bread is on Tuesday', source_turn_seq=2),
        ev('02:11', event='superseded', note_id='Note_1', superseded_by='Note_2')]))
    return tmp_path / 'w'


def test_a_replaced_memory_is_there_before_it_was_replaced_and_not_after(tmp_path):
    people = v.load(_world(tmp_path))
    ann, private = people['Ann'], v.Private(people, [])
    assert 'bread is on Monday' in v.then_page(ann, 2, private) and 'Tuesday' not in v.then_page(ann, 2, private)
    assert 'bread is on Tuesday' in v.then_page(ann, 3, private) and 'Monday' not in v.then_page(ann, 3, private)


def test_the_prompt_of_a_later_step_keeps_what_stayed_and_drops_what_did_not():
    session = ('\nSYSTEM:\nrules\n\nUSER:\nlog:\nend\n\nASSISTANT:\n{}\n\n'
               'USER: [+9 chars; first 5 unchanged from previous iteration]\nstep one\nend\n\nASSISTANT:\n{}\n')
    assert [u for _, u in v.split_prompts(session)] == ['log:\nend', 'log:\nstep one\nend']


def test_a_world_whose_people_have_not_been_asked_is_refused(tmp_path):
    (tmp_path / 'jill_chat').mkdir()
    r = subprocess.run([sys.executable, str(SRC / 'turn_viewer.py'), str(tmp_path / 'jill_chat')],
                       capture_output=True, text=True, timeout=20)
    assert r.returncode and 'not shown yet' in r.stderr


def test_the_world_is_shown_as_it_stood_then_and_never_what_nobody_has_seen(tmp_path):
    w = _world(tmp_path)
    (w / 'world').mkdir()
    (w / 'world' / 'people.json').write_text(json.dumps({'Ann': 'the garden', 'Ben': 'the garden'}))
    (w / 'world' / 'hidden.md').write_text('a brass key in box three')
    local = lambda s: v.when(f'2026-12-27T10:{s}+00:00').replace(tzinfo=None).isoformat()
    move = {'by': 'Ann', 'what': '', 'who': [], 'moved': True, 'at': 'the attic', 'near': []}
    (w / 'world' / 'record.jsonl').write_text('\n'.join(json.dumps(x) for x in (
        {'id': 1, 'time': local('01:30'), 'by': 'Ann', 'place': 'the garden', 'what': 'Ann sang.', 'who': ['Ben']},
        {'id': 2, 'time': local('02:30'), **move})))
    then, now = v.page(w, {'who': 'Ann', 'turn': '2', 'view': 'world'}), v.page(w, {'view': 'world'})
    assert 'the attic' not in then and 'the attic' in now
    assert 'Ann 2</a>' in then.split('Ann sang.')[0].rsplit('<li>', 1)[1]     # sung during her second turn
    assert 'brass key' not in then + now


def test_a_concern_that_a_turn_was_not_shown_is_not_listed_as_hers_then(tmp_path):
    """Draconia's page listed concerns of her first day after they had ended (2026-12-27)."""
    m = tmp_path / 'w' / 'Ann' / 'memory'
    m.mkdir(parents=True)
    (m / 'reasoning_trace.jsonl').write_text('\n'.join(json.dumps(
        {'turn_seq': n, 'ts': f'2026-12-27T10:0{n}:00+00:00', 'source': 'User', 'iters': 1, 'user_input': 'x', 'working_log': '',
         'raw_response': 'x', 'recall_hits': [], 'prefix_trace_refs': [], 'orientation': '', 'active_concerns': [c]})
        for n, c in ((1, '[agent 0.40] Read the papers'), (2, '[agent 0.70] Mend the roof'))))
    then = v.page(tmp_path / 'w', {'who': 'Ann', 'turn': '2', 'view': 'then'})
    assert 'Mend the roof' in then and 'Read the papers' not in then


def test_nothing_marked_private_is_on_any_page_and_the_rest_still_is(tmp_path):
    w = tmp_path / 'w'
    turn = lambda n, **k: {'turn_seq': n, 'ts': f'2026-12-27T10:0{n}:00+00:00', 'source': 'sensor:surroundings', 'iters': 1,
                           'user_input': 'the band played', 'working_log': '', 'raw_response': '(no reply)', 'recall_hits': [],
                           'active_concerns': [], 'prefix_trace_refs': [], 'orientation': '', **k}
    act = lambda **a: '--- iter 1 ---\nACTION: ' + json.dumps({'tool': 'act', **a}) + '\n$step1: OK: done'
    files = {
        'Ann': ([turn(1, working_log=act(thought='openly', say='Lovely punch tonight.')),
                 turn(2, working_log=act(thought='SECRET reason', say='SECRET I sold the ring', private=True)),
                 turn(3, prefix_trace_refs=[2], orientation='## O\n- What is going on: SECRET told Ben of the ring',
                      working_log=act(thought='SECRET is out', say='Shall we dance again?')),
                 turn(4, source='Ben', user_input='SECRET answer from Ben', private=True, raw_response='SECRET reply')],
                [{'event': 'write', 'note_id': 'Note_1', 'text': 'SECRET I told Ben', 'source_turn_seq': 2}]),
        'Ben': ([turn(1),
                 turn(2, user_input='Ann: "SECRET I sold the ring" (marked private)'),
                 turn(3, recall_hits=['[Note_7] SECRET she sold it'], working_log=act(thought='SECRET poor Ann', do='bowed to Ann'))],
                [{'event': 'write', 'note_id': 'Note_7', 'text': 'SECRET she sold it', 'source_turn_seq': 2}])}
    for name, (turns, memories) in files.items():
        m = w / name / 'memory'
        m.mkdir(parents=True)
        (m / 'reasoning_trace.jsonl').write_text('\n'.join(map(json.dumps, turns)))
        (m / 'memories.jsonl').write_text('\n'.join(json.dumps({'ts': '2026-12-27T10:02:10+00:00', **e}) for e in memories))
        (m / 'model_reasoning.jsonl').write_text('\n'.join(json.dumps(
            {'output': json.dumps({'tool': 'act', 'thought': x, 'say': y}), 'reasoning': 'SECRET thinking'})
            for x, y in [('SECRET is out', 'Shall we dance again?')]))
    (w / 'world').mkdir()
    (w / 'world' / 'people.json').write_text(json.dumps({'Ann': 'the hall', 'Ben': 'the hall'}))
    entry = lambda i, what, **k: json.dumps({'id': i, 'time': f'2026-12-27T10:0{i}:00+00:00', 'by': 'Ann', 'place': 'the hall',
                                             'who': ['Ann', 'Ben'], 'what': what, **k})
    (w / 'world' / 'record.jsonl').write_text('\n'.join([
        entry(1, 'Ann: "Lovely punch tonight."'), entry(2, 'Ann: "SECRET I sold the ring"', private=True),
        entry(3, 'Ann: "Shall we dance again?"')]) + '\n')

    pages = [v.page(w, q) for q in (
        {'view': 'world'}, *({'who': n, 'turn': str(s), 'view': view} for n, last in (('Ann', 4), ('Ben', 3))
                             for s in range(1, last + 1) for view in ('turn', 'then', 'world')),
        {'who': 'Ann', 'view': 'memory', 'id': 'Note_1'}, {'who': 'Ben', 'view': 'memory', 'id': 'Note_7'})]

    assert not [i for i, x in enumerate(pages) if 'SECRET' in x]
    assert pages[0].count('something private') >= 1
    assert 'Lovely punch tonight.' in v.page(w, {'who': 'Ann', 'turn': '1'})
    assert 'Shall we dance again?' in v.page(w, {'who': 'Ann', 'turn': '3'})
    assert 'Shall we dance again?' in pages[0]
