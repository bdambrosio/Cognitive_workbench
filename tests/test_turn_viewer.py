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
    ann = v.load(_world(tmp_path))['Ann']
    assert 'bread is on Monday' in v.then_page(ann, 2) and 'Tuesday' not in v.then_page(ann, 2)
    assert 'bread is on Tuesday' in v.then_page(ann, 3) and 'Monday' not in v.then_page(ann, 3)


def test_the_prompt_of_a_later_step_keeps_what_stayed_and_drops_what_did_not():
    session = ('\nSYSTEM:\nrules\n\nUSER:\nlog:\nend\n\nASSISTANT:\n{}\n\n'
               'USER: [+9 chars; first 5 unchanged from previous iteration]\nstep one\nend\n\nASSISTANT:\n{}\n')
    assert [u for _, u in v.split_prompts(session)] == ['log:\nend', 'log:\nstep one\nend']


def test_the_world_whose_people_have_not_agreed_yet_is_refused(tmp_path):
    (tmp_path / 'draconia_chat').mkdir()
    r = subprocess.run([sys.executable, str(SRC / 'turn_viewer.py'), str(tmp_path / 'draconia_chat')],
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
