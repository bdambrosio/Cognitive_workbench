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


def test_a_world_whose_people_have_not_been_asked_is_refused(tmp_path):
    (tmp_path / 'jill_chat').mkdir()
    r = subprocess.run([sys.executable, str(SRC / 'turn_viewer.py'), str(tmp_path / 'jill_chat')],
                       capture_output=True, text=True, timeout=20)
    assert r.returncode and 'not shown yet' in r.stderr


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


def test_a_letter_can_be_followed_from_the_turn_that_wrote_it_to_what_it_changed(tmp_path):
    """What each makes of the others was not stored with a turn, so a changed
    view could not be traced to the letter that changed it."""
    w = _world(tmp_path)
    ann = w / 'Ann' / 'memory'
    letter = {'id': 1, 'time': '2026-12-27T10:00:30+00:00', 'by': 'Ben', 'kind': 'letter', 'to': ['Ann'], 'text': 'question 2'}
    (w / 'world').mkdir()
    (w / 'world' / 'people.json').write_text(json.dumps({'people': {'Ann': 'in Bath', 'Ben': 'in York'}, 'others': []}))
    (w / 'world' / 'log.jsonl').write_text(json.dumps(letter) + '\n' + json.dumps({**letter, 'id': 2, 'text': 'nobody has read this'}))
    (w / 'world' / 'seen').mkdir()
    (w / 'world' / 'seen' / 'Ann.json').write_text(json.dumps({'id': 1, 'turns': []}))
    ben = w / 'Ben' / 'memory'
    ben.mkdir(parents=True)
    (ben / 'reasoning_trace.jsonl').write_text(json.dumps(
        {'turn_seq': 7, 'ts': '2026-12-27T10:00:40+00:00', 'source': 'Ben', 'autonomous': True, 'iters': 2, 'user_input': 'Ann', 'raw_response': 'Done.',
         'recall_hits': [], 'active_concerns': [],
         'working_log': '--- iter 1 ---\nACTION: {"thought": "I miss her.", "tool": "write", "to": "Ann", "text": "question 2"}\n$step1: OK: sent'}))
    turns = [json.loads(ln) for ln in (ann / 'reasoning_trace.jsonl').read_text().splitlines()]
    (ann / 'reasoning_trace.jsonl').write_text('\n'.join(json.dumps({**t, 'source': 'Ben'}) for t in turns))
    (ann / 'views.jsonl').write_text(json.dumps({'ts': '2026-12-27T10:02:20+00:00', 'turn_seq': 2, 'of': 'Ben', 'before': 'He is cold.', 'view': 'He is shy.',
                                                 'settled_before': '', 'settled': '- We meet on Sunday.'}))

    hers = v.page(w, {'who': 'Ann', 'turn': '2'})
    assert 'Ben 7</a>' in hers and 'letter from Ben' in hers
    assert '<del>He is cold.</del>' in hers and '+ He is shy.' in hers and '+ - We meet on Sunday.' in hers
    assert 'He is shy.' not in v.page(w, {'who': 'Ann', 'turn': '1'}) + v.page(w, {'who': 'Ann', 'turn': '2', 'view': 'then'})
    assert 'He is shy.' in v.page(w, {'who': 'Ann', 'turn': '3', 'view': 'then'})
    assert 'I miss her.' in v.page(w, {'who': 'Ben', 'turn': '7'})
    everything = v.page(w, {'view': 'world'})
    assert everything.count('not yet read') == 1 and 'not yet read' in everything.split('nobody has read this')[0]


def test_a_world_from_before_the_restart_can_still_be_opened(tmp_path):
    w = _world(tmp_path)
    (w / 'world').mkdir()
    (w / 'world' / 'people.json').write_text(json.dumps({'Ann': 'the garden'}))
    assert 'question 3' in v.page(w, {'who': 'Ann', 'turn': '3'})


def _group(tmp_path):
    """Ann's piece, approved by Cal, worked on, reported and checked by Ben."""
    w = _world(tmp_path)
    (w / 'world').mkdir()
    (w / 'world' / 'people.json').write_text(json.dumps({'people': dict.fromkeys(('Ann', 'Ben', 'Cal', 'Dee'), 'a desk'), 'others': []}))
    (w / 'world' / 'group.json').write_text(json.dumps({'director': 'Dee', 'adviser': 'Cal'}))
    board = v.Board(v.Places(w / 'world'))
    board.post('Dee', 'goal', 'How is bread made?')
    board.post('Ann', 'proposal', 'Nobody knows yet.', serves=1, question='How hot is the oven?', finished='a figure', hours=1)
    board.post('Cal', 'decision', 'Go ahead.', about=2, verdict='approve')
    board.add_time(2, 'Ann', v.datetime.now(), 600)
    board.post('Ann', 'report', 'It is 230 degrees.', to=['Ben'], about=2)
    board.post('Ben', 'check', 'I measured it too.', about=4, verdict='confirmed')
    board.world._add({'by': 'Dee', 'kind': 'letter', 'to': ['Ben'], 'text': 'Come on Monday.'})
    (w / 'shared' / 'pieces' / '2').mkdir(parents=True)
    (w / 'shared' / 'pieces' / '2' / 'notebook.md').write_text('oven opened at noon')
    return w


def test_the_board_shows_a_piece_with_its_decision_report_check_and_files(tmp_path):
    shown = v.page(_group(tmp_path), {'view': 'board'}).split('id="e1"')[1]
    order = [shown.index(x) for x in ('id="e2"', 'notebook.md', 'id="e3"', 'id="e4"', 'id="e5"')]
    assert order == sorted(order) and 'done, 0.2 of 1 hours used' in shown


def test_the_traffic_of_two_people_is_only_what_passed_between_them(tmp_path):
    w, day = _group(tmp_path), f'{v.datetime.now():%Y-%m-%d}'
    seen = lambda **q: [x in v.page(w, {'view': 'traffic', 'day': day, **q}) for x in ('Go ahead.', 'I measured it too.', 'Come on Monday.')]
    assert seen() == [True, True, True]
    assert seen(show='Ann,Ben') == [False, True, False]
    assert seen(show='Ben') == [False, True, True]
    assert seen(piece='2') == [True, True, False]


def test_only_files_of_the_group_are_shown(tmp_path):
    w = _group(tmp_path)
    assert 'oven opened at noon' in v.page(w, {'view': 'file', 'name': 'pieces/2/notebook.md'})
    assert 'bread is on Monday' not in v.page(w, {'view': 'file', 'name': '../Ann/memory/memories.jsonl'})
