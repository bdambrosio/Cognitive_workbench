"""The rules of the working group's board: what is refused, and what becomes of a
piece of work. They are what the group relies on instead of being told."""
import json
import sys
import threading
from datetime import datetime
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from places.board import Board  # noqa: E402
from places.places import Cannot, Places  # noqa: E402

PROMISE = {'question': 'Which?', 'finished': 'A table.', 'hours': 1}


@pytest.fixture
def board(tmp_path):
    (tmp_path / 'people.json').write_text(json.dumps({'people': {n: n for n in ('Bruce', 'Margaret', 'Ines', 'Tomas')}}))
    (tmp_path / 'group.json').write_text(json.dumps({'director': 'Bruce', 'adviser': 'Margaret'}))
    b = Board(Places(tmp_path))
    b.post('Bruce', 'goal', 'The whole')      # entry 1
    return b


def letters(board, name):
    return [e for e in board.world.log() if name in e['to']]


def approved(board, **more):
    n = board.post('Ines', 'proposal', 'Why now', serves=1, **PROMISE)['id']
    board.post('Margaret', 'decision', 'Go on', about=n, verdict='approve', **more)
    return n


def test_a_proposal_has_to_name_an_open_goal_entry(board):
    with pytest.raises(Cannot, match='serves'):
        board.post('Ines', 'proposal', 'Why now', **PROMISE)
    note = board.post('Ines', 'note', 'Something')['id']
    with pytest.raises(Cannot, match='not a goal entry'):
        board.post('Ines', 'proposal', 'Why now', serves=note, **PROMISE)
    part = board.post('Ines', 'goal', 'A part', serves=1)['id']
    board.post('Margaret', 'note', 'Settled', about=part, status='closed')
    with pytest.raises(Cannot, match='closed'):
        board.post('Ines', 'proposal', 'Why now', serves=part, **PROMISE)


def test_a_part_that_somebody_contradicts_stands_beside_the_other(board):
    part = board.post('Ines', 'goal', 'Seen so', serves=1)['id']
    board.post('Tomas', 'goal', 'Seen otherwise', serves=1, about=part, status='contradicted')
    board.post('Ines', 'proposal', 'Why now', serves=part, **PROMISE)
    assert 'CONTRADICTED by Tomas' in board.index()


def test_a_piece_goes_from_proposal_to_checked_result(board):
    n = approved(board, hours=0.5)
    assert board.piece_of('Ines')['state'] == 'approved'
    board.add_time(n, 'Ines', datetime.now(), 1800)
    assert board.piece_of('Ines')['state'] == 'time is up'
    board.post('Margaret', 'decision', 'A little more', about=n, verdict='more time', hours=0.25)
    assert board.piece_of('Ines')['state'] == 'approved'
    with pytest.raises(Cannot, match='to check it'):
        board.post('Ines', 'report', 'Done', about=n)
    r = board.post('Ines', 'report', 'Done', to=['Tomas'], about=n)['id']
    assert board.piece_of('Ines') is None
    with pytest.raises(Cannot, match='somebody else'):
        board.post('Ines', 'check', 'It is right', about=r, verdict='confirmed')
    assert board.piece(n)['state'] == 'reported, not checked yet'
    board.post('Tomas', 'check', 'I opened the script', about=r, verdict='confirmed')
    assert board.piece(n)['state'] == 'done'


def test_only_those_named_are_woken_and_a_decision_goes_to_whom_it_is_about(board):
    board.post('Tomas', 'note', 'For whoever reads it')
    assert board.world.log() == []
    n = approved(board)
    assert [e['entry'] for e in letters(board, 'Margaret')] == [n] and len(letters(board, 'Ines')) == 1 and not letters(board, 'Tomas')


def test_a_member_cannot_decide_or_hold_two_pieces(board):
    n = board.post('Ines', 'proposal', 'Why now', serves=1, **PROMISE)['id']
    with pytest.raises(Cannot, match='decide'):
        board.post('Tomas', 'decision', 'Yes', about=n, verdict='approve')
    with pytest.raises(Cannot, match='replaced'):
        board.post('Ines', 'proposal', 'Another', serves=1, **PROMISE)
    board.post('Margaret', 'decision', 'Too vague', about=n, verdict='send back')
    m = board.post('Ines', 'proposal', 'Better', serves=1, about=n, status='replaced', **PROMISE)['id']
    board.post('Margaret', 'decision', 'Yes', about=m, verdict='approve')
    assert board.piece_of('Ines')['proposal']['id'] == m
    with pytest.raises(Cannot, match='first'):
        board.post('Ines', 'proposal', 'A third', serves=1, about=m, status='replaced', **PROMISE)


def test_the_adviser_can_give_somebody_a_piece(board):
    with pytest.raises(Cannot, match='only'):
        board.post('Ines', 'proposal', 'For you', serves=1, worker='Tomas', **PROMISE)
    n = board.post('Margaret', 'proposal', 'For you', serves=1, worker='Tomas', **PROMISE)['id']
    assert board.piece_of('Tomas')['state'] == 'approved' and board.piece(n)['allowed'] == 1 and letters(board, 'Tomas')


def reported(board):
    n = approved(board)
    return n, board.post('Ines', 'report', 'Done', to=['Tomas'], about=n)['id']


def test_a_piece_is_done_by_a_check_and_by_nothing_else(board):
    """In two trials a member marked a piece as done; once it was Ruth's own, unchecked."""
    n = approved(board)
    for kind, more in (('report', {'to': ['Tomas']}), ('note', {})):
        with pytest.raises(Cannot, match='check'):
            board.post('Ines', kind, 'Done', about=n, status='done', **more)
    with pytest.raises(Cannot, match='check'):
        board.post('Margaret', 'note', 'Done', about=n, status='done')
    assert board.piece(n)['state'] == 'approved'


def test_what_others_say_about_a_piece_does_not_take_it_out_of_the_workers_hands(board):
    n = approved(board)
    board.post('Tomas', 'note', 'I doubt it', about=n, status='contradicted')
    assert board.piece_of('Ines')['state'] == 'approved' and 'contradicted' in board.index()
    for by in ('Tomas', 'Ines'):
        with pytest.raises(Cannot, match='Margaret'):
            board.post(by, 'note', 'Away with it', about=n, status='closed')
    board.post('Margaret', 'note', 'Not needed any more', about=n, status='closed')
    assert board.piece_of('Ines') is None


def test_somebody_has_one_piece_to_do_and_it_is_the_one_in_hand(board):
    sent_back = board.post('Ines', 'proposal', 'Why now', serves=1, **PROMISE)['id']
    board.post('Margaret', 'decision', 'Too vague', about=sent_back, verdict='send back')
    given = board.post('Margaret', 'proposal', 'For you', serves=1, worker='Ines', **PROMISE)['id']
    assert board.piece_of('Ines')['proposal']['id'] == given
    with pytest.raises(Cannot, match='in hand'):
        board.post('Margaret', 'decision', 'After all', about=sent_back, verdict='approve')
    board.post('Ines', 'report', 'Done', to=['Tomas'], about=given)
    board.post('Margaret', 'decision', 'After all', about=sent_back, verdict='approve')
    with pytest.raises(Cannot, match='in hand'):
        board.post('Margaret', 'decision', 'Go on with it', about=given, verdict='more time', hours=1)


@pytest.mark.parametrize('by, kind, fields', [
    ('Margaret', 'decision', {'about': 2}), ('Margaret', 'decision', {'about': 2, 'verdict': ['approve']}),
    ('Ines', 'proposal', {'serves': 1, **PROMISE, 'question': ['a', 'b']}), ('Ines', 'proposal', {'serves': 1, **PROMISE, 'finished': {'a': 1}}),
    ('Ines', 'note', {'about': 2, 'status': ['done']}), ('Ines', 'note', {'to': [['Tomas']]}), ('Ines', 'note', {'to': {'Tomas': 1}})])
def test_an_entry_that_could_not_be_read_afterwards_is_refused(board, by, kind, fields):
    board.post('Tomas', 'proposal', 'Why now', serves=1, **PROMISE)
    with pytest.raises(Cannot):
        board.post(by, kind, 'Interesting.', **fields)
    assert len(board.entries()) == 2 and board.index()


def test_of_two_approvals_at_once_one_counts(board):
    n = board.post('Ines', 'proposal', 'Why now', serves=1, **PROMISE)['id']
    both, refused, piece = threading.Barrier(2), [], board.piece

    def seen_by_both(*a):
        found = piece(*a)
        try:
            both.wait(0.5)
        except threading.BrokenBarrierError:
            pass
        return found
    board.piece = seen_by_both

    def approve(by):
        try:
            board.post(by, 'decision', 'Yes', about=n, verdict='approve')
        except Cannot as e:
            refused.append(e)
    two = [threading.Thread(target=approve, args=(by,)) for by in ('Bruce', 'Margaret')]
    [t.start() for t in two], [t.join() for t in two]
    board.piece = piece
    assert len(refused) == 1 and board.piece(n)['allowed'] == 1


def test_a_goal_entry_is_ended_by_whoever_put_it_up_or_those_who_decide_and_the_goal_itself_by_the_director(board):
    part = board.post('Ines', 'goal', 'A part', serves=1)['id']
    for by, about, status in (('Tomas', part, 'closed'), ('Ines', 1, 'done'), ('Margaret', 1, 'closed')):
        with pytest.raises(Cannot, match='goal entry'):
            board.post(by, 'note', 'Over', about=about, status=status)
    board.post('Tomas', 'note', 'I see it otherwise', about=part, status='contradicted')
    board.post('Ines', 'note', 'Settled', about=part, status='done')
    board.post('Ines', 'proposal', 'Why now', serves=1, **PROMISE)
    board.post('Bruce', 'note', 'We stop here', about=1, status='closed')


def test_a_decision_says_one_thing(board):
    n = board.post('Ines', 'proposal', 'Why now', serves=1, **PROMISE)['id']
    with pytest.raises(Cannot, match='status'):
        board.post('Margaret', 'decision', 'Yes and no', about=n, verdict='approve', status='closed')
    assert board.piece(n)['state'] == 'waiting for a decision'


def test_whoever_has_a_piece_is_told_when_it_is_ended(board):
    n = approved(board)
    board.post('Margaret', 'note', 'No longer wanted', about=n, status='closed')
    assert letters(board, 'Ines')[-1]['text'].endswith('No longer wanted')


def test_those_who_decide_can_put_another_piece_in_the_place_of_one_in_hand(board):
    n = approved(board)
    with pytest.raises(Cannot, match='in hand'):
        board.post('Margaret', 'proposal', 'This first', serves=1, worker='Ines', **PROMISE)
    other = board.post('Margaret', 'proposal', 'This instead', serves=1, worker='Ines', about=n, status='replaced', **PROMISE)['id']
    assert board.piece(n)['state'] == 'replaced' and board.piece_of('Ines')['proposal']['id'] == other


def test_an_entry_that_was_cut_short_stops_nobody_and_the_next_one_is_whole(board):
    """A line is half written while another reads, or for good after a crash."""
    with open(board.world.dir / 'board.jsonl', 'a') as f:
        f.write('{"id": 2, "text": "I have fou')
    assert [e['id'] for e in board.entries()] == [1]
    board.post('Ines', 'note', 'Here')
    assert [e['text'] for e in board.entries()] == ['The whole', 'Here']
