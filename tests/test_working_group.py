"""A member of the working group at a piece of work: what a sitting begins from,
how it ends, and what is kept of it. Only the model is scripted."""
import json
import sys
import time
from datetime import datetime, timedelta
from pathlib import Path
from types import SimpleNamespace

import pytest
import yaml

ROOT = Path(__file__).resolve().parent.parent
sys.path[:0] = [str(ROOT / 'src'), str(ROOT)]

import working_group  # noqa: E402

SHEETS = yaml.safe_load((ROOT / 'scenarios/working_group.yaml').read_text())


@pytest.fixture
def group(tmp_path, monkeypatch):
    """Ines, with an approved piece of an hour (entry 2). Each action in
    `group.will` is taken in turn; `group.read` holds every request."""
    monkeypatch.setattr(working_group, 'SCENARIOS', tmp_path)
    working_group.new('w', SHEETS['world'])
    monkeypatch.setenv('CW_PLACES', str(tmp_path / 'w' / 'world'))
    from core.extensions.working_group import WorkingGroup
    ines = WorkingGroup('Ines', dict(SHEETS['characters']['Ines'], setting=SHEETS['setting'], autonomy_enabled=True,
                                     world_config={'world_name': str(tmp_path / 'w')}))
    ines._post_turn_executor = SimpleNamespace(submit=lambda f, *a: f(*a))
    here = SimpleNamespace(will=[], read=[], ines=ines, board=ines._board, shared=tmp_path / 'w' / 'shared', before_step=lambda: None)

    def chat(messages, **_k):
        text = '\n'.join(str(m['content']) for m in messages)
        here.read.append(text)
        if text.rstrip().endswith('One JSON object.'):
            here.before_step()
            return json.dumps({'thought': 'because', **(here.will.pop(0) if here.will else {'tool': 'respond', 'text': ''})})
        return json.dumps({'handoff': 'Written from what happened.'} if '"handoff"' in text else {})
    monkeypatch.setattr(ines.backend, 'chat', chat)
    here.board.post('Ines', 'proposal', 'It decides the rest.', serves=1, question='Do old facts come back?', finished='A table of ten cases.', hours=1)
    here.board.post('Margaret', 'decision', 'Yes, but count the cases first.', about=2, verdict='approve')
    while ines._world.take('Ines'):
        pass
    here.steps = lambda: [t for t in here.read if t.rstrip().endswith('One JSON object.')]
    here.handoff = lambda: (here.shared / 'pieces/2/handoff.md').read_text()
    return here


def test_a_sitting_begins_from_all_that_made_the_piece_approved_and_all_that_was_found(group):
    group.will = [{'tool': 'exec-script', 'script': 'echo found 7 of 10'},
                  {'tool': 'record', 'kind': 'negative', 'text': 'Old facts came back in 7 of 10 cases.', 'runs': [1]},
                  {'tool': 'yield', 'next': 'Now the other model.'}]
    group.ines._handle_tick()
    group.read.clear()
    group.ines._handle_tick()
    for needed in ('A table of ten cases.', 'Yes, but count the cases first.', 'decision, from Margaret', 'How should a long-lived agent',
                   'Old facts came back in 7 of 10 cases.', 'Now the other model.', 'minutes are left', 'run 1, exec-script'):
        assert needed in group.steps()[0], needed


def test_when_the_hour_is_up_the_handoff_is_kept_first_and_then_only_the_report_is_left(group):
    group.board.add_time(2, 'Ines', datetime.now(), 3599.7)
    group.before_step = lambda: time.sleep(0.4)
    group.will = [{'tool': 'look'}, {'tool': 'yield', 'next': 'Seven cases are done, three are not.'}]
    group.ines._handle_tick()
    assert 'time for this piece is used up' not in group.steps()[0] and 'time for this piece is used up' in group.steps()[1]
    assert 'Seven cases are done' in group.handoff()

    group.read.clear()
    group.will = [{'tool': 'fetch-text', 'url': 'http://x'}, {'tool': 'exec-script', 'script': 'echo 7 of 10 > table.txt'},
                  {'tool': 'board', 'op': 'post', 'kind': 'report', 'about': 2, 'to': ['Tomas'], 'text': 'Seven of ten.'}]
    group.ines._handle_tick()
    assert 'Seven cases are done' in group.steps()[0] and 'not available in this turn' in group.steps()[1]
    assert group.board.piece(2)['state'] == 'reported, not checked yet'


def test_somebody_who_goes_on_after_the_time_is_stopped_and_nothing_is_lost(group):
    group.board.add_time(2, 'Ines', datetime.now(), 3599.7)
    group.before_step = lambda: time.sleep(0.4)
    group.will = [{'tool': 'look'}] * 12
    group.ines._handle_tick()
    assert len(group.steps()) < 8 and 'Written from what happened.' in group.handoff()


def test_a_call_to_a_seminar_breaks_off_a_sitting_and_the_work_goes_on_afterwards(group):
    group.before_step = lambda: len(group.steps()) == 2 and group.ines._world._add(
        {'by': 'Tomas', 'kind': 'letter', 'call': True, 'to': ['Ines'], 'text': 'Please come to The seminar room now.'})
    group.will = [{'tool': 'look'}] * 2
    group.ines._handle_tick()
    assert len(group.steps()) == 2 and 'Written from what happened.' in group.handoff()
    group.read.clear()
    group.ines._handle_tick()
    first, second = group.steps()
    assert 'A letter from Tomas:\nPlease come to The seminar room now.' in first.partition('## Now')[2]
    assert '## Now\nIt is my time to go on' in second and 'Written from what happened.' in second


def test_a_figure_that_no_run_shows_does_not_get_into_the_notebook(group):
    group.will = [{'tool': 'exec-script', 'script': 'echo 7'}, {'tool': 'record', 'kind': 'result', 'text': 'It was 8 of them.', 'runs': [1]}]
    group.ines._handle_tick()
    assert 'not in the output of the runs named: 8' in group.steps()[-1] and not (group.shared / 'pieces/2/notebook.md').exists()


def test_a_script_sees_the_group_s_folder_and_not_the_rest_of_the_project(group):
    group.will = [{'tool': 'exec-script', 'script': f'ls {ROOT}/scenarios {ROOT}/CLAUDE.md; ls {group.shared}; touch {group.shared}/members/Tomas_was_here; echo mine > a.txt'}]
    group.ines._handle_tick()
    out = (group.shared / 'pieces/2/runs/001.txt').read_text()
    assert 'jill-chat.yaml' not in out and 'pieces' in out
    assert (group.shared / 'pieces/2/a.txt').read_text() == 'mine\n' and not (group.shared / 'members/Tomas_was_here').exists()


def test_what_a_first_sitting_finished_can_be_reported_in_it_and_found_again_afterwards(group):
    """Mikko's report was refused in his first sitting; he then looked for his
    results outside it, found no such folder, and withdrew them as made up."""
    group.will = [{'tool': 'exec-script', 'script': 'echo ten of ten > result.txt'},
                  {'tool': 'board', 'op': 'post', 'kind': 'report', 'about': 2, 'to': ['Tomas'], 'text': 'Ten of ten.'}]
    group.ines._handle_tick()
    assert group.board.piece(2)['state'] == 'reported, not checked yet'

    group.ines._world._add({'by': 'Tomas', 'kind': 'letter', 'to': ['Ines'], 'text': 'How many was it?'})
    group.read.clear()
    group.will = [{'tool': 'exec-script', 'script': 'cat pieces/2/result.txt; echo changed > pieces/2/result.txt'}]
    group.ines._handle_tick()
    assert 'ten of ten' in group.steps()[1]
    assert (group.shared / 'pieces/2/result.txt').read_text() == 'ten of ten\n'


def test_a_report_on_a_piece_that_nobody_has_sat_down_to_is_refused(group):
    """Dev proposed a piece, and reported it done in the same turn, a minute later."""
    group.board.post('Margaret', 'decision', 'Not this.', about=2, status='closed')
    group.ines._world._add({'by': 'Tomas', 'kind': 'letter', 'to': ['Ines'], 'text': 'What will you do now?'})
    group.before_step = lambda: len(group.steps()) == 2 and group.board.post('Margaret', 'decision', 'Yes.', about=5, verdict='approve')
    group.will = [{'tool': 'board', 'op': 'post', 'kind': 'proposal', 'serves': 1, 'question': 'Why?', 'finished': 'A page.', 'hours': 1, 'text': 'Now.'},
                  {'tool': 'board', 'op': 'post', 'kind': 'report', 'about': 5, 'to': ['Tomas'], 'text': 'Done already.'}]
    group.ines._handle_tick()
    assert group.board.piece(5)['state'] == 'approved' and 'not had a sitting' in group.steps()[2]


def test_all_that_has_come_is_taken_in_at_once_and_a_letter_is_answered_only_by_writing(group):
    world = group.ines._world
    for by, text in (('Tomas', 'Which index do you need?'), ('Ruth', 'Thank you.'), ('Tomas', 'And by when?')):
        world.letter(by, ['Ines'], text)
    group.will = [{'tool': 'write', 'to': 'Tomas', 'text': 'By entity, tonight.'}, {'tool': 'respond', 'text': 'That is settled.'},
                  {'tool': 'yield', 'next': 'Go on.'}]
    group.ines._handle_tick()
    came = group.steps()[0].partition('## Now')[2]
    assert all(t in came for t in ('Which index do you need?', 'Thank you.', 'And by when?'))
    assert 'It is my time to go on' in group.steps()[2]      # the sitting comes next, not another letter
    assert [(e['to'], e['text']) for e in world.log() if e['by'] == 'Ines' and not e.get('entry')] == [(['Tomas'], 'By entity, tonight.')]


def test_a_report_is_refused_while_there_is_no_result_that_others_can_open(group):
    """Tomas's table was in a private note, and his report was confirmed all the same."""
    report = {'tool': 'board', 'op': 'post', 'kind': 'report', 'about': 2, 'to': ['Tomas'], 'text': 'Done.'}
    group.will = [{'tool': 'exec-script', 'script': 'echo 7'}, {'tool': 'record', 'kind': 'result', 'text': 'It was 7.', 'runs': [1]}, report,
                  {'tool': 'exec-script', 'script': 'echo 7 > table.txt'}, report]
    group.ines._handle_tick()
    assert 'There is no result in the folder' in group.steps()[3]
    assert group.board.piece(2)['state'] == 'reported, not checked yet'


def test_an_approval_leads_straight_to_the_sitting_and_other_things_come_first_without_work_on_the_piece(group):
    """The members did 72% of their work outside its sittings, mostly in the turn that brought the approval."""
    propose = dict(serves=1, question='Why?', finished='A page.', hours=1)
    group.board.post('Margaret', 'decision', 'Not this.', about=2, status='closed')
    group.ines._world.take('Ines')
    n = group.board.post('Ines', 'proposal', 'Now.', **propose)['id']
    group.board.post('Margaret', 'decision', 'Yes, go on.', about=n, verdict='approve')
    group.ines._handle_tick()
    assert 'It is my time to go on' in group.steps()[0] and 'Yes, go on.' in group.steps()[0]

    group.read.clear()
    group.ines._world.letter('Tomas', ['Ines'], 'Which index do you need?')
    group.ines._handle_tick()
    first, second = group.steps()
    assert 'Which index do you need?' in first and f'Entry {n} is mine and approved. I do not work on it now.' in first
    assert 'It is my time to go on' in second and 'I do not work on it now' not in second


# ---- a sitting, however it ends ----
RUN = {'tool': 'exec-script', 'script': 'echo found 7 of 10'}


def fails_at(group, step, error=RuntimeError('the model is gone'), for_good=False):
    """The model fails at this step of the turn and, `for_good`, ever after."""
    answer = group.ines.backend.chat

    def chat(messages, **k):
        if len(group.steps()) >= step - 1 and (for_good or str(messages[-1]['content']).rstrip().endswith('One JSON object.')):
            raise error
        return answer(messages, **k)
    group.ines.backend.chat = chat


def test_what_was_done_is_handed_on_when_the_model_fails_in_the_middle(group):
    group.will = [RUN]
    fails_at(group, 2)
    group.ines._handle_tick()
    assert 'Written from what happened.' in group.handoff()


def test_what_was_done_is_handed_on_when_the_sitting_ends_without_a_word(group):
    group.will = [RUN, {'tool': 'respond', 'text': ''}]
    group.ines._handle_tick()
    assert 'Written from what happened.' in group.handoff()


def test_what_was_done_is_handed_on_when_the_turn_breaks_off(group, monkeypatch):
    group.will = [RUN]
    note = group.ines._note_before_step
    monkeypatch.setattr(group.ines, '_note_before_step', lambda: 1 / 0 if len(group.steps()) == 1 else note())
    group.ines._handle_tick()
    assert 'Written from what happened.' in group.handoff()


def test_the_last_handoff_is_not_lost_when_a_new_one_cannot_be_written(group):
    group.will = [RUN, {'tool': 'yield', 'next': 'Seven cases are done, three are not.'}]
    group.ines._handle_tick()
    group.read.clear()
    group.will = [RUN]
    fails_at(group, 2, for_good=True)
    group.ines._handle_tick()
    assert 'broken off' in group.handoff() and 'Seven cases are done' in group.handoff()


def test_a_sitting_that_ended_with_the_report_hands_nothing_on(group):
    group.will = [{'tool': 'exec-script', 'script': 'echo 7 > table.txt'},
                  {'tool': 'board', 'op': 'post', 'kind': 'report', 'about': 2, 'to': ['Tomas'], 'text': 'Done.'}, {'tool': 'respond', 'text': ''}]
    group.ines._handle_tick()
    assert not any('"handoff"' in t for t in group.read)


# ---- what a checker opens is what was run ----
def test_a_script_cannot_change_what_earlier_runs_showed_nor_the_notebook(group):
    group.will = [RUN, {'tool': 'record', 'kind': 'result', 'text': 'It was 7 of 10.', 'runs': [1]},
                  {'tool': 'exec-script', 'script': 'cat runs/001.txt notebook.md; echo 9 > runs/001.txt; echo 9 > notebook.md; rm runs/001.sh; echo 9 > own.txt'},
                  {'tool': 'ask-model', 'file': 'own.txt', 'answers': 'notebook.md'}]
    group.ines._handle_tick()
    piece = group.shared / 'pieces/2'
    assert '7 of 10' in (piece / 'runs/001.txt').read_text() and 'It was 7 of 10.' in (piece / 'notebook.md').read_text()
    assert (piece / 'runs/001.sh').exists() and (piece / 'own.txt').read_text() == '9\n'
    assert 'It was 7 of 10.' in (piece / 'runs/002.txt').read_text() and 'put back' in group.steps()[3]
    assert 'ERROR' in group.steps()[4].rpartition('ask-model')[2]


def test_a_run_that_failed_is_kept_as_failed(group, monkeypatch):
    monkeypatch.setattr('core.company.Company._dispatch_discovered_tool', lambda *_a: 1 / 0)
    group.will = [{'tool': 'fetch-text', 'url': 'http://x'}, {'tool': 'record', 'kind': 'negative', 'text': 'There was nothing.', 'runs': [1]}]
    group.ines._handle_tick()
    assert 'ERROR: [run 1] ZeroDivisionError' in group.steps()[1] and 'OK: entry 1 of the notebook' in group.steps()[2]


def test_a_script_finds_nothing_from_another_world(group):
    """The sandbox has a folder by the name of whoever runs it, the same in every world."""
    group.will = [{'tool': 'exec-script', 'script': 'touch $SCRATCH/x.txt 2>/dev/null || echo closed; ls -A $SCRATCH | wc -l'}]
    group.ines._handle_tick()
    assert (group.shared / 'pieces/2/runs/001.txt').read_text().split() == ['OK:', 'closed', '0']


# ---- the time ----
def test_once_the_time_is_up_nothing_new_is_begun_and_three_steps_are_left(group):
    group.board.add_time(2, 'Ines', datetime.now(), 3599.7)
    group.before_step = lambda: time.sleep(0.4)
    group.will = [{'tool': 'look'}] + [RUN] * 9
    group.ines._handle_tick()
    assert len(group.steps()) == 4 and not (group.shared / 'pieces/2/runs/001.txt').exists()


def test_many_questions_to_the_model_stop_for_a_call(group):
    (group.shared / 'pieces/2').mkdir(parents=True, exist_ok=True)
    (group.shared / 'pieces/2/q.jsonl').write_text('{"prompt": "Well?"}\n' * 50)
    asked, answer = [], group.ines.backend.chat

    def chat(messages, **k):
        if messages[-1]['content'] != 'Well?':
            return answer(messages, **k)
        asked.append(1)
        if len(asked) == 5:
            group.ines._world._add({'by': 'Tomas', 'kind': 'letter', 'call': True, 'to': ['Ines'], 'text': 'Please come to The seminar room now.'})
        return 'Yes.'
    group.ines.backend.chat = chat
    group.will = [{'tool': 'ask-model', 'file': 'q.jsonl', 'answers': 'a.jsonl'}]
    group.ines._handle_tick()
    assert len(asked) < 10 and len((group.shared / 'pieces/2/a.jsonl').read_text().splitlines()) == 50
    assert 'not asked' in (group.shared / 'pieces/2/runs/001.txt').read_text()


def test_a_turn_for_the_report_that_brought_none_is_not_repeated_at_once(group):
    group.board.add_time(2, 'Ines', datetime.now(), 3600)
    group.ines._handle_tick()
    group.read.clear()
    group.ines._handle_tick()
    assert not group.steps()


# ---- what reaches it ----
def test_letters_taken_in_together_are_one_turn_of_the_hour(group):
    world = group.ines._world
    before = len(world._seen('Ines')['turns'])
    for n in range(20):
        world.letter('Tomas', ['Ines'], f'Letter {n}.')
    group.ines._handle_tick()
    assert len(world._seen('Ines')['turns']) == before + 1


def test_a_wait_ends_when_something_comes_and_not_when_nothing_did(group):
    group.will = [RUN, {'tool': 'yield', 'next': 'Read the answer.', 'wait_minutes': 60}]
    group.ines._handle_tick()
    group.read.clear()
    group.ines._process_user_turn('sensor:surroundings', 'Something has come.', False)
    group.ines._handle_tick()
    assert not group.steps()
    group.ines._world.letter('Tomas', ['Ines'], 'Here is the answer.')
    group.ines._handle_tick()
    assert 'It is my time to go on' in group.steps()[-1]


def test_the_approval_is_shown_once(group):
    group.ines._handle_tick()
    assert group.steps()[0].partition('It is my time to go on')[2].count('Yes, but count the cases first.') == 1


# ---- what the review of 2026-12-31 found ----
NOTED = {'tool': 'record', 'kind': 'result', 'text': 'It was 7 of 10.', 'runs': [1]}


@pytest.mark.parametrize('script', ['rm -rf runs', 'mv runs .old; ln -s .old runs', 'rm notebook.md; mkdir notebook.md', 'chmod 000 runs notebook.md'])
def test_what_a_script_does_to_the_records_is_undone_and_the_sitting_goes_on(group, script):
    group.will = [RUN, NOTED, {'tool': 'exec-script', 'script': script}, RUN]
    group.ines._handle_tick()
    piece = group.shared / 'pieces/2'
    assert '7 of 10' in (piece / 'runs/001.txt').read_text() and 'It was 7 of 10.' in (piece / 'notebook.md').read_text()
    assert 'put back' in group.steps()[3] and '[run 3]' in group.steps()[4] and (piece / 'runs/003.txt').exists()
    assert not (piece / 'runs').is_symlink()


def test_a_script_cannot_write_the_records_itself_nor_lead_what_we_write_elsewhere(group):
    outside = group.shared.parent / 'outside.txt'
    outside.write_text('not in reach')
    group.will = [{'tool': 'exec-script', 'script': f'ln -s {outside} runs/001.txt; ln -s {outside} runs/002.txt; echo 99 > runs/007.txt; echo "## Entry 1" > notebook.md'}, RUN]
    group.ines._handle_tick()
    piece = group.shared / 'pieces/2'
    assert outside.read_text() == 'not in reach' and not (piece / 'notebook.md').exists()
    assert sorted(f.name for f in (piece / 'runs').iterdir()) == ['001.sh', '001.txt', '002.sh', '002.txt', 'index.jsonl']


def test_more_time_ends_a_wait(group):
    group.will = [RUN, {'tool': 'yield', 'next': 'Go on when there is more time.', 'wait_minutes': 600}]
    group.ines._handle_tick()
    group.read.clear()
    group.board.post('Margaret', 'decision', 'An hour more.', about=2, verdict='more time', hours=1)
    group.ines._handle_tick()
    assert 'It is my time to go on' in group.steps()[0]


def test_that_nobody_says_anything_does_not_end_a_wait(group):
    world = group.ines._world
    world.go('Ines', 'The seminar room'), world.go('Tomas', 'The seminar room')
    while world.take('Ines'):
        pass
    log = world.dir / 'log.jsonl'
    past = (datetime.now().astimezone() - timedelta(minutes=20)).isoformat(timespec='seconds')
    log.write_text(''.join(json.dumps({**json.loads(ln), 'time': past}) + '\n' for ln in log.read_text().splitlines()))
    nid, _p = group.ines._add_work('My piece', 'Go on.', piece=2)
    group.ines._wait(nid, 600)
    group.ines._process_user_turn('sensor:surroundings', 'Something has come.', False)
    group.ines._handle_tick()
    assert 'Nobody has said or done anything' in group.steps()[0] and not any('It is my time to go on' in s for s in group.steps())


def test_a_proposal_that_was_not_decided_reaches_the_adviser_again_after_a_while(group):
    world, log = group.ines._world, group.ines._world.dir / 'log.jsonl'
    group.board.post('Margaret', 'decision', 'Not this.', about=2, status='closed')
    n = group.board.post('Ines', 'proposal', 'Then this.', serves=1, question='Why?', finished='A page.', hours=1)['id']
    for name in ('Ines', 'Margaret'):
        while world.take(name):         # Margaret's turn breaks off: she has it, and decides nothing
            pass
    group.ines._handle_tick()
    assert not world.waiting('Margaret', limit=0)
    past = (datetime.now().astimezone() - timedelta(minutes=20)).isoformat(timespec='seconds')
    log.write_text(''.join(json.dumps({**json.loads(ln), 'time': past}) + '\n' for ln in log.read_text().splitlines()))
    group.ines._handle_tick()
    group.ines._handle_tick()
    again = world.waiting('Margaret', limit=0)
    assert len(again) == 1 and again[0]['entry'] == n and 'Then this.' in again[0]['text']


def test_an_error_at_the_end_of_a_sitting_does_not_leave_it_open(group, monkeypatch):
    monkeypatch.setattr(group.ines, '_hand_off_from', lambda log: 1 / 0)
    group.will = [RUN]
    group.ines._handle_tick()
    assert group.ines._sitting is None and group.ines._turn_allowed_tools is None


@pytest.mark.parametrize('slip', [{'tool': 'board', 'op': 'post', 'kind': 'note', 'text': 'Hi', 'by': 'Ines'}, {'tool': 'board', 'op': 'read', 'entries': [{'id': 1}]},
                                  {'tool': 'record', 'kind': 'result', 'text': 'Nothing.', 'runs': [[1]]}])
def test_a_slip_of_the_model_gets_an_answer_and_does_not_end_the_turn(group, slip):
    group.will = [RUN, slip, {'tool': 'look'}]
    group.ines._handle_tick()
    assert len(group.steps()) == 4 and 'ERROR' in group.steps()[2]


def test_an_entry_is_found_by_its_number_written_as_a_text(group):
    group.will = [{'tool': 'board', 'op': 'read', 'entries': ['2']}]
    group.ines._handle_tick()
    assert 'OK:' in group.steps()[1].rpartition('$step1')[2] and 'A table of ten cases.' in group.steps()[1].rpartition('$step1')[2]


def test_the_turn_for_the_report_is_not_used_to_go_on_working(group):
    group.board.add_time(2, 'Ines', datetime.now(), 3600)
    group.will = [RUN] * 9
    group.ines._handle_tick()
    assert len(list((group.shared / 'pieces/2/runs').glob('*.txt'))) == 3


def test_answers_of_the_model_get_a_new_file_and_a_folder_that_is_there(group):
    piece = group.shared / 'pieces/2'
    piece.mkdir(parents=True)
    (piece / 'q.jsonl').write_text('{"prompt": "Well?"}\n'), (piece / 'result.csv').write_text('mine')
    group.will = [{'tool': 'ask-model', 'file': 'q.jsonl', 'answers': a} for a in ('result.csv', 'none/a.jsonl')]
    group.ines._handle_tick()
    assert (piece / 'result.csv').read_text() == 'mine' and 'Well?' not in group.read


@pytest.mark.parametrize('ending', [[], [{'tool': 'respond', 'text': 'Good.'}]])
def test_a_sitting_leaves_a_whole_handoff_also_after_small_things_or_a_word(group, ending):
    group.will = [{'tool': 'recall', 'query': 'old facts'}, *ending]
    if not ending:
        fails_at(group, 2)
    group.ines._handle_tick()
    assert 'Written from what happened.' in group.handoff()


def test_the_list_of_turns_in_this_hour_does_not_grow_for_ever(group):
    world = group.ines._world
    seen = world._seen('Ines')
    world._write('seen/Ines.json', {**seen, 'turns': ['2026-12-30T10:00:00'] * 50})
    world.letter('Tomas', ['Ines'], 'Well?')
    world.take('Ines')
    assert len(world._seen('Ines')['turns']) == 1
