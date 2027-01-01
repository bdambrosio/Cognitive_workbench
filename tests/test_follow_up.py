"""What was taken up in one turn is shown that turn when it comes back later:
a concern, the continuation of unfinished work, the result of a dispatch
(agreed with Jill, 2026-12-29). Whole turns, with only the model scripted;
each test reads the prompt the later turn was given."""
import json
import sys
import time
from pathlib import Path
from types import SimpleNamespace

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src'))
sys.path.insert(0, str(Path(__file__).resolve().parent))

from chat.chat_loop import ChatLoop  # noqa: E402
from test_person import town, wake  # noqa: E402,F401

VOLTAGE = 'The battery bank read 51.2 volts at one, and the old controller refused my connection.'
WHY = 'A refused connection just before a low reading looks like the old controller, not the battery.'


@pytest.fixture
def agent(tmp_path):
    return live(tmp_path)


def live(tmp_path, kind=ChatLoop):
    """An agent whose steps come from `agent.will`, and what it takes from a
    turn from `agent.after`. `agent.jobs`: work left for after a turn."""
    a = kind('Tester', {'chat': {'orientation': False}, 'llm_config': {'server': 'local'},
                        'autonomy_enabled': True, 'world_config': {'world_name': str(tmp_path)}})
    a.will, a.after, a.first_prompts, a.jobs = [], {}, [], []
    a._post_turn_executor = SimpleNamespace(submit=lambda f, *args, **k: a.jobs.append(lambda: f(*args, **k)))
    a._autonomy_enabled = True

    def chat(messages, **_k):
        text = '\n'.join(str(m['content']) for m in messages)
        if '## ReAct Tool Loop' in text:
            if text.rstrip().endswith("## Working log (this loop's actions and observations)") or '$step1' not in text.split('## Working log')[-1]:
                a.first_prompts.append(text)
            step = a.will.pop(0) if a.will else {'tool': 'respond', 'text': 'Noted.'}
            return step if isinstance(step, str) else json.dumps({'thought': 'because', **step})
        if '"agent_concerns": [{' in text:
            return json.dumps({'frame': 'none', 'memories': [], 'user_concerns': [], 'user_concerns_updated': [],
                               'user_concerns_closed': [], 'agent_concerns': a.after.pop('agent_concerns', [])})
        return '{"verdict": "fire"}'
    a.backend.chat = chat
    a.says = lambda text: a._process_user_turn('User', text, False)

    def settle():
        while a.jobs:
            a.jobs.pop(0)()
    a.settle = settle

    def due():
        """Every concern is due, and the next tick takes place."""
        for nid, note, _act in a._iter_active_agent_concerns():
            note['properties']['activation'] = 1.0
        a.first_prompts.clear()
        a._handle_tick()
        return a.first_prompts[0]
    a.due = due
    return a


def section(prompt, heading):
    """The text under a heading, or '' when it is not there."""
    _, found, rest = prompt.partition(f'## {heading}')
    return rest.partition('\n## ')[0] if found else ''


def crowd_out(agent):
    """Enough other turns that the first is no longer among the recent ones."""
    for n in range(30):
        agent.will = [{'tool': 'respond', 'text': f'Answer {n}.'}]
        agent.says(f'Something else, number {n}.')
        agent.jobs.clear()


def test_a_concern_shows_the_turn_it_was_made_from_and_not_a_later_one(agent):
    agent.will = [{'thought': WHY, 'tool': 'respond', 'text': 'I will look again tonight.'}]
    agent.says(VOLTAGE)
    agent.after['agent_concerns'] = [{'text': 'the low reading', 'instruction': 'Read the voltage again.',
                                      'rhythm_hours': 4, 'category': 'durable'}]
    waiting, agent.jobs[:] = list(agent.jobs), []
    crowd_out(agent)        # other turns begin before the first has been reflected on
    for job in waiting:
        job()
    began = section(agent.due(), 'Where this began')
    assert VOLTAGE in began and WHY in began and 'I will look again tonight.' in began
    assert 'number 29' not in began


def test_a_concern_made_during_a_turn_shows_that_turn(agent):
    agent.will = [{'thought': WHY, 'tool': 'mint', 'text': 'the low reading', 'instruction': 'Read the voltage again.', 'rhythm_hours': 24},
                  {'tool': 'respond', 'text': 'I will come back to it.'}]
    agent.says(VOLTAGE)
    agent.jobs.clear()
    crowd_out(agent)
    began = section(agent.due(), 'Where this began')
    assert VOLTAGE in began and WHY in began


def test_a_continuation_shows_where_it_began_and_where_it_was_left(agent):
    agent.will = [{'tool': 'yield', 'next': 'Compare the two controllers.'}]
    agent.says(VOLTAGE)
    agent.jobs.clear()
    crowd_out(agent)
    agent.will = [{'thought': 'The new controller agrees with the meter.', 'tool': 'yield', 'next': 'Now test the old one.'}]
    agent.due()
    agent.jobs.clear()
    crowd_out(agent)
    prompt = agent.due()
    assert VOLTAGE in section(prompt, 'Where this began')
    assert 'The new controller agrees with the meter.' in section(prompt, 'Where the work was left')


def test_a_dispatch_result_shows_the_turn_that_asked_for_it(agent):
    agent._bg_run_tool = lambda *_a: 'OK: it is a known fault'
    agent.will = [{'thought': WHY, 'tool': 'dispatch', 'label': 'fault', 'run': 'search-web', 'query': 'controller fault'},
                  {'tool': 'respond', 'text': 'I have asked.'}]
    agent.says(VOLTAGE)
    for _ in range(200):
        if agent._bg_done:
            break
        time.sleep(0.02)
    agent.jobs.clear()
    held, agent._bg_done[:] = list(agent._bg_done), []
    crowd_out(agent)
    agent._bg_done[:] = held
    agent.first_prompts.clear()
    agent.says('And?')
    prompt = agent.first_prompts[0]
    assert 'it is a known fault' in prompt
    asked = section(prompt, 'Where I asked for this')
    assert VOLTAGE in asked and WHY in asked


def test_what_a_tool_returned_is_cut_before_what_was_said_and_thought(agent):
    agent._run_note = lambda *_a, **_k: 'OK: ' + 'x' * 50_000
    said = VOLTAGE + ' ' + 'And another thing. ' * 90
    agent.will = [{'thought': f'{WHY * 6} ({n})', 'tool': 'note', 'op': 'list'} for n in range(4)]
    agent.will += [{'tool': 'mint', 'text': 'the low reading', 'instruction': 'Read it again.', 'rhythm_hours': 24},
                   {'tool': 'respond', 'text': 'I will come back to it.'}]
    agent.says(said)
    agent.jobs.clear()
    crowd_out(agent)
    began = section(agent.due(), 'Where this began')
    assert said.strip() in began
    assert all(f'{WHY * 6} ({n})' in began for n in range(4))
    assert len(began) < 7000


MINT = {'thought': WHY, 'tool': 'mint', 'text': 'the low reading', 'instruction': 'Read the voltage again.', 'rhythm_hours': 24}


@pytest.mark.parametrize('reply', ['[{"tool": "note"}]', 'null'])
def test_a_reply_the_loop_could_not_use_does_not_stop_the_concern_later(agent, reply):
    agent.will = [reply, MINT, {'tool': 'respond', 'text': 'I will come back to it.'}]
    agent.says(VOLTAGE)
    agent.jobs.clear()
    crowd_out(agent)
    began = section(agent.due(), 'Where this began')
    assert VOLTAGE in began and WHY in began


def test_a_step_in_a_code_fence_keeps_its_thought(agent):
    agent.will = ['```json\n' + json.dumps({**MINT, 'thought': WHY * 5}) + '\n```', {'tool': 'respond', 'text': 'I will come back to it.'}]
    agent.says(VOLTAGE)
    agent.jobs.clear()
    crowd_out(agent)
    assert f'I thought: {WHY * 5}' in section(agent.due(), 'Where this began')


def test_a_turn_that_broke_off_is_not_replaced_by_the_one_after_it(agent):
    agent.will = [MINT, {'tool': 'respond', 'text': 'I will come back to it.'}]
    run = agent._run_react_loop

    def breaks_off(*a, **k):
        run(*a, **k)
        raise RuntimeError('broken off')
    agent._run_react_loop = breaks_off
    agent.says(VOLTAGE)
    agent._run_react_loop = run
    agent.jobs.clear()
    crowd_out(agent)
    prompt = agent.due()
    assert 'Read the voltage again.' in prompt and '## Where this began' not in prompt


def test_no_two_turns_have_one_number_when_one_broke_off_before_a_restart(agent, tmp_path):
    agent.says('First.')
    run, agent._run_react_loop = agent._run_react_loop, lambda *_a, **_k: 1 / 0
    agent.says(VOLTAGE)
    agent._run_react_loop = run
    agent.says('Third.')
    again = live(tmp_path)
    again.says('Fourth.')
    numbers = [t['turn_seq'] for t in again._load_reasoning_records()]
    assert len(numbers) == 3 and len(set(numbers)) == 3


def test_a_letter_that_broke_off_is_not_replaced_by_the_next_one(town):     # noqa: F811
    potter = town.live('Potter')
    town.will['Potter'] = [{'tool': 'mint', 'text': 'Luna at the door', 'instruction': 'Write to her.', 'rhythm_hours': 24}]
    town.world.letter('Ron', ['Potter'], 'Luna waited an hour at your door on Sunday.')
    mint = potter._run_mint

    def breaks_off(*a, **k):
        mint(*a, **k)
        raise RuntimeError('broken off')
    potter._run_mint = breaks_off
    wake(potter)
    potter._run_mint = mint
    for n in range(30):
        town.world.letter('Draconia', ['Potter'], f'Another letter, number {n}.')
        wake(potter)
    for _nid, note, _act in potter._iter_active_agent_concerns():
        note['properties']['activation'] = 1.0 if 'Luna' in str(note['properties'].get('content')) else 0.0
    town.read.clear()
    potter._handle_tick()
    prompt = next(p for p in town.read if 'This is on my mind again: Luna at the door' in p and p.rstrip().endswith('One JSON object.'))
    assert '## Where this began' not in prompt


def test_what_was_asked_by_voice_is_shown_when_the_same_person_types(agent):
    agent._process_user_turn('Voice', VOLTAGE, False)
    agent.jobs.clear()
    crowd_out(agent)
    agent._bg_done.append({'id': 'a', 'label': 'fault', 'tool': 'search-web', 'query': 'controller fault', 'started_at': '', 'finished_at': '',
                           'result': 'OK: a known fault', 'counterpart': 'Voice', 'source_turn_seq': 1})
    agent.first_prompts.clear()
    agent.says('Good morning.')
    assert VOLTAGE in section(agent.first_prompts[0], 'Where I asked for this')


def test_the_turn_that_asked_is_not_shown_in_a_turn_with_somebody_else(agent):
    agent._peers = ['Jack']
    agent._bg_done[:] = [{'id': 'a', 'label': 'fault', 'tool': 'search-web', 'query': 'controller fault', 'started_at': '', 'finished_at': '',
                          'result': 'OK: a known fault', 'counterpart': 'User', 'source_turn_seq': 1}]
    held, agent._bg_done[:] = list(agent._bg_done), []
    agent.says(VOLTAGE)
    agent.jobs.clear()
    crowd_out(agent)
    agent._bg_done[:] = held
    agent.first_prompts.clear()
    agent._process_user_turn('Jack', 'Good morning.', False)
    assert 'a known fault' in agent.first_prompts[0] and VOLTAGE not in agent.first_prompts[0]


def test_a_turn_still_in_view_is_named_and_not_shown_again(agent):
    agent.will = [{'thought': WHY, 'tool': 'yield', 'next': 'Compare the two controllers.'}]
    agent.says(VOLTAGE)
    agent.jobs.clear()
    prompt = agent.due()
    recent = prompt.partition('## Recent reasoning')[2]
    assert recent.count(WHY) == 1
    assert 'trace #1' in section(prompt, 'Where this began')


@pytest.mark.parametrize('number', [None, 99_999])
def test_a_concern_whose_turn_is_not_known_or_not_found_runs_without_it(agent, number):
    agent.says(VOLTAGE)
    agent.jobs.clear()
    agent._add_agent_concern('the low reading', instruction='Read the voltage again.',
                             extra_properties={'source_turn_seq': number} if number else None)
    prompt = agent.due()
    assert 'Read the voltage again.' in prompt
    assert '## Where this began' not in prompt and '## Where the work was left' not in prompt


def test_what_is_on_a_persons_mind_shows_the_moment_it_came_from(town):     # noqa: F811
    potter = town.live('Potter')
    town.world.letter('Ron', ['Potter'], 'Luna waited an hour at your door on Sunday.')
    town.will['Potter'] = [{'thought': 'I had promised her.', 'tool': 'respond', 'text': 'I will put it right.'}]
    town.after['keep'] = {'memories': [], 'on_my_mind': [{'text': 'Luna at the door', 'instruction': 'Write to her.', 'rhythm_hours': 24}]}
    wake(potter)
    town.after.clear()
    for n in range(30):
        town.world.letter('Draconia', ['Potter'], f'Another letter, number {n}.')
        wake(potter)
    for _nid, note, _act in potter._iter_active_agent_concerns():
        note['properties']['activation'] = 1.0 if 'Luna' in str(note['properties'].get('content')) else 0.0
    town.read.clear()
    potter._handle_tick()
    prompt = next(p for p in town.read if 'This is on my mind again: Luna at the door' in p and p.rstrip().endswith('One JSON object.'))
    began = section(prompt, 'Where this began')
    assert 'Luna waited an hour at your door on Sunday.' in began and 'I had promised her.' in began
    assert 'turn' not in began.lower().split() and 'record' not in began.lower()


def test_a_long_scene_is_cut_at_its_beginning_and_keeps_what_was_thought(town):     # noqa: F811
    potter = town.live('Potter')
    heard = '\n'.join(f'Ron: “Remark {n}. ' + 'It went on for some time. ' * 8 + '”' for n in range(60))
    turn = {'turn_seq': 7, 'ts': '2026-12-29T18:00:00+00:00', 'source': 'Ron', 'autonomous': False, 'user_input': heard,
            'came': {'kind': 'room', 'place': 'the library', 'with': ['Ron'], 'heard': ['Ron'], 'active': ['Ron']},
            'working_log': '--- iter 1 ---\nACTION: {"thought": "He is putting something off.", "tool": "respond", "text": ""}', 'raw_response': ''}
    potter._turn = lambda _seq: turn
    nid = potter._add_agent_concern('Ron and what he puts off', entity='Ron', instruction='Ask him.', extra_properties={'source_turn_seq': 7})
    potter._current_turn = {'autonomous_concern_id': nid, 'source': 'Potter'}
    began = section(potter._build_react_user_prefix('Potter', 'It is on my mind.'), 'Where this began')
    assert 'In the library' in began and 'He is putting something off.' in began and 'Remark 59' in began
    assert len(began) < 6500
