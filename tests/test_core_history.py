"""What an agent has lived through stays whole in the core: through a turn that
breaks off, through a restart, and when turns follow each other quickly. Whole
turns with only the model scripted (faults found by Codex, 2026-12-31)."""
import json
import sys
import time
from datetime import datetime, timedelta
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src'))
sys.path.insert(0, str(Path(__file__).resolve().parent))

from core.company import account  # noqa: E402
from core.extensions.hogsworth import Hogsworth  # noqa: E402
from core.extensions.jill import Jill  # noqa: E402
from core.loop import _PostTurnQueue  # noqa: E402
from test_follow_up import MINT, VOLTAGE, crowd_out, live, section  # noqa: E402
from test_person import LAKE, acting, agree, clock, hall, town, wake  # noqa: E402,F401


@pytest.fixture
def jill(tmp_path):
    return live(tmp_path, Jill)


def broken_off(agent, text):
    """A turn that does what it was to do, and then fails."""
    run = agent._run_react_loop

    def breaks_off(*a, **k):
        run(*a, **k)
        raise RuntimeError('broken off')
    agent._run_react_loop = breaks_off
    agent.says(text)
    agent._run_react_loop = run
    agent.settle()


def test_after_a_restart_no_turn_is_taken_for_the_one_that_broke_off(jill, tmp_path):
    jill.says('Good morning.')
    jill.will = [MINT]
    broken_off(jill, VOLTAGE)
    again = live(tmp_path, Jill)
    again.says('The cat is asleep on the chair.')
    again.settle()
    crowd_out(again)
    prompt = again.due()
    assert 'Read the voltage again.' in prompt
    assert 'The cat is asleep' not in section(prompt, 'Where this began')


def test_a_continuation_still_shows_where_it_began_after_a_restart(jill, tmp_path):
    jill.will = [{'tool': 'yield', 'next': 'Read it again.'}]
    jill.says(VOLTAGE)
    jill.settle()
    jill.will = [{'tool': 'yield', 'next': 'Read it a second time.'}]
    jill.due()
    jill.settle()
    again = live(tmp_path, Jill)
    crowd_out(again)
    prompt = again.due()
    assert 'Read it a second time.' in prompt
    assert VOLTAGE in section(prompt, 'Where this began')


def test_what_is_kept_of_a_turn_is_drawn_from_that_turn_when_the_next_has_already_ended(jill):
    asked, answer = [], jill.backend.chat

    def chat(messages, **k):
        text = '\n'.join(str(m['content']) for m in messages)
        if '"agent_concerns": [{' in text:
            asked.append(text)
            return json.dumps({'frame': 'none', 'memories': [{'text': f'Memory {len(asked)}.', 'category': 'fact', 'polarity': 'positive'}],
                               'user_concerns': [], 'user_concerns_updated': [], 'user_concerns_closed': [], 'agent_concerns': []})
        return answer(messages, **k)
    jill.backend.chat = chat
    jill._check_memory_credit = lambda _c, _e, memories: memories
    for thought, words in (('The battery worries me.', VOLTAGE), ('Cats sleep a lot.', 'The cat is asleep on the chair.')):
        jill.will = [{'tool': 'respond', 'thought': thought, 'text': 'Noted.'}]
        jill.says(words)
    jill.settle()
    assert VOLTAGE in asked[0] and 'The battery worries me.' in asked[0]
    assert 'The cat is asleep' not in asked[0] and 'Cats sleep a lot.' not in asked[0]
    assert 'The cat is asleep' in asked[1] and 'Cats sleep a lot.' in asked[1]
    kept = {n['properties']['content']: n['properties'].get('source_turn_seq')
            for n in jill.resource_manager.resource_registry.values() if str(n['properties'].get('content')).startswith('Memory ')}
    assert kept == {'Memory 1.': 1, 'Memory 2.': 2}


def test_one_agents_work_after_its_turns_is_done_in_order_and_holds_up_nobody_else():
    one, other, done = _PostTurnQueue('one'), _PostTurnQueue('other'), []
    one.submit(lambda: (time.sleep(0.4), done.append('first')))
    one.submit(done.append, 'second')
    one.submit(lambda: 1 / 0)
    last = one.submit(done.append, 'third')
    other.submit(done.append, 'other')
    other.shutdown()
    one.shutdown()
    assert done == ['other', 'first', 'second', 'third'] and last.done()


def test_an_agent_with_much_to_do_after_its_turns_does_not_keep_others_waiting():
    busy, other, when, began = [_PostTurnQueue('a'), _PostTurnQueue('b')], _PostTurnQueue('c'), [], time.time()
    for q in busy:
        for _ in range(10):
            q.submit(time.sleep, 0.1)
    other.submit(lambda: when.append(time.time() - began))
    other.shutdown()
    assert when[0] < 0.5
    [q.shutdown() for q in busy]


class Killed(BaseException):
    """The process ends here."""


@pytest.mark.parametrize('end', [Killed, RuntimeError])
def test_a_turn_whose_keeping_was_cut_short_is_kept_the_next_time(town, monkeypatch, end):     # noqa: F811
    ron = town.live('Ron', Hogsworth)
    answer = ron.backend.chat

    def chat(messages, **k):
        if '"on_my_mind": [{' in str(messages[-1]['content']):
            raise end()
        return answer(messages, **k)
    monkeypatch.setattr(ron.backend, 'chat', chat)
    town.world.letter('Potter', ['Ron'], 'The owl has a broken wing.')
    try:
        wake(ron)
    except Killed:
        pass
    ron = town.live('Ron', Hogsworth)
    town.read.clear()
    town.world.letter('Potter', ['Ron'], 'Good night.')
    wake(ron)
    assert any('"on_my_mind": [{' in t and 'The owl has a broken wing.' in t for t in town.read)


def test_a_repository_that_was_let_go_is_not_back_after_a_restart(jill, tmp_path):
    (tmp_path / 'code').mkdir()
    assert jill._set_external_repo(str(tmp_path / 'code'), persist=True)[0]
    jill._clear_external_repo()
    assert live(tmp_path, Jill)._get_external_repo() is None


def test_a_thing_to_do_once_lives_out_its_half_day_where_the_clock_is_behind_utc(jill, monkeypatch):
    monkeypatch.setenv('TZ', 'America/Los_Angeles')
    time.tzset()
    try:
        nid = jill._add_agent_concern('Read the voltage', entity='User', provenance='inferred', instruction='Read it.',
                                      rhythm_hours=1, category='one_shot')
        props = jill.resource_manager.get_resource(nid)['properties']
        for hours, status in ((8, 'active'), (13, 'satisfied')):
            props['created_at'] = (datetime.now() - timedelta(hours=hours)).isoformat()
            jill._sweep_stale_agent_concerns()
            assert props['status'] == status, hours
    finally:
        monkeypatch.undo()
        time.tzset()


def test_what_is_kept_of_others_comes_back_when_the_repository_is_gone(jill, tmp_path):
    (tmp_path / 'code').mkdir()
    jill._set_external_repo(str(tmp_path / 'code'), persist=True)
    jill._save_state_note('companion_state', 'User', 'A long view.')
    jill._persist_to_disk()
    (tmp_path / 'code').rmdir()
    assert live(tmp_path, Jill)._companion_state == {'User': 'A long view.'}


def test_finished_work_that_is_being_continued_is_not_taken_up_from_its_beginning(jill, tmp_path):
    jill.will = [{'tool': 'yield', 'next': 'Compare the two controllers.'}]
    jill.says(VOLTAGE)
    jill.settle()
    jill.will = [{'tool': 'yield', 'next': 'Now test the old one.'}]
    jill.due()
    jill.settle()
    again = live(tmp_path, Jill)
    concerns = {n: r['properties'] for n, r in again.resource_manager.resource_registry.items() if r['properties'].get('kind') == 'agent_concern'}
    finished = next(n for n, p in concerns.items() if p['status'] == 'satisfied')
    again._add_agent_concern(concerns[finished]['content'], entity='User', provenance='asserted', instruction='Compare them.', rhythm_hours=24)
    assert concerns[finished]['status'] == 'satisfied'


def kept_twice(town, monkeypatch, fails):                    # noqa: F811
    """Two letters to Ron, each followed by what he keeps of it. `fails(text,
    n)`: whether the nth request about what to keep gets no usable answer."""
    ron, asked = town.live('Ron', Hogsworth), []
    answer = ron.backend.chat

    def chat(messages, **k):
        text = str(messages[-1]['content'])
        for sign, what in (('`settled`: what the two', 'view'), ('"on_my_mind": [{', 'keep')):
            if sign in text:
                asked.append((what, [t for t in ('The owl has a broken wing.', 'Good night.') if t in text.partition('WHAT HAS JUST PASSED')[2]]))
                if fails(what, sum(w == what for w, _t in asked)):
                    return 'not json'
        return answer(messages, **k)
    monkeypatch.setattr(ron.backend, 'chat', chat)
    town.after = {'view': {'view': 'He worries.', 'settled': []}}
    for text in ('The owl has a broken wing.', 'Good night.'):
        town.world.letter('Potter', ['Ron'], text)
        wake(ron)
    return ron, asked


OWL, NIGHT = ['The owl has a broken wing.'], ['Good night.']


def test_a_view_that_could_not_be_formed_is_formed_the_next_time_and_the_rest_is_not_done_again(town, monkeypatch):     # noqa: F811
    _ron, asked = kept_twice(town, monkeypatch, lambda what, n: what == 'view' and n < 3)
    assert asked == [('view', OWL), ('view', OWL), ('keep', OWL), ('view', OWL), ('view', NIGHT), ('keep', NIGHT)]


def test_what_was_kept_but_not_stored_is_only_stored_the_next_time(town, monkeypatch):     # noqa: F811
    store, times = Hogsworth._persist_to_disk, []
    monkeypatch.setattr(Hogsworth, '_persist_to_disk', lambda self: times.append(1) or len(times) > 1 and store(self))
    ron, asked = kept_twice(town, monkeypatch, lambda *_a: False)
    assert asked == [('view', OWL), ('keep', OWL), ('view', NIGHT), ('keep', NIGHT)] and ron._settled_to == 2


def test_a_turn_in_company_that_broke_off_does_not_lend_its_company_to_the_next(town):     # noqa: F811
    from places.places import Places
    (town.dir / 'world/places.json').write_text(json.dumps({'Hall': {'about': 'x'}, **{f'{n} home': {'about': 'y', 'home_of': n} for n in ('Potter', 'Ron', 'Draconia', 'Bruce')}}))
    world = town.world = Places()
    ron = town.live('Ron', Hogsworth)
    world.go('Ron', 'Hall'), world.go('Potter', 'Hall'), world.say('Potter', 'Hello Ron.')
    ron._note_before_step = lambda: 1 / 0
    wake(ron)
    ron = town.live('Ron', Hogsworth)
    world.letter('Draconia', ['Ron'], 'A private letter.')
    town.read.clear()
    wake(ron)
    view = next(t for t in town.read if '`settled`: what the two' in t)
    assert 'HAVE MADE OF Draconia' in view and 'HAVE MADE OF Potter' not in view


def test_like_concerns_are_still_found_when_what_one_of_them_continued_is_gone(jill):
    """A concern whose beginning is no longer stored made every search fail, and doubles were kept."""
    add = lambda text: jill._add_agent_concern(text, entity='User', provenance='asserted', instruction='Look.', rhythm_hours=24)
    first, other = add('The battery voltage is too low.'), add('The garden gate is broken.')
    jill.resource_manager.get_resource(other)['properties']['successor_of'] = 'Note_999'
    assert jill._being_continued() == {'Note_999'}
    assert add('The battery voltage is too low.') == first


def settled_with_potter(town, *answers):                     # noqa: F811
    """What stands between Ron and Potter after a letter for each of `answers`, in turn."""
    ron = town.live('Ron', Hogsworth)
    for answer in answers:
        town.after = {'view': {'Potter': answer}}
        town.world.letter('Potter', ['Ron'], 'I am tired.')
        wake(ron)
    return town.live('Ron', Hogsworth)._discourse_state.get('Potter', '')


TWO = {'view': 'He is tired.', 'settled': {'new': ['We meet on Sunday at six.', 'He brings the map.']}}


def test_what_was_settled_stays_when_an_answer_does_not_name_it(town):     # noqa: F811
    """The whole list was written anew after every talk: what was not repeated was gone, and
    an answer without `settled` left nothing."""
    assert settled_with_potter(town, TWO, {'view': 'He slept.'}, {'view': 'He is well.', 'settled': {'new': ['I write on Friday.']}}) == (
        '- We meet on Sunday at six.\n- He brings the map.\n- I write on Friday.')


def test_what_has_changed_or_is_over_is_named_by_its_number(town):     # noqa: F811
    after = settled_with_potter(town, TWO, {'view': 'He slept.', 'settled': {'changed': {'1': 'We meet on Monday at six.'}, 'over': [2, 7]}})
    assert after == '- We meet on Monday at six.'
    assert '1. We meet on Sunday at six.\n2. He brings the map.' in next(t for t in reversed(town.read) if '`settled`: what the two' in t)


def test_what_was_settled_is_kept_when_the_view_is_missing(town):     # noqa: F811
    ron = settled_with_potter(town, TWO, {'settled': {'over': [1]}})
    assert ron == '- He brings the map.'
    views = [json.loads(ln) for ln in (town.dir / 'Ron/memory/views.jsonl').read_text().splitlines()]
    assert views[-1]['view'] == 'He is tired.'


def test_what_one_hears_of_somebody_replaces_what_another_told_of_them(town, monkeypatch):     # noqa: F811
    """A memory was filed under whoever spoke last, and a correction replaces only what is filed
    under the same name: both stayed when they came from two people."""
    ron = town.live('Ron', Hogsworth)
    monkeypatch.setattr(ron, '_memory_relation', lambda *_a: 'revision')
    for by, hour, called in (('Draconia', 'six', 'Potter'), ('Bruce', 'seven', 'Harry Potter')):
        town.after = {'keep': {'memories': [{'text': f'Potter arrives at {hour} on Sunday 3 January 2027.', 'about': called}]}}
        town.world.letter(by, ['Ron'], f'Potter comes at {hour}.')
        wake(ron)
    assert [m[0] for m in ron._recall('When does Potter arrive?', k=5)] == ['Potter arrives at seven on Sunday 3 January 2027.']


def test_what_is_said_just_before_a_turn_of_ones_own_is_before_one_in_it(hall, clock):     # noqa: F811
    """Margaret closed a seminar saying that Mikko had not answered. He had,
    while it was being settled which of her affairs came next (2026-12-31)."""
    ron = hall.live('Ron', Hogsworth)
    agree(hall, ron, LAKE)
    clock('2027-01-03 16:00')
    fire = ron._fire_due_calendar

    def fire_after_a_word():
        if not hall.world.waiting('Ron', limit=0) and not acting(hall):
            hall.world.say('Potter', 'I have mended the boat.')
            hall.world.letter('Draconia', ['Ron'], 'The jetty is rotten.')
        return fire()
    ron._fire_due_calendar = fire_after_a_word
    hall.will['Ron'] = [{'tool': 'respond', 'text': 'Then we can go at once.'}]
    ron._handle_tick()
    own = acting(hall)
    assert len(own) == 1 and 'I gave my word on this.' in own[0]
    assert 'I have mended the boat.' in own[0] and 'The jetty is rotten.' in own[0]
    ron._handle_tick()
    later = acting(hall)[1:]
    assert len(later) == 2 and 'I have mended the boat.' in later[0] and 'Then we can go at once.' in later[0]


@pytest.mark.parametrize('speaks_with', ['respond', 'say'])
def test_what_is_said_while_one_makes_up_ones_mind_is_heard_before_one_speaks(hall, monkeypatch, speaks_with):     # noqa: F811
    """Neville answered before he had heard himself called, then heard the call
    and answered again; McGonagall had called him again (rehearsal, 2027-01-01)."""
    ron = hall.live('Ron', Hogsworth)
    chat = ron.backend.chat

    def chat_while_potter_speaks(messages, **k):
        answer = chat(messages, **k)
        if len(acting(hall)) == 1 and 'I found the map.' in answer:
            hall.world.say('Potter', 'Draconia has told me. It was the map.')
        return answer
    monkeypatch.setattr(ron.backend, 'chat', chat_while_potter_speaks)
    hall.world.say('Potter', 'Ron, what did you find?')
    hall.will['Ron'] = [{'tool': speaks_with, 'text': 'I found the map.'}, {'tool': speaks_with, 'text': 'It was under the stairs.'}]
    wake(ron)
    assert [e['text'] for e in hall.world.log() if e['by'] == 'Ron'] == ['It was under the stairs.']
    assert 'Draconia has told me.' in acting(hall)[1].partition('## What I have done since')[2]
    turn = ron._load_reasoning_records()[-1]
    assert 'Draconia has told me.' in account(turn)
    # McGonagall came upon the words she had held back, and said them after all.
    assert not any('I found the map.' in account(turn, brief=brief) for brief in (False, True))

    ron._handle_tick()      # it does not come a second time
    hall.world.say('Draconia', 'Supper.')
    hall.read.clear()
    wake(ron)
    before = acting(hall)[0].partition('## Now')[0]
    assert -1 < before.find('Draconia has told me.') < before.find('I: “It was under the stairs.”')
