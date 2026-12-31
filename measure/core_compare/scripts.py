"""The lives that both versions of the code are taken through. Everybody in them is
made up, and so is what is said. Each function is given `live` and `wait` of drive.py
and the empty folder of the world."""
import itertools
import json
import os
import shutil
from datetime import datetime, timedelta
from pathlib import Path
from types import SimpleNamespace

import yaml

ROOT = Path(__file__).resolve().parents[2]


def sheet(scenario, name, **more):
    """A character's settings, put together as launcher.py does it."""
    from launcher import parse_characters
    data = yaml.safe_load((ROOT / 'scenarios' / scenario).read_text())
    config = dict(parse_characters(data, data.get('llm_config') or {}, {}, data.get('setting', {})))[name]
    names = list(data['characters'])
    return {**config, 'autonomy_enabled': True, 'peers': [n for n in names if n != name], **more}


def jill(live, wait, world):
    """Jill's settings with an empty memory. The person who talks is invented."""
    config = sheet('jill-chat.yaml', 'Jill', exec_scope=None, external_repo='')

    def first_days(a):
        a.hears('Good morning. I am repairing an old rowing boat this month, a clinker dinghy from 1962, and I hope to have it in the water by the middle of April.')
        yield 'a first remark'
        wait(minutes=4)
        a.hears('Two of the planks near the keel are soft. I have been told that I can scarf in new larch, or replace them whole. Which would you do, and why?')
        yield 'a question that needs thought'
        wait(minutes=6)
        a.hears('What is 14 feet 3 inches in metres, and how many litres of varnish do I need for 11.5 square metres at 14 square metres a litre with three coats? Please use the calculator.')
        yield 'a question for a tool'
        wait(minutes=3)
        a.hears("Let's agree on something: whenever you give me a quantity to buy, add ten percent and say that you did.")
        yield 'a standing agreement'
        wait(minutes=20)
        a.hears('A new mail: subject "Your order of larch boards", from orders@timber.example', source='sensor:mail-watcher')
        yield 'a notice from a sensor'
        wait(minutes=2)
        a.hears('Please keep an eye on whether I have found a moisture meter. Ask me about it tomorrow. Take it up as a concern of your own.')
        yield 'a concern asked for'
        wait(minutes=5)
        a.hears('Would you look up in the background how long larch has to be steamed for a tight bend? Use dispatch with search-web, I do not need it now.')
        yield 'work in the background'
        wait(minutes=5)
        a.hears('Hello Jill, a routine note: the nightly scan found nothing new. Did you change anything on the machine today?', source='Sentinel', hops=1, xid='x1')
        yield 'a letter from another agent'
        wait(minutes=5)
        a.hears('Write a note of your own with the plan for the boat as you understand it so far.')
        yield 'a note of her own'
        wait(minutes=2)
        a.hears('That is all for today, thank you.', close=True)
        yield 'the end of a talk'
        (world / 'Jill' / 'memory' / 'schedule.yaml').write_text(yaml.safe_dump([
            {'text': 'Weather for varnishing', 'at': '2027-03-02 08:00', 'every_hours': 24, 'instruction': 'Say in one sentence what weather varnish needs. Do not look anything up.'},
            {'text': 'Check-in', 'after_quiet_hours': 3, 'instruction': 'Say something if there is something worth saying. Otherwise be silent.'}]))
        for h in range(26):
            wait(hours=1)
            a.tick()
            yield f'an hour passes ({h + 1})'
        a.hears('I found the meter. The planks read 24 percent, far too wet. What does that mean for April?')
        yield 'what a concern was waiting for'
        for h in range(5):
            wait(hours=3)
            a.tick()
            yield f'three hours pass ({h + 1})'

    def after_a_restart(a):
        a.hears('Good morning. Do you remember what I am working on, and what we agreed about quantities?')
        yield 'the first remark after a restart'
        wait(minutes=3)
        a.hears('Look through what you remember of our talks: when did I say I wanted to be finished? Use your recall tool.')
        yield 'thinking back'
        wait(minutes=3)
        a.hears('The meter matter is settled. Please retire that concern.')
        yield 'a concern let go'
        for d in range(4):
            wait(hours=26)
            a.tick()
            yield f'a day passes ({d + 1})'
        a.hears('I am back. How do things stand?')
        yield 'the last question'

    live('Jill', config, first_days)
    wait(hours=9)
    live('Jill', config, after_a_restart)


def _ron_at_home(world):
    """The rooms, with nobody's past in them, and the settings of one who lives there."""
    start = ROOT / 'scenarios' / 'hogsworth_start' / 'world'
    if not start.exists():
        raise SystemExit(f'{start} is not here. It is not in git; the script needs its rooms.')
    (world / 'world').mkdir()
    for f in ('people.json', 'places.json', 'hidden.json', 'state.json'):
        shutil.copy(start / f, world / 'world' / f)
    now = datetime.now().astimezone()
    at = lambda **k: (now + timedelta(**k)).isoformat(timespec='seconds')
    (world / 'world' / 'due.json').write_text(json.dumps([
        {'at': at(hours=5), 'to': ['Ron'], 'kind': 'calendar', 'for': at(hours=30), 'text': 'Supper at the kitchen table with Potter.'}]))
    os.environ['CW_PLACES'] = str(world / 'world')
    from places.places import Places
    town, home = Places(), "The Weasleys' house, Devon"
    places = json.loads((world / 'world' / 'places.json').read_text())
    for p in places.values():
        p.pop('opens', None)
    (world / 'world' / 'places.json').write_text(json.dumps(places, ensure_ascii=False))
    config = sheet('draconia.yaml', 'Ron')
    wakes = lambda a: a.hears('Something has come.', source='sensor:surroundings')
    return config, town, home, wakes


def ron(live, wait, world):
    """A Hogsworth character with an empty memory, in a made-up week in the same rooms."""
    config, town, home, wakes = _ron_at_home(world)

    def first_days(a):
        yield 'nothing yet'
        town.letter('Potter', ['Ron'], 'Ron, are you at home this week? I thought I might come down tomorrow, if your mother can bear it. I have slept badly and could do with a kitchen that is warm.')
        wakes(a)
        yield 'a letter'
        wait(minutes=50)
        town.letter('Hermione', ['Ron'], 'Have you still got my book on river birds? I need it by Friday. And tell me honestly how you are.')
        wakes(a)
        yield 'a letter from somebody else'
        wait(hours=2)
        town.letter('Potter', ['Ron'], 'Good. Then I come tomorrow at three, and stay for supper. I will bring the cider.')
        wakes(a)
        yield 'an appointment is made'
        for h in range(20):
            wait(hours=1)
            a.tick()
            yield f'an hour passes ({h + 1})'
        town.go('Potter', home)
        wakes(a)
        yield 'somebody comes in'
        for words in ('Here I am. It is colder on that platform than it has any right to be. Is there tea?',
                      'I keep dreaming of the same corridor. I did not want to put it in a letter.',
                      'Would you come with me on Saturday, to look at the old boathouse? At ten.'):
            wait(minutes=1)
            town.say('Potter', words)
            wakes(a)
            yield 'something is said'
        wait(minutes=2)
        town.happens(home, 'The lid of the kettle begins to rattle, and the kitchen window has steamed over.')
        wakes(a)
        yield 'something happens in the room'
        wait(minutes=3)
        town.go('Potter', "Potter's rooms, London")
        wakes(a)
        yield 'he leaves'
        for h in range(8):
            wait(hours=2)
            a.tick()
            yield f'two hours pass ({h + 1})'

    def after_a_restart(a):
        town.letter('Potter', ['Ron'], 'Thank you for yesterday. Do you remember what I told you about the corridor? I should like to know what you made of it.')
        wakes(a)
        yield 'a letter after a restart'
        for d in range(4):
            wait(hours=14)
            a.tick()
            yield f'half a day passes ({d + 1})'

    live('Ron', config, first_days)
    wait(hours=6)
    live('Ron', config, after_a_restart)


# ---- lives without a model ------------------------------------------------------
# What a model does in a few days is a small part of what the code allows. In these
# two, the actions are written here, so that each is taken at least once, also wrongly.

_will = []          # the next actions; an action may be a function of the agent
_who = [None]
#: A piece of a helper's instructions, and what that helper answers here.
_HELPERS = (
    ('Your job has five stages', lambda t: json.dumps({
        'frame': 'none', 'memories': [{'text': 'The dinghy is a clinker boat from 1962.', 'category': 'fact', 'polarity': 'positive'},
                                      {'text': f'The planks were looked at for the {next(_count)}th time.', 'category': 'event', 'polarity': 'positive'}],
        'user_concerns': [{'text': 'Whether the boat is ready by April', 'context': 'He asked about it.'}],
        'user_concerns_updated': [{'text': 'Whether the boat is ready by April', 'context': 'It is nearly certain now.'}],
        'user_concerns_closed': [], 'capability_gap': 'reading a moisture meter',
        'agent_concerns': [{'text': 'The wet planks', 'instruction': 'Ask how wet the planks are now.', 'rhythm_hours': 24}],
        'candidates': [{'text': 'Steaming larch', 'instruction': 'Find out how long larch is steamed.'}],
        'expectation_checks': [], 'fire_outcomes': [{'n': 1, 'outcome': 'engaged', 'evidence': 'He answered at once.'}]})),
    ('provenance auditor', lambda t: json.dumps({'claims': [{'claim': 'The boat is from 1962.', 'grounding': 'user_asserted', 'refs': ['user_input']}]})),
    ('autonomy triage', lambda t: json.dumps({'verdict': 'fire' if next(_count) % 2 else 'defer', 'reason': 'It is time.'})),
    ("on Ron's mind", lambda t: json.dumps({'verdict': 'fire' if next(_count) % 2 else 'defer', 'reason': 'It is time.'})),
    ('STATE OF MIND', lambda t: 'COMPANION MODEL: User\n\nCURRENT CHAPTER:\nHe repairs a boat.\n\nSTATE OF MIND:\nHe is patient.\n\nON THEIR MIND:\nThe wet planks.\n'),
    ('CHECK:', lambda t: 'Asked twice, no answer yet.\nCHECK: violated; aversive; he did not answer\nEXPECT: he answers by noon'),
    ('research worker', lambda t: json.dumps({'thought': 'enough', 'tool': 'respond', 'text': 'Larch is steamed for "an hour an inch".'})),
)
_count = itertools.count(1)


def answer(body):
    """The answer to one request in a life without a model."""
    text = '\n'.join(m['content'] if isinstance(m['content'], str) else str(m['content'][0].get('text')) for m in body['messages'])
    if (body.get('response_format') or {}).get('json_schema', {}).get('name') == 'react_action' and 'research worker' not in text[:4000]:
        act = _will.pop(0) if _will else {'tool': 'respond', 'text': 'That is all.'}
        act = act(_who[0]) if callable(act) else act
        return act if isinstance(act, str) else json.dumps({'thought': 'As written.', **act})
    return next((say(text) for piece, say in _HELPERS if piece in text), 'Nothing to add.')


def _concern(a, seed=False):
    """The number of a concern of the agent, one it was given or one it made."""
    return next((nid for nid, note, *_ in a._iter_active_agent_concerns() if bool((note.get('properties') or {}).get('seed')) == seed), 'Note_1')


def _asked(a, handler, key='x/Note_1', **payload):
    """A question of the resource browser or of the terminal, and what it is answered."""
    out = []
    query = SimpleNamespace(key_expr=key, payload=SimpleNamespace(to_bytes=lambda: json.dumps(payload).encode()),
                            reply=lambda *x, **k: out.append([str(y) for y in x] + [f'{n}={v}' for n, v in k.items()]))
    getattr(a, handler)(query)
    with open(a._memory_dir() / 'asked.txt', 'a') as f:      # so that it is compared
        print(handler, payload, out, file=f)
    return handler


def _questions(a, all_there_is=True):
    """Everything that is asked from outside, once each. Of a character the list of
    all it has is not asked: the two collections that leave_out names are in it."""
    mine = _concern(a)
    for h in (*(['_handle_resources_list_query'] if all_there_is else []), '_handle_own_notes_query', '_handle_resource_by_id_query', '_handle_status_query',
              '_handle_interrupt_query', '_handle_concerns_query'):
        yield _asked(a, h)
    yield _asked(a, '_handle_resource_update_query', content='Another text.')
    yield _asked(a, '_handle_remember_query', query='What is the boat made of?')
    for what in ({'action': 'set_instruction', 'value': 'Ask again.'}, {'action': 'set_rhythm_hours', 'value': 48}, {'action': 'close'}, {'action': 'reopen'}, {'action': 'abandon'},
                 {'action': 'activate'}, {'action': 'no such thing'}, {'action': 'delete'}):
        yield _asked(a, '_handle_concern_manage_query', concern_id=mine, **what)
    yield _asked(a, '_handle_concern_manage_query', action='wipe_non_seed')
    yield _asked(a, '_handle_resource_remove_query')


_COMMON = [
    [{'tool': 'mint', 'text': 'How the planks are drying', 'instruction': 'Ask what the meter reads.', 'rhythm_hours': 24}],
    [lambda a: {'tool': 'revise', 'concern_id': _concern(a), 'wip': 'Asked once.', 'rhythm_hours': 48, 'reason': 'It is slower than I thought.'},
     lambda a: {'tool': 'revise', 'concern_id': _concern(a, seed=True), 'text': 'Another text', 'reason': 'To see.'}],
    [{'tool': 'note', 'op': 'create', 'name': 'Boat', 'text': 'Larch, 24 percent.'}, {'tool': 'note', 'op': 'update', 'name': 'Boat', 'text': 'Larch, 20 percent.'},
     {'tool': 'note', 'op': 'read', 'name': 'Boat'}, {'tool': 'note', 'op': 'search', 'query': 'wood'}, {'tool': 'note', 'op': 'list'}, {'tool': 'note', 'op': 'read', 'name': 'None'}],
    [{'tool': 'collection', 'op': 'create', 'name': 'Papers', 'description': 'About the boat'}, {'tool': 'collection', 'op': 'add', 'name': 'Papers', 'note': 'Boat'},
     {'tool': 'collection', 'op': 'read', 'name': 'Papers'}, {'tool': 'collection', 'op': 'remove', 'name': 'Papers', 'note': 'Boat'}, {'tool': 'collection', 'op': 'delete', 'name': 'Papers', 'reason': 'Done.'}],
    [{'tool': 'recall', 'query': 'the planks'}, {'tool': 'memory', 'op': 'retire', 'id': 'Note_2', 'reason': 'It was wrong.'}, {'tool': 'memory', 'op': 'restore', 'id': 'Note_2', 'reason': 'It was right.'}],
    ['This is not an action.', '{"thought": "cut off', {'tool': 'respond', 'text': 'Now it is.'}],
    ['no', 'no', 'no', 'no', 'no'],
    [{'tool': 'fly', 'to': 'the moon'}, {'tool': 'search-web', 'query': 'How is larch steamed?'}, {'tool': 'calculate', 'expression': '17 * 3'}],
    [{'tool': 'calculate', 'expression': f'{n} * 3'} for n in range(20)],
    [{'tool': 'yield', 'next': 'Two planks are measured, the third is left.', 'text': 'I go on later.'}],
    [{'tool': 'yield', 'next': 'The third is left.'}],
    [lambda a: {'tool': 'retire', 'concern_id': _concern(a), 'reason': 'It is settled.'}, {'tool': 'retire', 'concern_id': 'Note_999', 'reason': 'It is settled.'}],
    [lambda a: _asked(a, '_handle_interrupt_query') and {'tool': 'calculate', 'expression': '2 + 2'}],
    [{'tool': 'respond', 'text': ''}],
]


def jill_drill(live, wait, world):
    config = sheet('jill-chat.yaml', 'Jill', exec_scope=None, external_repo='')
    hers = [
        [{'tool': 'concern-state', 'collection': 'both', 'status': 'any'}, lambda a: {'tool': 'concern-state', 'by_id': _concern(a)}, {'tool': 'concern-state', 'min_activation': 'much'}],
        [{'tool': 'display', 'content': '<p>A plank</p><img src="/proxy?url=http://boats.example/page">', 'format': 'html'}, {'tool': 'display', 'content': '| a | b |', 'format': 'markdown'}],
        [{'tool': 'display', 'content': '# A plank', 'format': 'markdown'}, {'tool': 'respond', 'text': 'It is on the screen.', 'popup': 'suppress'}],
        [{'tool': 'respond', 'text': 'Read this.', 'popup': 'loudly'}],
        [{'tool': 'actions', 'op': 'add', 'text': 'Buy larch', 'context': 'He asked.', 'remind_at': '2027-03-01 18:00'}, {'tool': 'actions', 'op': 'list'}],
        [{'tool': 'agent-say', 'to': 'Sentinel', 'text': 'Is all well?'}, {'tool': 'agent-say', 'to': 'Nobody', 'text': 'Is all well?'}],
        [{'tool': 'security', 'query': 'Who is on the network?'}],
        [{'tool': 'inspect', 'query': 'Where is the clock read?'}],
        [{'tool': 'inspect_external', 'query': 'What is this?'}],
        [{'tool': 'justify'}, {'tool': 'justify', 'turn_seq': 'last'}, {'tool': 'justify', 'turn_seq': 2}],
        [{'tool': 'process_text', 'source': 'Larch is steamed for an hour an inch.', 'instruction': 'Shorten it.'}, {'tool': 'process_text', 'source': '$step1', 'instruction': 'Shorten it again.'},
         {'tool': 'process_text', 'source': '', 'instruction': ''}, {'tool': 'respond', 'text': '$step2'}],
        [{'tool': 'dispatch', 'label': 'steam', 'run': 'research', 'query': 'How long is larch steamed?', 'legs': 2}, {'tool': 'dispatch', 'label': 'code', 'run': 'inspect', 'query': 'Where is the clock read?'},
         {'tool': 'dispatch', 'label': 'web', 'run': 'search-web', 'query': 'larch'}, {'tool': 'dispatch', 'label': '', 'run': 'fly', 'query': ''}, {'tool': 'task', 'op': 'list'}],
        [{'tool': 'task', 'op': 'status', 'label': 'steam'}, {'tool': 'task', 'op': 'stop', 'label': 'steam'}, {'tool': 'task', 'op': 'resume', 'label': 'steam'}, {'tool': 'task', 'op': 'answer', 'label': 'steam', 'text': 'Yes.'}],
        [{'tool': 'research', 'query': 'How long is larch steamed?'}, {'tool': 'camera-capture'}],
    ]

    def days(a):
        _who[0] = a
        for n, acts in enumerate(_COMMON[:-2] + hers + _COMMON[-2:]):
            _will[:] = acts
            wait(minutes=7)
            a.hears(f'This is remark {n + 1}, about the planks of the boat.')
            yield f'actions {n + 1}'
        _will[:] = [{'tool': 'respond', 'text': 'Good day, Sentinel.'}]
        a.hears('Is all well with you?', source='Sentinel', hops=1, xid='x1')
        yield 'another agent'
        _will[:] = [{'tool': 'agent-say', 'to': 'Sentinel', 'text': 'And with you?'}]
        a.hears('Is all still well with you?', source='Sentinel', hops=9, xid='x2')
        yield 'another agent, for too long'
        (world / 'Jill' / 'memory' / 'schedule.yaml').write_text(yaml.safe_dump([
            {'text': 'Mail', 'at': '2027-03-02 08:00', 'every_hours': 12, 'tools': ['calculate'], 'show_said': True, 'instruction': 'Look at the mail.'},
            {'text': 'Check-in', 'after_quiet_hours': 3, 'show_said': True, 'instruction': 'Say something.'}, {'text': 'Not readable', 'at': 'soon'}]))
        for h in range(20):
            _will[:] = [{'tool': 'search-web', 'query': 'larch'}, {'tool': 'calculate', 'expression': '1+1'}] if h % 3 else [{'tool': 'yield', 'next': 'More is left.'}]
            wait(hours=3)
            a.tick()
            yield f'three hours pass ({h + 1})'
        for path in ('/nowhere', str(ROOT / 'docs'), None):
            yield _asked(a, '_handle_external_repo_query', action='set' if path else 'clear', path=path)
            yield _asked(a, '_handle_external_repo_query', action='get')
            _will[:] = [{'tool': 'inspect_external', 'query': 'What is this?'}]
            a.hears('What is in that folder?')
            yield 'a folder to read'
        yield from _questions(a)

    live('Jill', config, days)
    wait(hours=9)
    live('Jill', config, lambda a: iter(('a restart',)))


def ron_drill(live, wait, world):
    config, town, home, wakes = _ron_at_home(world)
    his = [
        [{'tool': 'look'}, {'tool': 'say', 'text': 'Tea?'}, {'tool': 'say', 'text': 'Not a word of it to Mum.', 'quietly_to': ['Potter']}, {'tool': 'say', 'text': 'Hello?', 'quietly_to': ['Hermione']}],
        [{'tool': 'do', 'what': 'fill the kettle'}, {'tool': 'do', 'what': ''}, {'tool': 'say', 'text': ''}],
        [{'tool': 'write', 'to': 'Hermione', 'text': 'I have your book.'}, {'tool': 'write', 'to': 'Nobody', 'text': 'Hello.'}],
        [{'tool': 'go', 'to': "King's Cross station"}, {'tool': 'go', 'to': 'the moon'}, {'tool': 'go', 'to': home}],
        [{'tool': 'inspect', 'query': 'Where am I?'}, {'tool': 'dispatch', 'label': 'x', 'run': 'inspect', 'query': 'y'}, {'tool': 'display', 'content': 'x'}],
    ]

    def days(a):
        _who[0] = a
        yield 'nothing yet'
        town.go('Potter', home)
        for n, acts in enumerate(his + _COMMON[:-2] + _COMMON[-2:]):
            _will[:] = acts
            wait(minutes=7)
            if n % 2:
                town.letter('Hermione', ['Ron'], f'This is letter {n}, about the book and the boat.')
            else:
                town.say('Potter', f'This is remark {n}, about the planks of the boat.')
            wakes(a)
            yield f'actions {n + 1}'
        for h in range(20):
            _will[:] = [{'tool': 'search-web', 'query': 'larch'}] if h % 3 else [{'tool': 'yield', 'next': 'More is left.'}]
            wait(hours=3)
            a.tick()
            yield f'three hours pass ({h + 1})'
        yield from _questions(a, all_there_is=False)

    live('Ron', config, days)
    wait(hours=9)
    live('Ron', config, lambda a: iter(('a restart',)))
