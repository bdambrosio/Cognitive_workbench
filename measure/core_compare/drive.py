"""One life, from a script, in one version of the chat loop. Run by compare.py, not by hand.

    drive.py SCRIPT CODE MODE WORLD OUT

SCRIPT  a name in scripts.py
CODE    old (src/chat) or new (src/core)
MODE    record: the model answers, and each answer is kept in OUT/answers.jsonl
        replay: the kept answers are given again, and no model is asked
        drill: the answers are those that scripts.py sets, and no model is asked
WORLD   the folder the agent's files go to
OUT     requests.jsonl (all that was sent to the model), published.jsonl (all that
        was published), functions.txt (what ran), and misses.jsonl (requests that
        the recording does not hold)

So that two runs can be compared to the letter, the clock moves only when the script
or an answer of the model moves it, ids are numbered, and work that is normally done
beside a turn is done after it. Nothing but the model can be reached, and no
other program is started.
"""
import hashlib
import itertools
import json
import os
import queue
import random
import socket
import subprocess
import sys
import threading
import time
import types
import uuid
from datetime import timedelta
from pathlib import Path

HERE, ROOT = Path(__file__).resolve().parent, Path(__file__).resolve().parents[2]
SCRIPT, CODE, MODE, WORLD, OUT = sys.argv[1], sys.argv[2], sys.argv[3], Path(sys.argv[4]), Path(sys.argv[5])
sys.path[:0] = [str(ROOT / 'src'), str(HERE)]
MODEL = ('127.0.0.1', 5000)

# These are compiled against the real clock and crash on another.
import faiss, numpy, pandas, requests, sentence_transformers, yaml  # noqa: E401,E402,F401

# ---- the clock ---------------------------------------------------------------
import datetime as _dt  # noqa: E402

_real_datetime = _dt.datetime


class Clock:
    now = _real_datetime(2027, 3, 1, 9, 0, tzinfo=_dt.timezone(timedelta(hours=-8))).timestamp()


class datetime(_real_datetime):
    @classmethod
    def now(cls, tz=None):
        return cls.fromtimestamp(Clock.now, tz)

    @classmethod
    def utcnow(cls):
        return cls.fromtimestamp(Clock.now, _dt.timezone.utc).replace(tzinfo=None)

    @classmethod
    def today(cls):
        return cls.fromtimestamp(Clock.now)


_dt.datetime = datetime
_wall = time.monotonic
time.time = time.monotonic = time.perf_counter = lambda: Clock.now
time.sleep = lambda s: None

# ---- ids ---------------------------------------------------------------------
_numbers = itertools.count(1)
uuid.uuid4 = lambda: uuid.UUID(hashlib.md5(b'%d' % next(_numbers)).hexdigest())

# ---- nothing else can be reached or started ----------------------------------
_connect = socket.socket.connect


def _only_the_model(self, address):
    if address != MODEL:
        raise ConnectionRefusedError('not in a comparison')      # the address is another one each time
    return _connect(self, address)


socket.socket.connect = _only_the_model
_run = subprocess.run


def _only_git(args, *a, **k):
    if args and args[0] == 'git':       # the substrate line: the same in both runs
        return subprocess.CompletedProcess(args, 0, stdout='0000000\n' if 'rev-parse' in args else '', stderr='')
    raise OSError(f'not in a comparison: {args}')


subprocess.run = _only_git

# The memories that a helper chooses from are shown to it in a random order.
random.seed(0)

# ---- the model ---------------------------------------------------------------
import scripts
_post, _get = requests.post, requests.get
_asked = open(OUT / 'requests.jsonl', 'w')
_misses = open(OUT / 'misses.jsonl', 'w')
_kept = OUT / 'answers.jsonl' if MODE == 'record' else Path(os.environ['ANSWERS'])
_answers, _order, _models = {}, [], None
if MODE == 'drill':
    _models = {'data': [{'id': 'nvidia/Qwen3.8-Flash-Next-FP4-Local', 'max_model_len': 262144}]}
elif MODE == 'replay':
    for line in _kept.read_text().splitlines():
        r = json.loads(line)
        if 'models' in r:
            _models = r['models']
        else:
            _answers.setdefault(r['key'], []).append(r['answer'])
            _order.append(r['answer'])
else:
    _kept = open(_kept, 'w')
_n = itertools.count()


class Answer:
    ok, status_code, reason, headers = True, 200, 'OK', {}

    def __init__(self, data):
        self._data, self.text = data, json.dumps(data)

    def json(self):
        return json.loads(self.text)

    def raise_for_status(self):
        pass


def post(url, headers=None, json=None, timeout=None, **k):
    if not url.startswith('http://127.0.0.1:5000/'):       # refused where a connection is made
        return _post(url, headers=headers, json=json, timeout=timeout, **k)
    body, n = json, next(_n)
    text = globals()['json'].dumps(body, ensure_ascii=False, sort_keys=True)
    key = hashlib.sha1(text.encode()).hexdigest()
    print(globals()['json'].dumps({'n': n, 'key': key, 'body': body}, ensure_ascii=False), file=_asked, flush=True)
    if MODE == 'record':
        r = _post(url, headers=headers, json=body, timeout=600)
        r.raise_for_status()
        answer = r.json()
        print(globals()['json'].dumps({'key': key, 'answer': answer}, ensure_ascii=False), file=_kept, flush=True)
    elif MODE == 'drill':
        answer = {'choices': [{'message': {'role': 'assistant', 'content': scripts.answer(body)}, 'finish_reason': 'stop'}],
                  'usage': {'prompt_tokens': 0, 'completion_tokens': 0}}
    elif _answers.get(key):
        answer = _answers[key].pop(0)
    else:
        print(globals()['json'].dumps({'n': n}), file=_misses, flush=True)
        if n >= len(_order):
            raise requests.exceptions.HTTPError('the recording has no more answers')
        answer = _order[n]
    Clock.now += 7
    return Answer(answer)


def get(url, *a, **k):
    global _models
    if not url.endswith('/v1/models'):
        raise requests.exceptions.ConnectionError(f'not in a comparison: {url}')
    if _models is None:
        _models = _get(url, timeout=10).json()
        print(json.dumps({'models': _models}), file=_kept, flush=True)
    return Answer(_models)


requests.post, requests.get = post, get

# ---- work beside a turn is done after it --------------------------------------
_start, _later = threading.Thread.start, []


def start(self):
    if isinstance(self, threading.Timer):       # it would wait in the real time
        return
    if getattr(self._target, '__name__', '') == '_bg_worker':
        _later.append(self)
    else:
        _start(self)


threading.Thread.start = start


class Now:
    """Stands where the queue of work after a turn is: does it at once."""
    def submit(self, f, *a, **k):
        try:
            f(*a, **k)
        except Exception:
            import traceback
            traceback.print_exc()

    def shutdown(self, wait=True):
        pass


# ---- a life ------------------------------------------------------------------
_published = open(OUT / 'published.jsonl', 'w')


class Wire:
    """Stands where a publisher is."""
    def __init__(self, key):
        self.key = key

    def undeclare(self):
        pass

    def put(self, payload, *_a, **_k):
        payload = payload.decode() if isinstance(payload, bytes) else str(payload)
        print(json.dumps({'key': self.key, 'payload': payload}, ensure_ascii=False), file=_published, flush=True)


class Session:
    opened = []

    def declare_publisher(self, key, *_a, **_k):
        self.opened.append(f'publishes {key}')
        return Wire(key)

    def declare_subscriber(self, key, does, *_a, **_k):
        self.opened.append(f'hears {key}: {does.__name__}')
        return Wire(key)

    def declare_queryable(self, key, does, *_a, **_k):
        self.opened.append(f'answers {key}: {does.__name__}')
        return Wire(key)

    def close(self):
        # In no order: nothing depends on which of them is opened first.
        (WORLD / 'wires.txt').write_text('\n'.join(sorted(self.opened)))


def loop_class(person: bool):
    if CODE == 'old':
        if person:
            from chat.person import PersonLoop as Loop
        else:
            from chat.chat_loop import ChatLoop as Loop
    else:
        from core.extensions import hogsworth, jill
        Loop = hogsworth.Hogsworth if person else jill.Jill
    return Loop


def as_before():
    """Takes back in the new code what it does otherwise than the old on purpose
    (2026-12-31), so that everything else can still be compared to the letter.
    Each of these has its own test in tests/test_core_history.py. The other
    repairs of that day do not show in the scripts."""
    from datetime import datetime as moment, timezone
    from core import company, loop, memories

    def read_as_utc(text):
        t = moment.fromisoformat(str(text))
        return t if t.tzinfo else t.replace(tzinfo=timezone.utc)
    memories.stored_time = read_as_utc                          # local times were taken for UTC
    company._TRIES_TO_KEEP = 1                                  # a turn that could not be kept was left at once
    loop.ChatLoop._delete_state_note = lambda *_a: None         # a state note was never deleted
    # All that was settled with somebody was written anew after every talk. Now only changes are named.
    # And every memory was filed under the last who spoke. Now it is filed under whom it is about.
    from core.extensions.hogsworth import Hogsworth
    Hogsworth._PROMPTS = {**company.TEXTS, **company.read_texts(ROOT / 'src/chat/person_prompts.md')}
    company.numbered = lambda settled: settled
    company.settled_after = lambda _stood, settled: '\n'.join(
        f'- {company._short(s, 400)}' for s in settled or [] if str(s).strip())


def live(name, config, steps):
    """Runs the agent's own `run` until `steps`, a generator, ends. Each time the
    inbox is empty, the next step is taken."""
    Loop = loop_class(bool((config.get('chat') or {}).get('person')))
    if CODE == 'new':
        as_before()
    a = Loop(name, dict(config, world_config={'world_name': str(WORLD)}), threading.Event())
    a._post_turn_executor = Now()
    a._acquire_character_lock, a._release_character_lock = lambda: None, lambda: None

    def open_wire():
        a._zenoh_session, a._peer_pubs = Session(), {}
        a._action_pub = Wire(f'cognitive/{name}/action')
    if MODE == 'drill':
        import zenoh
        zenoh.open = lambda *_a: Session()
    else:
        a._open_zenoh, a._shutdown_zenoh = open_wire, lambda: None
    a.hears = lambda text, source='User', **k: a._on_sense_data(types.SimpleNamespace(payload=json.dumps(
        {'mode': 'text', 'content': json.dumps({'source': source, 'text': text, **k})}).encode()))
    a.tick = lambda: a._on_sense_data(types.SimpleNamespace(payload=json.dumps(
        {'mode': 'text', 'content': json.dumps({'source': 'sensor:tick', 'text': ''})}).encode()))
    a.wait = wait
    script, take = steps(a), a._inbox.get

    def get_next(*_a, **_k):
        while True:
            while _later:
                _later.pop(0).run()
            try:
                return take(timeout=0)      # it would wait for ever: the clock stands still
            except queue.Empty:
                pass
            try:
                step = next(script)
                print(f'[{datetime.now():%a %H:%M}] {name}: {step}', flush=True)
            except StopIteration:
                return {'__shutdown__': True}
    a._inbox.get = get_next
    a.run()
    return a


def wait(**k):
    Clock.now += timedelta(**k).total_seconds()


_ran = set()
_dirs = tuple(str(ROOT / 'src' / d) + '/' for d in ('chat', 'core'))


def _note(frame, event, _arg):
    if event == 'call' and frame.f_code.co_filename.startswith(_dirs):
        _ran.add((frame.f_code.co_filename, frame.f_code.co_qualname))


if __name__ == '__main__':
    began = _wall()
    sys.setprofile(_note)
    getattr(scripts, SCRIPT)(live, wait, WORLD)
    sys.setprofile(None)
    (OUT / 'functions.txt').write_text('\n'.join(sorted(f'{Path(f).relative_to(ROOT / "src")} {q}' for f, q in _ran)))
    print(f'{next(_n)} requests, {_wall() - began:.0f} s')
    sys.stdout.flush()
    os._exit(0)         # a worker that waits in the real time would keep it open
