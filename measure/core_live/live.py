#!/usr/bin/env python3
"""Run the Hogsworth cast in a test world.

    live.py run WORLD PROGRAMME [--life N] [--members NAME ...]
    live.py times WORLD

WORLD must begin with `test_`. If it does not exist, it is made from
scenarios/hogsworth_start. This is the real launcher (src/launcher.py) with
draconia.yaml; what is different, in this process only:
  - the clock is moved, as PROGRAMME says, and Bruce's part is played from it;
  - a message channel of its own, so that it hears no other world;
  - no search-web, which costs money, and no exec-script, whose scratch folder
    goes by the name of the character only, so that a test could leave files
    there for the same character of the real world;
  - its log is WORLD/engine.log, and every turn and every model call is
    written to WORLD/turns.jsonl and WORLD/calls.jsonl.
A character that is running elsewhere cannot be started here as well.

PROGRAMME is a YAML list of lives. Each life is one start and stop of the
engine; `--life N` runs only that one (from 1), otherwise all run one after
the other. A life is a list of parts:
    clock:    what the clock is set to at the start, '2027-01-03 15:58'
    minutes:  how long it then runs
    bruce:    what Bruce does, in order: [{at: minutes after the start, and one
              of  post: file or pattern under WORLD/letters
                  say: text | go: place | do: what | write: {to: NAME, text: ...}}]
Between two parts the clock is moved when no model call has been under way for
5 seconds, or after 2 minutes.

`times` tells how long people waited for an answer, from those files.
"""
import argparse
import builtins
import datetime as dt
import json
import logging
import os
import signal
import statistics
import subprocess
import sys
import threading
import time
import types
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
SRC, SCENARIOS = ROOT / 'src', ROOT / 'scenarios'
OWN_BUS = 50   # added to the port_offset of draconia.yaml

_real, _shift = dt.datetime, dt.timedelta(0)


class _AnyDatetime(type):
    def __instancecheck__(cls, x):
        return isinstance(x, _real)


class Moved(_real, metaclass=_AnyDatetime):
    @classmethod
    def now(cls, tz=None):
        t = _real.now(tz) + _shift
        return cls(t.year, t.month, t.day, t.hour, t.minute, t.second, t.microsecond, t.tzinfo, fold=t.fold)

    @classmethod
    def utcnow(cls):
        return cls.now(dt.timezone.utc).replace(tzinfo=None)

    @classmethod
    def today(cls):
        return cls.now()


def move_the_clock() -> None:
    """Gives `Moved` to the code of this project, wherever it imports datetime.
    Compiled libraries keep the real one: with the other, one of them crashed."""
    moved, real_import = types.ModuleType('datetime'), builtins.__import__
    moved.__dict__.update({**vars(dt), 'datetime': Moved})

    def import_(name, globals=None, locals=None, fromlist=(), level=0):
        ours = name == 'datetime' and str((globals or {}).get('__file__') or '').startswith(str(SRC))
        return moved if ours else real_import(name, globals, locals, fromlist, level)
    builtins.__import__ = import_


def set_clock(to: str) -> None:
    global _shift
    _shift = _real.fromisoformat(str(to)) - _real.now()


class Record:
    """Lines for turns.jsonl and calls.jsonl, and whether anything is under way."""

    def __init__(self, world: Path):
        self.world, self.lock, self.open, self.quiet_since = world, threading.Lock(), 0, time.monotonic()

    def line(self, file: str, **what) -> None:
        with self.lock, open(self.world / file, 'a') as f:
            f.write(json.dumps(what, ensure_ascii=False) + '\n')

    def around(self, cls, method: str, file: str, about) -> None:
        inner, me = getattr(cls, method), self
        calls = file == 'calls.jsonl'

        def outer(obj, *a, **k):
            began, t0, failed = Moved.now().astimezone().isoformat(), time.monotonic(), ''
            if calls:
                with me.lock:
                    me.open += 1
                    under_way = me.open
            try:
                return inner(obj, *a, **k)
            except BaseException as e:
                failed = type(e).__name__
                raise
            finally:
                if calls:
                    with me.lock:
                        me.open -= 1
                        me.quiet_since = time.monotonic()
                me.line(file, began=began, took=round(time.monotonic() - t0, 2), failed=failed,
                        **({'under_way': under_way} if calls else {}), **about(obj, a, k))
        setattr(cls, method, outer)

    def wait_until_quiet(self) -> None:
        end = time.monotonic() + 120
        while time.monotonic() < end and (self.open or time.monotonic() - self.quiet_since < 5):
            time.sleep(0.5)


def play(life: list, world: Path, record: Record) -> None:
    """Bruce's part, and the clock. Ends the engine when the life is over."""
    from places.bruce import NAME, command, post
    from places.places import Cannot, Places
    places = Places(world / 'world')
    try:
        for n, part in enumerate(life):
            if n:
                record.wait_until_quiet()
                set_clock(part['clock'])
            began = time.monotonic()
            print(f"--- the clock: {Moved.now():%a %-d %b %H:%M}, for {part['minutes']} minutes", flush=True)
            for act in part.get('bruce') or []:
                time.sleep(max(0, began + act['at'] * 60 - time.monotonic()))
                try:
                    if 'post' in act:
                        files = sorted((world / 'letters').glob(act['post']))
                        if not files:
                            raise ValueError(f"no letter {act['post']}")
                        for f in files:
                            post(places, f)
                    elif 'write' in act:
                        places.letter(NAME, [act['write']['to']], act['write']['text'])
                    elif 'say' in act:
                        places.say(NAME, act['say'])
                    else:
                        word = 'go' if 'go' in act else 'do'
                        command(places, '/' + word, act[word])
                except (Cannot, ValueError) as e:
                    print(f'BRUCE COULD NOT: {act}: {e}', flush=True)
            time.sleep(max(0, began + part['minutes'] * 60 - time.monotonic()))
    except Exception:
        logging.getLogger('live').exception('the programme broke off')
        print('THE PROGRAMME BROKE OFF, see engine.log', flush=True)
    os.kill(os.getpid(), signal.SIGINT)


def run(world: Path, life: list, members: list) -> None:
    os.chdir(SRC)
    sys.path[:0] = [str(SRC), str(ROOT)]
    set_clock(life[0]['clock'])
    move_the_clock()
    import launcher
    log = logging.FileHandler(world / 'engine.log')
    log.setFormatter(launcher.file_handler.formatter)
    log.setLevel(logging.INFO)
    root = logging.getLogger()
    root.removeHandler(launcher.file_handler)
    root.addHandler(log)
    launcher.file_handler = log

    import chat.backend
    from core.extensions.hogsworth import Hogsworth
    record = Record(world)
    record.around(Hogsworth, '_process_user_turn', 'turns.jsonl',
                  lambda o, a, k: {'who': o.character_name, 'source': k.get('source', a[0] if a else ''), 'own': bool(k.get('autonomous'))})
    record.around(chat.backend._ChatBackend, 'chat', 'calls.jsonl',
                  lambda o, a, k: {'thread': threading.current_thread().name, 'effort': k.get('reasoning_effort')})

    given, offset = launcher.load_scenario, launcher.apply_port_offset

    def scenario(file):
        s = given(file)
        s['private_log'] = False    # a test world: its log may say everything
        for c in s['characters'].values():
            c['chat'] = {**c['chat'], 'tools': [t for t in c['chat']['tools'] if t not in ('search-web', 'exec-script')]}
        return s
    launcher.load_scenario, launcher.apply_port_offset = scenario, lambda n: offset(n + OWN_BUS)
    threading.Thread(target=play, args=(life, world, record), daemon=True).start()
    sys.argv = ['launcher.py', 'draconia.yaml', '--world-name', world.name, '--autonomy',
                *(['--characters', *members] if members else [])]
    launcher.main()


def times(world: Path) -> None:
    lines = lambda f: [json.loads(x) for x in f.read_text().splitlines() if x.strip()] if f.exists() else []
    at = lambda s: _real.fromisoformat(s).timestamp()
    turns, calls, log = lines(world / 'turns.jsonl'), lines(world / 'calls.jsonl'), lines(world / 'world/log.jsonl')
    spread = lambda v: f'{len(v):4}  middle {statistics.median(v):5.0f} s   nine in ten under {sorted(v)[int(.9 * (len(v) - 1))]:5.0f} s   longest {max(v):5.0f} s' if v else '   0'
    by = {}
    for t in turns:
        by.setdefault(t['who'], []).append((at(t['began']), at(t['began']) + t['took']))
    begins, ends, first = {}, {}, min((t[0] for v in by.values() for t in v), default=0)
    for e in log:
        if at(e['time']) < first - 60:      # from before these runs
            continue
        kind = 'letter' if e['kind'] == 'letter' else 'in a room'
        for who in e.get('to') or []:
            if e['kind'] in ('letter', 'say') and (next_ := next((t for t in sorted(by.get(who, [])) if t[0] >= at(e['time'])), None)):
                begins.setdefault(kind, []).append(next_[0] - at(e['time']))
                ends.setdefault(kind, []).append(next_[1] - at(e['time']))
    print(f'{world.name}: {len(turns)} turns, {len(calls)} model calls, {len(log)} events')
    for kind in begins:
        print(f'  {kind}: until the turn begins {spread(begins[kind])}\n  {kind}: until the turn ends   {spread(ends[kind])}')
    print(f"  a turn takes      {spread([t['took'] for t in turns])}\n  a model call takes{spread([c['took'] for c in calls])}")
    print(f"  model calls at once, at most: {max((c['under_way'] for c in calls), default=0)}")
    print(f"  failed: turns {[t['failed'] for t in turns if t['failed']]}, calls {[c['failed'] for c in calls if c['failed']]}")
    print(f"  turns of their own: {sum(t['own'] for t in turns)};  turns by person: " + ', '.join(f'{w} {len(v)}' for w, v in sorted(by.items())))


def main() -> None:
    import yaml
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('do', choices=('run', 'times'))
    ap.add_argument('world')
    ap.add_argument('programme', nargs='?', type=Path)
    ap.add_argument('--life', type=int)
    ap.add_argument('--members', nargs='+', default=[])
    a = ap.parse_args()
    if not a.world.startswith('test_'):
        ap.error('only a world whose name begins with test_')
    world = SCENARIOS / a.world
    if a.do == 'times':
        return times(world)
    if not a.programme:
        ap.error('which programme?')
    lives = yaml.safe_load(a.programme.read_text())
    if a.life:
        return run(world, lives[a.life - 1], a.members)
    if world.exists():
        ap.error(f'{world} is there already; with --life N it goes on from where it is')
    subprocess.run([sys.executable, SRC / 'places/worlds.py', 'new', a.world], check=True)
    for n in range(len(lives)):
        # Each life in a process of its own, as when the engine is stopped and started.
        subprocess.run([sys.executable, __file__, a.do, a.world, str(a.programme.resolve()), '--life', str(n + 1),
                        *(['--members', *a.members] if a.members else [])], check=True)


if __name__ == '__main__':
    main()
