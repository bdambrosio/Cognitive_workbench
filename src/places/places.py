"""A small shared world: places, who is where, and one record of what happened.

Characters act in it with the `act` tool (src/tools_places/act) and take in
what others do through the `surroundings` sensor. When something has passed,
the `afterwards` sensor gives it to them once more, whole. Bruce is in it
through src/places/bruce.py. There is no process of its own: whoever acts
waits for the others, asks the model what comes of it, and adds to the record.
People are told what reached them meanwhile.

The folder (scenarios/draconia_chat/world, or CW_PLACES) holds:
    people.json     {name: where they are at the start}
    places.md       what anyone may know of the places
    hidden.md       what is so but nobody has seen. Private: not for Bruce
    due.json        things that happen by themselves at a set time, optional:
                    [{"at": "2027-06-05T17:00", "what": "...",
                      "who": ["Potter"] or "in": "Hogsworth"}]
    record.jsonl    what happened, only ever added to
    seen/<name>.json  how far each person has been told

A person is only ever given entries whose `who` has their name.
"""
import fcntl
import json
import logging
import os
import re
import time
from contextlib import contextmanager
from datetime import datetime, timedelta
from pathlib import Path

import requests

from chat.backend import backend_from_llm_config
from places import acts
from utils.json_utils import repair_json_string

logger = logging.getLogger(__name__)

_REPO = Path(__file__).resolve().parents[2]
_PROMPTS = dict(re.findall(r'<!-- prompt: (\w+) -->\n(.*?)\n<!-- end -->',
                           (Path(__file__).parent / 'prompts.md').read_text(), re.S))
#: Most turns a person is given in an hour. Nothing else stops two people in
#: one room from answering each other for ever. The rehearsed ball gave each
#: about 78 an hour (2026-12-26).
TURNS_PER_HOUR = 120
#: People together, and nothing done or said for this long: each is given one
#: more turn, one after the other. Without it, once both have let a moment
#: pass nothing would reach either again (first rehearsal, 2026-12-26).
LULL = timedelta(minutes=1)
#: Something is over for a person when nothing has reached them for this long.
OVER_AFTER = timedelta(minutes=15)
#: Most entries a person is reminded of on a turn that comes from elsewhere.
LATELY = 40
#: And of what the world itself did that day, such as a ball beginning, most
#: entries besides those. They say what an evening was.
EVENTS = 12
#: Seconds the model may take over one answer. With five people acting most take
#: 15 and some 40. The backend starts a call that timed out again, twice.
ANSWER_WITHIN = 90
_damage_logged = set()


class NothingHappened(Exception):
    """The model gave no usable answer; the record is unchanged."""


class Busy(Exception):
    """The lock is held, and the caller did not want to wait."""


def folder() -> Path:
    return Path(os.environ.get('CW_PLACES') or _REPO / 'scenarios/draconia_chat/world')


def local_model():
    return backend_from_llm_config({'server': 'local', 'reasoning_levels': 'model'})


#: For this long after something private, what a person does is taken for an
#: answer to it when nobody else takes it in. See Places._circle.
ANSWERED_WITHIN = timedelta(minutes=5)


def as_told(entry: dict) -> str:
    """An entry as the people it reached read it: they can see the mark."""
    return entry['what'] + (' (marked private)' if entry.get('private') else '')


class Places:
    def __init__(self, where: Path = None, backend=None):
        self.dir = Path(where or folder())
        self._backend = backend     # for what was set to happen; see _enter_due
        self.start = json.loads((self.dir / 'people.json').read_text())

    # ---- files ----
    @contextmanager
    def lock(self, which: str = '', wait: bool = True):
        """'' to act: one at a time, for as long as the model takes.
        '-<name>' while that person acts, waiting included.
        '-files' for a moment, to add to the record or change what a person
        has been told. Always taken in the order: name, '', files."""
        with open(self.dir / f'.lock{which}', 'a') as f:
            try:
                fcntl.flock(f, fcntl.LOCK_EX | (0 if wait else fcntl.LOCK_NB))
            except BlockingIOError:
                raise Busy()
            yield

    def record(self) -> list:
        file = self.dir / 'record.jsonl'
        out = []
        # Split at line ends only: splitlines() also splits inside an entry
        # that contains, for example, a Unicode line separator.
        for ln in file.read_text(errors='replace').split('\n') if file.exists() else []:
            try:
                if ln.strip():
                    out.append({'id': 0, **json.loads(ln)})
            except (ValueError, TypeError):
                # One damaged line must not stop everybody. It stays in the file.
                if ln not in _damage_logged:
                    _damage_logged.add(ln)
                    logger.error(f'places: damaged line in {file} passed over ({len(ln)} characters)')
        return out

    def _add(self, lines: list) -> None:
        file = self.dir / 'record.jsonl'
        n = max((ln['id'] for ln in self.record()), default=0)
        text = ''.join(json.dumps({'id': n + i, **ln}, ensure_ascii=False) + '\n'
                       for i, ln in enumerate(lines, 1))
        # After a half-written line, begin a new one.
        if file.exists() and not file.read_bytes().endswith(b'\n') and file.stat().st_size:
            text = '\n' + text
        with open(file, 'a') as f:
            f.write(text)
            f.flush()
            os.fsync(f.fileno())

    def seen(self, name: str) -> dict:
        file = self.dir / 'seen' / f'{name}.json'
        return {'told': 0, 'closed': 0, 'turns': [],
                **(json.loads(file.read_text()) if file.exists() else {})}

    def _save_seen(self, name: str, seen: dict) -> None:
        (self.dir / 'seen').mkdir(exist_ok=True)
        file = self.dir / 'seen' / f'{name}.json'
        part = file.with_suffix('.part')
        with open(part, 'w') as f:
            f.write(json.dumps(seen))
            f.flush()
            os.fsync(f.fileno())
        os.replace(part, file)

    def _text(self, name: str) -> str:
        file = self.dir / name
        return file.read_text().strip() if file.exists() else ''

    # ---- where people are ----
    def where(self, record: list = None) -> dict:
        at = dict(self.start)
        for ln in self.record() if record is None else record:
            if ln.get('moved'):
                at[ln['by']] = ln['at']
        return at

    def with_(self, name: str, record: list = None) -> list:
        """Who is with a person. The model says so each time somebody acts;
        for two people, what was said last about either of them holds. Never
        worked out from the wording of where they are."""
        near = set()
        for ln in self.record() if record is None else record:
            if 'near' in ln:
                if ln['by'] == name:
                    near = set(ln['near'])
                elif name in ln['near']:
                    near.add(ln['by'])
                else:
                    near.discard(ln['by'])
        return [p for p in self.start if p in near]

    def here(self, name: str) -> str:
        """Where a person is and who is with them, in a sentence each."""
        others = self.with_(name)
        return (f"You are at: {self.where()[name]}. "
                + (f"Here with you: {', '.join(others)}." if others
                   else "None of the people you know is with you."))

    def lately(self, name: str, writer: str = '', now: datetime = None) -> str:
        """For a turn that did not come from the world, such as a message:
        where a person is, where the writer is, and what the person has taken
        in that is not yet among their memories, or that is less than a day
        old. Without it both Ron and Potter answered each other as if the
        letters they had just read did not exist (seen live 2026-12-27), and
        four of five said after a ball that there had been none: a memory of
        it is there, but a short question does not always bring it back
        (rehearsal, the same day)."""
        seen, record = self.seen(name), self.record()
        day_ago = ((now or datetime.now()) - timedelta(days=1)).isoformat()
        mine = [ln for ln in record if ln['what'] and name in ln['who'] and ln['id'] <= seen['told']
                and (ln['id'] > seen['closed'] or ln['time'] > day_ago)]
        events = [ln for ln in mine[:-LATELY] if not ln.get('by')][-EVENTS:]
        mine = [f"[{datetime.fromisoformat(ln['time']):%A %H:%M}] {as_told(ln)}" for ln in events + mine[-LATELY:]]
        away = writer in self.start and writer not in self.with_(name, record)
        return '\n'.join(filter(None, [
            self.here(name),
            away and f'{writer} is not with you. {writer} is at: {self._areas(record)[writer]}.',
            mine and 'What you saw and heard lately, oldest first:', *mine]))

    def did(self, name: str) -> str:
        """What a person has done in the last day, without what was said.
        `lately` ends after LATELY entries, which in company is a few minutes:
        a rehearsed Potter was told he had not eaten six minutes after he had."""
        day_ago = (datetime.now() - timedelta(days=1)).isoformat()
        return '\n'.join([f"[{datetime.fromisoformat(ln['time']):%A %H:%M}] {as_told(ln)}" for ln in self.record()
                          if ln.get('by') == name and ln['time'] > day_ago
                          and not ln['what'].startswith(f'{name}: "')][-LATELY:])

    def _areas(self, record: list) -> dict:
        area = dict(self.start)
        for ln in record:
            if ln.get('moved'):
                area[ln['by']] = ln.get('area') or ln['at']
        return area

    def whereabouts(self, name: str) -> str:
        """`here`, then where the others are, where one can go, and how."""
        area = self._areas(self.record())
        away = [p for p in self.start if p != name and p not in self.with_(name)]
        # The headings of places.md are the places; what is under a place has
        # a lower heading.
        places = [ln[3:].strip() for ln in self._text('places.md').splitlines()
                  if ln.startswith('## ')]
        return '\n'.join(filter(None, [
            self.here(name),
            away and 'The others: ' + '; '.join(f'{p} is at {area[p]}' for p in away) + '.',
            places and f"Places to go: {'; '.join(places)}. An ordinary place elsewhere will do too.",
            'To go, say so as something you do: go to Hogsworth, to the library. '
            'It takes no time worth telling.']))

    # ---- what happens ----
    def _moved(self, line: dict, name: str, m: dict) -> dict:
        at = f"{str(m['place']).strip()}, {str(m['at']).strip()}"
        return {**line, 'place': at, 'by': name, 'what': '', 'who': [], 'moved': True, 'at': at,
                'area': str(m['place']).strip(), 'near': [p for p in m['near'] if p != name]}

    def _ask(self, backend, instruction: str, blocks: list, check) -> dict:
        text = '\n\n'.join(f'===== {h} =====\n{t or "Nothing."}' for h, t in blocks)
        prompt = f'{text}\n\n{instruction}'
        why = ''
        for attempt in (1, 2):
            try:
                raw = backend.chat([{'role': 'user', 'content': prompt + why}],
                                   max_tokens=8000, is_json=True, reasoning_effort='low',
                                   timeout_s=ANSWER_WITHIN)
            except (requests.RequestException, RuntimeError) as e:
                logger.error(f'places: the model did not answer: {e!r}')
                raise NothingHappened() from e
            answer = raw if isinstance(raw, dict) else repair_json_string(raw or '')
            try:
                check(answer)
                return answer
            except (KeyError, TypeError, ValueError, AttributeError) as e:
                logger.warning(f'places: answer {attempt} of 2 not usable: {e!r}')
                why = f'\n\nAn earlier answer could not be used: {e}. Answer again in full.'
        raise NothingHappened()

    def _blocks(self, record: list, now: datetime) -> list:
        # The whole record: what is not shown is no longer so. It only grows
        # at its end, so the server has most of the prompt already.
        lines = [f"[{ln['time'][:16].replace('T', ' ')}, {ln['place']}] {ln['what']} "
                 f"(taken in by {', '.join(ln['who']) or 'nobody'})"
                 for ln in record if ln.get('what')]
        return [('THE RECORD', '\n'.join(lines)),
                ('WHERE EVERYONE IS', '\n'.join(
                    f"{p}: {a} (with {', '.join(self.with_(p, record)) or 'none of the others'})"
                    for p, a in self.where(record).items())),
                ('THE TIME', f'{now:%A %-d %B %Y, %H:%M}')]

    def _known(self, names: list) -> None:
        """Take out the background people THE PLACES names: nothing is told to
        them. Any other name that is not, or may be meant for, one of ours is an error."""
        ours, text = {w for p in self.start for w in p.split()}, self._text('places.md')
        names[:] = [n for n in names if n in self.start or ours & set(n.split())
                    or not re.search(rf'\b{re.escape(n)}\b', text)]
        if unknown := [n for n in names if n not in self.start]:
            raise ValueError(f'not people in WHERE EVERYONE IS: {unknown}')

    def _check(self, answer: dict) -> None:
        for h in answer['happened']:
            self._known(h['who'])
            if not str(h['what']).strip():
                raise ValueError('an entry says nothing')

    def act(self, backend, name: str, do: str = '', say: str = '', now: datetime = None,
            private: bool = None, takes_time: bool = False) -> str:
        """What came of it, as `name` took it in, with anything else that had
        reached them by its end. `private`: True or False as the person marked
        it, None if they did not say. `takes_time`: return when it is over.
        Others can act meanwhile."""
        with self.lock(f'-{name}'):
            answer, began = acts.settle(self, backend, name, (do or '').strip(), (say or '').strip(), now, private)
            if takes_time:
                acts.wait_out(answer, began)
            with self.lock('-files'):
                seen = self.seen(name)
                text = self._told(name, seen['told'])
                seen['told'] = self.record()[-1]['id'] if self.record() else 0
                self._save_seen(name, seen)
        return f'{text or "Nothing came of it that you could see or hear."}\n\n{self.here(name)}'

    def what_comes_of(self, backend, name: str, do: str, say: str, record: list, now: datetime) -> dict:
        def check(a):
            self._check(a)
            self._known(a['near'])
            self._known(a['words']['heard_by'] if say else [])
            if not str(a['place']).strip() or not str(a['at']).strip():
                raise ValueError('"place" or "at" is empty')

        instruction = '\n\n'.join(_PROMPTS[p] for p in (['act', 'words'] if say else ['act']))
        return self._ask(backend, instruction.replace('<<name>>', name), [
            ('THE PLACES', self._text('places.md')),
            ('WHAT IS NOT KNOWN', self._text('hidden.md')),
            *self._blocks(record, now),
            (f'WHAT {name} DOES NOW', '\n'.join(filter(None, [
                do and f'Sets out to do: {do}', say and f'Says: "{say}"'])))], check)

    def enter(self, name: str, say: str, private, a: dict, at) -> None:
        now, record = at or datetime.now(), self.record()
        before = self.where(record)[name]
        line = {'time': now.isoformat(timespec='seconds'), 'by': name}
        moved = self._moved(line, name, a)
        if private:     # not where somebody goes, only what they do and say
            line['private'] = True
        happened = a['happened']
        # The model may forget that a person sees what they themselves do.
        if not any(name in h['who'] for h in happened):
            happened = [{**h, 'who': [name, *h['who']]} for h in happened]
        if say:
            after = a['words'].get('after')
            happened.insert(after if isinstance(after, int) else len(happened),
                            {'what': f'{name}: "{say}"',
                             'who': list(dict.fromkeys([name, *a['words']['heard_by']]))})
        circle = self._circle(name, record, now) if private is None else set()
        lines = [{**line, 'place': moved['at'], 'what': str(h['what']).strip(), 'who': h['who'],
                  **({'private': True} if circle and set(h['who']) <= circle else {})}
                 for h in happened]
        if moved['at'] != before or set(moved['near']) != set(self.with_(name, record)):
            lines.append(moved)
        with self.lock('-files'):
            self._add(lines)

    def _circle(self, name: str, record: list, now: datetime) -> set:
        """Those who took in the last private thing that reached a person from
        somebody else, if that was just now. An answer that only they take in
        is private too, as an answer to a private letter is: three in ten
        rehearsed answers were whispered back and left unmarked (2026-12-27)."""
        for ln in reversed(record):
            if now - datetime.fromisoformat(ln['time']) > ANSWERED_WITHIN:
                break
            if ln.get('private') and ln['by'] != name and name in ln['who']:
                return set(ln['who'])
        return set()

    def _befalls(self, backend, which: str, text: str, record: list, now: datetime) -> tuple:
        """For something that nobody here does: who takes it in, and an entry
        for each person it leaves elsewhere. Its words are never the model's."""
        def check(a):
            self._known(a['who'] if which == 'happens' else [])
            for m in a.setdefault('moved', []):
                self._known(m['near'])
                self.start[m['name']], str(m['place']), str(m['at'])    # an error if missing
        a = self._ask(backend, _PROMPTS[which], [
            ('THE PLACES', self._text('places.md')), *self._blocks(record, now),
            ('WHAT IS WRITTEN NOW', text)], check)
        line = {'time': now.isoformat(timespec='seconds'), 'by': ''}
        return a.get('who', []), [self._moved(line, m['name'], m) for m in a['moved']]

    def happens(self, backend, text: str, now: datetime = None) -> None:
        now = now or datetime.now()
        with self.lock():
            who, moved = self._befalls(backend, 'happens', text, self.record(), now)
            with self.lock('-files'):
                self._add([{'time': now.isoformat(timespec='seconds'), 'by': '', 'place': '',
                            'what': text, 'who': who}, *moved])

    def correct(self, backend, text: str, now: datetime = None) -> None:
        """Put the record right by adding to it. Nobody takes it in."""
        now = now or datetime.now()
        with self.lock():
            _, moved = self._befalls(backend, 'correct', text, self.record(), now)
            with self.lock('-files'):
                self._add([{'time': now.isoformat(timespec='seconds'), 'by': '', 'place': 'CORRECTION',
                            'what': text, 'who': []}, *moved])

    def _enter_due(self, now: datetime) -> None:
        """Enter what was set to happen by now and has not been entered."""
        file = self.dir / 'due.json'
        if not file.exists():
            return
        record = self.record()
        done = {ln.get('due') for ln in record}
        for d in json.loads(file.read_text()):
            when = datetime.fromisoformat(d['at'])
            key = f"{d['at']} {d['what']}"
            # A thing missed by more than an hour (the computer was off) did
            # not reach anyone. That it was missed is entered once.
            if key in done or now < when:
                continue
            line = {'time': now.isoformat(timespec='seconds'), 'by': '', 'place': d.get('in', '')}
            if now >= when + timedelta(hours=1):
                logger.warning(f'places: missed, and reached nobody: {key}')
                with self.lock('-files'):
                    self._add([{**line, 'what': '', 'who': [], 'due': key, 'missed': True}])
                continue
            who, moved = d.get('who'), []
            if not d.get('who'):    # who is there to see it is for the model to say
                self._backend = self._backend or local_model()
                text = f"At {d['in']}, for whoever of them is there, and for nobody if none is: {d['what']}"
                try:
                    who, moved = self._befalls(self._backend, 'happens', text, record, now)
                except NothingHappened:
                    continue    # asked again at the next look
            with self.lock('-files'):
                self._add([{**line, 'what': d['what'], 'who': who, 'due': key}, *moved])

    # ---- what a person is told ----
    def _mine(self, name: str, after: int) -> list:
        return [ln for ln in self.record()
                if ln['id'] > after and ln['what'] and name in ln['who']]

    def _told(self, name: str, after: int) -> str:
        return '\n'.join(as_told(ln) for ln in self._mine(name, after))

    def news(self, name: str, now: datetime = None, limit: bool = True) -> str:
        """What reached a person since they were last told, or ''. Marks it
        told. Raises Busy while this person acts: the act tells them."""
        now = now or datetime.now()
        with self.lock(f'-{name}', wait=False):
            try:
                with self.lock(wait=False):
                    self._enter_due(now)
                quiet = True
            except Busy:        # what is due is entered at a later look
                quiet = False
            with self.lock('-files'):
                return self._news(name, now, limit, quiet)

    def _news(self, name: str, now: datetime, limit: bool, quiet: bool) -> str:
        seen = self.seen(name)
        lull = ''
        if not self._mine(name, seen['told']):
            lull = self._lull(name, seen, now) if quiet else ''
            if not lull:
                return ''
        hour_ago = (now - timedelta(hours=1)).isoformat()
        seen['turns'] = [t for t in seen['turns'] if t > hour_ago]
        if limit and len(seen['turns']) >= TURNS_PER_HOUR:
            return ''
        text = lull or self._told(name, seen['told'])
        seen['told'] = self.record()[-1]['id'] if self.record() else 0
        seen['turns'].append(now.isoformat())
        self._save_seen(name, seen)
        return text

    def _lull(self, name: str, seen: dict, now: datetime) -> str:
        """That it has gone quiet, once for each silence and person, when
        others are there. Whoever acted longest ago is asked first."""
        record = self.record()
        others = self.with_(name, record)
        mine = [ln for ln in record if ln['what'] and name in ln['who']]
        if not others or not mine or seen.get('lull') == mine[-1]['id']:
            return ''
        acted = {p: max((ln['id'] for ln in record if ln['by'] == p and ln['what']), default=0)
                 for p in [name, *others]}
        turn = 1 + sorted(acted, key=lambda p: (acted[p], p)).index(name)
        if now - datetime.fromisoformat(mine[-1]['time']) < LULL * turn:
            return ''
        seen['lull'] = mine[-1]['id']
        return f"Nobody has said or done anything for a while. The last thing was: {as_told(mine[-1])}"

    def over(self, name: str, now: datetime = None) -> str:
        """All that has reached a person since the last time something was
        over for them, once nothing has reached them for OVER_AFTER."""
        now = now or datetime.now()
        with self.lock(f'-{name}', wait=False), self.lock('-files'):
            seen = self.seen(name)
            mine = self._mine(name, seen['closed'])
            if (not mine or mine[-1]['id'] > seen['told']
                    or now - datetime.fromisoformat(mine[-1]['time']) < OVER_AFTER):
                return ''
            out, head, ids, at = [], None, {ln['id'] for ln in mine}, self.start[name]
            for ln in self.record():
                if ln.get('moved') and ln['by'] == name:
                    at = ln['at']
                if ln['id'] not in ids:
                    continue
                # An entry has the place where its doer ended up, not who saw it.
                if (place := ln['place'] if ln['by'] in ('', name) else at) != head:
                    head = place
                    out.append(f"\n[{datetime.fromisoformat(ln['time']):%A %-d %B, %H:%M}"
                               + (f', {head}]' if head else ']'))
                out.append(as_told(ln))
            seen['closed'] = mine[-1]['id']
            self._save_seen(name, seen)
        return '\n'.join(out).strip()
