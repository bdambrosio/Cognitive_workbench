"""A small shared world: places, who is where, and one record of what happened.

Characters act in it with the `act` tool (src/tools_places/act) and take in
what others do through the `surroundings` sensor. When something has passed,
the `afterwards` sensor gives it to them once more, whole. Bruce is in it
through src/places/bruce.py. There is no process of its own: whoever acts
holds the lock, asks the model what comes of it, and adds to the record.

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
from contextlib import contextmanager
from datetime import datetime, timedelta
from pathlib import Path

from chat.backend import backend_from_llm_config
from utils.json_utils import repair_json_string

logger = logging.getLogger(__name__)

_REPO = Path(__file__).resolve().parents[2]
_PROMPTS = dict(re.findall(r'<!-- prompt: (\w+) -->\n(.*?)\n<!-- end -->',
                           (Path(__file__).parent / 'prompts.md').read_text(), re.S))
#: Entries of the record the model is shown.
RECORD_SHOWN = 200
#: Most turns a person is given in an hour. Nothing else stops two people in
#: one room from answering each other for ever.
TURNS_PER_HOUR = 40
#: People together, and nothing done or said for this long: each is given one
#: more turn, one after the other. Without it, once both have let a moment
#: pass nothing would reach either again (first rehearsal, 2026-12-26).
LULL = timedelta(minutes=1)
#: Something is over for a person when nothing has reached them for this long.
OVER_AFTER = timedelta(minutes=15)


class NothingHappened(Exception):
    """The model gave no usable answer; the record is unchanged."""


class Busy(Exception):
    """Someone else is acting, and the caller did not want to wait."""


def folder() -> Path:
    return Path(os.environ.get('CW_PLACES') or _REPO / 'scenarios/draconia_chat/world')


class Places:
    def __init__(self, where: Path = None, backend=None):
        self.dir = Path(where or folder())
        self._backend = backend     # for what was set to happen; see _enter_due
        self.start = json.loads((self.dir / 'people.json').read_text())

    # ---- files ----
    @contextmanager
    def lock(self, wait: bool = True):
        with open(self.dir / '.lock', 'w') as f:
            try:
                fcntl.flock(f, fcntl.LOCK_EX | (0 if wait else fcntl.LOCK_NB))
            except BlockingIOError:
                raise Busy()
            yield

    def record(self) -> list:
        file = self.dir / 'record.jsonl'
        return [json.loads(ln) for ln in file.read_text().splitlines()] if file.exists() else []

    def _add(self, lines: list) -> None:
        n = len(self.record())
        text = ''.join(json.dumps({'id': n + i, **ln}, ensure_ascii=False) + '\n'
                       for i, ln in enumerate(lines, 1))
        with open(self.dir / 'record.jsonl', 'a') as f:
            f.write(text)

    def seen(self, name: str) -> dict:
        file = self.dir / 'seen' / f'{name}.json'
        return {'told': 0, 'closed': 0, 'turns': [],
                **(json.loads(file.read_text()) if file.exists() else {})}

    def _save_seen(self, name: str, seen: dict) -> None:
        (self.dir / 'seen').mkdir(exist_ok=True)
        file = self.dir / 'seen' / f'{name}.json'
        part = file.with_suffix('.part')
        part.write_text(json.dumps(seen))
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

    def whereabouts(self, name: str) -> str:
        """`here`, then where the others are, where one can go, and how."""
        area = dict(self.start)
        for ln in self.record():
            if ln.get('moved'):
                area[ln['by']] = ln.get('area') or ln['at']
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
    def _ask(self, backend, which: str, blocks: list, check, name: str = '') -> dict:
        text = '\n\n'.join(f'===== {h} =====\n{t or "Nothing."}' for h, t in blocks)
        prompt = text + '\n\n' + _PROMPTS[which].replace('<<name>>', name)
        why = ''
        for attempt in (1, 2):
            raw = backend.chat([{'role': 'user', 'content': prompt + why}],
                               max_tokens=8000, is_json=True, reasoning_effort='low')
            answer = raw if isinstance(raw, dict) else repair_json_string(raw or '')
            try:
                check(answer)
                return answer
            except (KeyError, TypeError, ValueError, AttributeError) as e:
                logger.warning(f'places: answer {attempt} of 2 to `{which}` not usable: {e!r}')
                why = f'\n\nAn earlier answer could not be used: {e}. Answer again in full.'
        raise NothingHappened()

    def _blocks(self, record: list, now: datetime) -> list:
        lines = [f"[{ln['time'][:16].replace('T', ' ')}, {ln['place']}] {ln['what']} "
                 f"(taken in by {', '.join(ln['who']) or 'nobody'})"
                 for ln in record if ln.get('what')][-RECORD_SHOWN:]
        return [('THE RECORD', '\n'.join(lines)),
                ('WHERE EVERYONE IS', '\n'.join(
                    f"{p}: {a} (with {', '.join(self.with_(p, record)) or 'none of the others'})"
                    for p, a in self.where(record).items())),
                ('THE TIME', f'{now:%A %-d %B %Y, %H:%M}')]

    def _check(self, answer: dict) -> None:
        for h in answer['happened']:
            unknown = [w for w in h['who'] if w not in self.start]
            if unknown:
                raise ValueError(f'not people in WHERE EVERYONE IS: {unknown}')
            if not h.get('said') and not str(h['what']).strip():
                raise ValueError('an entry says nothing')

    def act(self, backend, name: str, do: str = '', say: str = '', now: datetime = None) -> str:
        """What came of it, as `name` took it in, with anything that reached
        them before it and that they had not been told."""
        do, say = (do or '').strip(), (say or '').strip()

        def check(a):
            self._check(a)
            said = [h for h in a['happened'] if h.get('said')]
            if len(said) != (1 if say else 0):
                raise ValueError(f'{len(said)} entries have "said": true; there must be '
                                 f'{"exactly one" if say else "none"}')
            if not str(a['place']).strip() or not str(a['at']).strip():
                raise ValueError('"place" or "at" is empty')
            if not set(a['near']) <= set(self.start) - {name}:
                raise ValueError(f'"near" may name only the others in WHERE EVERYONE IS: {a["near"]}')

        with self.lock():
            now = now or datetime.now()
            record = self.record()
            before = self.where(record)[name]
            a = self._ask(backend, 'act', [
                ('THE PLACES', self._text('places.md')),
                ('WHAT IS NOT KNOWN', self._text('hidden.md')),
                *self._blocks(record, now),
                (f'WHAT {name} DOES NOW', '\n'.join(filter(None, [
                    do and f'Sets out to do: {do}', say and f'Says: "{say}"'])))], check, name)
            area = str(a['place']).strip()
            at = f"{area}, {str(a['at']).strip()}"
            # The model may forget that a person sees what they themselves do.
            if not any(name in h['who'] or h.get('said') for h in a['happened']):
                for h in a['happened']:
                    h['who'].append(name)
            lines = []
            for h in a['happened']:
                who = list(dict.fromkeys(([name] if h.get('said') else []) + h['who']))
                lines.append({'time': now.isoformat(timespec='seconds'), 'place': at, 'by': name,
                              'what': f'{name}: "{say}"' if h.get('said') else str(h['what']).strip(),
                              'who': who})
            if at != before or set(a['near']) != set(self.with_(name, record)):
                lines.append({'time': now.isoformat(timespec='seconds'), 'place': at, 'by': name,
                              'what': '', 'who': [], 'moved': True, 'at': at, 'area': area,
                              'near': list(a['near'])})
            self._add(lines)
            seen = self.seen(name)
            text = self._told(name, seen['told'])
            seen['told'] = len(self.record())
            self._save_seen(name, seen)
        return f'{text or "Nothing came of it that you could see or hear."}\n\n{self.here(name)}'

    def happens(self, backend, text: str, now: datetime = None) -> None:
        with self.lock():
            now = now or datetime.now()
            record = self.record()
            a = self._ask(backend, 'happens', [
                ('THE PLACES', self._text('places.md')), *self._blocks(record, now),
                ('WHAT HAPPENS NOW', text)], self._check)
            at = self.where(record)
            self._add([{'time': now.isoformat(timespec='seconds'), 'by': '',
                        'place': at[h['who'][0]] if h['who'] else '',
                        'what': str(h['what']).strip(), 'who': h['who']} for h in a['happened']])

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
            # not reach anyone.
            if key in done or not when <= now < when + timedelta(hours=1):
                continue
            line = {'time': now.isoformat(timespec='seconds'), 'by': '',
                    'place': d.get('in', ''), 'due': key}
            if d.get('who'):
                self._add([{**line, 'what': d['what'], 'who': d['who']}])
                continue
            # Who is there to see it is for the model to say.
            self._backend = self._backend or backend_from_llm_config(
                {'server': 'local', 'reasoning_levels': 'model'})
            try:
                a = self._ask(self._backend, 'happens', [
                    ('THE PLACES', self._text('places.md')), *self._blocks(record, now),
                    ('WHAT HAPPENS NOW', f"At {d['in']}, for whoever of them is there, and "
                                         f"for nobody if none is: {d['what']}")], self._check)
            except NothingHappened:
                continue    # asked again at the next look
            self._add([{**line, 'what': str(h['what']).strip(), 'who': h['who']}
                       for h in a['happened']] or [{**line, 'what': '', 'who': []}])

    # ---- what a person is told ----
    def _mine(self, name: str, after: int) -> list:
        return [ln for ln in self.record()
                if ln['id'] > after and ln['what'] and name in ln['who']]

    def _told(self, name: str, after: int) -> str:
        return '\n'.join(ln['what'] for ln in self._mine(name, after))

    def news(self, name: str, now: datetime = None, limit: bool = True) -> str:
        """What reached a person since they were last told, or ''. Marks it
        told. Raises Busy while someone is acting."""
        now = now or datetime.now()
        with self.lock(wait=False):
            self._enter_due(now)
            seen = self.seen(name)
            lull = ''
            if not self._mine(name, seen['told']):
                lull = self._lull(name, seen, now)
                if not lull:
                    return ''
            hour_ago = (now - timedelta(hours=1)).isoformat()
            seen['turns'] = [t for t in seen['turns'] if t > hour_ago]
            if limit and len(seen['turns']) >= TURNS_PER_HOUR:
                return ''
            text = lull or self._told(name, seen['told'])
            seen['told'] = len(self.record())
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
        return f"Nobody has said or done anything for a while. The last thing was: {mine[-1]['what']}"

    def over(self, name: str, now: datetime = None) -> str:
        """All that has reached a person since the last time something was
        over for them, once nothing has reached them for OVER_AFTER."""
        now = now or datetime.now()
        with self.lock(wait=False):
            seen = self.seen(name)
            mine = self._mine(name, seen['closed'])
            if (not mine or mine[-1]['id'] > seen['told']
                    or now - datetime.fromisoformat(mine[-1]['time']) < OVER_AFTER):
                return ''
            out, head = [], None
            for ln in mine:
                if ln['place'] != head:
                    head = ln['place']
                    out.append(f"\n[{datetime.fromisoformat(ln['time']):%A %-d %B, %H:%M}"
                               + (f', {head}]' if head else ']'))
                out.append(ln['what'])
            seen['closed'] = mine[-1]['id']
            self._save_seen(name, seen)
        return '\n'.join(out).strip()
