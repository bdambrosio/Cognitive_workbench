"""A small shared world: what happens in it, and whom each thing reaches.

Read docs/places.md first. In short: the world gives a person only what
reaches them now, and never what has been. What they keep of it is their own
memory's business.

The folder (scenarios/<world>/world, named by CW_PLACES) holds:
    people.json       {"people": {name: where they live, in words},
                       "others": [who can also be written to, such as the school],
                       "also_called": {name: [other names that find them]}}
    places.json       {place: {"about": what anyone there can see,
                       "home_of": the person who is there unless state.json
                                  says otherwise,
                       "of": whose own it is: others can go in only while that
                             person is there,
                       "known_to": [who can go there; everybody if left out],
                       "in_sight": [places whose people can be seen from here],
                       "opens": the time before which nobody can go there}}
                      Read afresh each time, so a place can be added while
                      people are about. Without this file there are only
                      letters.
    hidden.json       {place or thing: what nobody has seen yet}. Not for Bruce
    state.json        how things stand: {"at": {person: place},
                       "things": {thing: {"at": place or person, "note": ...}},
                       "notes": {place: how it is now,
                                 person: what others can see on them}}
    due.json          what will happen at a set time:
                      [{"at": time, "to": [names] or "in": place, "text": ...,
                       "kind": "happens" or "calendar",
                       "for": with "calendar", the day and time under which the
                              text is put on the calendars of those in "to".
                              They are not given a turn until then,
                       "now": with "in", how the place is from then on. Whoever
                              comes later sees that, and is not told the text}]
    log.jsonl         every event, only ever added to: id, time, by, kind,
                      place, to, text. For delivery, for Bruce and for
                      src/turn_viewer.py. The only model that is given any of
                      it is the one asked by `do`: the last events of one room
    seen/<name>.json  how far each person has taken things in
A place is one space for hearing: whoever is in it hears what is said there.
"""
import fcntl
import json
import logging
import os
import re
from contextlib import contextmanager
from datetime import datetime, timedelta
from pathlib import Path

logger = logging.getLogger(__name__)

#: Most turns the world gives one person in an hour. Nothing else stops two
#: people from answering each other for ever.
TURNS_PER_HOUR = 120
#: In company, when nothing has been said or done for LULL, one after the other
#: is given one more turn, NEXT apart, until something happens. Otherwise, once
#: everyone has let a moment pass, nothing would ever reach any of them again.
LULL, NEXT = timedelta(seconds=60), timedelta(seconds=45)
#: Events of a room that the model asked by `do` is given.
LATELY_HERE = 20
#: What is taken in by itself, as a turn of its own. All else that has happened
#: around a person is taken in together.
ALONE = ('letter',)

_PROMPT = re.search(r'<!-- prompt: do -->\n(.*?)\n<!-- end -->', (Path(__file__).parent / 'do.md').read_text(), re.S).group(1)


class NoWorld(Exception):
    """There is no world in the folder given, or no folder was given."""


class Cannot(Exception):
    """It cannot be done. Says why, to the person who tried."""


def names(them: list) -> str:
    return ' and '.join(filter(None, [', '.join(them[:-1]), *them[-1:]]))


def told(e: dict, me: str = '') -> str:
    """One event of a room, as `me` took it in, or for Bruce as it was."""
    if e['kind'] != 'say':
        return e['text']
    to = [n for n in e['to'] if n != me] + (['me'] if me in e['to'] else [])
    return f"{e['by']}{', quietly to ' + names(to) if e.get('quiet') else ''}: “{e['text']}”"


class Places:
    def __init__(self, where: Path = None):
        where = where or os.environ.get('CW_PLACES')
        if not where or not (Path(where) / 'people.json').exists():
            raise NoWorld(f'No world in {where!r}. Make one with src/places/worlds.py and '
                          'start the launcher with --world-name.')
        self.dir = Path(where)
        whole = self._read('people.json')
        self.people = whole['people']
        self.others = whole.get('others') or []
        self.also_called = whole.get('also_called') or {}
        self.rooms = (self.dir / 'places.json').exists()
        self._backend = None

    # ---- files ----
    @contextmanager
    def _lock(self):
        with open(self.dir / '.lock', 'a') as f:
            fcntl.flock(f, fcntl.LOCK_EX)
            yield

    def _read(self, name: str, empty=None):
        file = self.dir / name
        return json.loads(file.read_text()) if file.exists() else ({} if empty is None else empty)

    def _write(self, name: str, what) -> None:
        file = self.dir / name
        file.parent.mkdir(exist_ok=True)
        part = file.with_suffix('.part')
        part.write_text(json.dumps(what, ensure_ascii=False, indent=1))
        os.replace(part, file)

    def log(self) -> list:
        file, out = self.dir / 'log.jsonl', []
        # Split at line ends only: splitlines() also splits inside an entry
        # that contains, for example, a Unicode line separator.
        for n, ln in enumerate(file.read_text().split('\n') if file.exists() else [], 1):
            if ln.strip():
                try:
                    out.append(json.loads(ln))
                except ValueError:
                    # One damaged line must not stop everybody. It stays there.
                    logger.error(f'places: line {n} of {file} is damaged and was passed over')
        return out

    def _add(self, entry: dict) -> dict:
        file = self.dir / 'log.jsonl'
        entry = {'id': max((e['id'] for e in self.log()), default=0) + 1,
                 'time': datetime.now().astimezone().isoformat(timespec='seconds'), **entry}
        # After a half-written line, begin a new one.
        broken = file.exists() and file.stat().st_size and not file.read_bytes().endswith(b'\n')
        with open(file, 'a') as f:
            f.write(('\n' if broken else '') + json.dumps(entry, ensure_ascii=False) + '\n')
            f.flush()
            os.fsync(f.fileno())
        return entry

    def _seen(self, name: str) -> dict:
        return {'id': 0, 'turns': [], 'lull': 0, **self._read(f'seen/{name}.json')}

    # ---- letters ----
    def addressee(self, to: str) -> str:
        """The one who is meant by a name on an envelope, full or short, or ''."""
        words = {w.casefold() for w in to.replace(',', ' ').split()}
        found = [n for n in [*self.people, *self.others]
                 if words & {w.casefold() for w in (n, *self.also_called.get(n, []))}]
        return found[0] if len(found) == 1 else ''

    def letter(self, by: str, to: list, text: str) -> dict:
        with self._lock():
            return self._add({'by': by, 'kind': 'letter', 'to': to, 'text': text})

    # ---- where people are ----
    def places(self) -> dict:
        return self._read('places.json')

    def state(self) -> dict:
        return {'at': {}, 'things': {}, 'notes': {}, **self._read('state.json')}

    def at(self, name: str) -> str:
        """The place a person is in, or '' in a world that has only letters."""
        return self.state()['at'].get(name) or next((p for p, d in self.places().items() if d.get('home_of') == name), '')

    def here(self, name: str) -> list:
        """Who is in the same place as a person."""
        place = self.at(name)
        return self._in(place, name) if place else []

    def _in(self, place: str, but: str = '') -> list:
        return [n for n in self.people if n != but and self.at(n) == place]

    def known(self, name: str) -> list:
        """The places a person can name and go to."""
        return [p for p, d in self.places().items() if name in d.get('known_to', [name])]

    def surroundings(self, name: str) -> str:
        """What a person sees where they are, now: never what has been, nor
        where anyone out of sight is."""
        place = self.at(name)
        if not place:
            return f'I am {self.people[name]}.'
        d, state, others = self.places()[place], self.state(), self.here(name)
        things = lambda where: '; '.join(t + (f" ({x['note']})" if x.get('note') else '') for t, x in state['things'].items() if x['at'] == where)
        return '\n'.join(filter(None, [
            f"I am here: {place}. {d['about']}", state['notes'].get(place),
            f'Here with me: {names(others)}.' if others else 'Nobody I know is here with me.',
            *(f'From here I see, in {p}: {names(them)}.' for p in d.get('in_sight', []) if (them := self._in(p))),
            *(f"{n}: {state['notes'][n]}" for n in others if state['notes'].get(n)),
            things(place) and f'Also here: {things(place)}.', state['notes'].get(name) and f"What others can see on me: {state['notes'][name]}", things(name) and f'I have with me: {things(name)}.',
            *(f'{n} has: {things(n)}.' for n in others if things(n))]))

    def add_place(self, place: str, about: str, **more) -> None:
        with self._lock():
            all_ = self.places()
            if place in all_:
                raise Cannot(f'There is a place called {place} already.')
            self._write('places.json', {**all_, place: {'about': about, **more}})

    # ---- what people do ----
    def say(self, by: str, text: str, to: list = None) -> dict:
        """Everyone in the place hears it; or, with `to`, only those named."""
        with self._lock():
            here = self.here(by)
            if not here:
                raise Cannot('there is nobody here to hear it.')
            if to and set(to) - set(here):
                raise Cannot(f'{names([n for n in to if n not in here])} is not here. Here: {names(here)}.')
            return self._add({'by': by, 'kind': 'say', 'place': self.at(by), 'to': to or here, 'text': text,
                              **({'quiet': True} if to else {})})

    def go(self, by: str, to: str) -> None:
        with self._lock():
            old, place, state = self.at(by), self._way(by, to), self.state()
            state['at'][by] = place
            self._write('state.json', state)
            self._went(by, old, place)

    def _way(self, by: str, to: str) -> str:
        """The place that is meant, if they can go there now."""
        # By its whole name, or by what comes after the comma if only one has that.
        said = ' '.join(to.split()).strip(' .').casefold()
        found = [p for p in self.known(by) if p.casefold() == said] or [p for p in self.known(by) if p.casefold().partition(', ')[2] == said]
        place = found[0] if len(found) == 1 else ''
        if not place:
            raise Cannot(f'{to!r} is no place I know by that name. I know: ' + '; '.join(self.known(by)) + '.')
        d = self.places()[place]
        if place == self.at(by):
            raise Cannot('I am there already.')
        if d.get('opens') and datetime.now().astimezone() < (opens := datetime.fromisoformat(d['opens']).astimezone()):
            raise Cannot(f'it is not open before {opens:%A %-d %B, %H:%M}.')
        if d.get('of') not in (None, by) and self.at(d['of']) != place:
            raise Cannot('the door is shut, and nobody answers.')
        return place

    def _went(self, by: str, old: str, place: str) -> None:
        for where, what in ((old, f'{by} left.'), (place, f'{by} came in.')):
            self._add({'by': by, 'kind': 'go', 'place': where, 'to': self._in(where, by), 'text': what})

    def do(self, by: str, what: str) -> str:
        """What somebody sets out to do is a request. One model call, given only
        the room, decides what comes of it and tells that; it is kept whole or
        not at all. The rest of the world goes on meanwhile. What takes them
        into another place, such as getting on a train, is a `go`, with what
        they took up in doing it."""
        for again in (False, True):
            with self._lock():
                place, state, here = self.at(by), self.state(), self.here(by)
                recent = [e for e in self.log() if e.get('place') == place][-LATELY_HERE:]
            a = self._ask(by, what, place, state, here, recent)
            with self._lock():
                now = self.state()
                if not again and any(now['things'].get(t['thing']) != state['things'].get(t['thing']) for t in a['things']):
                    continue        # somebody else was quicker
                to = self._way(by, a['goes_to']) if a.get('goes_to') else ''
                still = self.here(by)
                # Whoever goes has with them what they took up. "here" could then mean either place.
                now['things'].update({t['thing']: {'at': by if t['at'] == by else place, 'note': str(t.get('note') or '')}
                                      for t in a['things'] if t['at'] == by or not to})
                for of, note in ((place, '' if to else a.get('place_note')), (by, a.get('seen_on'))):
                    if note:        # nothing said about it changes nothing
                        now['notes'][of] = str(note)
                if to:
                    now['at'][by] = to
                self._write('state.json', now)
                for h in a.get('happened') or []:
                    self._add({'by': by, 'kind': 'do', 'place': place, 'to': [n for n in here if n in h['seen_by'] and n in still], 'text': h['what']})
                if to:
                    self._went(by, place, to)
                    return f'{by} went to {to}.'
                return ' '.join(h['what'] for h in a['happened'])

    def _ask(self, by: str, what: str, place: str, state: dict, here: list, recent: list) -> dict:
        from chat.backend import backend_from_llm_config
        from utils.json_utils import repair_json_string
        self._backend = self._backend or backend_from_llm_config({'server': 'local', 'reasoning_levels': 'model'})
        near = {t: x for t, x in state['things'].items() if x['at'] in (place, by, *here)}
        hidden = self._read('hidden.json')
        blocks = [
            ('THE PLACE', f"{place}. {self.places()[place]['about']}"), ('HOW THE PLACE IS NOW', state['notes'].get(place)),
            ('WHO IS HERE', '\n'.join(n + (f": {state['notes'][n]}" if state['notes'].get(n) else '') for n in (by, *here))),
            ('WHAT IS HERE', '\n'.join(f"{t}: {'in this place' if x['at'] == place else x['at'] + ' has it'}{'; ' + x['note'] if x.get('note') else ''}" for t, x in near.items())),
            ('WHAT NOBODY HAS SEEN YET', '\n\n'.join(f'{k}: {hidden[k]}' for k in (place, *near) if k in hidden)),
            ('WHAT HAS LATELY HAPPENED HERE', '\n'.join(f"[{datetime.fromisoformat(e['time']):%A %H:%M}] {told(e)}" for e in recent)),
            ('OTHER PLACES', '\n'.join(f"{p}: {self.places()[p]['about']}" for p in self.known(by) if p != place)),
            ('THE TIME', f'{datetime.now():%A %-d %B %Y, %H:%M}'), (f'WHAT {by} DOES', what)]
        prompt = '\n\n'.join(f'===== {h} =====\n{t}' for h, t in blocks if t) + '\n\n' + _PROMPT.replace('{name}', by)
        why = ''
        for attempt in (1, 2):
            raw = self._backend.chat([{'role': 'user', 'content': prompt + why}], max_tokens=8000, is_json=True, reasoning_effort='low')
            a = raw if isinstance(raw, dict) else repair_json_string(raw or '')
            try:
                if a.get('goes_to'):
                    if a['goes_to'] not in self.known(by) or a['goes_to'] == place:
                        raise ValueError(f'"goes_to" is not one of OTHER PLACES: {a["goes_to"]!r}')
                a['things'] = a.get('things') or []
                # The model writes "McGonagall" for the "Mcgonagall" it was given.
                spelt = {n.casefold(): n for n in (by, *here)}
                for t in a['things']:
                    t['at'] = spelt.get(t['at'].casefold(), t['at'])
                for h in a.get('happened') or []:
                    h['seen_by'] = [spelt.get(n.casefold(), n) for n in h['seen_by']]
                    if not str(h['what']).strip():
                        raise ValueError('an entry of "happened" says nothing')
                    if set(h['seen_by']) - {by, *here}:
                        raise ValueError(f'"seen_by" has somebody who is not under WHO IS HERE: {h["seen_by"]}')
                for t in a['things']:
                    if t['at'] not in ('here', by):
                        raise ValueError(f'"at" of {t["thing"]!r} is neither "here" nor "{by}"')
                    if t['thing'] in state['things'] and t['thing'] not in near:
                        raise ValueError(f'{t["thing"]!r} is not here')
                if a.get('goes_to') or a.get('happened'):
                    return a
                raise ValueError('"happened" is empty')
            except (KeyError, TypeError, ValueError, AttributeError) as e:
                logger.warning(f'places: answer {attempt} of 2 not usable: {type(e).__name__}')
                why = f'\n\nAn earlier answer could not be used: {e}. Answer again in full.'
        raise Cannot('nothing came of it.')

    # ---- what happens by itself ----
    def happens(self, place: str, text: str) -> dict:
        """Bruce says that something happens in a place."""
        with self._lock():
            if place not in self.places():
                raise Cannot(f'There is no place called {place}.')
            return self._add({'by': '', 'kind': 'happens', 'place': place, 'to': self._in(place), 'text': text})

    def _enter_due(self) -> None:
        now, is_due = datetime.now().astimezone(), lambda d: datetime.fromisoformat(d['at']).astimezone() <= now
        if not any(map(is_due, self._read('due.json', []))):
            return
        with self._lock():
            from chat.own_calendar import enter
            due = self._read('due.json', [])
            self._write('due.json', [d for d in due if not is_due(d)])
            for d in sorted(filter(is_due, due), key=lambda d: d['at']):
                if d['kind'] == 'calendar':
                    for name in d['to']:
                        try:
                            enter(self.dir.parent / name / 'memory', d['for'], d['text'], by=d.get('by', 'Hogsworth'))
                        except (OSError, ValueError) as e:
                            logger.error(f'places: not put on the calendar of {name}: {e}')
                    self._add({'by': '', 'kind': 'calendar', 'to': [], 'text': f"On the calendar of {names(d['to'])} for {d['for']}: {d['text']}"})
                    continue
                self._add({'by': '', 'kind': d['kind'], 'to': d.get('to') or self._in(d['in']), 'text': d['text'],
                           **({'place': d['in']} if d.get('in') else {})})
                if 'now' in d:
                    state = self.state()
                    state['notes'][d['in']] = d['now']
                    self._write('state.json', state)

    # ---- what reaches a person ----
    def waiting(self, name: str, limit: int = TURNS_PER_HOUR) -> list:
        """What has reached a person and has not been taken in. Empty while
        they have had `limit` turns in the last hour; it waits. limit=0 only
        looks, and has no lulls."""
        if limit:
            self._enter_due()
        return self._waiting(name, limit)

    def _waiting(self, name: str, limit: int) -> list:
        seen, hour_ago = self._seen(name), (datetime.now() - timedelta(hours=1)).isoformat()
        if limit and sum(t > hour_ago for t in seen['turns']) >= limit:
            return []
        log = self.log()
        new = [e for e in log if e['id'] > seen['id'] and name in e['to']]
        return new or (self._lull(name, seen, log) if limit and self.rooms else [])

    def lively(self, name: str, place: str) -> bool:
        """Whether a person is still in a place where something has only just
        been said or done, in company."""
        last = next((e for e in reversed(self.log()) if e.get('place') == place), None)
        return bool(self.at(name) == place and self.here(name) and last
                    and datetime.now().astimezone() - datetime.fromisoformat(last['time']) < LULL)

    def _lull(self, name: str, seen: dict, log: list) -> list:
        place, here = self.at(name), self.here(name)
        last = next((e for e in reversed(log) if e.get('place') == place), None)
        if not here or not last or last['id'] == seen['lull']:
            return []
        turn = [n for n in self.people if n == name or n in here].index(name)
        if datetime.now().astimezone() - datetime.fromisoformat(last['time']) < LULL + turn * NEXT:
            return []
        return [{'id': seen['id'], 'time': datetime.now().astimezone().isoformat(timespec='seconds'), 'by': '', 'kind': 'lull', 'place': place,
                 'to': [name], 'text': 'Nobody has said or done anything for a little while.', 'after': last['id']}]

    def take(self, name: str, limit: int = TURNS_PER_HOUR) -> dict:
        """What a person takes in next, or None: one letter, or everything that
        has happened around them until the next letter, as {'kind': 'room',
        'by': who spoke or acted last, or '', 'events': [...], 'text': ...}. It
        counts as taken in from here on."""
        with self._lock():
            new = self._waiting(name, limit)
            if not new:
                return None
            if new[0]['kind'] in ALONE:
                got, last = new[0], new[0]
            else:
                events = new[:next((i for i, e in enumerate(new) if e['kind'] in ALONE), len(new))]
                last, place = events[-1], self.at(name)
                got = {'kind': 'room', 'by': next((e['by'] for e in reversed(events) if e['by']), ''), 'place': place, 'events': events,
                       'time': last['time'],
                       'text': '\n'.join((f"(in {e['place']}) " if e.get('place', place) != place else '') + told(e, name) for e in events)}
            now = datetime.now()
            seen = self._seen(name)
            self._write(f'seen/{name}.json', {
                'id': last['id'], 'turns': [*(t for t in seen['turns'] if t > (now - timedelta(hours=1)).isoformat()), now.isoformat()],
                'lull': last.get('after', seen['lull'])})
            return got
