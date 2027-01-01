#!/usr/bin/env python3
"""The bulletin board of a working group, and the time worked on each piece.

    board.py WORLD                        the whole board, for Bruce
    board.py WORLD post KIND TEXT [FIELD=VALUE ...]     an entry from Bruce
        e.g.  board.py seminar1 post decision "Go ahead." about=12 verdict=approve

In the world's folder (scenarios/<world>/world):
    group.json    {"director": name, "adviser": name}: the two who decide
    board.jsonl   the entries, only ever added to. An entry says of an earlier
                  one what has become of it: {"about": 7, "status": "done"}
    time.jsonl    the time worked on each piece, a line for each session

What has become of an entry or a piece of work is worked out from these each
time and is written down nowhere else. A piece of work goes from one state to
the next by these entries only:
    a proposal by its worker     -> waiting for a decision
    a proposal for somebody, or the decision "approve" or "more time"
                                 -> approved, until its time is up
    the decision "send back"     -> sent back
    the worker's report          -> reported
    somebody else's check of it  -> done, or reported and not confirmed
    `status` "replaced" or "closed", by one of the two who decide, or by the
    worker before it is approved -> replaced, closed
Nobody has more than one piece approved and not yet reported. Whatever else is
said about a piece changes nothing. A goal entry is ended by whoever put it up
or by the two who decide, and entry 1, the goal itself, only by the director.
Whoever an entry names in `to` gets it as a letter. Nobody else is woken.
Rules: docs/proposals/2026-12-30-working-group-and-core.md, section 2.
"""
import json
import logging
import sys
from datetime import datetime
from pathlib import Path
from typing import Any, Dict, List, Optional

if __name__ == '__main__':
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from places.places import Cannot, Places, names  # noqa: E402

logger = logging.getLogger(__name__)

KINDS = ('goal', 'open work', 'proposal', 'decision', 'report', 'check', 'note')
#: What an entry can say has become of an earlier one.
STATUS = ('done', 'replaced', 'contradicted', 'closed')
#: Those of them that end a piece of work.
ENDS = ('replaced', 'closed')
VERDICTS = {'decision': ('approve', 'send back', 'more time'), 'check': ('confirmed', 'not confirmed')}
#: What a proposal has to say besides the goal entry that it serves.
PROMISE = ('question', 'finished', 'hours')
#: Hours that an approved piece has when the decision names no others.
HOURS = 1.0
#: The states of a piece in which it is still somebody's to do.
IN_WORK = ('approved', 'time is up')


def number(value: Any, what: str) -> int:
    try:
        return int(value)
    except (TypeError, ValueError):
        raise Cannot(f'`{what}` is the number of an entry, not {value!r}.')


def hours(value: Any) -> float:
    try:
        found = float(value)
    except (TypeError, ValueError):
        found = 0
    if not 0 < found <= 24:
        raise Cannot(f'`hours` is a number of hours, such as 1 or 0.5, not {value!r}.')
    return found


class Board:
    def __init__(self, world: Places):
        self.world = world
        roles = world._read('group.json')
        self.director, self.adviser = roles['director'], roles['adviser']
        self.deciders = (self.director, self.adviser)
        self.members = [n for n in world.people if n not in self.deciders]

    # ---- files ----
    def _lines(self, name: str) -> List[dict]:
        file, out = self.world.dir / name, []
        for ln in file.read_text().split('\n') if file.exists() else []:
            if ln.strip():
                try:
                    out.append(json.loads(ln))
                except ValueError:      # being written just now, or cut short by a crash
                    logger.warning(f'board: a line of {file} is not whole and was passed over')
        return out

    def _append(self, name: str, row: dict) -> None:
        file = self.world.dir / name
        broken = file.exists() and file.stat().st_size and not file.read_bytes().endswith(b'\n')
        with open(file, 'a') as f:
            f.write(('\n' if broken else '') + json.dumps(row, ensure_ascii=False) + '\n')

    def entries(self) -> List[dict]:
        return self._lines('board.jsonl')

    def entry(self, n: Any, what: str = 'about') -> dict:
        n = number(n, what)
        found = next((e for e in self.entries() if e['id'] == n), None)
        if not found:
            raise Cannot(f'there is no entry {n} on the board.')
        return found

    # ---- what has become of things ----
    def became(self, n: int, entries: Optional[List[dict]] = None) -> List[dict]:
        """The entries that say what has become of entry `n`, oldest first."""
        return [e for e in entries or self.entries() if e.get('about') == n and e.get('status')]

    def is_open(self, n: int, entries: Optional[List[dict]] = None) -> bool:
        """`contradicted` leaves an entry open: it is one opinion against another."""
        return all(e['status'] == 'contradicted' for e in self.became(n, entries))

    def piece(self, n: int, entries: Optional[List[dict]] = None, times: Optional[List[dict]] = None) -> Dict[str, Any]:
        """A proposal and all that has come of it."""
        entries, times = entries or self.entries(), self._lines('time.jsonl') if times is None else times
        p = next(e for e in entries if e['id'] == n)
        about = [e for e in entries if e.get('about') == n]
        yes = [e for e in about if e.get('verdict') in ('approve', 'more time')]
        allowed = sum(e.get('hours', HOURS) for e in yes) + (p['hours'] if p.get('worker') else 0)
        used = sum(t['seconds'] for t in times if t['piece'] == n) / 3600
        last = next((e for e in reversed(about) if e.get('verdict') in VERDICTS['decision'] or e['kind'] == 'report' or e.get('status') in ENDS), None)
        check = next((e for e in reversed(entries) if e['kind'] == 'check' and last and e.get('about') == last['id']), None)
        if last is None:
            state = 'approved' if p.get('worker') else 'waiting for a decision'
        elif last.get('status') in ENDS:
            state = last['status']
        elif last['kind'] == 'report':
            state = {'confirmed': 'done', 'not confirmed': 'reported, and not confirmed'}.get((check or {}).get('verdict'), 'reported, not checked yet')
        else:
            state = 'sent back' if last['verdict'] == 'send back' else 'approved'
        if state == 'approved' and used >= allowed:
            state = 'time is up'
        return {'proposal': p, 'worker': p.get('worker') or p['by'], 'state': state, 'allowed': allowed, 'used': used,
                'approval': yes[-1] if yes else p if p.get('worker') else None, 'last': last, 'check': check,
                'sent_back': sum(e.get('verdict') == 'send back' for e in about)}

    def pieces(self) -> List[Dict[str, Any]]:
        entries, times = self.entries(), self._lines('time.jsonl')
        return [self.piece(e['id'], entries, times) for e in entries if e['kind'] == 'proposal']

    def piece_of(self, name: str) -> Optional[Dict[str, Any]]:
        """The piece that somebody has in hand: the one to be done, or else the
        one proposed."""
        mine = [p for p in self.pieces() if p['worker'] == name]
        return next((p for states in (IN_WORK, ('waiting for a decision', 'sent back')) for p in mine if p['state'] in states), None)

    def add_time(self, piece: int, by: str, began: datetime, seconds: float) -> None:
        with self.world._lock():
            self._append('time.jsonl', {'piece': piece, 'by': by, 'began': began.astimezone().isoformat(timespec='seconds'),
                                        'seconds': round(seconds, 1)})

    # ---- putting something up ----
    def post(self, by: str, kind: str, text: str, to: Optional[list] = None, **fields) -> dict:
        """Raises Cannot, with the reason, if the entry is not complete."""
        text, fields = str(text or '').strip(), {k: v for k, v in fields.items() if v not in (None, '', [])}
        if kind not in KINDS:
            raise Cannot(f'`kind` is one of: {", ".join(KINDS)}.')
        allowed = {'about', 'status', *(('serves', 'worker', *PROMISE) if kind == 'proposal' else ()),
                   *(('serves',) if kind in ('goal', 'open work') else ()), *(('verdict', 'hours') if kind == 'decision' else ()),
                   *(('verdict',) if kind == 'check' else ())}
        if unknown := set(fields) - allowed:
            raise Cannot(f'an entry of the kind {kind} has no {names(sorted(unknown))}.')
        if not text:
            raise Cannot('there is nothing in `text`.')
        if no_text := [k for k in ('question', 'finished', 'worker', 'status', 'verdict') if not isinstance(fields.get(k, ''), str)]:
            raise Cannot(f'{names([f"`{k}`" for k in no_text])} is to be a text.')
        to = [to] if isinstance(to, str) else to or []
        if not isinstance(to, list) or not all(isinstance(n, str) for n in to):
            raise Cannot('`to` is a list of names.')
        to = [self.world.addressee(n) or n for n in to]
        if strangers := [n for n in to if n not in self.world.people]:
            raise Cannot(f'{names(strangers)} is nobody here.')
        # Nobody else can post between the check and the entry.
        with self.world._lock():
            if 'about' in fields:
                fields['about'] = self.entry(fields['about'])['id']
            if 'status' in fields and (fields['status'] not in STATUS or 'about' not in fields):
                raise Cannot(f'`status` is one of {", ".join(STATUS)}, and says what has become of the entry in `about`.')
            if 'serves' in fields:
                fields['serves'] = self._goal_entry(fields['serves'])
            if 'status' in fields and 'verdict' in fields:
                raise Cannot('an entry has a `verdict` or a `status`, not both.')
            also = [*getattr(self, f'_{kind}', lambda *_: [])(by, fields, to), *self._may_end(by, fields)]
            entry = {'id': max((e['id'] for e in self.entries()), default=0) + 1,
                     'time': datetime.now().astimezone().isoformat(timespec='seconds'), 'by': by, 'kind': kind, 'text': text, **fields,
                     **({'to': to} if to else {})}
            self._append('board.jsonl', entry)
            told = [n for n in dict.fromkeys([*to, *also]) if n != by]
            if told:
                self.world._add({'by': by, 'kind': 'letter', 'to': told, 'entry': entry['id'],
                                 'text': f'I have put this on the board.\n\n{self.show(entry)}'})
        return entry

    def _may_end(self, by: str, f: dict) -> list:
        """Whether `status` may say this of the piece of work or the goal entry
        in `about`, and who is to be told."""
        if f.get('status') not in ('done', *ENDS):
            return []
        e = self.entry(f['about'])
        if e['kind'] == 'goal':
            who = [self.director] if e['id'] == 1 else list(dict.fromkeys([e['by'], *self.deciders]))
            if by not in who:
                raise Cannot(f'only {names(who)} can end goal entry {e["id"]}. If I see it otherwise, I say so with `status`: "contradicted".')
        if e['kind'] != 'proposal':
            return []
        p, instead = self.piece(f['about']), 'What I want to say about it I put up as a note without `status`.'
        if f['status'] == 'done':
            raise Cannot(f'a piece of work is done when somebody else has checked its report and confirmed it. {instead}')
        if by not in self.deciders and not (by == p['worker'] and p['state'] in ('waiting for a decision', 'sent back')):
            raise Cannot(f'only {names(list(self.deciders))} can end this piece. It is by {p["worker"]}: {p["state"]}. {instead}')
        return [p['worker']]

    def _none_in_hand(self, worker: str, f: dict) -> None:
        """Or one who decides gives something else in its place."""
        if (p := self.piece_of(worker)) and p['state'] in IN_WORK and not (
                'worker' in f and f.get('status') == 'replaced' and f['about'] == p['proposal']['id']):
            raise Cannot(f'{worker} has a piece in hand: entry {p["proposal"]["id"]}. That comes first.')

    def _goal_entry(self, n: Any) -> int:
        e = self.entry(n, 'serves')
        if e['kind'] != 'goal':
            raise Cannot(f'entry {e["id"]} is not a goal entry. `serves` is the number of the goal entry that this comes under. '
                         'If there is none for it yet, put up a goal entry first.')
        if not self.is_open(e['id']):
            raise Cannot(f'goal entry {e["id"]} is {self.became(e["id"])[-1]["status"]}.')
        return e['id']

    # What each kind needs, and who gets it as a letter besides those in `to`.
    def _proposal(self, by, f, to) -> list:
        if missing := [k for k in ('serves', *PROMISE) if k not in f]:
            raise Cannot(f'a proposal also needs {names([f"`{m}`" for m in missing])}.')
        f['hours'] = hours(f['hours'])
        if 'worker' in f:
            f['worker'] = self.world.addressee(str(f['worker']))
            if by not in self.deciders or f['worker'] not in self.members:
                raise Cannot(f'only {names(list(self.deciders))} can give a piece of work to somebody, and only to a member.')
        worker = f.get('worker') or by
        if worker not in self.members:
            raise Cannot('only members propose work for themselves.')
        self._none_in_hand(worker, f)
        if (p := self.piece_of(worker)) and 'worker' not in f and not (f.get('about') == p['proposal']['id'] and f.get('status') == 'replaced'):
            raise Cannot(f'I have a proposal up: entry {p["proposal"]["id"]}, {p["state"]}. To put this in its place, '
                         f'add `about`: {p["proposal"]["id"]} and `status`: "replaced".')
        return [worker] if 'worker' in f else [self.adviser]

    def _decision(self, by, f, to) -> list:
        if by not in self.deciders:
            raise Cannot(f'only {names(list(self.deciders))} decide.')
        if 'verdict' not in f:
            if 'hours' in f:
                raise Cannot('`hours` goes with `verdict`.')
            if f.get('status') not in ENDS and 'about' in f and self.entry(f['about'])['kind'] == 'proposal':
                raise Cannot(f'a decision on a piece of work has a `verdict`: {", ".join(VERDICTS["decision"])}. To say something about it, I put up a note.')
            return []       # a decision about something else than a piece of work
        self._verdict('decision', f)
        p = self._about('proposal', f)
        can = {'approve': ('waiting for a decision', 'sent back'), 'send back': ('waiting for a decision',),
               'more time': (*IN_WORK, 'reported, not checked yet', 'reported, and not confirmed')}[f['verdict']]
        if p['state'] not in can:
            raise Cannot(f'the piece of entry {p["proposal"]["id"]} is: {p["state"]}. That cannot be decided on it now.')
        if f['verdict'] != 'send back' and p['state'] not in IN_WORK:
            self._none_in_hand(p['worker'], f)
        if 'hours' in f:
            f['hours'] = hours(f['hours'])
        elif f['verdict'] == 'more time':
            raise Cannot('`more time` needs `hours`: how many more.')
        return [p['worker']]

    def _report(self, by, f, to) -> list:
        p = self._about('proposal', f)
        if p['worker'] != by or p['state'] not in IN_WORK:
            raise Cannot(f'a report is on a piece that I have in hand. Entry {p["proposal"]["id"]} is by {p["worker"]}: {p["state"]}.')
        if not [n for n in to if n != by]:
            raise Cannot('a report needs `to`: the name of whoever I ask to check it.')
        return []

    def _check(self, by, f, to) -> list:
        self._verdict('check', f)
        report = self.entry(f.get('about'))
        if report['kind'] != 'report':
            raise Cannot('`about` of a check is the number of a report.')
        if report['by'] == by:
            raise Cannot('my own report is checked by somebody else.')
        return [report['by']]

    def _about(self, kind: str, f: dict) -> dict:
        e = self.entry(f.get('about'))
        if e['kind'] != kind:
            raise Cannot(f'`about` is the number of the {kind}. Entry {e["id"]} is a {e["kind"]}.')
        return self.piece(e['id'])

    @staticmethod
    def _verdict(kind: str, f: dict) -> None:
        if f.get('verdict') not in VERDICTS[kind]:
            raise Cannot(f'`verdict` of a {kind} is one of: {", ".join(VERDICTS[kind])}.')

    # ---- reading it ----
    def head(self, e: dict, entries: Optional[List[dict]] = None) -> str:
        """What an entry is, and what has become of it."""
        entries = entries or self.entries()
        out = [f"Entry {e['id']}, {e['kind']}, from {e['by']}, {datetime.fromisoformat(e['time']):%a %-d %b %H:%M}"]
        if e.get('about') and e['kind'] != 'goal':
            out.append(f"about entry {e['about']}")
        if e.get('serves'):
            out.append(f"under goal entry {e['serves']}")
        if e.get('verdict'):
            out.append(e['verdict'] + (f", {e['hours']:g} hours" if 'hours' in e else ''))
        if e['kind'] == 'proposal':
            p = self.piece(e['id'], entries)
            out.append(f"{'for ' + p['worker'] + ', ' if e.get('worker') else ''}{p['state']}, {p['used']:.1f} of {p['allowed'] or e['hours']:g} hours used")
            out += [f"{x['status']} (entry {x['id']})" for x in self.became(e['id'], entries) if x['status'] == 'contradicted']
        else:
            out += [f"{x['status'].upper()} by {x['by']} (entry {x['id']})" for x in self.became(e['id'], entries)]
        return '; '.join(out)

    def show(self, e: dict) -> str:
        promise = [f'{k}: {e[k]}' for k in ('question', 'finished') if e.get(k)]
        return '\n'.join([f'[{self.head(e)}]', *promise, e['text']])

    def index(self, short: int = 160) -> str:
        """The board at a glance: each goal entry with what comes under it, then
        the rest. What is closed, replaced or done has one line at the end."""
        entries = self.entries()
        shut = {e['id'] for e in entries if not self.is_open(e['id'], entries)}
        line = lambda e: f"{self.head(e, entries)}: {' '.join((e.get('question') or e['text']).split())[:short]}"
        out, placed = [], set()

        def under(goal: Optional[int], depth: int) -> None:
            for e in entries:
                if e.get('serves') == goal and e['id'] not in placed | shut and (goal or e['kind'] == 'goal'):
                    placed.add(e['id'])
                    out.append('  ' * depth + '- ' + line(e))
                    under(e['id'], depth + 1)
        under(None, 0)
        rest = [e for e in entries if e['id'] not in placed | shut]
        return '\n'.join([*out, *(['The rest, oldest first:', *('- ' + line(e) for e in rest)] if rest else []),
                          *([f'No longer open: entries {names([str(n) for n in sorted(shut)])}.'] if shut else [])]) or 'Nothing yet.'


def main(argv: list) -> None:
    if not argv:
        raise SystemExit(__doc__)
    board = Board(Places(Path(__file__).resolve().parents[2] / 'scenarios' / argv[0] / 'world'))
    if argv[1:2] == ['post'] and len(argv) >= 4:
        fields: Dict[str, Any] = dict(a.split('=', 1) for a in argv[4:])
        to = [n.strip() for n in fields.pop('to', '').split(',') if n.strip()]
        try:
            print(board.show(board.post(board.director, argv[2], argv[3], to, **fields)))
        except Cannot as e:
            raise SystemExit(f'Not posted: {e}')
    elif len(argv) == 1:
        print('\n\n'.join(map(board.show, board.entries())) or 'Nothing yet.')
    else:
        raise SystemExit(__doc__)


if __name__ == '__main__':
    main(sys.argv[1:])
