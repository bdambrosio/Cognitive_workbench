"""A small shared world: what happens in it, and whom each thing reaches.

Read docs/places.md first. In short: the world gives a person only what
reaches them now, and never what has been. What they keep of it is their own
memory's business.

At present the only thing that happens is a letter. The folder
(scenarios/<world>/world, named by CW_PLACES) holds:
    people.json       {"people": {name: where they are},
                       "others": [who can also be written to, such as the school],
                       "also_called": {name: [other names that find them]}}
    log.jsonl         every event, only ever added to: id, time, by, kind, to,
                      text. For delivery, for Bruce and for src/turn_viewer.py;
                      no prompt of a character is built from it
    seen/<name>.json  how far each person has taken things in
"""
import fcntl
import json
import logging
import os
from contextlib import contextmanager
from datetime import datetime, timedelta
from pathlib import Path

logger = logging.getLogger(__name__)

#: Most turns the world gives one person in an hour. Nothing else stops two
#: people from answering each other for ever.
TURNS_PER_HOUR = 120


class NoWorld(Exception):
    """There is no world in the folder given, or no folder was given."""


class Places:
    def __init__(self, where: Path = None):
        where = where or os.environ.get('CW_PLACES')
        if not where or not (Path(where) / 'people.json').exists():
            raise NoWorld(f'No world in {where!r}. Make one with src/places/worlds.py and '
                          'start the launcher with --world-name.')
        self.dir = Path(where)
        whole = json.loads((self.dir / 'people.json').read_text())
        self.people = whole['people']
        self.others = whole.get('others') or []
        self.also_called = whole.get('also_called') or {}

    # ---- files ----
    @contextmanager
    def _lock(self):
        with open(self.dir / '.lock', 'a') as f:
            fcntl.flock(f, fcntl.LOCK_EX)
            yield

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
        file = self.dir / 'seen' / f'{name}.json'
        return json.loads(file.read_text()) if file.exists() else {'id': 0, 'turns': []}

    def _save_seen(self, name: str, seen: dict) -> None:
        file = self.dir / 'seen' / f'{name}.json'
        file.parent.mkdir(exist_ok=True)
        part = file.with_suffix('.part')
        part.write_text(json.dumps(seen))
        os.replace(part, file)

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

    # ---- what reaches a person ----
    def waiting(self, name: str, limit: int = TURNS_PER_HOUR) -> list:
        """What has reached a person and has not been taken in. Empty while
        they have had `limit` turns in the last hour; it waits."""
        seen, hour_ago = self._seen(name), (datetime.now() - timedelta(hours=1)).isoformat()
        if limit and sum(t > hour_ago for t in seen['turns']) >= limit:
            return []
        return [e for e in self.log() if e['id'] > seen['id'] and name in e['to']]

    def take(self, name: str, limit: int = TURNS_PER_HOUR) -> dict:
        """The next thing for a person to take in, or None. It counts as taken
        in from here on."""
        with self._lock():
            new = self.waiting(name, limit)
            if not new:
                return None
            now = datetime.now()
            turns = [t for t in self._seen(name)['turns'] if t > (now - timedelta(hours=1)).isoformat()]
            self._save_seen(name, {'id': new[0]['id'], 'turns': [*turns, now.isoformat()]})
            return new[0]
