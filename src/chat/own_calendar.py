"""A calendar of one's own: what its owner has agreed to do or be at, and when
(docs/proposals/2026-12-29-calendars.md; approved by Bruce, 2026-12-29).

`<memory>/calendar.yaml` is a list of entries, soonest first:
    at:       '2027-01-03 18:00', local time
    text:     all that the owner needs to know then, in plain words
    with:     [names] of those who said that they will be there; may be absent
    by:       'agreed', or who put it there
    came_up:  when its turn was given; only while the second look is awaited
Bruce can edit the file by hand.

- After a turn with somebody, one model call says what changes in the calendar,
  from what was said. What it does not name stays. No tool is needed, and there
  is none.
- At its time an entry leads to one turn of the owner's own. Code makes nobody
  keep an agreement.
- Where the owner can see who is present (`_sees_who_is_here`), an entry with a `with`
  is looked at once more, SECOND_LOOK later. Only if somebody is missing does
  the owner get one more turn.
- Others put entries there with `enter`.

Used by the people of Hogsworth (chat/person.py). Jill does not have it. Giving
it to her is a change to her at level 3, and needs her consent first.
"""
import fcntl
import logging
from contextlib import contextmanager
from datetime import datetime, timedelta
from pathlib import Path
from typing import Any, Callable, Dict, List, Optional

import yaml

from chat.background import _now, _parse_at
from utils.file_utils import atomic_write_text
from utils.json_utils import repair_json_string

logger = logging.getLogger('chat_loop')

CALENDAR_FILE = 'calendar.yaml'
SECOND_LOOK = timedelta(minutes=15)
#: How many days ahead the question names with their dates. Without the list,
#: the local model often gave a weekday the wrong date.
DAYS_NAMED = 14
AGREED = 'agreed'

_QUESTION = """Say what changes in {me}'s calendar after what was just said. It holds what {me} has agreed or promised to do or be at on one particular day, named in what was said. It does not hold what only others will do, or what is not agreed. Every entry that you do not name stays as it is. Mostly nothing changes, and both lists are empty.

Answer with JSON and nothing else: {"no_longer": [<the numbers of entries that were called off, that {me} has already done, or whose place is taken by an entry under `calendar`>], "calendar": [<only what is new or has changed> {"at": "<YYYY-MM-DD HH:MM. If no hour was said, the hour at which {me} had best think of it>", "what": "<all that {me} will need to know then: what, where, any condition, and that no hour was said if none was>", "will_be_there": ["<who else has said that they will be at that place then; often nobody>"]}]}"""


def _day(at: datetime) -> str:
    return f'{at:%A %-d %B, %H:%M}'


def _names(them: List[str]) -> str:
    return ' and '.join(filter(None, [', '.join(them[:-1]), *them[-1:]]))


def _read(folder: Path) -> List[Dict[str, Any]]:
    """Raises ValueError if the file is not a list of entries: what cannot be
    read must not be written over."""
    file = folder / CALENDAR_FILE
    try:
        found = yaml.safe_load(file.read_text(encoding='utf-8')) if file.exists() else []
    except yaml.YAMLError as e:
        raise ValueError(f'{file} is not readable: {e}')
    if not isinstance(found or [], list):
        raise ValueError(f'{file} is not a list')
    out = []
    for e in found or []:
        at = _parse_at(e.get('at')) if isinstance(e, dict) else None
        if at is None or not str(e.get('text') or '').strip():
            raise ValueError(f'{file}: an entry needs `at` and `text`: {e!r}')
        out.append({**e, 'at': f'{at:%Y-%m-%d %H:%M}'})
    return sorted(out, key=lambda e: e['at'])


@contextmanager
def _held(folder: Path):
    folder.mkdir(parents=True, exist_ok=True)
    with open(folder / '.calendar.lock', 'a') as f:
        fcntl.flock(f, fcntl.LOCK_EX)
        yield


def _change(folder: Path, how: Callable[[list], list]) -> None:
    with _held(folder):
        after = sorted(how(_read(folder)), key=lambda e: e['at'])
        atomic_write_text(folder / CALENDAR_FILE, yaml.safe_dump(after, allow_unicode=True, sort_keys=False))


def enter(folder: Path, at: str, text: str, by: str) -> None:
    """Put an entry on somebody's calendar. `folder` is their memory folder."""
    when = _parse_at(at)
    if when is None:
        raise ValueError(f'{at!r} is not a day and a time')
    _change(folder, lambda now: [*now, {'at': f'{when:%Y-%m-%d %H:%M}', 'text': text, 'by': by}])


class CalendarMixin:

    def _sees_who_is_here(self) -> bool:
        return False

    def _not_here(self, names: List[str]) -> List[str]:
        """Those of `names` who are not where the owner is."""
        raise NotImplementedError

    def _calendar(self) -> List[Dict[str, Any]]:
        try:
            return _read(self._memory_dir())
        except ValueError as e:
            logger.warning(f'[{self.character_name}] {e}')
            return []

    def _render_calendar_block(self) -> str:
        """What is to come, for the prompt; empty when there is nothing."""
        rows = [f"- {_day(_parse_at(e['at']))}: {e['text']}" for e in self._calendar() if not e.get('came_up')]
        return '\n'.join(['## On my calendar', *rows]) if rows else ''

    # ---- an entry comes due ----
    def _fire_due_calendar(self) -> bool:
        """Give the turn for one entry that is due. True if there was one. The
        file is changed first, so that a crash cannot give the turn twice."""
        now = _now()
        for e in self._calendar():
            at = _parse_at(e['at'])
            again = _parse_at(e.get('came_up'))
            if (again + SECOND_LOOK if again else at) > now:
                continue
            look_again = not again and bool(e.get('with')) and self._sees_who_is_here()
            missing = self._not_here(e['with']) if again else []
            _change(self._memory_dir(), lambda all_: [
                x for x in all_ if x != e] + ([{**e, 'came_up': f'{now:%Y-%m-%d %H:%M}'}] if look_again else []))
            if again and not missing:
                continue
            if again:
                text = f"It is {_day(now)}. On my calendar for {_day(at)}: {e['text']}\nI do not see {_names(missing)} here."
            else:
                text = f"It is {_day(now)}. On my calendar for {_day(at)}: {e['text']}"
                if e.get('by') == AGREED:
                    text += '\nI gave my word on this. If I do not keep to it, I let whoever counts on me know.'
            logger.info(f"[{self.character_name}] calendar: {e['at']} {e['text']!r}{' (second look)' if again else ''}")
            self._process_user_turn(source=self.character_name, text=text, close=False, autonomous=True,
                                    trigger=f"calendar: {e['text']}")
            return True
        return False

    # ---- what was said changes it ----
    def _update_calendar(self, before: List[str], just: List[str]) -> None:
        """One model call says what `just` changes, the lines just said or
        written; `before` are the last ones before those."""
        me, now = self.character_name, _now()
        try:
            stood = _read(self._memory_dir())
        except ValueError as e:
            logger.warning(f'[{me}] calendar not updated: {e}')
            return
        coming = ', '.join(f'{now + timedelta(days=d):%A %Y-%m-%d}' for d in range(1, DAYS_NAMED + 1))
        prompt = '\n\n'.join(filter(None, [
            f'Today is {now:%A %Y-%m-%d, %H:%M}. The coming days: {coming}.',
            f"{me.upper()}'S CALENDAR UNTIL NOW:\n" + ('\n'.join(f"{n}. {e['at']}: {e['text']}" for n, e in enumerate(stood, 1)) or 'Empty.'),
            before and 'SAID BEFORE:\n' + '\n'.join(before), 'JUST SAID:\n' + '\n'.join(just),
            _QUESTION.replace('{me}', me)]))
        for attempt in (1, 2):
            result = self._llm_generate([{'role': 'user', 'content': prompt}], max_tokens=8192, is_json=True, reasoning_effort='low')
            answer = result.text if result.success else None
            answer = repair_json_string(answer) if isinstance(answer, str) else answer
            rows = answer.get('calendar') if isinstance(answer, dict) else None
            gone = answer.get('no_longer') or [] if isinstance(answer, dict) else None
            if isinstance(rows, list) and all(isinstance(r, dict) for r in rows) and isinstance(gone, list):
                break
            logger.warning(f'[{me}] calendar: answer {attempt} of 2 not usable')
        else:
            return
        given, gone = [e for r in rows if (e := self._entry(r, stood, now))], {str(n).strip() for n in gone}
        after = sorted([e for n, e in enumerate(stood, 1) if str(n) not in gone and e not in given] + given, key=lambda e: e['at'])
        if after != stood:
            logger.info(f'[{me}] calendar was {stood}, is {after}')
            # What was put there, or came due, during the call stands.
            _change(self._memory_dir(), lambda current: [
                e for e in after if e in current or e not in stood] + [e for e in current if e not in stood])

    def _entry(self, row: Dict[str, Any], stood: List[Dict[str, Any]], now: datetime) -> Optional[Dict[str, Any]]:
        """An entry of the answer: one that stood, or a new one, or None."""
        at, text = _parse_at(row.get('at')), ' '.join(str(row.get('what') or '').split())
        if at is None or not text:
            logger.warning(f'[{self.character_name}] calendar: left out {row!r}')
            return None
        key = f'{at:%Y-%m-%d %H:%M}'
        same = [e for e in stood if e['at'] == key]
        old = next((e for e in same if e['text'] == text), None) or next((e for e in same if at <= now), None)
        if old:
            return old
        if at <= now:
            logger.info(f'[{self.character_name}] calendar: {key} has passed, not entered: {text!r}')
            return None
        others = row.get('will_be_there') if isinstance(row.get('will_be_there'), list) else []
        others = [str(n) for n in others if n and n != self.character_name]
        return {'at': key, 'text': text, **({'with': others} if others else {}), 'by': AGREED}
