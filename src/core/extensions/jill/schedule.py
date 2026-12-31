"""Bruce's schedule (agreed with Jill, 2026-10-01).

THE SCHEDULE. Bruce writes `<memory>/schedule.yaml`, a list of items:

    - text: Weekly outreach figures
      at: 2026-10-08 15:00          # local time
      every_hours: 168              # optional; omit for once
      instruction: Report the week's sends and replies from the outreach page.

An item fires at its time, not after an interval since its last fire. The
tick reads the file each pass, so an edit needs no restart. A due
occurrence fires once, with autonomy on; one that came due while she was
down fires late, once, and says so. Each fired occurrence is recorded in
`<memory>/schedule_fired.json` before its turn runs. Her prompt lists the
upcoming items under a heading saying Bruce wrote them, apart from the
concerns she or reflection create.

A QUIET-PERIOD ITEM (Bruce's design, agreed with Jill, 2026-10-04) has
`after_quiet_hours` in place of `at` and `every_hours`:

    - text: Check-in
      after_quiet_hours: 1
      instruction: ...

Its turn comes due when no person (HUMAN_SOURCES) has spoken to her for that
long and its last turn was at least that long ago; this holds from startup.
A turn in which she stays silent changes nothing else, so the next comes one
quiet period later. Once she speaks in one of its turns, the item gives no
further turns until a person speaks to her. "Spoken to her" is a turn from a
person; activity elsewhere on the machine is not seen. The time of its last
turn and of her last remark in one are kept in `schedule_fired.json`.

A TOOL LIMIT (Bruce, 2026-11-19). An item of either kind may carry `tools`,
a list of tool names:

    - text: Morning summary
      at: 2026-10-04 07:00
      every_hours: 24
      tools: [check-email, check-calendar]
      instruction: ...

The turn that item fires can use only the tools listed, and `respond`. Every
other tool, built-in or discovered, is left out of that turn's catalog and
refused if she emits it. `yield`, `dispatch`, `research` and `task` are refused
even when listed: the first two and `task` hand work to something that runs
after the turn, and `research` hands what the turn read to a worker that has
the web tools. Her reply in a
limited turn is not copied to the canvas, which would render an image tag in
it. An item without `tools` is not limited. An item whose `tools` is not a list of names is left out, not
run without a limit. The limit is for a turn that reads content written by
strangers, such as mail: it removes the tools that could carry what was read
to anyone but Bruce. It does not cover later turns. Her reply in a limited
turn, and that turn's working log, are in the prompts of later turns, which
are not limited.

WHAT SHE SAID (Bruce, 2026-12-02). An item of either kind may carry
`show_said: true`. After each of its turns in which she speaks, the start of
what she said is recorded in `<memory>/schedule_said.json` under the item's
`text`, with the time; the last SAID_KEEP are kept. Each turn of that item is
shown the record, so that a recurring check can tell whether it has already
reported something. The record is what she said, written by this code, not a
rule: what to do about a repeat is for the item's instruction to say. It is
the schedule's counterpart of a concern's `surfaced` list (chat/concerns.py),
and keeps the same number of entries at the same length.
"""
from __future__ import annotations

import logging
from typing import Any
from typing import Dict
from core.background import HUMAN_SOURCES
from typing import List
from core.background import NEVER_IN_A_LIMITED_TURN
from typing import Optional
from typing import Tuple
from datetime import datetime
import json
from datetime import timedelta

logger = logging.getLogger('chat_loop')

SCHEDULE_FILE = 'schedule.yaml'
SCHEDULE_FIRED_FILE = 'schedule_fired.json'
SCHEDULE_SAID_FILE = 'schedule_said.json'
#: Entries kept per item in the record of what she said, and the characters
#: kept of each: the values of a concern's `surfaced` list.
SAID_KEEP = 12
SAID_CHARS = 220
#: How many upcoming schedule items the prompt lists.
SCHEDULE_PROMPT_ITEMS = 5
#: How many stored turns per source are searched for the last one from a
#: person. Her own messages to that person are stored in the same list.
HUMAN_TURN_LOOKBACK = 200


def _now() -> datetime:
    """Local wall-clock time, naive, as a person writes it down."""
    return datetime.now()


def _parse_at(value: Any) -> Optional[datetime]:
    if isinstance(value, datetime):
        return value.replace(tzinfo=None)
    try:
        return datetime.fromisoformat(str(value).strip())
    except ValueError:
        return None


def _parse_tools(value: Any) -> Tuple[bool, Optional[Tuple[str, ...]]]:
    """An item's `tools` value as (readable, names). Absent is readable and
    means no limit (None). Anything but a list of non-empty strings is not
    readable."""
    if value is None:
        return True, None
    if not isinstance(value, list) or not all(
            isinstance(t, str) and t.strip() for t in value):
        return False, None
    return True, tuple(t.strip() for t in value)


def occurrence_due(at: datetime, every_hours: Optional[float],
                   now: datetime) -> Optional[datetime]:
    """The latest occurrence at or before `now`, or None when none is."""
    if at > now:
        return None
    if not every_hours:
        return at
    step = timedelta(hours=float(every_hours))
    return at + step * int((now - at) / step)


def next_occurrence(at: datetime, every_hours: Optional[float],
                    now: datetime) -> Optional[datetime]:
    """The first occurrence after `now`, or None for a single item past."""
    if at > now:
        return at
    if not every_hours:
        return None
    return occurrence_due(at, every_hours, now) + timedelta(hours=float(every_hours))


class Schedule:

    def _schedule_items(self) -> List[Dict[str, Any]]:
        """Bruce's schedule, parsed; an item that cannot be read is logged and
        left out."""
        f = self._memory_dir() / SCHEDULE_FILE
        if not f.is_file():
            return []
        import yaml
        try:
            raw = yaml.safe_load(f.read_text(encoding='utf-8')) or []
        except Exception as e:
            logger.warning(f"[{self.character_name}] {SCHEDULE_FILE} unreadable: {e}")
            return []
        if not isinstance(raw, list):
            logger.warning(f"[{self.character_name}] {SCHEDULE_FILE} is not a list of items")
            return []
        items = []
        for n, it in enumerate(raw, 1):
            at = _parse_at((it or {}).get('at')) if isinstance(it, dict) else None
            text = str((it or {}).get('text') or '').strip() if isinstance(it, dict) else ''
            every = (it or {}).get('every_hours') if isinstance(it, dict) else None
            try:
                every = float(every) if every not in (None, '') else None
            except (TypeError, ValueError):
                every = -1
            quiet = (it or {}).get('after_quiet_hours') if isinstance(it, dict) else None
            show_said = isinstance(it, dict) and it.get('show_said') is True
            if isinstance(it, dict) and it.get('show_said') not in (None, True, False):
                logger.warning(f"[{self.character_name}] {SCHEDULE_FILE} item {n}: "
                               f"`show_said` must be true or false; taken as false")
            tools_ok, tools = _parse_tools(it.get('tools') if isinstance(it, dict) else None)
            if not tools_ok:
                logger.warning(f"[{self.character_name}] {SCHEDULE_FILE} item {n} left out: "
                               f"`tools` must be a list of tool names")
                continue
            if quiet not in (None, ''):
                try:
                    quiet = float(quiet)
                except (TypeError, ValueError):
                    quiet = -1
                if not text or quiet <= 0 or at is not None or every is not None:
                    logger.warning(f"[{self.character_name}] {SCHEDULE_FILE} item {n} left out: "
                                   f"a quiet-period item needs `text` and a positive "
                                   f"`after_quiet_hours`, and no `at` or `every_hours`")
                    continue
                items.append({'text': text, 'at': None, 'every_hours': None,
                              'after_quiet_hours': quiet, 'tools': tools,
                              'show_said': show_said,
                              'instruction': str(it.get('instruction') or '').strip()})
                continue
            if at is None or not text or (every is not None and every <= 0):
                logger.warning(f"[{self.character_name}] {SCHEDULE_FILE} item {n} left out: "
                               f"it needs `text`, an `at` time, and a positive "
                               f"`every_hours` if any")
                continue
            items.append({'text': text, 'at': at, 'every_hours': every,
                          'after_quiet_hours': None, 'tools': tools,
                          'show_said': show_said,
                          'instruction': str(it.get('instruction') or '').strip()})
        return items

    def _schedule_fired(self) -> Dict[str, str]:
        f = self._memory_dir() / SCHEDULE_FIRED_FILE
        if not f.is_file():
            return {}
        try:
            return json.loads(f.read_text(encoding='utf-8'))
        except Exception as e:
            logger.warning(f"[{self.character_name}] {SCHEDULE_FIRED_FILE} unreadable: {e}")
            return {}

    @staticmethod
    def _schedule_key(item: Dict[str, Any], occurrence: datetime) -> str:
        return f"{item['text']}|{item['at'].isoformat()}|{occurrence.isoformat()}"

    def _due_schedule_item(self, now: Optional[datetime] = None
                           ) -> Optional[Tuple[Dict[str, Any], datetime]]:
        """The earliest due occurrence not yet fired, or None."""
        now = now or _now()
        fired = self._schedule_fired()
        due = []
        for it in self._schedule_items():
            if it['after_quiet_hours']:
                continue
            occ = occurrence_due(it['at'], it['every_hours'], now)
            if occ is not None and self._schedule_key(it, occ) not in fired:
                due.append((occ, it))
        if not due:
            return None
        occ, it = min(due, key=lambda x: x[0])
        return it, occ

    def _due_quiet_item(self, now: datetime) -> Optional[Dict[str, Any]]:
        """The first quiet-period item whose turn is due, or None. See the
        module docstring for the rule."""
        items = [it for it in self._schedule_items() if it['after_quiet_hours']]
        if not items:
            return None
        last_human = self._last_human_turn()
        fired = self._schedule_fired()
        for it in items:
            quiet = timedelta(hours=it['after_quiet_hours'])
            if last_human is not None and now - last_human < quiet:
                continue
            spoke = _parse_at(fired.get(self._quiet_key(it, 'spoke'), ''))
            if spoke is not None and (last_human is None or spoke > last_human):
                continue
            last_turn = _parse_at(fired.get(self._quiet_key(it, 'turn'), ''))
            if last_turn is not None and now - last_turn < quiet:
                continue
            return it
        return None

    @staticmethod
    def _quiet_key(item: Dict[str, Any], what: str) -> str:
        """Key in schedule_fired.json for a quiet-period item's last turn
        (`turn`) or her last remark in one (`spoke`)."""
        return f"{item['text']}|quiet|{what}"

    def _last_human_turn(self) -> Optional[datetime]:
        """When a person last spoke to her, or None with none on record."""
        latest: Optional[datetime] = None
        for source in HUMAN_SOURCES:
            for t in self.store.get_recent_turns(source, limit=HUMAN_TURN_LOOKBACK,
                                                 scope='all'):
                if t.get('direction') != 'in' or not t.get('timestamp'):
                    continue
                at = datetime.fromisoformat(t['timestamp'])
                if latest is None or at > latest:
                    latest = at
        return latest

    def _last_human_turn_line(self, now: datetime) -> str:
        """One line for a scheduled turn: when a person last spoke to her.
        Her prompt's conversation history carries no dates, so without this
        she cannot tell whether Bruce has spoken today."""
        latest = self._last_human_turn()
        head = "Last human turn (User or Voice): "
        if latest is None:
            return head + "none on record."
        return (head + f"{latest:%Y-%m-%d %H:%M}"
                + ("." if latest.date() == now.date() else "; none today."))

    def _run_scheduled_turn(self, item: Dict[str, Any], text: str) -> None:
        """Run the item's turn. With `tools` on the item, the turn is told
        its limit and runs under it; the limit is lifted when the turn ends,
        however it ends."""
        tools = item.get('tools')
        if item.get('show_said'):
            text += self._said_block(item)
            self._turn_reply = ''
        if tools is not None:
            text += ("\n\nBruce limited this turn's tools to: "
                     + ", ".join(tuple(t for t in tools if t not in NEVER_IN_A_LIMITED_TURN)
                                 + ('respond',))
                     + ". No other tool is available in this turn.")
        self._turn_allowed_tools = None if tools is None else frozenset(tools)
        try:
            self._process_user_turn(source=self.character_name, text=text, close=False,
                                    autonomous=True,
                                    trigger=f"schedule: {item['text']}")
        finally:
            self._turn_allowed_tools = None
        if item.get('show_said'):
            self._record_said(item, self._turn_reply)

    def _schedule_said(self) -> Dict[str, List[Dict[str, str]]]:
        f = self._memory_dir() / SCHEDULE_SAID_FILE
        if not f.is_file():
            return {}
        try:
            record = json.loads(f.read_text(encoding='utf-8'))
        except Exception as e:
            logger.warning(f"[{self.character_name}] {SCHEDULE_SAID_FILE} unreadable: {e}")
            return {}
        if not isinstance(record, dict):
            logger.warning(f"[{self.character_name}] {SCHEDULE_SAID_FILE} is not a mapping; ignored")
            return {}
        return record

    def _record_said(self, item: Dict[str, Any], reply: str) -> None:
        """Add what she said in this item's turn to its record. Nothing is
        added for a turn in which she stayed silent."""
        said = ' '.join(str(reply or '').split())
        if not said:
            return
        record = self._schedule_said()
        entries = record.get(item['text'])
        if not isinstance(entries, list):
            entries = []
        entries.append({'at': _now().strftime('%Y-%m-%d %H:%M'), 'text': said[:SAID_CHARS]})
        record[item['text']] = entries[-SAID_KEEP:]
        from utils.file_utils import atomic_write_json
        try:
            atomic_write_json(self._memory_dir() / SCHEDULE_SAID_FILE, record)
        except Exception as e:
            logger.warning(f"[{self.character_name}] {SCHEDULE_SAID_FILE} not written: {e}")

    def _said_block(self, item: Dict[str, Any]) -> str:
        """The record of what she said in this item's earlier turns, for its
        turn's text."""
        entries = self._schedule_said().get(item['text'])
        lines = [f"- [{e.get('at', '')}] {e.get('text', '')}"
                 for e in (entries if isinstance(entries, list) else [])
                 if isinstance(e, dict)]
        if not lines:
            return "\n\nWhat you said in this item's earlier turns: nothing on record."
        return ("\n\nWhat you said in this item's earlier turns (recorded by the "
                "harness, the start of each message, most recent last). This is a "
                "record, not a rule: the procedure above says what to do about a "
                "repeat.\n" + "\n".join(lines))

    def _fire_due_schedule(self) -> bool:
        """Fire one due scheduled item as an autonomous turn. Returns True
        when one fired. The occurrence is recorded before the turn runs, so a
        crash inside the turn cannot make it fire again."""
        hit = self._due_schedule_item()
        if hit is None:
            return self._fire_due_quiet_item()
        item, occ = hit
        now = _now()
        fired = self._schedule_fired()
        fired[self._schedule_key(item, occ)] = now.isoformat(timespec='seconds')
        from utils.file_utils import atomic_write_json
        atomic_write_json(self._memory_dir() / SCHEDULE_FIRED_FILE, fired)
        late = now - occ
        when = (f"Due {occ:%Y-%m-%d %H:%M}"
                + (f"; it is now {now:%Y-%m-%d %H:%M}, so this runs late"
                   if late > timedelta(minutes=10) else ""))
        text = (f"An item Bruce scheduled has come due: {item['text']}\n"
                f"{when}\n{self._last_human_turn_line(now)}\nMode: autonomous\n\n"
                f"Execute the following procedure now and produce the appropriate "
                f"output. If the procedure specifies silence under some condition, "
                f"stay silent.\n\n{item['instruction'] or item['text']}")
        logger.info(f"[{self.character_name}] scheduled item fired: {item['text']!r} ({when})")
        self._run_scheduled_turn(item, text)
        return True

    def _fire_due_quiet_item(self) -> bool:
        """Fire one due quiet-period item as an autonomous turn. Returns True
        when one fired. The turn's time is recorded before it runs, and her
        remark, if she makes one, after."""
        now = _now()
        item = self._due_quiet_item(now)
        if item is None:
            return False
        from utils.file_utils import atomic_write_json
        fired = self._schedule_fired()
        fired[self._quiet_key(item, 'turn')] = now.isoformat(timespec='seconds')
        atomic_write_json(self._memory_dir() / SCHEDULE_FIRED_FILE, fired)
        text = (f"An item Bruce scheduled has come due: {item['text']}\n"
                f"Due because no person has spoken to you for "
                f"{item['after_quiet_hours']:g} hour(s). "
                f"It is now {now:%A %Y-%m-%d %H:%M}.\n"
                f"{self._last_human_turn_line(now)}\nMode: autonomous\n\n"
                f"Execute the following procedure now and produce the appropriate "
                f"output. If the procedure specifies silence under some condition, "
                f"stay silent.\n\n{item['instruction'] or item['text']}")
        logger.info(f"[{self.character_name}] quiet-period item fired: {item['text']!r}")
        self._turn_spoke = False
        self._run_scheduled_turn(item, text)
        if self._turn_spoke:
            fired = self._schedule_fired()
            fired[self._quiet_key(item, 'spoke')] = _now().isoformat(timespec='seconds')
            atomic_write_json(self._memory_dir() / SCHEDULE_FIRED_FILE, fired)
        return True

    def _render_schedule_block(self, now: Optional[datetime] = None) -> str:
        """Bruce's upcoming items for the prompt; empty when there are none."""
        now = now or _now()
        rows = []
        quiet_items = []
        for it in self._schedule_items():
            if it['after_quiet_hours']:
                quiet_items.append(it)
                continue
            nxt = next_occurrence(it['at'], it['every_hours'], now)
            if nxt is not None:
                rows.append((nxt, it))
        if not rows and not quiet_items:
            return ''
        rows.sort(key=lambda x: x[0])
        lines = ["## Scheduled by Bruce (he wrote these; each fires at its time, "
                 "or when its row says, apart from my concerns)"]
        for nxt, it in rows[:SCHEDULE_PROMPT_ITEMS]:
            rep = (f", then every {it['every_hours']:g}h" if it['every_hours'] else "")
            lines.append(f"- next {nxt:%a %Y-%m-%d %H:%M}{rep}: {it['text']}")
        for it in quiet_items:
            lines.append(f"- when no person has spoken to me for "
                         f"{it['after_quiet_hours']:g}h, and not again after I speak "
                         f"in it until a person speaks: {it['text']}")
        return "\n".join(lines)
