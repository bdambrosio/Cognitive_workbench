"""An agent that lives among others: rooms, letters, and a calendar.

What differs from ChatLoop:
  - what reaches it comes from the shared world (src/places/places.py): one
    letter, or all that has happened around it since its last turn. It is an
    ordinary turn from whoever wrote, or spoke or acted last;
  - its answer goes back the way that came: a letter answers a letter, and in
    a room it is said aloud. What was said there while it made up its mind, it
    hears before it speaks;
  - after a turn it settles what it makes of whoever took part, and what stays
    with it, from its own record of that turn. In company it does so once
    for several turns: at a pause, on leaving, or after _UNSETTLED of them;
  - what it agrees to for a certain day goes on its calendar by itself, and
    comes back to it then (own_calendar.py);
  - there is no user: no list of a user's concerns, no claim checking, no
    screens.
An extension gives it its texts (`_PROMPTS`) and says what it can do
(`_IN_A_PLACE`, `_OWN_TOOLS`).
"""
import json
import logging
import re
from datetime import datetime, timedelta, timezone
from itertools import groupby
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

import numpy as np

from core.loop import ChatLoop, SENSOR_SOURCE_PREFIX
from core.concerns import _MINT_RHYTHM_MAX_HOURS, _MINT_RHYTHM_MIN_HOURS
from core.memories import needed_memories_messages
from chat.own_calendar import CalendarMixin
from core.react import REACT_MAX_ITERS, _REACT_TOOLS
from core.memories import _MEMORY_TEXT_LIMIT
from places.places import Cannot, Places, names, told
from utils.file_utils import append_jsonl, atomic_write_text, read_jsonl
from utils.json_utils import repair_json_string
from utils.turn_record import steps

logger = logging.getLogger('chat_loop')

_WORLD = SENSOR_SOURCE_PREFIX + 'surroundings'
#: Turns of its own that a person has before it: in full, and in one line.
_LATELY_FULL, _LATELY = 2, 12
#: How near in meaning a letter must be for thinking back to bring it up.
_LETTER_NEAR = 0.6
#: Letters and talk kept word for word in memory, with everyone together.
_WORDS_KEPT = 600
#: Of what was said and done in company of late, how much is before it.
_TALK, _TALK_HOURS = 40, 3
#: How much of what was said before is read with what was just said, to see
#: what was agreed.
_SAID_BEFORE = 12
#: Turns in company after which it settles what it makes of them, if there has
#: been no pause. After every turn, with six at a table, this work fell minutes
#: behind the talk (trial, 2026-12-29).
_UNSETTLED = 4
#: So often is it tried to keep what passed in a turn.
_TRIES_TO_KEEP = 3
def _when(ts: str) -> str:
    return f'{datetime.fromisoformat(ts).astimezone():%A %-d %B, %H:%M}'


def _local(ts: str) -> str:
    """A time as the store writes it, so that the two can be compared."""
    return datetime.fromisoformat(ts).astimezone().replace(tzinfo=None).isoformat()


def _short(text: str, most: int) -> str:
    text = ' '.join(str(text).split())
    return text if len(text) <= most else text[:most].rstrip() + ' …'


def _blocks(*pairs) -> str:
    return '\n\n'.join(f'===== {h} =====\n{t.strip()}' for h, t in pairs if t and t.strip())


def _moment(turn: dict) -> str:
    """An earlier turn, in full if it is short. What tools gave back is
    shortened first, then what was said; what it thought is not."""
    for words, back_words in ((6000, 1500), (6000, 300), (6000, 60), (1500, 60), (600, 60)):
        text = account(turn, words, back_words=back_words)
        if len(text) <= 6000:
            return text
    # A long talk: when and where, and then the last of it with what it thought.
    return f"{text.partition(chr(10))[0]}\n … {text[-5500:]}"


def answered(turn: dict) -> bool:
    return turn.get('raw_response') not in ('', '(no reply)', None)


def dealt_with(turn: dict) -> List[str]:
    """Everyone a turn was with: who wrote, spoke or acted, and whom the
    person wrote or spoke to. Not those who only stood by."""
    came = turn.get('came') or {}
    out = list(came.get('active') or ([] if turn.get('autonomous') or came else [turn['source']]))
    for a, back in steps(turn):
        for sign in ('OK: sent to ', 'OK: said to '):
            if a.get('tool') in ('write', 'say') and sign in back:
                out += [n.strip(' .') for n in re.split(', | and ', back.partition(sign)[2].splitlines()[0])]
    return list(dict.fromkeys(out))


def did_something(turn: dict) -> bool:
    """Whether a turn of its own did anything that somebody could notice."""
    return any(a.get('tool') in ('write', 'say', 'do', 'go') and ': OK' in back for a, back in steps(turn))


def account(turn: dict, words: int = 6000, brief: bool = False, back_words: Optional[int] = None) -> str:
    """A turn as the person who lived it could tell it, from its own record.
    `brief`: only what came and what was sent. `back_words`: of what a tool
    gave back, a quarter of `words` unless it is given."""
    back_words = words // 4 if back_words is None else back_words
    own, came = bool(turn.get('autonomous')), turn.get('came')
    room = came and came['kind'] == 'room'
    out = [f"[{_when(turn['ts'])}] " + (
           f"In {came['place']}, {'with ' + names(came['with']) if came['with'] else 'alone'}:\n" + '\n'.join(
               _short(ln, words) for ln in turn['user_input'].splitlines()) if room else
           _short(turn['user_input'], words) if own else
           f"A letter came from {turn['source']}: “{_short(turn['user_input'], words)}”")]
    for a, back in steps(turn):
        tool, thought = a.get('tool'), str(a.get('thought') or '').strip()
        if thought and not brief:
            out.append(f'I thought: {thought}')
        came_back = back.partition(':')[2].strip()     # after "$stepN:"
        if tool in ('say', 'respond') and came_back.startswith('EMPTY'):
            # Without the words that were held back: they would be taken for said, or for still to be said.
            if not brief:
                out += [_short(ln, words) for ln in came_back.removeprefix('EMPTY: ').rpartition('\n\n')[0].splitlines()]
            continue
        if tool in ('respond', None):
            continue
        if tool == 'write' and came_back.startswith('OK'):
            out.append(f"I wrote to {a.get('to')}: “{_short(a.get('text', ''), words)}”")
            continue
        if tool == 'say' and came_back.startswith('OK'):
            out.append(f"I said{', quietly to ' + names([q] if isinstance(q, str) else q) if (q := a.get('quietly_to')) else ''}: “{_short(a.get('text', ''), words)}”")
            continue
        if tool == 'do':
            out.append(f"I set out to {_short(a.get('what', ''), 400)}. {_short(came_back.removeprefix('OK: '), back_words)}")
            continue
        if tool == 'go':
            out.append(f"I went to {a.get('to')}." if came_back.startswith('OK') else f"I could not go to {a.get('to')}: {_short(came_back, 300)}")
            continue
        if brief or tool == 'look':
            continue
        if tool == 'yield':
            out.append(f"I left it there, to go on with this: {_short(a.get('next', ''), words)}")
            continue
        did = {k: v for k, v in a.items() if k not in ('thought', 'tool')}
        out.append(f'I did this: {tool} {_short(json.dumps(did, ensure_ascii=False), 400)}. What came of it: {_short(came_back, back_words)}')
    said = turn['raw_response'] if answered(turn) else ''
    if room:
        out.append(f'I said: “{_short(said, words)}”' if said and came['heard'] else 'I said nothing more.')
    elif own:
        out += [f'I concluded: {_short(said, words)}'] if said else []
    else:
        out.append(f'I answered: “{_short(said, words)}”' if said else 'I did not answer.')
    return '\n'.join(out)


def read_texts(file: Path) -> Dict[str, str]:
    """The texts in a file, each between `<!-- prompt: NAME -->` and `<!-- end -->`."""
    return dict(re.findall(r'<!-- prompt: ([\w:-]+) -->\n(.*?)\n<!-- end -->', file.read_text(), re.S))


#: The texts that whoever lives among others reads. An extension adds its own.
TEXTS = {**read_texts(Path(__file__).resolve().parents[1] / 'chat' / 'person_prompts.md'),
         **read_texts(Path(__file__).with_name('company_prompts.md'))}


def numbered(settled: str) -> str:
    return '\n'.join(f'{i}. {line[2:]}' for i, line in enumerate(settled.splitlines(), 1))


def settled_after(stood: str, changes) -> str:
    """What is settled with somebody, one `- ` line each, after `changes` (the
    `settled` of an answer to the prompt `view`). What they do not name stays."""
    lines = dict(enumerate(stood.splitlines(), 1))
    changes = changes or {}
    if not isinstance(changes, dict):
        logger.warning(f'what is settled was left as it stood; this is not a change to it: {changes!r}')
        return stood
    line = lambda text: f'- {_short(" ".join(str(text).split()), 400)}'
    changed, over = changes.get('changed') or {}, changes.get('over') or []
    for n, text in [*(changed.items() if isinstance(changed, dict) else ()), *((n, None) for n in (over if isinstance(over, list) else [over]))]:
        if not (str(n).isdigit() and int(n) in lines):
            logger.warning(f'nothing settled has the number {n!r}')
        elif text is None:
            lines[int(n)] = None
        elif str(text).strip():
            lines[int(n)] = line(text)
    new = changes.get('new') or []
    return '\n'.join(dict.fromkeys([*filter(None, lines.values()),
                                    *(line(t) for t in (new if isinstance(new, list) else [new]) if str(t).strip())]))


class _NoScreen:
    """Stands where the canvas is: a person has nothing of the kind."""
    def new_turn(self): pass
    def set_content(self, *_a, **_k): return 0
    def attach_session(self, _session): pass
    def close(self): pass


class Company(CalendarMixin, ChatLoop):

    #: Every text it reads or is written for by a model, by name.
    _PROMPTS: Dict[str, str] = {}
    #: What it can do where it is.
    _IN_A_PLACE: tuple = ()
    #: What it can do by itself, in the order it is told of it. The tools of
    #: src/tools that it also has are named in the scenario file, `chat.tools`.
    _OWN_TOOLS: tuple = ()
    _SEEDS_ARE_FIXED = False
    _CUT_OFF_BY_CAP = _CUT_OFF_BY_NO_ACTION = ''

    def __init_subclass__(cls, **k):
        super().__init_subclass__(**k)
        if cls._PROMPTS:
            cls._REACT_TRAILER, cls._BUDGET_NOTE = cls._PROMPTS['next'], cls._PROMPTS['tired']
            cls._TRUNCATED_PARENT_PREAMBLE = cls._PROMPTS['broken_off'] + '\n'

    def __init__(self, character_name: str, character_config: dict, shutdown_event=None):
        super().__init__(character_name, character_config, shutdown_event)
        self._world = Places()
        self.attribution_enabled = False
        self._peers = []
        self._canvas = _NoScreen()
        self.store.retention = _WORDS_KEPT
        # What happens in a room is filed line by line, each under whoever it
        # came from.
        self._keep_letter, self.store.record_incoming = self.store.record_incoming, self._file_what_came
        # Never in the run log. `chat.save_reasoning` keeps it in its folder.
        self.backend.reasoning_sink = self._take_reasoning
        named = (character_config.get('chat') or {}).get('tools') or []
        missing = [t for t in named if t not in self._discovered_tools or f'tool:{t}' not in self._PROMPTS]
        if missing:
            raise ValueError(f'{character_name}: chat.tools names {missing}, which is not in src/tools '
                             'or has no description among its texts')
        self._discovered_tools = {t: self._discovered_tools[t] for t in named}
        # The assistant's own tools, should the model think of one.
        self._omitted_tools = [t for t in _REACT_TOOLS if t not in self._OWN_TOOLS]
        #: What the turn is an answer to; None when the turn is its own.
        self._arrived: Optional[dict] = None
        self._letter_meaning: Dict[str, Any] = {}
        #: The last turn of which everything that is to be kept has been kept.
        settled = self._memory_dir() / 'settled.json'
        if not settled.exists():
            settled.parent.mkdir(parents=True, exist_ok=True)
            # A new life begins at 0; one from before this file, at its last turn.
            atomic_write_text(settled, str(max((t['turn_seq'] for t in self._load_reasoning_records()), default=0)))
        self._settled_to = json.loads(settled.read_text())
        #: The turns, up to which number, whose keeping is under way or has
        #: failed; which parts of it are done, and how often it has been tried.
        self._unkept: Dict[str, Any] = {'to': 0, 'done': set(), 'tries': 0}
        self._calendar_to = self._settled_to

    # ---- one way in, and the way back ----
    def _process_user_turn(self, source: str, text: str, close: bool, **kw) -> None:
        self._arrived, self._with = None, self._world.here(self.character_name)
        #: What was taken in during the turn; whether that has held its words
        #: back; and the last event that was before it from the start.
        self._meanwhile, self._held_back, self._shown_to = [], False, 0
        if source == _WORLD:
            self._arrived = self._world.take(self.character_name)
            if self._arrived is None:       # taken in on an earlier waking
                return
            source, text, kw = self._arrived['by'] or self.character_name, self._arrived['text'], {'modality': self._arrived['kind']}
        super()._process_user_turn(source, text, close, **kw)

    def _run_react_loop(self, *a, **k):
        try:
            return super()._run_react_loop(*a, **k)
        except Exception:
            # The base sends an apology. A person who fails to answer is silent.
            logger.exception(f'[{self.character_name}] turn broke off')
            return '', [], [], 'crashed'

    def _may_be_silent(self, source, autonomous, from_sensor) -> bool:
        return True

    def _react_fallback_synthesis(self, *_a, **_k) -> str:
        return ''       # never a letter that the person did not write

    def _yield_without_words(self, next_slice: str) -> str:
        return ''

    def _kind(self) -> str:
        return self._arrived['kind'] if self._arrived else ''

    def _file_what_came(self, source, text, close=False, modality=None):
        if self._kind() != 'room':
            return self._keep_letter(source, text, close=close, modality=modality)
        self._file_events(self._arrived['events'])

    def _file_events(self, events: list) -> None:
        for e in events:
            self._keep_letter(e['by'] or self.character_name, told(e, self.character_name), modality=e['kind'])

    def _heard_first(self) -> str:
        """Takes in what has been said around it since the turn began, before
        its own words go out. Returns what it is told of that, once a turn, if it
        was not before it already; '' if the words can go out."""
        new = self._world.waiting(self.character_name, limit=0)
        if self._held_back or not new or new[0]['kind'] == 'letter' or not any(e['kind'] == 'say' for e in new):
            return ''
        events = self._world.take(self.character_name, limit=0)['events']
        self._file_events(events)
        self._meanwhile += events
        fresh = [e for e in events if e['id'] > self._shown_to]
        self._held_back = any(e['kind'] == 'say' for e in fresh)
        return 'EMPTY: ' + self._PROMPTS['heard_first'].format(heard='\n'.join(told(e, self.character_name) for e in fresh)) if self._held_back else ''

    def _before_answer(self, text: str) -> str:
        aloud = self._kind() == 'room' and text.strip() and self._world.here(self.character_name)
        return self._heard_first() if aloud else ''

    def _record_reply(self, entity, reply, act_type, close, silent) -> None:
        aloud = self._world.here(self.character_name) if self._kind() == 'room' and not silent else []
        if self._world.rooms and self._pending_turn_seq and self._kind() != 'letter':
            a = self._arrived or {}
            append_jsonl(self._memory_dir() / 'came.jsonl', {
                'turn_seq': self._pending_turn_seq, 'kind': a.get('kind') or 'own', 'place': a.get('place') or self._world.at(self.character_name),
                'with': self._with, 'heard': aloud,
                'active': list(dict.fromkeys(e['by'] for e in [*(a.get('events') or []), *self._meanwhile] if e['by']))}, character=self.character_name)
        if silent:
            return
        if self._kind() == 'letter':
            self._send(self._arrived['by'], reply)
        elif aloud:
            self._say(reply)

    def _say(self, text: str, to: Optional[list] = None) -> List[str]:
        e = self._world.say(self.character_name, text, to)
        self._keep_own(e['to'], f"I{', quietly to ' + names(to) if to else ''}: “{text}”", 'say')
        return e['to']

    def _keep_own(self, reached: list, text: str, kind: str) -> None:
        self.store.record_outgoing(', '.join(reached) or self.character_name, text, act_type=kind)
        self._append_conversation_entry('out', ', '.join(reached) or 'nobody', text, meta=kind)

    def _load_reasoning_records(self) -> List[Dict[str, Any]]:
        """Each turn with how it came about, under `came`: absent for a letter."""
        file = self._memory_dir() / 'came.jsonl'
        came = {c['turn_seq']: c for c in map(json.loads, file.read_text().splitlines())} if file.exists() else {}
        return [{**t, 'came': came.get(t.get('turn_seq'))} for t in super()._load_reasoning_records()]

    def _publish_say(self, text, **_k) -> None:
        """Nothing: the letter has gone, and there are no screens."""

    def _send(self, to: str, text: str) -> None:
        self._world.letter(self.character_name, [to], text)
        self.store.record_outgoing(to, text, act_type='letter')
        self._append_conversation_entry('out', to, text, meta='letter')

    def _respond_reaches(self, name: str) -> bool:
        """Whether what it answers now goes to this person anyway."""
        return bool(self._arrived) and name == self._arrived['by']

    def _run_write(self, to: str, text: str) -> str:
        name, text = self._world.addressee(to), text.strip()
        if not text:
            return 'ERROR: not sent. There is nothing in `text`.'
        if not name or name == self.character_name:
            return f'ERROR: not sent. No letter can be got to {to!r} from here.'
        if self._respond_reaches(name):
            return f'ERROR: not sent. What goes to {name} now goes in `respond`.'
        self._send(name, text)
        return f'OK: sent to {name}.'

    # ---- what it can do ----
    def _canonical_tool_name(self, tool: Any) -> Optional[str]:
        return tool if tool == 'write' or tool in self._place_tools() else super()._canonical_tool_name(tool)

    def _place_tools(self) -> tuple:
        return self._IN_A_PLACE if self._world.rooms else ()

    def _tools(self) -> list:
        return [t for t in (*self._OWN_TOOLS, *self._discovered_tools) if t not in self._IN_A_PLACE or t in self._place_tools()]

    def _dispatch_discovered_tool(self, name, action, log) -> str:
        if name == 'write':
            return self._run_write(str(action.get('to') or ''), self._resolve_react_value(action.get('text', ''), log))
        if name in self._place_tools():
            try:
                return self._in_a_place(name, action, log)
            except Cannot as e:
                return f'ERROR: {e}'
        return super()._dispatch_discovered_tool(name, action, log)

    def _in_a_place(self, name: str, action: dict, log) -> str:
        me = self.character_name
        if name == 'look':
            return f'OK: {self._world.surroundings(me)}'
        if name == 'go':
            self._world.go(me, str(action.get('to') or ''))
            self._keep_own(self._world.here(me), f'I went to {self._world.at(me)}.', 'go')
            return f'OK: {self._world.surroundings(me)}'
        if name == 'say':
            to = action.get('quietly_to') or []
            to = [self._world.addressee(str(n)) or str(n) for n in ([to] if isinstance(to, str) else to)]
            text = str(self._resolve_react_value(action.get('text', ''), log)).strip()
            if not text:
                return 'ERROR: not said. There is nothing in `text`.'
            if first := self._heard_first():
                return first
            return f"OK: said to {names(self._say(text, to or None))}."
        what = str(action.get('what') or '').strip()
        if not what:
            return 'ERROR: nothing done. `what` says what I do.'
        before = self._world.at(me)
        came = self._world.do(me, what)
        if self._world.at(me) != before:
            self._keep_own(self._world.here(me), f'I went to {self._world.at(me)}.', 'go')
            return f'OK: {self._world.surroundings(me)}'
        self._keep_own(self._world.here(me), came, 'do')
        return f'OK: {came}'

    def _build_react_tool_catalog(self) -> str:
        fill = {'mint': {'least': _MINT_RHYTHM_MIN_HOURS, 'most': _MINT_RHYTHM_MAX_HOURS}, 'yield': {'most': REACT_MAX_ITERS},
                'go': {'places': '; '.join(self._world.known(self.character_name))}}
        out = []
        for t in self._tools():
            text = self._PROMPTS[f'tool:{t}']
            for k, v in fill.get(t, {}).items():
                text = text.replace('{' + k + '}', str(v))
            out.append(f'- **{t}** {text}')
        return '\n'.join(out)

    def _unknown_tool(self, tool: Any) -> str:
        return self._PROMPTS['unknown'].format(tool=repr(tool), there_is=', '.join(self._tools()))

    _omitted_tool = _unknown_tool

    def _unreadable_note(self, truncated: bool) -> str:
        return self._PROMPTS['too_long' if truncated else 'unreadable']

    def _run_remember(self, query: str) -> str:
        """The base has a helper model search the files of the memory folder,
        which also hold the model's reasoning. A person has what it kept in
        memory, and the letters."""
        if not query.strip():
            return 'EMPTY: I was not trying to remember anything in particular.'
        memories = [f'- [{m[3]}, {str(m[4] or "")[:10]}] {m[0]}' for m in self._recall(query, k=10)]
        near = []

        def meaning(text):
            v = np.array(self.resource_manager._generate_embedding(text))
            return v / np.linalg.norm(v)
        asked = meaning(query)
        for w in self.store.get_recent_turns_with_everyone(_WORDS_KEPT):
            if w['text'] not in self._letter_meaning:
                self._letter_meaning[w['text']] = meaning(w['text'])
            near.append((float(self._letter_meaning[w['text']] @ asked), w))
        near = sorted((x for x in near if x[0] >= _LETTER_NEAR), key=lambda x: -x[0])[:5]
        letters = [f"- {_when(w['timestamp'])}, {self._as_kept(w, 1200, ' ')}" for _s, w in sorted(near, key=lambda x: x[1]['timestamp'])]
        if not memories and not letters:
            return 'EMPTY: nothing comes back to me.'
        return 'OK: ' + '\n\n'.join(filter(None, [
            memories and 'What I remember, with the day I kept it:\n' + '\n'.join(memories),
            letters and 'Letters I still have, and things said, that may bear on it, oldest first:\n' + '\n'.join(letters)]))

    # ---- what it starts by itself ----
    #: One at a time: whatever comes meanwhile is next.
    _AUTONOMOUS_FIRE_CAP = 1

    def _handle_tick(self) -> None:
        """What has reached a person comes before anything of their own. What
        comes while this is taken in waits, or a lively room would keep them
        from their own affairs for ever."""
        new = lambda: [e['id'] for e in self._world.waiting(self.character_name) if e['kind'] != 'lull']
        last = max(new(), default=0)
        while any(i <= last for i in new()):
            self._process_user_turn(_WORLD, '', False)
        super()._handle_tick()

    def _fire_due_schedule(self) -> bool:
        return self._fire_due_calendar() or super()._fire_due_schedule()

    def _sees_who_is_here(self) -> bool:
        return self._world.rooms

    def _not_here(self, names) -> list:
        who, here = [self._world.addressee(n) for n in names], self._world.here(self.character_name)
        return [n for n in who if n in self._world.people and n != self.character_name and n not in here]

    def _note_what_was_agreed(self, others: list, since: str) -> None:
        """`since`: when the last turn before those now settled was over."""
        said = [(w['timestamp'], f"[{_when(w['timestamp'])}] {self._as_kept(w, 3000, ' ')}") for w in self._words()
                if set(others) & {w['source'], *w['target'].split(', ')}]
        just = [line for at, line in said if at > since]
        if just:
            self._update_calendar([line for at, line in said if at <= since][-_SAID_BEFORE:], just)

    # ---- what is on its mind ----
    def _run_mint(self, text, instruction, rhythm_hours, personal=None) -> str:
        if not text.strip() or not instruction.strip():
            return 'ERROR: it needs both `text`, what it is, and `instruction`, what I mean to do when I come back to it.'
        if self._minted_this_turn:
            return 'ERROR: one at a time. I have taken something to heart just now already.'
        if super()._run_mint(text, instruction, rhythm_hours).startswith('OK'):
            return 'OK: it stays with me, and I will come back to it.'
        return 'EMPTY: there is as much on my mind already as I can carry. I would have to let go of something first.'

    def _run_retire(self, concern_id, reason) -> str:
        if not str(reason or '').strip():
            return 'ERROR: it needs a `reason`.'
        if not super()._run_retire(concern_id, reason).startswith('OK'):
            return f'ERROR: {concern_id!r} is not something on my mind now.'
        props = self.resource_manager.get_resource(str(concern_id).strip())['properties']
        return f"OK: I have let go of this: {props.get('content')}"

    def _run_revise(self, concern_id, args) -> str:
        props = (self.resource_manager.get_resource(str(concern_id or '').strip()) or {}).get('properties') or {}
        if props.get('kind') == 'agent_concern' and set(args) & {'text', 'instruction', 'rhythm_hours'}:
            if props.get('seed'):
                return 'ERROR: this has been with me too long to be put in other words. I can change `wip`, or let go of it with `retire`.'
            if props.get('system_spawned'):
                return 'ERROR: this is only the rest of something I began. I finish it, or let go of it with `retire`.'
        return super()._run_revise(concern_id, args)

    def _fire_text(self, nid, text, instruction, wip, finished) -> str:
        return '\n\n'.join(filter(None, [
            self._PROMPTS['again'].format(text=text, instruction=instruction.strip()),
            wip and self._PROMPTS['again_so_far'].format(wip=wip),
            finished and self._PROMPTS['again_done'].format(nid=nid)]))

    def _triage_text(self, may_be_finished: bool) -> str:
        return '\n'.join(self._PROMPTS[p].replace('{name}', self.character_name)
                         for p in ('now_or_later', *(['now_or_later_done'] if may_be_finished else [])))

    def _wip_text(self) -> str:
        return self._PROMPTS['unfinished'].replace('{name}', self.character_name)

    def _yielded_title(self, next_slice: str) -> str:
        return f'To go on with: {_short(next_slice, 160)}'

    def _successor_title(self, parent_text, parent_id, depth) -> str:
        return parent_text

    def _record_surfaced(self, *_a) -> None:
        """Nothing: what it wrote to whom is in its letters."""

    def _register_fire_outcome(self, *_a, **_k) -> None:
        """Nothing: that asks what a user made of it."""

    def _top_active_user_concerns(self, *_a, **_k) -> list:
        return []

    def _turn_counterpart(self) -> str:
        return self._arrived['by'] if self._arrived else self.character_name

    # ---- what it has before it ----
    @staticmethod
    def _as_kept(w: dict, most: int, gap: str = '\n') -> str:
        """A letter, or something said or done, out of the store."""
        came = w['direction'] == 'in'
        if (w.get('modality') if came else w.get('act_type')) in (None, 'letter'):
            return (f"{w['source']} to me" if came else f"I to {w['target']}") + f":{gap}{_short(w['text'], most)}"
        return _short(w['text'], most)

    def _words(self, other: str = '') -> list:
        """Letters and talk, oldest first: with everyone, or with one person."""
        return [w for w in self.store.get_recent_turns_with_everyone(_WORDS_KEPT)
                if not other or other in (w['source'], *w['target'].split(', '))]

    def _talk(self) -> list:
        """What was said and done around it in the last hours."""
        since = (datetime.now() - timedelta(hours=_TALK_HOURS)).isoformat()
        return [w for w in self._words() if w['timestamp'] > since
                and (w.get('modality') if w['direction'] == 'in' else w['act_type']) in ('say', 'do', 'go', 'happens', 'lull')]
    def _lately(self) -> List[dict]:
        day_ago = (datetime.now(timezone.utc) - timedelta(days=1)).isoformat()
        return [t for t in self._load_reasoning_records() if t.get('ts', '') > day_ago][-_LATELY:]

    def _memories_for_turn(self, source, text, autonomous, from_sensor) -> list:
        if autonomous or source == self.character_name:
            return self._recall(text, k=5)
        return super()._memories_for_turn(source, text, autonomous, from_sensor)

    def _which_memories(self, sender, previous_exchange, message, texts) -> list:
        _system, material = needed_memories_messages(self.character_name, sender, previous_exchange, message, texts)
        if self._kind() == 'room':
            previous_exchange = '\n'.join(_short(w['text'], 600) for w in self._talk()[:-len(self._arrived['events'])][-6:])
            _system, material = needed_memories_messages(self.character_name, 'the people here', previous_exchange, message, texts)
        return [{'role': 'system', 'content': self._PROMPTS['comes_to_mind_here' if self._kind() == 'room' else 'comes_to_mind'].replace('{name}', self.character_name).replace('{other}', sender)}, material]

    def _also_before_it(self) -> List[str]:
        """Sections that it has before it in every turn, besides the common ones."""
        return []

    def _on_mind(self) -> List[Tuple[str, dict]]:
        found = sorted(self._iter_active_agent_concerns(), key=lambda c: -c[2])
        return [(nid, note.get('properties') or {}) for nid, note, _a in found]

    def _build_react_system_prompt(self, source, orientation, now_str, recall=None, agent_concerns=None, user_concerns=None) -> str:
        them = '' if source == self.character_name else source
        view, settled = self._companion_state.get(them, '').strip(), self._discourse_state.get(them, '').strip()
        mind = []
        for nid, p in self._on_mind():
            mind.append(f"- {str(p.get('content') or '').strip()} ({nid})")
            if p.get('instruction'):
                mind.append(f"    When I come back to it: {' '.join(str(p['instruction']).split())}")
        memories = []
        for text, _cat, _pol, nid, made, *tel in recall or []:
            flag = (tel[0] if tel and tel[0] else {}).get('flag')
            memories.append(f"- [{nid}, {str(made or '')[:10]}] {'[flagged] ' if flag else ''}{text}")
            if flag:
                memories.append(f"    This may put it right [{flag['by']}]: {flag['text']}")
        return '\n\n'.join(filter(None, [
            f'You are {self.character_name}.',
            f'## Who I am\n{self.persona}',
            self.setting and f'## The world I live in\n{self.setting}',
            self._PROMPTS['how'], self._world.rooms and self._PROMPTS['rooms'], '## What I can do\n' + self._build_react_tool_catalog(),
            mind and '## What is on my mind\nSome of it I come back to by myself, when it has waited long enough.\n\n' + '\n'.join(mind),
            view and f'## What I make of {them}\nAs things stand. I may be wrong.\n\n{view}',
            settled and f'## What is settled between {them} and me\n{settled}',
            memories and '## What this brings back to me\nMemories of mine, with the day I kept each one. One marked `[flagged]` may be put right by the one under it.\n\n' + '\n'.join(memories),
            orientation, *self._also_before_it(),
            self._render_calendar_block(),
            f'## Where and when\n{self._world.surroundings(self.character_name)}\nIt is {datetime.now():%A %-d %B %Y, %H:%M}.']))

    def _build_react_user_prefix(self, source: str, user_text: str) -> str:
        own, room = source == self.character_name and self._kind() != 'room', self._kind() == 'room'
        # What has just come is given below, and is the last in the store.
        words = (self._talk()[:-len(self._arrived['events'])][-_TALK:] if room else
                 self._words()[-self.history_limit:] if own else self._words(source)[:-1][-self.history_limit:])
        said = [f"[{_when(w['timestamp'])}] {self._as_kept(w, 3000)}" for w in words]
        past, others = self._lately(), self._world.here(self.character_name)
        same = [t for t in past if t['source'] == source][-_LATELY_FULL:]
        self._last_inject_trace_seqs = [t['turn_seq'] for t in past]
        # What was said in company is in `said`: of those turns only the reasons.
        shown = words[0]['timestamp'] if room and words else '9'
        lived = [f"[{_when(t['ts'])}] I thought: " + ' '.join(str(a.get('thought') or '') for a, _b in steps(t))
                 if room and (t['came'] or {}).get('kind') == 'room' and _local(t['ts']) > shown
                 else account(t, 1500) if t in same and not room else _short(account(t, 200, brief=True), 600) for t in past]
        if room:
            now, last = f"## Now: around me, in {self._arrived['place']}", self._PROMPTS['here'].format(others=names(others)) if others else self._PROMPTS['here_alone']
        elif own:
            now, last = '## Now', self._PROMPTS['alone_in_company'].format(others=names(others)) if others else self._PROMPTS['alone']
        else:
            now, last = f'## Now: a letter has come from {source}', self._PROMPTS['letter'].format(writer=source)
        # Before a turn of their own there is a check, which can take a minute.
        # What came meanwhile is given here. It is taken in when the person
        # speaks, or else afterwards.
        waiting = self._world.waiting(self.character_name, limit=0) if own else []
        self._shown_to = max((e['id'] for e in waiting), default=0)
        since = [f"A letter from {e['by']}: “{_short(e['text'], 3000)}”" if e['kind'] == 'letter' else _short(told(e, self.character_name), 3000)
                 for e in waiting]
        whence = [self._PROMPTS[which].format(moment=_moment(turn)) for which, turn in self._turns_it_came_from()
                  if room or turn['turn_seq'] not in [t['turn_seq'] for t in same]]     # those are given in full
        return '\n\n'.join(filter(None, [
            said and ('## What was said and done around me until now, oldest first\n' if room else '## Letters and talk of late, oldest first\n' if own else
                      f'## Letters and talk between {source} and me, oldest first\n') + ('\n' if room else '\n\n').join(said),
            lived and '## What I have lately done and thought\n' + '\n\n'.join(lived),
            *whence, f'{now}\n{user_text}', since and '## What has just come, and I have not answered yet\n' + '\n'.join(since), last,
            '## What I have done since'])) + '\n'

    # ---- afterwards ----
    def _ask(self, prompt: str, user: str, effort: Optional[str] = 'low', other: str = '') -> Optional[dict]:
        """One of the prompts, after what it is about. None if there was no
        usable answer, twice."""
        system = self._PROMPTS[prompt].replace('{name}', self.character_name).replace('{other}', other)
        for attempt in (1, 2):
            result = self._llm_generate([{'role': 'user', 'content': f'{user}\n\n{system}'}],
                                        max_tokens=8192, is_json=True, reasoning_effort=effort)
            answer = result.text if result.success else None
            answer = repair_json_string(answer) if isinstance(answer, str) else answer
            if isinstance(answer, dict):
                return answer
            logger.warning(f'[{self.character_name}] {prompt}: answer {attempt} of 2 not usable')
        return None

    def _turns_referred_to(self) -> List[int]:
        return [*super()._turns_referred_to(), *(r['turn_seq'] for r in read_jsonl(self._memory_dir() / 'came.jsonl'))]

    def _did_something(self, turn: dict) -> bool:
        return did_something(turn) or bool((turn.get('came') or {}).get('active'))     # it heard somebody

    def _after_own_turn(self, turn_seq: Optional[int]) -> None:
        """A turn of its own stays with it if it did something to somebody in
        it. What it only thought is in its notes on the concern."""
        turn = self._turn(turn_seq)
        if turn and self._did_something(turn):
            self._post_turn_executor.submit(self._post_turn_work_tracked, self.character_name, False, turn_seq)

    def _turn(self, turn_seq: Optional[int]) -> Optional[dict]:
        return next((t for t in reversed(self._load_reasoning_records()) if t.get('turn_seq') == turn_seq), None)

    def _post_turn_work(self, source, close, turn_seq=None, from_sensor=False, silent=False) -> None:
        """Keeps what has passed since the last turn that was kept. What fails,
        or is cut short by the end of the process, is done the next time, for
        the same turns; after _TRIES_TO_KEEP failures they are left."""
        new = [t for t in self._load_reasoning_records() if t.get('turn_seq', 0) > self._settled_to
               and (not t.get('autonomous') or self._did_something(t))]
        if not new:     # settled with an earlier one, or it broke off before it began
            return
        room = lambda t: t['came']['place'] if t['came'] and t['came']['kind'] == 'room' else None
        if all(map(room, new)) and len(new) < _UNSETTLED and self._world.lively(self.character_name, room(new[-1])):
            return      # the talk goes on
        them = lambda turns: [o for o in dict.fromkeys(o for t in turns for o in dealt_with(t)) if o in self._world.people and o != self.character_name]
        if fresh := [t for t in new if t['turn_seq'] > self._calendar_to]:
            since = max((_local(t['ts']) for t in self._load_reasoning_records() if t.get('turn_seq', 0) < fresh[0]['turn_seq']), default='')
            self._calendar_to = fresh[-1]['turn_seq']
            try:
                self._note_what_was_agreed(them(fresh), since)
            except Exception:
                logger.exception(f"[{self.character_name}] calendar after turn {new[-1]['turn_seq']}")
        again = self._unkept['to']
        for _key, together in groupby(new, key=lambda t: 'again' if t['turn_seq'] <= again else room(t) or t['turn_seq']):
            turns = list(together)
            last, what, others = turns[-1], '\n\n'.join(map(account, turns)), them(turns)
            n = last['turn_seq']
            if self._unkept['to'] != n:
                self._unkept = {'to': n, 'done': set(), 'tries': 0}
            done = self._unkept['done']
            for part, keep in (('views', lambda: others and self._settle_views(others, what, n)), ('memories', lambda: self._keep(last, what))):
                try:
                    if part not in done:
                        keep()
                        done.add(part)
                except Exception:
                    logger.exception(f"[{self.character_name}] {part} after turn {n}")
            if not (self._persist_to_disk() and len(done) == 2):
                self._unkept['tries'] += 1
                logger.error(f"[{self.character_name}] turn {n} was not kept, attempt {self._unkept['tries']} of {_TRIES_TO_KEEP}")
                if self._unkept['tries'] < _TRIES_TO_KEEP:
                    return
            self._settled_to = n
            atomic_write_text(self._memory_dir() / 'settled.json', str(self._settled_to))

    def _settle_views(self, others: list, what: str, turn_seq: int) -> None:
        answer = self._ask('view', _blocks(
            ('WHO YOU ARE', self.persona), *(b for o in others for b in (
                (f'WHAT YOU HAVE MADE OF {o} UNTIL NOW', self._companion_state.get(o) or 'Only what is said above.'),
                (f'WHAT HAS BEEN SETTLED BETWEEN YOU AND {o}', numbered(self._discourse_state.get(o, '')) or 'Nothing.'))),
            ('WHAT HAS JUST PASSED', what)), other=names(others))
        if answer is None:
            raise RuntimeError(f'no usable answer on {names(others)}')
        # It may give a person's full or first name instead of the one asked for.
        by_name = {self._world.addressee(n): a for n, a in answer.items() if isinstance(a, dict)}
        for other in others:
            if other in by_name:
                self._settle_view(other, by_name[other], turn_seq)
            else:
                logger.warning(f'[{self.character_name}] view of {other} after turn {turn_seq}: not in the answer, which has {list(answer)}')

    def _settle_view(self, other: str, answer: dict, turn_seq: int) -> None:
        before, stood = self._companion_state.get(other, ''), self._discourse_state.get(other, '')
        view = str(answer.get('view') or '').strip() or before      # without one, the view it had stands
        settled = settled_after(stood, answer.get('settled'))
        if (view, settled) == (before, stood):
            return
        for kind, state, text in (('companion_state', self._companion_state, view), ('discourse_state', self._discourse_state, settled)):
            state[other] = text
            self._save_state_note(kind, other, text)
            self._write_state_snapshot(kind, other, text)
        append_jsonl(self._memory_dir() / 'views.jsonl', {
            'turn_seq': turn_seq, 'of': other, 'before': before, 'view': view, 'settled_before': stood, 'settled': settled},
            character=self.character_name)

    def _keep(self, turn: dict, what: str) -> None:
        mind = self._on_mind()
        known = self._recall(what, k=8, threshold=0.4)
        expected = [(p.get('content'), (nid, 'agent', p, *ex)) for nid, p in mind if (ex := self.expect_line(p, 'agent'))]
        answer = self._ask('keep', _blocks(
            ('WHO YOU ARE', self.persona), ('WHAT YOU REMEMBER ALREADY', '\n'.join(f'- {m[0]}' for m in known)),
            ('WHAT IS ON YOUR MIND ALREADY', '\n'.join(f"- {p.get('content')}" for _n, p in mind)),
            ('THE DAY', f"{datetime.fromisoformat(turn['ts']).astimezone():%A %-d %B %Y}"),
            ('WHAT YOU EXPECTED', '\n'.join(f'{i}. About “{text}”: {e[3]}' for i, (text, e) in enumerate(expected, 1))),
            ('WHAT HAS JUST PASSED', what)))
        if answer is None:
            raise RuntimeError('no usable answer on what to keep')
        about = self.character_name if turn.get('autonomous') else turn['source']
        rows = lambda key: [r for r in answer.get(key) or [] if isinstance(r, dict)]
        self._last_turn_seq = turn['turn_seq']
        for m in (answer.get('memories') or [])[:6]:
            m = m if isinstance(m, dict) else {'text': m}
            # Filed under whom it is about: a correction replaces only what is filed under the same name.
            self._remember(self._cut_logged(str(m.get('text') or '').strip(), _MEMORY_TEXT_LIMIT, 'memory'),
                           entity=self._world.addressee(str(m.get('about') or '')) or about, source_turn_seq=turn['turn_seq'])
        for c in rows('on_my_mind')[:1]:
            nid = self._add_agent_concern(str(c.get('text') or ''), entity=about, provenance='inferred',
                                          instruction=c.get('instruction'), rhythm_hours=c.get('rhythm_hours'),
                                          source_turn_seq=turn['turn_seq'])
            if nid:
                self._write_autonomy_event({'event': 'came_to_mind', 'turn_seq': turn['turn_seq'], 'concern_id': nid, 'text': c['text']})
        self._log_concern_candidates([{**c, 'affectable': bool(c.get('instruction')), 'promote': bool(c.get('instruction'))}
                                      for c in rows('noticed')], turn['turn_seq'], about)
        by_number = {str(i): text for i, (text, _e) in enumerate(expected, 1)}
        self._log_expectation_checks([{**c, 'concern': by_number[str(c.get('n'))]} for c in rows('expected') if str(c.get('n')) in by_number],
                                     dict(expected), turn['turn_seq'])
