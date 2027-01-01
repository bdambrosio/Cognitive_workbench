"""A member of a working group, or its adviser: an agent that lives among others
(core/company.py) and does approved pieces of work with them.

Rules: docs/proposals/2026-12-30-working-group-and-core.md, sections 2 and 6.
What it adds:
  - the bulletin board (src/places/board.py): an index of it is before the
    agent in every turn;
  - a piece of work that was approved is a concern. It is not judged: whenever
    nothing has reached the agent, the next sitting on it begins, until it is
    reported or its hours are used up. Then only the report is left to do;
  - a sitting begins from the approved proposal, the notebook and the handoff.
    The handoff is on disk when the turn is over, however it ends;
  - between two sittings it takes in all that has reached it, letters and talk,
    in one turn. A letter is answered with `write`, if at all;
  - being called to a seminar breaks off a sitting after the step under way;
  - every script, page and search is kept as a numbered run, so that a checker
    can open it, and the notebook takes a figure only from such a run. A script
    can read the runs, the notebook and the handoff, and cannot change them;
  - scripts see the group's folder, scenarios/<world>/shared, and nothing else.
"""
import json
import logging
import shutil
import threading
import time
from concurrent.futures import ThreadPoolExecutor
from datetime import datetime, timedelta, timezone
from pathlib import Path
from typing import Any, List, Optional, Tuple

from core.tools import _REPO_ROOT
from core.company import _TALK_HOURS, TEXTS, Company, _when, did_something, read_texts
from places.board import IN_WORK, Board, number
from places.places import TURNS_PER_HOUR, Cannot, Places, names, told
from utils.file_utils import atomic_write_text
from utils.turn_record import steps
from workflowsv2.research import figures

logger = logging.getLogger('chat_loop')

_HERE = Path(__file__).resolve()
_PROMPTS = {**TEXTS, **read_texts(_HERE.with_name('working_group_prompts.md'))}
#: Requests of the whole group to the model at once: others use it too.
_AT_ONCE = threading.Semaphore(4)
#: One search for papers at a time.
_PAPERS = threading.Lock()
#: Paid searches of the whole group in a day (Bruce, 2026-12-30).
SEARCHES_A_DAY = 100
#: Somebody without a piece of work looks for one this often.
LOOK_AGAIN = timedelta(minutes=15)
#: Steps that are left for the handoff once the time is up. Then the sitting is
#: ended, and the handoff is written from what happened in it.
STEPS_AFTER_TIME = 3
SCRIPT_LIMITS = {'seconds': 600, 'memory_mb': 16384}
#: A script that is begun gets so many seconds, however little time is left.
LEAST_SECONDS = 60
MOST_PROMPTS, ANSWER_TOKENS = 100, 4096
#: Of what a run gave back, what is shown: the start and the end.
_HEAD, _TAIL = 6000, 2000
_NOTEBOOK_SHOWN = 40_000
#: Tools whose results are kept as numbered runs.
_KEPT = ('exec-script', 'ask-model', 'fetch-text', 'semantic-scholar', 'search-web')
_RECORDS = ('result', 'negative', 'method', 'problem')
#: What can be done in the turn that is only for the report.
_FOR_THE_REPORT = frozenset(('board', 'record', 'recall', 'exec-script'))


class _TakenTogether(Places):
    def take(self, name: str, limit: int = TURNS_PER_HOUR) -> Optional[dict]:
        """All that has reached somebody, letters too, as one thing that has
        happened around them. In the trial of 2026-12-31 the adviser took each
        letter by itself, and fell 15 minutes behind the seminar."""
        before = self._seen(name)['turns']
        got = super().take(name, limit)
        if not got:
            return None
        parts = [got]
        while self.waiting(name, limit=0) and (more := super().take(name, limit)):
            parts.append(more)
        events = [e for p in parts for e in p.get('events', [p])]
        sits = all(self._starts_a_sitting(e, name) for e in events)
        with self._lock():      # each `take` has counted as a turn of this hour
            seen = self._seen(name)
            earlier = [t for t in before if t in seen['turns']]         # those of this hour
            self._write(f'seen/{name}.json', {**seen, 'turns': earlier if sits else [*earlier, seen['turns'][-1]]})
        if sits:
            return None
        tell = lambda e: f"A letter from {e['by']}:\n{e['text']}\n" if e['kind'] == 'letter' else told(e, name)
        return {'kind': 'room', 'by': next((e['by'] for e in reversed(events) if e['by']), ''), 'place': self.at(name),
                'events': events, 'time': events[-1]['time'], 'text': '\n'.join(map(tell, events)).strip()}


    def _starts_a_sitting(self, e: dict, name: str) -> bool:
        """An approval of somebody's own piece needs no turn: the sitting that
        it leads to begins with it. In the trials of 2026-12-31 the members did
        the work in the turn that brought it, uncounted and in another folder."""
        if not e.get('entry'):
            return False
        board = Board(self)
        entry = board.entry(e['entry'])
        return entry.get('verdict') in ('approve', 'more time') and board.piece(entry['about'])['worker'] == name


class WorkingGroup(Company):

    _PROMPTS = _PROMPTS
    _IN_A_PLACE = ('say', 'go', 'look')
    _OWN_TOOLS = ('respond', 'board', 'call', *_IN_A_PLACE, 'write', 'record', 'ask-model', 'recall', 'note', 'memory',
                  'mint', 'retire', 'revise', 'yield')

    def __init__(self, character_name: str, character_config: dict, shutdown_event=None):
        super().__init__(character_name, character_config, shutdown_event)
        self._world = _TakenTogether()
        self._board = Board(self._world)
        self._decides = character_name in self._board.deciders
        self._shared = self._world.dir.parent / 'shared'
        self._sitting: Optional[dict] = None    # the piece that this turn is spent on
        self._reporting = False
        self._steps_over = 0
        self._handed_off = False
        self._log: list = []                    # of the turn under way
        self._script_limits = SCRIPT_LIMITS
        #: Kept by the name alone, so it would come from one world into another.
        self._scratch = str(Path(_REPO_ROOT) / 'scratch' / character_name)
        self._exec_scope = {'read': [str(self._desk())], 'write': [], 'mask': []}     # set for each script
        ask = self.backend.chat

        def one_of_few(*a, **k):
            with _AT_ONCE:
                return ask(*a, **k)
        self.backend.chat = one_of_few

    # ---- what it has before it ----
    def _build_react_tool_catalog(self) -> str:
        text = super()._build_react_tool_catalog()
        return self._filled(text, most=MOST_PROMPTS, folder=self._desk(), shared=self._shared, searches=SEARCHES_A_DAY)

    def _filled(self, text: str, **more) -> str:
        for k, v in {'deciders': names([self._board.adviser, self._board.director]), 'adviser': self._board.adviser,
                     'director': self._board.director, 'name': self.character_name, **more}.items():
            text = text.replace('{' + k + '}', str(v))
        return text

    def _build_react_system_prompt(self, *a, **k) -> str:
        return self._filled(super()._build_react_system_prompt(*a, **k))

    def _also_before_it(self) -> List[str]:
        who = '\n'.join(f'- {n}: {what}' for n, what in self._world.people.items())
        return [f"## What we work towards\n{self._board.entry(1)['text']}", f'## Who we are\n{who}',
                _PROMPTS['decide'] if self._decides else '', _PROMPTS['work'] if self._sitting else self._not_now(),
                f'## The bulletin board, at a glance\nWith `board` and `op`: "read" I see entries in full.\n\n{self._board.index()}']

    def _not_now(self) -> str:
        piece = self._board.piece_of(self.character_name)
        return _PROMPTS['not_now'].replace('{n}', str(piece['proposal']['id'])) if piece and piece['state'] in IN_WORK else ''

    def _build_react_user_prefix(self, source: str, user_text: str) -> str:
        come = [self._board.entry(e['entry']) for e in (self._arrived or {}).get('events', []) if e.get('entry')]
        new = {e['id']: e['by'] for e in come if e['kind'] == 'proposal'} if self._decides else {}
        for by in dict.fromkeys(new.values()):
            before = [p for p in self._board.pieces() if p['worker'] == by and p['proposal']['id'] not in new]
            user_text += f'\n\nWhat {by} proposed before, and what came of it:\n' + (
                '\n\n'.join('\n'.join([self._board.show(p['proposal']), *(self._board.show(e) for e in (p['last'], p['check']) if e)])
                            for p in before[-5:]) or 'Nothing yet: this is the first.')
        return super()._build_react_user_prefix(source, user_text)

    def _talk(self) -> list:
        """Letters too: they are taken in together with what was said."""
        since = (datetime.now() - timedelta(hours=_TALK_HOURS)).isoformat()
        return [w for w in self._words() if w['timestamp'] > since]

    def _respond_reaches(self, name: str) -> bool:
        return False        # what it answers is said aloud where it is

    # ---- which piece is next ----
    def _concern_with(self, **what) -> Optional[Tuple[str, dict]]:
        return next(((nid, p) for nid, note, _a in self._iter_active_agent_concerns()
                     if all((p := note.get('properties') or {}).get(k) == v for k, v in what.items())), None)

    def _piece_in(self, nid: Optional[str]) -> Optional[int]:
        note = self.resource_manager.get_resource(nid) if nid else None
        return ((note or {}).get('properties') or {}).get('piece')

    def _is_work(self, nid: Optional[str]) -> bool:
        note = self.resource_manager.get_resource(nid) if nid else None
        props = (note or {}).get('properties') or {}
        return bool(props.get('piece') or props.get('looking'))

    def _check_and_fire_agent_concerns(self) -> List[Tuple[str, str, str]]:
        """Work comes before anything else that is on its mind."""
        work = None if self._decides else self._next_work()
        return [work] if work else [c for c in super()._check_and_fire_agent_concerns() if not self._is_work(c[0])]

    def _triage_fire_candidate(self, nid, text, instruction) -> str:
        """The approval has settled that a piece is to be done now."""
        return 'fire' if self._is_work(nid) else super()._triage_fire_candidate(nid, text, instruction)

    def _next_work(self) -> Optional[Tuple[str, str, str]]:
        me, now = self.character_name, datetime.now(timezone.utc)
        piece = self._board.piece_of(me)
        mine = piece['proposal']['id'] if piece and piece['state'] in IN_WORK else None
        for nid, note, _a in list(self._iter_active_agent_concerns()):
            if (n := (note.get('properties') or {}).get('piece')) and n != mine:
                self._satisfy_agent_concern(nid, via='reported')
        if self._world.lively(me, self._world.at(me)):
            return None         # it is in a talk
        if mine:
            found = self._concern_with(piece=mine) or self._add_work(
                f"My piece of work, entry {mine}: {piece['proposal']['question']}", 'Go on with it until it is reported.', piece=mine)
            until = found[1].get('waits_until')
            return None if until and until > now.isoformat() else (found[0], str(found[1]['content']), str(found[1]['instruction']))
        if piece and piece['state'] == 'waiting for a decision':
            self._ask_again(piece['proposal'])
            return None
        found = self._concern_with(looking=True) or self._add_work('Finding my next piece of work', 'Look for it, and propose it.', looking=True)
        last = found[1].get('last_fired_at')
        if last and now - datetime.fromisoformat(last) < LOOK_AGAIN:
            return None
        return found[0], str(found[1]['content']), str(found[1]['instruction'])

    def _ask_again(self, proposal: dict) -> None:
        """The adviser has had it for LOOK_AGAIN and has not decided: the turn
        that it came with may have broken off. It is brought once more."""
        n, adviser = proposal['id'], self._board.adviser
        brought = [e for e in self._world.log() if e.get('entry') == n and adviser in e.get('to', [])]
        if any(e.get('entry') == n for e in self._world.waiting(adviser, limit=0)) or brought and \
                datetime.now(timezone.utc) - datetime.fromisoformat(brought[-1]['time']) < LOOK_AGAIN:
            return
        text = f'This still waits for a decision.\n\n{self._board.show(proposal)}'
        with self._world._lock():
            self._world._add({'by': self.character_name, 'kind': 'letter', 'to': [adviser], 'entry': n, 'text': text})

    def _add_work(self, text: str, instruction: str, **what) -> Tuple[str, dict]:
        nid = self._add_agent_concern(text, entity=self.character_name, instruction=instruction, rhythm_hours=1,
                                      skip_recurrence=True)
        if not nid:
            raise RuntimeError(f'{self.character_name}: no concern could be made for {text!r}')
        props = self.resource_manager.get_resource(nid)['properties']
        props.update(what)      # not when it is made: the store keeps only names that it knows
        return nid, props

    # ---- a sitting ----
    def _fire_text(self, nid, text, instruction, wip, finished) -> str:
        if not self._is_work(nid):
            return super()._fire_text(nid, text, instruction, wip, finished)
        n = self._piece_in(nid)
        if not n:
            piece = self._board.piece_of(self.character_name)
            return (_PROMPTS['sent_back'].format(n=piece['proposal']['id'], why=piece['last']['text'])
                    if piece and piece['state'] == 'sent back' else _PROMPTS['looking'])
        p, folder = self._board.piece(n), self._folder_of(n)
        read = lambda name: (folder / name).read_text().strip() if (folder / name).exists() else ''
        notebook, handoff = read('notebook.md'), read('handoff.md')
        if len(notebook) > _NOTEBOOK_SHOWN:
            notebook = f'(Earlier entries are not shown. They are in {folder}/notebook.md.)\n…' + notebook[-_NOTEBOOK_SHOWN:]
        runs = [json.loads(ln) for ln in read('runs/index.jsonl').split('\n') if ln]
        # The texts of others may hold braces, so what is filled in is not filled again.
        fill = {'n': n, 'adviser': self._board.adviser, 'used': f"{p['used']:.2f}", 'allowed': f"{p['allowed']:g}",
                'left': max(0, round((p['allowed'] - p['used']) * 60)), 'piece': self._piece_text(p),
                'notebook': notebook or 'Empty: nothing has been recorded yet.',
                'runs': '\n'.join(f"- run {r['run']}, {r['tool']}: {r['what']}" for r in runs[-40:]) or 'None yet.',
                'handoff': handoff or 'None: this is the first sitting.'}
        return _PROMPTS['time_is_up' if p['state'] == 'time is up' else 'sitting'].format(**fill)

    def _piece_text(self, p: dict) -> str:
        """What was approved, by whom, and what the board says about it by now."""
        n, entries = p['proposal']['id'], self._board.entries()
        goal = [e for e in entries if e['id'] == p['proposal'].get('serves')]
        others = [e for e in entries if e['id'] not in (n, *(g['id'] for g in goal)) and e.get('serves') == p['proposal'].get('serves')]
        about = [e for e in entries if e.get('about') in (n, *(g['id'] for g in goal)) and e != p['approval']]
        part = lambda title, them: them and f'## {title}\n' + '\n\n'.join(map(self._board.show, them))
        return '\n\n'.join(filter(None, [
            part('What I promised', [p['proposal']]), p['approval'] is not p['proposal'] and part('The approval', [p['approval']]),
            part('The goal entry that it serves', goal), part('Said about these on the board', about),
            others and '## Also under that goal entry\n' + '\n'.join(f"- {self._board.head(e)}: {(e.get('question') or e['text'])[:300]}" for e in others)]))

    def _process_user_turn(self, source, text, close, **kw) -> None:
        nid = kw.get('autonomous_concern_id')
        n = self._piece_in(nid)
        self._log = []
        if not n:
            before = self._world._seen(self.character_name)['id']
            super()._process_user_turn(source, text, close, **kw)
            # What a wait was for may have come. An approval comes without a turn,
            # and that all are silent is a turn without anything having come.
            if self._world._seen(self.character_name)['id'] != before:
                for _nid, note, _a in self._iter_active_agent_concerns():
                    (note.get('properties') or {}).pop('waits_until', None)
            return
        self._sitting, self._steps_over, self._handed_off = self._board.piece(n), 0, False
        self._reporting = self._sitting['state'] == 'time is up'
        self._turn_allowed_tools = _FOR_THE_REPORT if self._reporting else None
        began, clock = datetime.now(), time.monotonic()
        try:
            super()._process_user_turn(source, text, close, **kw)
        finally:
            try:
                self._board.add_time(n, self.character_name, began, time.monotonic() - clock)
                in_hand = self._board.piece(n)['state'] in IN_WORK
                if in_hand and self._reporting:
                    self._wait(nid, LOOK_AGAIN.total_seconds() / 60)        # there was no report; not again at once
                elif in_hand and not self._handed_off:
                    self._hand_off_from(self._log)
            finally:
                self._sitting, self._reporting, self._turn_allowed_tools = None, False, None

    def _run_react_loop(self, *a, **k):
        got = super()._run_react_loop(*a, **k)
        self._log = got[1] or self._log         # when it broke off: what the last tool was given
        return got

    def _seconds_left(self) -> float:
        """Of the piece in hand, counting the sitting under way."""
        began = datetime.fromisoformat(self._current_turn['started_at'])
        used = self._sitting['used'] * 3600 + (datetime.now(timezone.utc) - began).total_seconds()
        return self._sitting['allowed'] * 3600 - used

    def _time_is_up(self) -> bool:
        return self._seconds_left() <= 0

    def _note_before_step(self) -> str:
        if not self._sitting or self._reporting or not self._time_is_up():
            return ''
        self._steps_over += 1
        return _PROMPTS['note_time'] if self._steps_over == 1 else ''

    def _person_is_waiting(self) -> bool:
        """A sitting ends for a call to a seminar and for the director, and when
        its time was up STEPS_AFTER_TIME steps ago."""
        if not (self._current_turn or {}).get('cuttable'):
            return False
        return self._steps_over >= STEPS_AFTER_TIME or self._is_called()

    def _is_called(self) -> bool:
        return any(e.get('call') or e['by'] == self._board.director for e in self._world.waiting(self.character_name, limit=0))

    # ---- the handoff ----
    def _hand_off(self, text: str) -> None:
        file = self._folder_of(self._sitting['proposal']['id']) / 'handoff.md'
        atomic_write_text(file, f'({_when(datetime.now(timezone.utc).isoformat())})\n{text.strip()}\n')
        self._handed_off = True

    def _hand_off_from(self, log: list) -> None:
        """For a sitting that ended before it could say what comes next."""
        done = '\n'.join(f'{label}: {str(content)[:3000]}' for label, content in log)
        if self._sitting and not self._reporting and done:
            answer = self._ask('handoff', f'{self._piece_text(self._sitting)}\n\n===== THE SITTING =====\n{done}') or {}
            file = self._folder_of(self._sitting['proposal']['id']) / 'handoff.md'
            self._hand_off(str(answer.get('handoff') or '') or 'The last sitting was broken off. The runs and the notebook show how far it came.'
                           + (f'\n\nThe handoff before it:\n{file.read_text()}' if file.exists() else ''))

    def _preempted_exit(self, i, log, iters):
        self._hand_off_from(log)
        return super()._preempted_exit(i, log, iters)

    def _note_cut_fire(self, concern_id, tools) -> None:
        if not self._is_work(concern_id):
            super()._note_cut_fire(concern_id, tools)

    def _maybe_spawn_successor_concern(self, parent_id, parent_instruction, log) -> Optional[str]:
        if not self._is_work(parent_id):
            return super()._maybe_spawn_successor_concern(parent_id, parent_instruction, log)
        self._hand_off_from(log)
        return None

    def _spawn_successor_from_yield(self, parent_id, next_slice) -> Optional[str]:
        if not self._is_work(parent_id):
            return super()._spawn_successor_from_yield(parent_id, next_slice)
        if self._sitting and not self._reporting:
            self._hand_off(next_slice)
            self._wait(parent_id, self._react_yielded.get('wait_minutes'))
        return None

    def _wait(self, nid: str, minutes: Any) -> None:
        """No sitting for so long, unless something reaches it before."""
        try:
            wait = timedelta(minutes=min(float(minutes), 24 * 60))
        except (TypeError, ValueError):
            return
        self.resource_manager.get_resource(nid)['properties']['waits_until'] = (datetime.now(timezone.utc) + wait).isoformat()

    def _record_surfaced(self, concern_id, entity, reply) -> None:
        if self._sitting and not self._reporting and not self._react_yield_next:
            self._hand_off_from([*self._log, ('WHAT I CONCLUDED', reply)])

    def _update_concern_wip(self, concern_id, *a) -> None:
        if not self._is_work(concern_id):       # the notebook and the handoff are kept instead
            super()._update_concern_wip(concern_id, *a)

    def _run_retire(self, concern_id, reason) -> str:
        if self._is_work(str(concern_id or '').strip()):
            return 'ERROR: that is my work. A piece ends with its report on the board.'
        return super()._run_retire(concern_id, reason)

    def _did_something(self, turn: dict) -> bool:
        return did_something(turn) or any(
            a.get('tool') in ('board', 'call') and a.get('op') != 'read' and ': OK' in back for a, back in steps(turn))

    # ---- what it can do ----
    def _canonical_tool_name(self, tool: Any) -> Optional[str]:
        return tool if tool in ('board', 'call', 'record', 'ask-model') else super()._canonical_tool_name(tool)

    def _dispatch_discovered_tool(self, name, action, log) -> str:
        self._log = log
        try:
            if name == 'board':
                return self._run_board({k: self._resolve_react_value(v, log) if isinstance(v, str) else v
                                        for k, v in action.items() if k not in ('thought', 'tool')})
            if name == 'call':
                return self._run_call(action)
            if name == 'record':
                return self._run_record({**action, 'text': self._resolve_react_value(action.get('text', ''), log)})
            if name in _KEPT:
                return self._kept_run(name, action, log)
        except Cannot as e:
            return f'ERROR: {e}'
        except Exception as e:      # a slip in the fields of an action does not end the turn
            logger.exception(f'[{self.character_name}] {name}')
            return f'ERROR: {type(e).__name__}: {e}'
        return super()._dispatch_discovered_tool(name, action, log)

    def _run_board(self, a: dict) -> str:
        op = a.pop('op', None)
        if op == 'read':
            wanted = a.get('entries')
            wanted = [number(n, 'entries') for n in (wanted if isinstance(wanted, list) else [wanted])]
            there = {e['id']: e for e in self._board.entries()}
            found = [self._board.show(there[n]) for n in wanted if n in there]
            missing = [str(n) for n in wanted if n not in there]
            return ('OK:' if found else 'EMPTY:') + (f" There is no entry {' or '.join(missing)}. The last is {max(there)}." if missing else '') + '\n' + '\n\n'.join(found)
        if op != 'post':
            return 'ERROR: `op` is "read" or "post".'
        if a.get('kind') == 'report' and not self._sitting and (p := self._board.piece_of(self.character_name)) and not p['used']:
            raise Cannot('I have not had a sitting on this piece yet. The first begins by itself, once this turn has ended. The work is done there.')
        if a.get('kind') == 'report' and (p := self._board.piece_of(self.character_name)) and not self._result_files(p['proposal']['id']):
            raise Cannot(f"not posted. There is no result in the folder of this piece, {self._folder_of(p['proposal']['id'])}, where others can open it. "
                         'The notebook, the runs and my own notes do not count. I save the result there as a file, and report then'
                         + ('.' if self._sitting else '; I can do that in my next sitting on it, which begins by itself.'))
        entry = self._board.post(self.character_name, a.pop('kind', None), a.pop('text', ''), a.pop('to', None), **a)
        return f"OK: it is entry {entry['id']}." + (
            '' if entry['kind'] != 'proposal' or self._decides else
            ' If it is approved, my first sitting on it begins by itself. This sitting has done its work, and I end it now.')

    def _run_call(self, a: dict) -> str:
        to = a.get('to') or []
        to = [self._world.addressee(str(n)) for n in ([to] if isinstance(to, str) else to)]
        about, place = str(a.get('about') or '').strip(), str(a.get('place') or '')
        if not about or not to or not all(n and n != self.character_name for n in to):
            return 'ERROR: it needs `to`, the names of those I call, and `about`.'
        if place not in self._world.known(self.character_name):
            return f"ERROR: `place` is one of: {'; '.join(self._world.known(self.character_name))}."
        text = f'Please come to {place} now, for a seminar. It is about this: {about}'
        with self._world._lock():
            self._world._add({'by': self.character_name, 'kind': 'letter', 'call': True, 'to': to, 'text': text})
        self._keep_own(to, text, 'letter')
        return f'OK: {names(to)} will get this at once.'

    # ---- runs and the notebook ----
    def _folder_of(self, piece: int) -> Path:
        folder = self._shared / 'pieces' / str(piece)
        (folder / 'runs').mkdir(parents=True, exist_ok=True)
        return folder

    def _result_files(self, piece: int) -> list:
        folder = self._folder_of(piece)
        return [f for f in folder.rglob('*') if f.is_file() and f.stat().st_size and folder / 'runs' not in f.parents
                and f.name not in ('notebook.md', 'handoff.md')]

    def _desk(self) -> Path:
        """Where it writes: the folder of the piece in hand, or its own."""
        if self._sitting:
            return self._folder_of(self._sitting['proposal']['id'])
        folder = self._shared / 'members' / self.character_name
        (folder / 'runs').mkdir(parents=True, exist_ok=True)
        (self._shared / 'pieces').mkdir(exist_ok=True)
        if not (folder / 'pieces').exists():    # so that pieces/12 is found from here too; to be read only
            (folder / 'pieces').symlink_to('../../pieces')
        return folder

    def _searches(self, one_more: bool = False) -> int:
        with self._world._lock():
            made, today = self._world._read('searches.json'), f'{datetime.now():%Y-%m-%d}'
            if one_more:
                if made.get(today, 0) >= SEARCHES_A_DAY:
                    raise Cannot(f'the {SEARCHES_A_DAY} web searches that the group has in a day are used up.')
                made[today] = made.get(today, 0) + 1
                self._world._write('searches.json', made)
            return made.get(today, 0)

    def _protected(self, desk: Path) -> dict:
        """What a checker opens, and what is in it."""
        return {f: f.read_bytes() for f in (desk / 'notebook.md', desk / 'handoff.md', *(desk / 'runs').glob('*')) if f.is_file()}

    def _put_back(self, desk: Path, kept: dict) -> List[str]:
        """Makes the records what they were, whatever a script has put in their
        place, and says which it had changed. Nothing is written through a link."""
        def same(f: Path) -> bool:
            try:
                return not f.is_symlink() and f.is_file() and f.read_bytes() == kept.get(f)
            except OSError:
                return False

        def remove(f: Path) -> None:
            if f.is_dir() and not f.is_symlink():
                shutil.rmtree(f)
            elif f.is_symlink() or f.exists():
                f.unlink()
        runs = desk / 'runs'
        desk.chmod(0o755)
        if runs.is_symlink() or not runs.is_dir():
            remove(runs)
            runs.mkdir()
        runs.chmod(0o755)
        records = {desk / 'notebook.md', desk / 'handoff.md', *runs.iterdir(), *kept}
        changed = sorted(f for f in records if not same(f) and (f in kept or f.is_symlink() or f.exists()))
        for f in changed:
            remove(f)
            if f in kept:
                f.write_bytes(kept[f])
        return [str(f.relative_to(desk)) for f in changed]

    def _kept_run(self, name: str, action: dict, log) -> str:
        if self._sitting and not self._reporting and self._time_is_up():
            raise Cannot('the time for this piece is used up. I begin nothing new, and end this sitting with `yield`.')
        if self._reporting:
            self._steps_over += 1
            if self._steps_over > STEPS_AFTER_TIME:
                raise Cannot('the time for this piece is used up. I report what there is.')
        left = SEARCHES_A_DAY - self._searches(one_more=True) if name == 'search-web' else None
        desk = self._desk()
        index = desk / 'runs' / 'index.jsonl'
        n = len(index.read_text().splitlines()) + 1 if index.exists() else 1
        what = next((str(action[k]) for k in ('query', 'url', 'paper_id', 'file') if action.get(k)), str(action.get('thought') or ''))
        with open(index, 'a') as f:
            f.write(json.dumps({'run': n, 'tool': name, 'what': ' '.join(what.split())[:200]}, ensure_ascii=False) + '\n')
        if name == 'exec-script':
            script = self._resolve_react_value(action.get('script', ''), log)
            (desk / 'runs' / f'{n:03d}.sh').write_text(script)
            self._exec_scope = {'read': [str(desk), str(self._shared)], 'write': [str(desk)], 'mask': [self._scratch]}
            left_s = LEAST_SECONDS if self._reporting else self._seconds_left() if self._sitting else SCRIPT_LIMITS['seconds']
            self._script_limits = {**SCRIPT_LIMITS, 'seconds': int(min(SCRIPT_LIMITS['seconds'], max(LEAST_SECONDS, left_s)))}
        kept = self._protected(desk)
        try:
            if name == 'ask-model':
                result = self._ask_model(action)
            elif name == 'semantic-scholar':
                with _PAPERS:       # the service refuses several at once
                    result = super()._dispatch_discovered_tool(name, action, log)
                    time.sleep(1)
            else:
                result = super()._dispatch_discovered_tool(name, action, log)
        except Cannot as e:
            result = f'ERROR: {e}'
        except Exception as e:      # a run that failed is a run too
            logger.exception(f'[{self.character_name}] run {n}, {name}')
            result = f'ERROR: {type(e).__name__}: {e}'
        if changed := self._put_back(desk, kept):
            result += ('\n(A script cannot put anything into `runs/`, or change the notebook or the handoff. This is put back as it was, '
                       f"and what was new there is gone: {', '.join(changed[:10])}. What I want to keep I save beside `runs/`.)")
        file = desk / 'runs' / f'{n:03d}.txt'
        file.write_text(result)
        if name == 'exec-script' and len(result) > _HEAD + _TAIL:
            result = f'{result[:_HEAD]}\n[… {len(result) - _HEAD - _TAIL} characters are left out here; all of it is in {file} …]\n{result[-_TAIL:]}'
        status, colon, rest = result.partition(':')
        return f'{status}{colon} [run {n}]{rest}' + (f'\n(The group has {left} web searches left today.)' if left is not None else '')

    def _ask_model(self, a: dict) -> str:
        desk = self._desk().resolve()
        asked, answers = ((desk / str(a.get(k) or '')).resolve() for k in ('file', 'answers'))
        if desk not in asked.parents or desk not in answers.parents or not asked.is_file() or answers.exists() \
                or not answers.parent.is_dir() or desk / 'runs' in answers.parents or answers.name in ('notebook.md', 'handoff.md'):
            raise Cannot(f'`file` is a file, and `answers` the name for a new one, in my folder: {desk}. A folder in it that I name has to be there already.')
        try:
            prompts = [str(json.loads(ln)['prompt']) for ln in asked.read_text().split('\n') if ln.strip()]
        except (ValueError, KeyError, TypeError) as e:
            raise Cannot(f'each line of `file` is to be {{"prompt": ...}}: {type(e).__name__}: {e}')
        if not 0 < len(prompts) <= MOST_PROMPTS:
            raise Cannot(f'`file` has {len(prompts)} prompts. It can have 1 to {MOST_PROMPTS}.')

        def ask(prompt: str) -> str:
            if self._is_called() or self._sitting and not self._reporting and self._time_is_up():
                return '[not asked]'
            try:
                return self.backend.chat([{'role': 'user', 'content': prompt}], max_tokens=ANSWER_TOKENS, reasoning_effort='none') or ''
            except Exception as e:
                logger.warning(f'[{self.character_name}] ask-model: {e}')
                return f'[failed: {type(e).__name__}]'
        with ThreadPoolExecutor(2) as pool:
            got = list(pool.map(ask, prompts))
        answers.write_text(''.join(json.dumps({'answer': g}, ensure_ascii=False) + '\n' for g in got))
        left_out = got.count('[not asked]')
        return f'OK: {len(got)} answers are in {answers.name}, {sum(g.startswith("[failed: ") or not g for g in got)} of them empty or failed.' + (
            f' {left_out} were not asked, because I was called or the time was up; their answer is “[not asked]”.' if left_out else '') + '\n' + '\n'.join(
            f'{i}. {" ".join(g.split())[:400]}' for i, g in enumerate(got[:10], 1)) + ('\n…' if len(got) > 10 else '')

    def _run_record(self, a: dict) -> str:
        if not self._sitting:
            raise Cannot('a notebook belongs to a piece of work, and I am not at one now.')
        kind, text, desk = a.get('kind'), str(a.get('text') or '').strip(), self._desk()
        if kind not in _RECORDS or not text:
            raise Cannot(f'it needs `text`, and `kind`: {", ".join(_RECORDS)}.')
        index = desk / 'runs' / 'index.jsonl'
        known = {r['run']: r['tool'] for r in map(json.loads, index.read_text().splitlines())} if index.exists() else {}
        runs = a.get('runs') if isinstance(a.get('runs'), list) else []
        if strange := [r for r in runs if r not in known]:
            raise Cannot(f'not recorded: there is no run {strange}. `runs` is a list of run numbers.')
        if weak := [r for r in runs if known[r] == 'search-web']:
            raise Cannot(f'not recorded: run {weak} is a web search, which is a model\'s summary. Read the source, and name that run.')
        if kind in ('result', 'negative') and not runs:
            raise Cannot(f'not recorded: a {kind} names in `runs` the runs that it rests on.')
        unchecked = a.get('unchecked') if isinstance(a.get('unchecked'), dict) else {}
        if empty := [r for r in runs if not (desk / 'runs' / f'{r:03d}.txt').exists()]:
            raise Cannot(f'not recorded: run {empty} was broken off and has no output.')
        shown = [(desk / 'runs' / f'{r:03d}.txt').read_text() for r in runs]
        if lost := [m for m in figures.missing(text, shown) if m not in unchecked]:
            raise Cannot(f'not recorded: these figures are not in the output of the runs named: {", ".join(lost)}. Correct them, name the '
                         'run that shows them, or print them with a script. Only if that cannot be done, list them in `unchecked`, with the reason.')
        file = desk / 'notebook.md'
        n = file.read_text().count('\n## Entry ') + 1 if file.exists() else 1
        with open(file, 'a') as f:
            f.write(f'\n## Entry {n}: {kind}\n{text}\nRuns: {", ".join(f"{r} ({known[r]})" for r in runs) or "none"}. {datetime.now():%a %-d %b %H:%M}.\n'
                    + ''.join(f'Not checked: {k} ({v})\n' for k, v in unchecked.items()))
        return f'OK: entry {n} of the notebook.'
