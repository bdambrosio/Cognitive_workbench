"""A character who is a person: `chat.person: true` in the scenario file.

The whole of the chat loop (memory, view of others, concerns, orientation)
works for the character's own life instead of for a user. What differs from
ChatLoop:
  - what reaches it comes from the shared world (src/places/places.py), one
    thing at a time, and is an ordinary turn from whoever it came from;
  - its answer goes back the way that came: a letter answers a letter;
  - every text it reads is worded for a person (person_prompts.md);
  - after a turn it settles what it makes of whoever took part, and what stays
    with it, from its own record of that turn;
  - there is no user: no list of a user's concerns, no claim checking, no
    screens.
Rules: docs/places.md.
"""
import json
import logging
import re
from datetime import datetime, timedelta, timezone
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

import numpy as np

from chat.chat_loop import ChatLoop, SENSOR_SOURCE_PREFIX
from chat.concerns import _MINT_RHYTHM_MAX_HOURS, _MINT_RHYTHM_MIN_HOURS
from chat.memories import needed_memories_messages
from chat.react import REACT_MAX_ITERS, _REACT_TOOLS
from chat.reflection import _MEMORY_TEXT_LIMIT
from places.places import Places
from utils.file_utils import append_jsonl
from utils.json_utils import repair_json_string
from utils.turn_record import steps

logger = logging.getLogger('chat_loop')

_PROMPTS = dict(re.findall(r'<!-- prompt: ([\w:-]+) -->\n(.*?)\n<!-- end -->',
                           (Path(__file__).parent / 'person_prompts.md').read_text(), re.S))
_WORLD = SENSOR_SOURCE_PREFIX + 'surroundings'
#: What a person can do by itself, in the order it is told of it. The tools of
#: src/tools that it also has are named in the scenario file, `chat.tools`.
_OWN_TOOLS = ('respond', 'write', 'recall', 'note', 'collection', 'memory', 'mint', 'retire', 'revise', 'yield')
#: Turns of its own that a person has before it: in full, and in one line.
_LATELY_FULL, _LATELY = 2, 12
#: How near in meaning a letter must be for thinking back to bring it up.
_LETTER_NEAR = 0.6
#: Letters and talk kept word for word in memory, with everyone together.
_WORDS_KEPT = 200
_ORIENTATION = (('happening', 'What is going on'), ('body', 'My body'), ('pull', 'What I feel drawn to'),
                ('asked', 'What is asked of me'), ('settled', 'What is so'))
_BODY = re.compile(r'^- My body: (.+)$', re.M)


def _when(ts: str) -> str:
    return f'{datetime.fromisoformat(ts).astimezone():%A %-d %B, %H:%M}'


def _short(text: str, most: int) -> str:
    text = ' '.join(str(text).split())
    return text if len(text) <= most else text[:most].rstrip() + ' …'


def _blocks(*pairs) -> str:
    return '\n\n'.join(f'===== {h} =====\n{t.strip()}' for h, t in pairs if t and t.strip())


def wrote_to(turn: dict) -> List[str]:
    """Everyone a letter went to on a turn, its answer included."""
    out = [str(back.partition('OK: sent to ')[2]).strip(' .') for a, back in steps(turn)
           if a.get('tool') == 'write' and 'OK: sent to ' in back]
    if turn.get('raw_response') not in ('', '(no reply)', None) and not turn.get('autonomous'):
        out.append(turn['source'])
    return list(dict.fromkeys(out))


def account(turn: dict, words: int = 6000, brief: bool = False) -> str:
    """A turn as the person who lived it could tell it, from its own record.
    `brief`: only what came and what was sent."""
    own = bool(turn.get('autonomous'))
    out = [f"[{_when(turn['ts'])}] " + (_short(turn['user_input'], words) if own else
           f"A letter came from {turn['source']}: “{_short(turn['user_input'], words)}”")]
    for a, back in steps(turn):
        tool, thought = a.get('tool'), str(a.get('thought') or '').strip()
        if thought and not brief:
            out.append(f'I thought: {thought}')
        came = back.partition(':')[2].strip()     # after "$stepN:"
        if tool in ('respond', None):
            continue
        if tool == 'write' and came.startswith('OK'):
            out.append(f"I wrote to {a.get('to')}: “{_short(a.get('text', ''), words)}”")
            continue
        if brief:
            continue
        if tool == 'yield':
            out.append(f"I left it there, to go on with this: {_short(a.get('next', ''), words)}")
            continue
        did = {k: v for k, v in a.items() if k not in ('thought', 'tool')}
        out.append(f'I did this: {tool} {_short(json.dumps(did, ensure_ascii=False), 400)}. What came of it: {_short(came, words // 4)}')
    said = turn.get('raw_response')
    if said in ('', '(no reply)', None):
        said = ''
    if own:
        out += [f'I concluded: {_short(said, words)}'] if said else []
    else:
        out.append(f'I answered: “{_short(said, words)}”' if said else 'I did not answer.')
    return '\n'.join(out)


class _NoScreen:
    """Stands where the canvas is: a person has nothing of the kind."""
    def new_turn(self): pass
    def set_content(self, *_a, **_k): return 0
    def attach_session(self, _session): pass
    def close(self): pass


class PersonLoop(ChatLoop):

    _SEEDS_ARE_FIXED = False
    _REACT_TRAILER = _PROMPTS['next']
    _BUDGET_NOTE = _PROMPTS['tired']
    _CUT_OFF_BY_CAP = _CUT_OFF_BY_NO_ACTION = ''
    _TRUNCATED_PARENT_PREAMBLE = _PROMPTS['broken_off'] + '\n'

    def __init__(self, character_name: str, character_config: dict, shutdown_event=None):
        super().__init__(character_name, character_config, shutdown_event)
        self._world = Places()
        self.unnoticed = str(character_config.get('unnoticed') or '').strip()
        self.attribution_enabled = False
        self._peers = []
        self._canvas = _NoScreen()
        self.store.retention = _WORDS_KEPT
        # Never in the run log. `chat.save_reasoning` keeps it in its folder.
        self.backend.reasoning_sink = self._take_reasoning
        named = (character_config.get('chat') or {}).get('tools') or []
        missing = [t for t in named if t not in self._discovered_tools or f'tool:{t}' not in _PROMPTS]
        if missing:
            raise ValueError(f'{character_name}: chat.tools names {missing}, which is not in src/tools '
                             'or has no description in person_prompts.md')
        self._discovered_tools = {t: self._discovered_tools[t] for t in named}
        # The assistant's own tools, should the model think of one.
        self._omitted_tools = [t for t in _REACT_TOOLS if t not in _OWN_TOOLS]
        #: The letter being answered; None when the turn is its own.
        self._arrived: Optional[dict] = None
        self._body: Optional[str] = None
        self._letter_meaning: Dict[str, Any] = {}

    # ---- one way in, and the way back ----
    def _process_user_turn(self, source: str, text: str, close: bool, **kw) -> None:
        self._arrived = None
        if source == _WORLD:
            self._arrived = self._world.take(self.character_name)
            if self._arrived is None:       # taken in on an earlier waking
                return
            source, text, kw = self._arrived['by'], self._arrived['text'], {'modality': self._arrived['kind']}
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

    def _record_reply(self, entity, reply, act_type, close, silent) -> None:
        if self._arrived and not silent:
            self._send(self._arrived['by'], reply)

    def _publish_say(self, text, **_k) -> None:
        """Nothing: the letter has gone, and there are no screens."""

    def _send(self, to: str, text: str) -> None:
        self._world.letter(self.character_name, [to], text)
        self.store.record_outgoing(to, text, act_type='letter')
        self._append_conversation_entry('out', to, text, meta='letter')

    def _run_write(self, to: str, text: str) -> str:
        name, text = self._world.addressee(to), text.strip()
        if not text:
            return 'ERROR: not sent. There is nothing in `text`.'
        if not name or name == self.character_name:
            return f'ERROR: not sent. No letter can be got to {to!r} from here.'
        if self._arrived and name == self._arrived['by']:
            return f'ERROR: not sent. What goes to {name} now goes in `respond`.'
        self._send(name, text)
        return f'OK: sent to {name}.'

    # ---- what it can do ----
    def _canonical_tool_name(self, tool: Any) -> Optional[str]:
        return 'write' if tool == 'write' else super()._canonical_tool_name(tool)

    def _dispatch_discovered_tool(self, name, action, log) -> str:
        if name == 'write':
            return self._run_write(str(action.get('to') or ''), self._resolve_react_value(action.get('text', ''), log))
        return super()._dispatch_discovered_tool(name, action, log)

    def _build_react_tool_catalog(self) -> str:
        fill = {'mint': {'least': _MINT_RHYTHM_MIN_HOURS, 'most': _MINT_RHYTHM_MAX_HOURS}, 'yield': {'most': REACT_MAX_ITERS}}
        out = []
        for t in (*_OWN_TOOLS, *self._discovered_tools):
            text = _PROMPTS[f'tool:{t}']
            for k, v in fill.get(t, {}).items():
                text = text.replace('{' + k + '}', str(v))
            out.append(f'- **{t}** {text}')
        return '\n'.join(out)

    def _unknown_tool(self, tool: Any) -> str:
        return _PROMPTS['unknown'].format(tool=repr(tool), there_is=', '.join((*_OWN_TOOLS, *self._discovered_tools)))

    _omitted_tool = _unknown_tool

    def _unreadable_note(self, truncated: bool) -> str:
        return _PROMPTS['too_long' if truncated else 'unreadable']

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
        letters = [f"- {_when(w['timestamp'])}, " + (f"{w['source']} to me" if w['direction'] == 'in' else f"I to {w['target']}")
                   + f": {_short(w['text'], 1200)}" for _s, w in sorted(near, key=lambda x: x[1]['timestamp'])]
        if not memories and not letters:
            return 'EMPTY: nothing comes back to me.'
        return 'OK: ' + '\n\n'.join(filter(None, [
            memories and 'What I remember, with the day I kept it:\n' + '\n'.join(memories),
            letters and 'Letters I still have that may bear on it, oldest first:\n' + '\n'.join(letters)]))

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
            _PROMPTS['again'].format(text=text, instruction=instruction.strip()),
            wip and _PROMPTS['again_so_far'].format(wip=wip),
            finished and _PROMPTS['again_done'].format(nid=nid)]))

    def _triage_text(self, may_be_finished: bool) -> str:
        return '\n'.join(_PROMPTS[p].replace('{name}', self.character_name)
                         for p in ('now_or_later', *(['now_or_later_done'] if may_be_finished else [])))

    def _wip_text(self) -> str:
        return _PROMPTS['unfinished'].replace('{name}', self.character_name)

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
    def _lately(self) -> List[dict]:
        day_ago = (datetime.now(timezone.utc) - timedelta(days=1)).isoformat()
        return [t for t in self._load_reasoning_records() if t.get('ts', '') > day_ago][-_LATELY:]

    def _memories_for_turn(self, source, text, autonomous, from_sensor) -> list:
        return self._recall(text, k=5) if autonomous else super()._memories_for_turn(source, text, autonomous, from_sensor)

    def _which_memories(self, sender, previous_exchange, message, texts) -> list:
        _system, material = needed_memories_messages(self.character_name, sender, previous_exchange, message, texts)
        return [{'role': 'system', 'content': _PROMPTS['comes_to_mind'].replace('{name}', self.character_name).replace('{other}', sender)}, material]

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
            _PROMPTS['how'], '## What I can do\n' + self._build_react_tool_catalog(),
            mind and '## What is on my mind\nSome of it I come back to by myself, when it has waited long enough.\n\n' + '\n'.join(mind),
            view and f'## What I make of {them}\nAs things stand. I may be wrong.\n\n{view}',
            settled and f'## What is settled between {them} and me\n{settled}',
            memories and '## What this brings back to me\nMemories of mine, with the day I kept each one. One marked `[flagged]` may be put right by the one under it.\n\n' + '\n'.join(memories),
            orientation,
            f'## Where and when\nI am {self._world.people[self.character_name]}. It is {datetime.now():%A %-d %B %Y, %H:%M}.']))

    def _build_react_user_prefix(self, source: str, user_text: str) -> str:
        own = source == self.character_name
        words = (self.store.get_recent_turns_with_everyone(self.history_limit) if own
                 else self.store.get_recent_turns(source, limit=self.history_limit))
        if not own and words:       # the letter itself, which is given below
            words = words[:-1]
        said = [f"[{_when(w['timestamp'])}] " + (f"{w['source']} to me" if w['direction'] == 'in' else f"I to {w['target']}")
                + f":\n{_short(w['text'], 3000)}" for w in words]
        past = self._lately()
        same = [t for t in past if t['source'] == source][-_LATELY_FULL:]
        self._last_inject_trace_seqs = [t['turn_seq'] for t in past]
        lived = [account(t, 1500) if t in same else _short(account(t, 200, brief=True), 600) for t in past]
        return '\n\n'.join(filter(None, [
            said and ('## Letters of late, oldest first\n' if own else f'## Letters between {source} and me, oldest first\n') + '\n\n'.join(said),
            lived and '## What I have lately done and thought\n' + '\n\n'.join(lived),
            f'## Now\n{user_text}' if own else f'## Now: a letter has come from {source}\n{user_text}',
            _PROMPTS['alone'] if own else _PROMPTS['letter'].format(writer=source),
            '## What I have done since'])) + '\n'

    # ---- how things stand with it just before it acts ----
    def _orientation_summary(self, source: str, text: str) -> str:
        if not self.orientation_enabled:
            return ''
        if self._body is None:
            last = next((t for t in reversed(self._load_reasoning_records()) if _BODY.search(t.get('orientation') or '')), None)
            self._body = f"{_when(last['ts'])}: {_BODY.search(last['orientation']).group(1)}" if last else ''
        own, now = source == self.character_name, datetime.now().astimezone()
        user = _blocks(
            ('WHO THIS IS', self.persona), ('WHAT THEY HAVE NOT NOTICED IN THEMSELVES', self.unnoticed),
            ('WHAT IS ON THEIR MIND', '\n'.join(f"- {p.get('content')}" for _n, p in self._on_mind())),
            (f'WHAT THEY MAKE OF {source}', '' if own else self._companion_state.get(source, '')),
            ('WHERE THEY ARE', self._world.people[self.character_name]),
            ('WHAT THEY HAVE LATELY DONE', '\n\n'.join(_short(account(t, 300, brief=True), 900) for t in self._lately())),
            ('HOW THEIR BODY WAS', self._body), ('THE TIME', f'{now:%A %-d %B %Y, %H:%M}'),
            ('WHAT COMES BACK TO THEIR MIND NOW' if own else f'A LETTER THAT HAS JUST COME FROM {source}', text))
        answer = self._ask('orientation', user, effort=self._reasoning_effort)
        lines = [f"- {label}: {_short(answer[k], 400)}" for k, label in _ORIENTATION if str((answer or {}).get(k) or '').strip()]
        if not lines:
            return ''
        block = '\n'.join(['## How things stand with me (guidance, not a script)', *lines])
        if m := _BODY.search(block):
            self._body = f'{now:%A %-d %B, %H:%M}: {m.group(1)}'
        return block

    # ---- afterwards ----
    def _ask(self, prompt: str, user: str, effort: Optional[str] = 'low', other: str = '') -> Optional[dict]:
        """One of the prompts, after what it is about. None if there was no
        usable answer, twice."""
        system = _PROMPTS[prompt].replace('{name}', self.character_name).replace('{other}', other)
        for attempt in (1, 2):
            result = self._llm_generate([{'role': 'user', 'content': f'{user}\n\n{system}'}],
                                        max_tokens=8192, is_json=True, reasoning_effort=effort)
            answer = result.text if result.success else None
            answer = repair_json_string(answer) if isinstance(answer, str) else answer
            if isinstance(answer, dict):
                return answer
            logger.warning(f'[{self.character_name}] {prompt}: answer {attempt} of 2 not usable')
        return None

    def _after_own_turn(self, turn_seq: Optional[int]) -> None:
        """A turn of its own stays with it if it did something to somebody in
        it. What it only thought is in its notes on the concern."""
        turn = self._turn(turn_seq)
        if turn and wrote_to(turn):
            self._post_turn_executor.submit(self._post_turn_work_tracked, self.character_name, False, turn_seq)

    def _turn(self, turn_seq: Optional[int]) -> Optional[dict]:
        return next((t for t in reversed(self._load_reasoning_records()) if t.get('turn_seq') == turn_seq), None)

    def _post_turn_work(self, source, close, turn_seq=None, from_sensor=False, silent=False) -> None:
        turn = self._turn(turn_seq)
        if turn is None:        # the turn broke off before it began
            return
        try:
            what = account(turn)
            for other in dict.fromkeys([*([] if turn.get('autonomous') else [turn['source']]), *wrote_to(turn)]):
                if other in self._world.people:
                    self._settle_view(other, what, turn_seq)
            self._keep(turn, what)
            self._persist_to_disk()
        except Exception:
            logger.exception(f'[{self.character_name}] after turn {turn_seq}')

    def _settle_view(self, other: str, what: str, turn_seq: int) -> None:
        before, stood = self._companion_state.get(other, ''), self._discourse_state.get(other, '')
        answer = self._ask('view', _blocks(
            ('WHO YOU ARE', self.persona), (f'WHAT YOU HAVE MADE OF {other} UNTIL NOW', before or 'Only what is said above.'),
            (f'WHAT HAS BEEN SETTLED BETWEEN YOU AND {other}', stood or 'Nothing.'), ('WHAT HAS JUST PASSED', what)), other=other)
        view = str((answer or {}).get('view') or '').strip()
        if not view:
            return      # the view it had stands
        settled = '\n'.join(f'- {_short(s, 400)}' for s in answer.get('settled') or [] if str(s).strip())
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
            ('WHAT YOU EXPECTED', '\n'.join(f'{i}. About “{text}”: {e[3]}' for i, (text, e) in enumerate(expected, 1))),
            ('WHAT HAS JUST PASSED', what)))
        if answer is None:
            return
        about = self.character_name if turn.get('autonomous') else turn['source']
        rows = lambda key: [r for r in answer.get(key) or [] if isinstance(r, dict)]
        self._last_turn_seq = turn['turn_seq']
        for m in (answer.get('memories') or [])[:6]:
            self._remember(self._cut_logged(str(m).strip(), _MEMORY_TEXT_LIMIT, 'memory'), entity=about,
                           source_turn_seq=turn['turn_seq'])
        for c in rows('on_my_mind')[:1]:
            nid = self._add_agent_concern(str(c.get('text') or ''), entity=about, provenance='inferred',
                                          instruction=c.get('instruction'), rhythm_hours=c.get('rhythm_hours'))
            if nid:
                self._write_autonomy_event({'event': 'came_to_mind', 'turn_seq': turn['turn_seq'], 'concern_id': nid, 'text': c['text']})
        self._log_concern_candidates([{**c, 'affectable': bool(c.get('instruction')), 'promote': bool(c.get('instruction'))}
                                      for c in rows('noticed')], turn['turn_seq'], about)
        by_number = {str(i): text for i, (text, _e) in enumerate(expected, 1)}
        self._log_expectation_checks([{**c, 'concern': by_number[str(c.get('n'))]} for c in rows('expected') if str(c.get('n')) in by_number],
                                     dict(expected), turn['turn_seq'])
