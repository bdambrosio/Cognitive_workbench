"""A character who is a person: `chat.person: true` in the scenario file.

The whole of the chat loop (memory, view of others, concerns, orientation)
works for the character's own life instead of for a user. It lives among others
(core/company.py). What only a person has:
  - every text it reads is worded for a person (person_prompts.md);
  - a body, and things that it has not noticed in itself. Both are in the
    account it is given of how things stand, before each turn.
Rules: docs/places.md.
"""
import re
from datetime import datetime
from pathlib import Path
from typing import Optional

from core.company import Company, _blocks, _short, _when, account, read_texts

_PROMPTS = read_texts(Path(__file__).resolve().parents[2] / 'chat' / 'person_prompts.md')
#: What a person can do by itself, in the order it is told of it. The tools of
#: src/tools that it also has are named in the scenario file, `chat.tools`.
_IN_A_PLACE = ('say', 'do', 'go', 'look')
_OWN_TOOLS = ('respond', *_IN_A_PLACE, 'write', 'recall', 'note', 'collection', 'memory', 'mint', 'retire', 'revise', 'yield')
_ORIENTATION = (('happening', 'What is going on'), ('body', 'My body'), ('pull', 'What I feel drawn to'),
                ('asked', 'What is asked of me'), ('settled', 'What is so'))
_BODY = re.compile(r'^- My body: (.+)$', re.M)


class Hogsworth(Company):

    _PROMPTS, _IN_A_PLACE, _OWN_TOOLS = _PROMPTS, _IN_A_PLACE, _OWN_TOOLS

    def __init__(self, character_name: str, character_config: dict, shutdown_event=None):
        super().__init__(character_name, character_config, shutdown_event)
        self.unnoticed = str(character_config.get('unnoticed') or '').strip()
        self._body: Optional[str] = None

    # ---- how things stand with it just before it acts ----
    def _orientation_summary(self, source: str, text: str) -> str:
        if not self.orientation_enabled:
            return ''
        if self._body is None:
            last = next((t for t in reversed(self._load_reasoning_records()) if _BODY.search(t.get('orientation') or '')), None)
            self._body = f"{_when(last['ts'])}: {_BODY.search(last['orientation']).group(1)}" if last else ''
        own, now, room = source == self.character_name, datetime.now().astimezone(), self._kind() == 'room'
        others = self._world.here(self.character_name) if room else [] if own else [source]
        user = _blocks(
            ('WHO THIS IS', self.persona), ('WHAT THEY HAVE NOT NOTICED IN THEMSELVES', self.unnoticed),
            ('WHAT IS ON THEIR MIND', '\n'.join(f"- {p.get('content')}" for _n, p in self._on_mind())),
            *((f'WHAT THEY MAKE OF {o}', self._companion_state.get(o, '')) for o in others),
            ('WHERE THEY ARE', self._world.surroundings(self.character_name)),
            ('WHAT WAS SAID AND DONE AROUND THEM', '\n'.join(_short(w['text'], 300) for w in self._talk()[:-len(self._arrived['events'])][-12:]) if room else ''),
            ('WHAT THEY HAVE LATELY DONE', '\n\n'.join(_short(account(t, 300, brief=True), 900) for t in self._lately())),
            ('HOW THEIR BODY WAS', self._body), ('THE TIME', f'{now:%A %-d %B %Y, %H:%M}'),
            ('WHAT HAS JUST BEEN SAID AND DONE THERE' if room else 'WHAT COMES BACK TO THEIR MIND NOW' if own else f'A LETTER THAT HAS JUST COME FROM {source}', text))
        answer = self._ask('orientation', user, effort=self._reasoning_effort)
        lines = [f"- {label}: {_short(answer[k], 400)}" for k, label in _ORIENTATION if str((answer or {}).get(k) or '').strip()]
        if not lines:
            return ''
        block = '\n'.join(['## How things stand with me', *lines])
        if m := _BODY.search(block):
            self._body = f'{now:%A %-d %B, %H:%M}: {m.group(1)}'
        return block
