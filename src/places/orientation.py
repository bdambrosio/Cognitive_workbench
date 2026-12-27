"""Where a character in the shared world stands before it acts or answers.

Takes the place of the assistant's orientation (src/character_evaluator.py)
for characters with chat.lived_sensors. That one asks whether system status was
checked and what a user wants; this one asks what is going on, what state the
character's body is in, and what it feels drawn to. The last is there because a
body makes itself felt as wanting something; it is worded as a feeling, not as
a decision (Bruce, 2026-12-27). The result is guidance shown to the
character, and is saved in its turn record as `orientation`.
"""
import re

from places.places import _PROMPTS

_LINES = (('happening', 'What is going on'), ('body', 'My body'), ('pull', 'What I feel drawn to'),
          ('asked', 'What is asked of me'), ('settled', 'What is so'))
_BODY = re.compile(r'^- My body: (.+)$', re.M)


def messages(who: str, machinery: str, on_mind: list, view: str, writer: str, lately: str,
             did: str, exchange: str, body: str, now: str, text: str) -> list:
    blocks = (('WHO THIS IS', who), ('WHAT THEY KNOW OF THEIR OWN MACHINERY', machinery),
              ('WHAT IS ON THEIR MIND', '\n'.join(f'- {c}' for c in on_mind)),
              (f'WHAT THEY MAKE OF {writer}', view), ('WHERE THEY ARE AND WHAT HAS HAPPENED', lately),
              ('WHAT THEY HAVE DONE', did), ('THE LAST THAT WAS WRITTEN BETWEEN THEM', exchange), ('HOW THEIR BODY WAS', body),
              ('THE TIME', now), ('WHAT REACHES THEM NOW', text))
    return ['\n\n'.join(f'===== {h} =====\n{t.strip()}' for h, t in blocks if t and t.strip()),
            _PROMPTS['orientation']]


def render(answer: dict) -> str:
    """The block the character reads. '' if there is nothing to say."""
    lines = [f'- {label}: {" ".join(str(answer[k]).split())}' for k, label in _LINES
             if str(answer.get(k) or '').strip()]
    return '\n'.join(['## ORIENTATION (how things stand with me; guidance, not a script)', *lines]) if lines else ''


def body_in(orientation: str) -> str:
    """The line about the body in an orientation saved earlier, or ''."""
    m = _BODY.search(orientation or '')
    return m.group(1) if m else ''
