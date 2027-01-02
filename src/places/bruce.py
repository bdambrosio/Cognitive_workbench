#!/usr/bin/env python3
"""Be in the shared world yourself: python src/places/bruce.py WORLD

Letters to you appear as they come, and so does what is said and done where you
are. To write a letter, begin with a name:

    Potter: Thank you for yours. I arrive on Sunday.

For a longer one, give the name and the colon alone, then the letter, then a
line with only a full stop. Where you are:
    any other line    you say it aloud, to everyone there
    /quiet Ron: ...   you say it so that only Ron hears
    /do WHAT          you do something: /do pour myself a drink
    /go PLACE         you go there. /go alone lists the places
    /look             what you see
From outside the world:
    /happens PLACE: WHAT       something happens there: a bell rings
    /place NAME: DESCRIPTION   there is a new place, which everybody knows
    /post FILE   send the letter in a file, or in several: /post letters/inv*.txt
                 A file begins "From: Bruce", "To: Potter, Ron", and an empty
                 line. With "From: Hogsworth" it comes from the school.
    /quit
Letters written to the school are shown to you as well. The up arrow brings back
what you typed before, also from an earlier day.
"""
import glob
import sys
import threading
import time
from datetime import datetime
from pathlib import Path

from prompt_toolkit import PromptSession
from prompt_toolkit.history import FileHistory
from prompt_toolkit.patch_stdout import patch_stdout

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from places.places import Cannot, Places, names   # noqa: E402
from places.worlds import WORLDS, hold   # noqa: E402

NAME = 'Bruce'
PROMPT = 'you> '


def post(world: Places, file: Path) -> dict:
    head, _, text = file.read_text().partition('\n\n')
    fields = dict(ln.split(':', 1) for ln in head.splitlines())
    if set(fields) != {'From', 'To'} or not text.strip():
        raise ValueError(f'{file} must begin with "From: ..." and "To: ...", then an empty line and the letter.')
    by, to = world.addressee(fields['From']), [world.addressee(n) for n in fields['To'].split(',')]
    if not by or not all(to):
        raise ValueError(f'{file} names somebody who is not in this world.')
    return world.letter(by, to, text.strip())


def show(entry: dict) -> str:
    if entry['kind'] == 'room':
        return entry['text']
    to = '' if entry['to'] == [NAME] else f' to {", ".join(entry["to"])}'
    return f'--- {datetime.fromisoformat(entry["time"]):%A %H:%M}, a letter from {entry["by"]}{to}:\n{entry["text"]}\n---'


def listen(world: Places) -> None:
    while True:
        for name in (NAME, *world.others):
            while entry := world.take(name, lulls=False):
                print(show(entry), flush=True)
        time.sleep(2)


def command(world: Places, word: str, rest: str) -> str:
    if word == '/look':
        return world.surroundings(NAME)
    if word == '/go':
        if not rest:
            return 'Places: ' + '; '.join(world.known(NAME))
        world.go(NAME, rest)
        return world.surroundings(NAME)
    if word == '/do' and rest:
        return world.do(NAME, rest)
    head, _, text = (x.strip() for x in rest.partition(':'))
    if not text:
        return 'That is not a command, or something is missing. They are listed at the top.'
    if word == '/quiet':
        world.say(NAME, text, [world.addressee(n) or n for n in head.split(',')])
        return ''
    if word == '/happens':
        return f"(noticed by {names(world.happens(head, text)['to']) or 'nobody'})"
    if word == '/place':
        world.add_place(head, text)
        return f'(there is now {head})'
    return 'There is no such command. They are listed at the top.'


def read_letter(session: PromptSession) -> str:
    lines = []
    while True:
        for line in session.prompt('').split('\n'):   # pasted text comes as one piece
            if line == '.':
                return '\n'.join(lines).strip()
            lines.append(line)


def main(argv: list) -> None:
    if len(argv) != 1:
        raise SystemExit(__doc__)
    folder = WORLDS / argv[0]
    world = Places(folder / 'world')
    print(__doc__.split('\n\n', 1)[1])
    session = PromptSession(history=FileHistory(str(folder / 'typed_by_bruce.txt')))
    with hold(folder), patch_stdout():
        threading.Thread(target=listen, args=(world,), daemon=True).start()
        while True:
            try:
                line = session.prompt(PROMPT).strip()
                word, _, rest = line.partition(' ')
                name, colon, text = line.partition(':')
                if not line:
                    continue
                if word == '/quit':
                    return
                if word == '/post' and rest:
                    for file in sorted(glob.glob(str(Path(rest).expanduser()))) or [rest]:
                        print('(sent to ' + ', '.join(post(world, Path(file))['to']) + ')')
                elif line.startswith('/'):
                    if said := command(world, word, rest.strip()):
                        print(said)
                elif not colon or not (to := world.addressee(name)) or to == NAME:
                    if not world.here(NAME):
                        print(f'Nobody is with you to hear that. You can write to {", ".join(n for n in [*world.people, *world.others] if n != NAME)}.')
                    else:
                        world.say(NAME, line)
                elif text := text.strip() or read_letter(session):
                    world.letter(NAME, [to], text)
                    print(f'(sent to {to})')
            except Cannot as e:
                print(f'No: {e}')
            except (OSError, ValueError) as e:
                print(f'Not sent: {e}')
            except (EOFError, KeyboardInterrupt):
                return


if __name__ == '__main__':
    main(sys.argv[1:])
