#!/usr/bin/env python3
"""Be in the shared world yourself: python src/places/bruce.py WORLD

Letters to you appear as they come. To write one, begin with a name:

    Potter: Thank you for yours. I arrive on Sunday.

For a longer one, give the name and the colon alone, then the letter, then a
line with only a full stop. Also:
    /post FILE   send the letter in a file, from whoever its first line names.
                 The file begins "From: Hogsworth", "To: Potter, Ron", and an
                 empty line. This is how the school writes.
    /quit
Letters written to the school are shown to you as well. The up arrow brings back
what you typed before, also from an earlier day.
"""
import sys
import threading
import time
from datetime import datetime
from pathlib import Path

from prompt_toolkit import PromptSession
from prompt_toolkit.history import FileHistory
from prompt_toolkit.patch_stdout import patch_stdout

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from places.places import Places   # noqa: E402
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
    to = '' if entry['to'] == [NAME] else f' to {", ".join(entry["to"])}'
    return f'--- {datetime.fromisoformat(entry["time"]):%A %H:%M}, a letter from {entry["by"]}{to}:\n{entry["text"]}\n---'


def listen(world: Places) -> None:
    while True:
        for name in (NAME, *world.others):
            while entry := world.take(name, limit=0):
                print(show(entry), flush=True)
        time.sleep(2)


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
                    print('(sent to ' + ', '.join(post(world, Path(rest).expanduser())['to']) + ')')
                elif line.startswith('/') or not colon:
                    print('Begin with a name and a colon, or use /post FILE or /quit.')
                elif not (to := world.addressee(name)) or to == NAME:
                    print(f'You can write to {", ".join(n for n in [*world.people, *world.others] if n != NAME)}.')
                elif text := text.strip() or read_letter(session):
                    world.letter(NAME, [to], text)
                    print(f'(sent to {to})')
            except (OSError, ValueError) as e:
                print(f'Not sent: {e}')
            except (EOFError, KeyboardInterrupt):
                return


if __name__ == '__main__':
    main(sys.argv[1:])
