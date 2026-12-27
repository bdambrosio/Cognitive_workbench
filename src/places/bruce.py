#!/usr/bin/env python3
"""Be in the shared world yourself.

    zenoh_venv/bin/python src/places/bruce.py

Type what you do. Words in "double quotes" are what you say:

    go to Hogsworth
    "Good evening." 
    cross to the window and say quietly to Draconia "Are you enjoying this?"

You are shown what Bruce could see and hear, as it happens. Also:
    /happens TEXT   make something happen. They read it as you write it:
                    /happens It began to snow in London.
    /correct TEXT   put right something the world has wrong; nobody notices it:
                    /correct three of the boxes are open, not two
    /where          where you are, where the others are, and where you can go
    /quit
"""
import logging
import re
import sys
import threading
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from places.places import Busy, NothingHappened, Places, local_model   # noqa: E402

NAME = 'Bruce'
PROMPT = 'you> '


def listen(world: Places) -> None:
    busy_since = None
    while True:
        try:
            text = world.news(NAME, limit=False)
            busy_since = None
            if text:
                print(f'\r{text}\n{PROMPT}', end='', flush=True)
        except Busy:
            busy_since = busy_since or time.monotonic()
            if time.monotonic() - busy_since > 20:
                print(f'\r(somebody is still in the middle of something)\n{PROMPT}', end='', flush=True)
                busy_since = time.monotonic()
        time.sleep(2)


def main() -> None:
    # A retried answer is for the log, not for the scene on the screen.
    logging.basicConfig(filename=Path(__file__).resolve().parents[2] / 'logs' / 'places.log',
                        format='%(asctime)s %(name)s %(levelname)s %(message)s')
    world = Places()
    backend = local_model()
    print(__doc__.split('\n\n', 2)[2].strip() + f'\n\n{world.whereabouts(NAME)}\n')
    threading.Thread(target=listen, args=(world,), daemon=True).start()
    while True:
        try:
            line = input(PROMPT).strip()
        except (EOFError, KeyboardInterrupt):
            return
        word, _, rest = line.partition(' ')
        try:
            if not line:
                continue
            elif word == '/quit':
                return
            elif word == '/where':
                print(world.whereabouts(NAME))
            elif word == '/happens' and rest:
                world.happens(backend, rest)
                print('(it has happened)')
            elif word == '/correct' and rest:
                world.correct(backend, rest)
                print('(it is so)')
            elif word.startswith('/'):
                print('/happens TEXT, /correct TEXT, /where or /quit')
            else:
                said = re.findall(r'["“]([^"”]+)["”]', line)
                do = re.sub(r'["“][^"”]+["”]', '(the words below)' if len(said) else '', line).strip()
                if do == '(the words below)':
                    do = ''
                print(world.act(backend, NAME, do, ' '.join(said)))
        except NothingHappened:
            print('(the model gave no usable answer; nothing happened. Try again.)')


if __name__ == '__main__':
    main()
