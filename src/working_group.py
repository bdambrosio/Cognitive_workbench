#!/usr/bin/env python3
"""Make a world for the working group, and run the group in it.

    working_group.py new NAME                 scenarios/NAME, with only the goal on the board
    working_group.py run NAME [--minutes N] [--seminar HH:MM] [--members NAME ...]

`--minutes`: stop by itself after so long. `--seminar`: the seminar of today,
which goes on everybody's calendar. `--members`: only these, and the adviser.
To stop, press Ctrl-C once and wait: everybody finishes the turn they are at.
What the engine has to say is in scenarios/NAME/engine.log.
The board: src/places/board.py NAME. Bruce's own window: src/places/bruce.py NAME.
Rules: docs/proposals/2026-12-30-working-group-and-core.md.
"""
import argparse
import json
import logging
import os
import signal
import sys
import threading
import time
from datetime import datetime
from pathlib import Path

import yaml

SRC = Path(__file__).resolve().parent
sys.path[:0] = [str(SRC), str(SRC.parent)]
SCENARIOS = SRC.parent / 'scenarios'
SEMINAR_ROOM = 'The seminar room'


def new(name: str, world: dict) -> None:
    folder = SCENARIOS / name
    if folder.exists():
        raise SystemExit(f'{folder} is there already.')
    where = folder / 'world'
    where.mkdir(parents=True)
    desk = lambda n: f"{n}'s desk"
    places = {SEMINAR_ROOM: {'about': 'A long table, and chairs for everybody.'},
              **{desk(n): {'about': f'A desk in a room of its own, where {n} works.', 'home_of': n} for n in world['people']}}
    for file, what in {'people.json': {'people': world['people'], 'others': []}, 'places.json': places,
                       'group.json': {k: world[k] for k in ('director', 'adviser')}}.items():
        (where / file).write_text(json.dumps(what, ensure_ascii=False, indent=1))
    from places.board import Board
    from places.places import Places
    Board(Places(where)).post(world['director'], 'goal', world['goal'])
    print(folder)


def run(name: str, scenario: dict, a: argparse.Namespace) -> None:
    folder = SCENARIOS / name
    logging.basicConfig(level=logging.INFO, format='%(asctime)s - %(name)s - %(levelname)s - %(message)s',
                        handlers=[logging.FileHandler(folder / 'engine.log')])
    # Before anything that reads them is imported. Its own message bus: others run beside it.
    os.environ['CW_BUS_PORT'] = str(7446 + scenario['port_offset'])
    os.environ['CW_PLACES'] = str(folder / 'world')
    from chat.own_calendar import enter
    from core.extensions.working_group import WorkingGroup
    from core.loop import set_post_turn_workers
    from places.worlds import hold
    from utils.sensor_loader import load_sensors
    in_use = hold(folder)   # until the process ends  # noqa: F841
    set_post_turn_workers(scenario['post_turn_workers'])
    everybody = scenario['characters']
    adviser = scenario['world']['adviser']
    who = [n for n in everybody if not a.members or n in (adviser, *a.members)]
    if a.seminar:
        for n in who:
            enter(folder / n / 'memory', f'{datetime.now():%Y-%m-%d} {a.seminar}',
                  f'The daily seminar, in “{SEMINAR_ROOM}”. Everybody comes. {adviser} leads it.', by=scenario['world']['director'])
    stop, sensors = threading.Event(), load_sensors(str(SRC / 'sensors'))
    threads = []
    for n in who:
        config = {**everybody[n], 'characters': everybody, 'setting': scenario['setting'], 'world_config': {'world_name': name},
                  'map_name': name, 'is_infospace': True, 'autonomy_enabled': True, 'reasoning_effort': None,
                  '_sensor_metadata_by_name': sensors}
        threads.append(threading.Thread(target=WorkingGroup(n, config, stop).run, name=n))
    for t in threads:
        t.start()
    print(f'{len(who)} are at work: {", ".join(who)}. Ctrl-C once to stop.', flush=True)
    signal.signal(signal.SIGINT, lambda *_: stop.set())
    signal.signal(signal.SIGTERM, lambda *_: stop.set())
    ends = time.monotonic() + a.minutes * 60 if a.minutes else float('inf')
    while not stop.wait(1) and time.monotonic() < ends and any(t.is_alive() for t in threads):
        pass
    print('Finishing what is under way.', flush=True)
    stop.set()
    for t in threads:
        t.join()
    print('(ended)')


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('do', choices=('new', 'run'))
    ap.add_argument('name')
    ap.add_argument('--minutes', type=float)
    ap.add_argument('--seminar', metavar='HH:MM')
    ap.add_argument('--members', nargs='+')
    a = ap.parse_args()
    scenario = yaml.safe_load((SCENARIOS / 'working_group.yaml').read_text())
    new(a.name, scenario['world']) if a.do == 'new' else run(a.name, scenario, a)


if __name__ == '__main__':
    main()
