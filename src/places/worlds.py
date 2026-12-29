#!/usr/bin/env python3
"""Make, keep and bring back worlds. A world is the folder scenarios/<name>.

    worlds.py new NAME                  from scenarios/hogsworth_start
    worlds.py snapshot NAME LABEL       to /data/places_snapshots/NAME-LABEL
    worlds.py restore NAME-LABEL NEW    from there to scenarios/NEW
    worlds.py list
    worlds.py watch NAME                everything that has happened there, then
                                        each new thing as it happens; Ctrl-C ends

Each is a plain copy of the folder. Nothing is ever overwritten, and a world
that is running is not copied. Start a world with
    launcher.py draconia.yaml --world-name NAME --autonomy
"""
import argparse
import fcntl
import re
import shutil
import sys
import time
from datetime import datetime
from pathlib import Path

WORLDS = Path(__file__).resolve().parents[2] / 'scenarios'
KEPT = Path('/data/places_snapshots')
START = 'hogsworth_start'
#: Lives that are not test material.
NEVER = {'jill_chat', 'draconia_chat'}


def hold(world: Path, mode: int = fcntl.LOCK_SH):
    """Marks a world as in use for as long as the returned file stays open.
    The launcher and bruce.py share it; a copy needs it alone."""
    f = open(world / 'world' / '.in_use', 'a')
    fcntl.flock(f, mode | fcntl.LOCK_NB)
    return f


def copy(source: Path, target: Path) -> None:
    for world in (source, target):
        if world.name in NEVER:
            raise SystemExit(f'{world.name} is not a test world.')
    if not (source / 'world' / 'people.json').exists():
        raise SystemExit(f'There is no world in {source}.')
    if target.exists():
        raise SystemExit(f'{target} is there already.')
    try:
        with hold(source, fcntl.LOCK_EX):
            part = target.with_name(target.name + '.part')
            shutil.copytree(source, part, symlinks=True)
            part.rename(target)
    except BlockingIOError:
        raise SystemExit(f'{source.name} is running. Stop it first.')
    print(target)


def watch(world: Path) -> None:
    """For Bruce: shows also what did not reach him. Only reads."""
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
    from places.places import NoWorld, Places, names, told
    shown = 0
    try:
        places = Places(world / 'world')
        while True:
            for e in places.log():
                if e['id'] > shown:
                    at = f'{datetime.fromisoformat(e["time"]):%a %H:%M}'
                    if e['kind'] == 'letter':
                        print(f'{at}  {e["by"]} to {", ".join(e["to"])}, letter\n\n{e["text"]}\n\n{"-" * 60}', flush=True)
                    elif e['kind'] == 'plan':
                        print(f'{at}  {names(e["to"])} had planned for now: {e["text"]}', flush=True)
                    else:
                        print(f'{at}  [{e["place"]}] {told(e)}', flush=True)
                    shown = e['id']
            time.sleep(1)
    except NoWorld as e:
        raise SystemExit(str(e))
    except KeyboardInterrupt:
        pass


def main(argv: list) -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest='do', required=True)
    for do, args in (('new', ['name']), ('snapshot', ['name', 'label']), ('restore', ['snapshot', 'name']), ('list', []), ('watch', ['name'])):
        p = sub.add_parser(do)
        for a in args:
            p.add_argument(a)
    a = ap.parse_args(argv)
    for name in [v for k, v in vars(a).items() if k != 'do']:
        if not re.fullmatch(r'\w[\w.-]*', name):
            raise SystemExit(f'{name!r} will not do as a name: letters, digits, _ . and - only.')
    if a.do == 'new':
        copy(WORLDS / START, WORLDS / a.name)
    elif a.do == 'snapshot':
        KEPT.mkdir(parents=True, exist_ok=True)
        copy(WORLDS / a.name, KEPT / f'{a.name}-{a.label}')
    elif a.do == 'restore':
        copy(KEPT / a.snapshot, WORLDS / a.name)
    elif a.do == 'watch':
        watch(WORLDS / a.name)
    else:
        for where in (WORLDS, KEPT):
            print(f'{where}: ' + (', '.join(sorted(p.parent.parent.name for p in where.glob('*/world/people.json'))) or 'none'))


if __name__ == '__main__':
    main(sys.argv[1:])
