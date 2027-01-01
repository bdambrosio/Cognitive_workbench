#!/usr/bin/env python3
"""Shows whether two versions of the chat loop do the same.

    compare.py record SCRIPT       (jill or ron) the old code, with the real model on port
                                   5000. Needed once, and again when the old code, a
                                   scenario or a tool description has changed
    compare.py check [SCRIPT ...]  the old and the new code side by side, without a model.
                                   jill and ron are given the recorded answers. jill_drill
                                   and ron_drill are given answers written in scripts.py,
                                   so that they come through what a model seldom does
    compare.py free SCRIPT         (jill or ron) old and new with the real model answering
                                   freely: counts of tools, concerns and prompt lengths

It passes when all that was sent to the model, all that was published and every
stored file are the same to the letter. For the character Ron, the few things that
leave_out below names are not compared. What the new code does otherwise on purpose is
taken back for the comparison; as_before in drive.py names it. The runs are kept in measure/core_compare/runs,
which git ignores. They see an empty memory: the folders of Jill and of hogsworth2 are
hidden from them, and they can write only to their own folder.
"""
import difflib
import filecmp
import json
import os
import shutil
import subprocess
import sys
import tempfile
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

HERE, ROOT = Path(__file__).resolve().parent, Path(__file__).resolve().parents[2]
RUNS = HERE / 'runs'
#: Lives that are nobody's test material.
HIDDEN = ('jill_chat', 'hogsworth2', 'hogsworth1', 'draconia_chat')


def drive(script: str, code: str, mode: str, name: str = '') -> Path:
    out = RUNS / f'{script}-{code}-{name or mode}'
    shutil.rmtree(out, ignore_errors=True)
    (out / 'world').mkdir(parents=True)
    # Every run sees its files under one path, so that the path does not differ.
    seat = Path('/tmp/core_compare')
    recording = RUNS / f'{script}-old-record' / 'answers.jsonl'
    python = ROOT / 'zenoh_venv/bin/python'
    command = ['bwrap', '--ro-bind', '/', '/', '--dev', '/dev', '--proc', '/proc', '--tmpfs', '/tmp', '--bind', str(out), str(seat),
               *(x for w in HIDDEN if (ROOT / 'scenarios' / w).exists() for x in ('--tmpfs', str(ROOT / 'scenarios' / w))),
               # Importing the launcher opens its log file.
               '--tmpfs', str(ROOT / 'logs'),
               *(['--ro-bind', str(recording), '/tmp/answers.jsonl'] if mode == 'replay' else []),
               '--chdir', str(ROOT / 'src'), '--die-with-parent',
               '--setenv', 'ANSWERS', '/tmp/answers.jsonl', '--setenv', 'HF_HUB_OFFLINE', '1', '--setenv', 'PYTHONHASHSEED', '0',
               '--setenv', 'CUDA_VISIBLE_DEVICES', '', '--setenv', 'OMP_NUM_THREADS', '4', '--setenv', 'PYTHONDONTWRITEBYTECODE', '1', '--setenv', 'TZ', 'America/Los_Angeles',
               str(python), '-X', 'faulthandler', str(HERE / 'drive.py'), script, code, mode, str(seat / 'world'), str(seat)]
    with open(out / 'log.txt', 'w') as log:
        done = subprocess.run(command, stdout=log, stderr=subprocess.STDOUT)
    print(f'{out.name}: ' + ((out / 'log.txt').read_text().strip().splitlines() or ['said nothing'])[-1])
    if done.returncode:
        raise SystemExit(f'It stopped with {done.returncode}: see {out / "log.txt"}')
    return out


def lines(file: Path) -> list:
    return [json.loads(ln) for ln in file.read_text().splitlines()] if file.exists() else []


def leave_out(world: Path) -> None:
    """Takes from a character's stored files what the old code keeps there and the new
    code does not: things of the assistant that no character is shown. It is
    the version of the code and which game worlds run, in the record of each turn
    and in a file; two collections that are always empty; and the terminal's
    command that says which code the assistant is to read."""
    for f in world.glob('wires.txt'):
        f.write_text('\n'.join(ln for ln in f.read_text().splitlines() if '/control/external_repo' not in ln))
    for f in world.glob('*/memory/substrate_marker.json'):
        f.unlink()
    for f in world.glob('*/memory/reasoning_trace.jsonl'):
        rows = [{k: v for k, v in r.items() if k not in ('substrate_line', 'embodiment_line')} for r in lines(f)]
        f.write_text(''.join(json.dumps(r, ensure_ascii=False) + '\n' for r in rows))
    for f in world.glob('resources/*/resources.json'):
        d = json.loads(f.read_text())
        kept = {k: c for k, c in d['collection_instances'].items()
                if c['properties']['content'] or c['properties'].get('collection_name') not in ('user_concerns', 'agent_threads')}
        d['collection_counter'] -= len(d['collection_instances']) - len(kept)
        d['collection_instances'] = kept
        f.write_text(json.dumps(d))


def differs(a: Path, b: Path, known: bool = False) -> list:
    """What is not the same in two runs, in words. With `known`, without what
    leave_out names."""
    if known:
        with tempfile.TemporaryDirectory() as t:
            two = [Path(shutil.copytree(r, Path(t) / r.name)) for r in (a, b)]
            for r in two:
                leave_out(r / 'world')
            return differs(*two)
    out = []
    for name in ('requests.jsonl', 'published.jsonl'):
        x, y = lines(a / name), lines(b / name)
        if len(x) != len(y):
            out.append(f'{name}: {len(x)} and {len(y)} entries')
        first = next(((p, q) for p, q in zip(x, y) if p != q), None)
        if first:
            show = [json.dumps(e, ensure_ascii=False, indent=1).replace('\\n', '\n').splitlines() for e in first]
            n = sum(p != q for p, q in zip(x, y))
            out.append(f'{name}: {n} entries differ. The first is number {x.index(first[0])}:\n'
                       + '\n'.join(list(difflib.unified_diff(*show, 'recorded', 'now', lineterm='', n=1))[:40]))
    files = [{p.relative_to(r / 'world') for p in (r / 'world').rglob('*') if p.is_file()} for r in (a, b)]
    out += [f'file only in one: {p}' for p in sorted(files[0] ^ files[1])]
    changed = [p for p in sorted(files[0] & files[1]) if not filecmp.cmp(a / 'world' / p, b / 'world' / p, shallow=False)]
    return out + [f'file differs: {p}' for p in changed]


def check(script: str) -> bool:
    kept = RUNS / f'{script}-old-record'
    mode = 'replay' if kept.exists() else 'drill'
    with ThreadPoolExecutor(2) as ex:
        old, new = ex.map(lambda code: drive(script, code, mode), ('old', 'new'))
    if mode == 'replay':
        off = differs(kept, old)
        print(f'{script}: the old code repeats its recording ' + ('to the letter.' if not off else 'NOT exactly:\n' + '\n'.join(off)))
    known = script.startswith('ron')
    found = differs(old, new, known)
    if found:
        print(f'{script}: old and new DIFFER\n' + '\n'.join(found))
        return False
    stored = sum(1 for p in (new / 'world').rglob('*') if p.is_file())
    print(f'{script}: old and new are the same to the letter: {len(lines(new / "requests.jsonl"))} requests to the model, '
          f'{len(lines(new / "published.jsonl"))} messages published, {stored} stored files.'
          + (' Left out is what leave_out in this file names.' if known else ''))
    return not (mode == 'replay' and off)


def free(script: str) -> None:
    """Old and new, each once more with the real model. The answers now differ by
    chance, so this only counts; the recording is a second run of the old code, and
    shows how much two runs of the same code differ."""
    with ThreadPoolExecutor(2) as ex:
        list(ex.map(lambda code: drive(script, code, 'record', 'free'), ('old', 'new')))
    count(script)


def count(script: str) -> None:
    for run in (RUNS / f'{script}-{x}' for x in ('old-record', 'old-free', 'new-free')):
        turns, ends, sizes = [], {}, []
        for f in run.glob('world/*/memory/reasoning_trace.jsonl'):
            turns = [[str(m.get('tool')) for m in (r.get('tool_meta') or {}).values()] for r in lines(f)]
        for f in run.glob('world/resources/*/resources.json'):
            for n in json.loads(f.read_text())['note_instances'].values():
                p = n.get('properties') or {}
                if p.get('kind') == 'agent_concern':
                    k = ('given' if p.get('seed') else 'made', p.get('status'), 'fired' if p.get('last_fired_at') else 'never fired')
                    ends[k] = ends.get(k, 0) + 1
        sizes = sorted(len(json.dumps(r['body'])) for r in lines(run / 'requests.jsonl') if 'response_format' in r['body'])
        used = {}
        for t in turns:
            for tool in t:
                used[tool] = used.get(tool, 0) + 1
        print(f'{run.name}: {len(turns)} turns; tools {dict(sorted(used.items()))}; concerns {ends}; '
              f'{len(sizes)} steps, prompt of the middle one {sizes[len(sizes) // 2]} characters, the longest {sizes[-1]}')


def main() -> None:
    if len(sys.argv) < 2 or sys.argv[1] not in ('record', 'check', 'free') or (sys.argv[1] in ('record', 'free') and len(sys.argv) < 3):
        raise SystemExit(__doc__)
    if sys.argv[1] == 'record':
        drive(sys.argv[2], 'old', 'record')
        return
    if sys.argv[1] == 'free':
        free(sys.argv[2])
        return
    with ThreadPoolExecutor(4) as ex:
        good = list(ex.map(check, sys.argv[2:] or ('jill', 'ron', 'jill_drill', 'ron_drill')))
    raise SystemExit(0 if all(good) else 1)


if __name__ == '__main__':
    main()
