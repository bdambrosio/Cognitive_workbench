#!/usr/bin/env python3
"""One-time retirement of memories that only record that something arrived.

Until 2026-12-06 reflection stored a memory after sensor turns on which the
agent said nothing. Most of those memories say only that a feed item or an
email arrived. This pass lists them for the agent to confirm, then retires
the confirmed ones. Proposal: docs/proposals/2026-12-06-no-arrival-memories.md.

Three steps, each a separate run from the repo root:

    list     python3 src/scripts/retire_arrival_memories.py --out FILE
             Reads the store and the trace, asks the agent's own model about
             each candidate, writes FILE (jsonl). Changes nothing, so it can
             run while the agent is up.
    apply    python3 src/scripts/retire_arrival_memories.py --apply IDS
             IDS is a text file of note ids, one per line: the ones the agent
             confirmed. Run with the agent DOWN: it edits resources.json
             directly, and a running agent would overwrite the edit or lose
             its own writes.
    undo     python3 src/scripts/retire_arrival_memories.py --undo
             Restores every memory this pass retired. Agent DOWN.

A candidate is a live memory written by the reflection of a sensor turn. The
sensor is found by looking up the memory's `source_turn_seq` in the trace,
not from the memory's text. That number is the turn current when the memory
was written, and reflection runs after its turn, so a few memories carry a
neighbouring turn's number; the model's verdict and the agent's confirmation
are what decide, not the lookup.

Nothing is deleted. A retired memory is not recalled; its note stays.
"""

import argparse
import json
import os
import sys
from pathlib import Path

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))

import yaml  # noqa: E402

from chat.chat_loop import ChatLoop, is_sensor_source  # noqa: E402
from chat.memories import apply_memory_state, memory_is_live  # noqa: E402
from utils.file_utils import append_jsonl, atomic_write_json  # noqa: E402

PASS = 'retire_arrival_memories'
REASON = ('records only that a feed item, an email or a sensor report '
          'arrived; one-time pass, confirmed by the agent')

_JUDGE_SYS = (
    "You sort memories that a chat agent stored after a sensor told it that "
    "something arrived (new items in a news feed, a new email, a report). "
    "Answer with exactly one word.\n\n"
    "arrival: the memory is a record that items arrived. It says that feed "
    "items, emails or reports came in, and gives no more about them than "
    "their titles, headlines, subjects, senders or dates. A list of "
    "headlines from a feed on some date is an arrival record, even though "
    "each headline carries some news.\n\n"
    "keep: the memory holds anything more than that. Examples: one item "
    "stated as a fact in its own right; what a message or article said "
    "beyond its title; something a person asked for "
    "or is waiting on; a decision the agent made about the item or about "
    "items of that kind; a fact about the user or the user's projects.\n\n"
    "When unsure, answer keep.")


def sensor_turns(trace_path: Path) -> dict:
    """turn_seq -> sensor source, for every sensor turn in the trace."""
    out = {}
    with open(trace_path, errors='replace') as f:
        for line in f:
            try:
                r = json.loads(line)
            except ValueError:
                continue
            if is_sensor_source(r.get('source')) and not r.get('autonomous'):
                out[str(r.get('turn_seq'))] = r['source']
    return out


def candidates(resources: dict, sensors: dict) -> list:
    out = []
    for nid, note in resources['note_instances'].items():
        p = note.get('properties') or {}
        if p.get('kind') != 'memory' or not memory_is_live(p):
            continue
        source = sensors.get(str(p.get('source_turn_seq')))
        if source:
            out.append({'note_id': nid, 'text': str(p.get('content') or ''),
                        'category': p.get('category'), 'source': source,
                        'created_at': str(p.get('created_at') or '')})
    out.sort(key=lambda c: c['created_at'])
    return out


def make_judge(scenario: str, character: str, world: str):
    """The agent's own model, through the same backend and sampling
    settings the agent uses."""
    cfg = yaml.safe_load(open(scenario))
    char_cfg = (cfg.get('characters') or {}).get(character) or {}
    loop = object.__new__(ChatLoop)
    loop.character_name = character
    loop.config = {'llm_config': char_cfg.get('llm_config') or cfg.get('llm_config') or {},
                   'world_config': {'world_name': world}}
    loop.backend = loop._make_backend()

    def judge(text: str) -> str:
        """'arrival', 'keep', or 'failed'. Only 'arrival' is listed for
        retirement."""
        res = loop._llm_generate(
            [{'role': 'system', 'content': _JUDGE_SYS},
             {'role': 'user', 'content': f"MEMORY:\n{text}\n\nOne word:"}],
            max_tokens=16, cot_profile='none', reasoning_effort='none')
        if not res.success:
            print(f"    ! judge call failed ({res.error}); not listed", file=sys.stderr)
            return 'failed'
        word = str(res.text or '').strip().strip('.`"\'*').lower()
        if word in ('arrival', 'keep'):
            return word
        print(f"    ! judge said {word[:40]!r}; not listed", file=sys.stderr)
        return 'failed'

    return judge


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    ap.add_argument('--scenario', default='scenarios/jill-chat.yaml')
    ap.add_argument('--world', default='jill_chat')
    ap.add_argument('--character', default='Jill')
    ap.add_argument('--out', help='list step: where to write the verdicts (jsonl)')
    ap.add_argument('--apply', metavar='IDS',
                    help='apply step: file of confirmed note ids, one per line')
    ap.add_argument('--undo', action='store_true',
                    help='restore every memory this pass retired')
    a = ap.parse_args()
    if sum(bool(x) for x in (a.out, a.apply, a.undo)) != 1:
        ap.error('give exactly one of --out, --apply, --undo')

    base = Path('scenarios') / a.world
    res_path = base / 'resources' / a.character / 'resources.json'
    mem_log = base / a.character / 'memory' / 'memories.jsonl'
    trace = base / a.character / 'memory' / 'reasoning_trace.jsonl'
    if not res_path.exists():
        print(f'ERROR: not found: {res_path}; run from the repo root', file=sys.stderr)
        return 1
    resources = json.loads(res_path.read_text())
    notes = resources['note_instances']

    if a.undo:
        # A retirement clears the memory's contradiction flag. The flag it
        # had is in the `before` of the event this pass logged, and is put
        # back.
        flags = {}
        if mem_log.exists():
            for line in mem_log.read_text().splitlines():
                try:
                    e = json.loads(line)
                except ValueError:
                    continue
                if e.get('trigger') == PASS and e.get('event') == 'retired':
                    before = e.get('before') if isinstance(e.get('before'), dict) else {}
                    flags[e.get('note_id')] = {k: before[k] for k in ('flagged_by', 'flagged_at')
                                               if k in before}
        events = []
        for nid, note in notes.items():
            p = note.get('properties') or {}
            if p.get('retired') and p.get('retired_reason') == REASON:
                events.append({**apply_memory_state(p, 'restore', reason=f'undo of {PASS}'),
                               'note_id': nid, 'trigger': PASS})
                p.update(flags.get(nid) or {})
        atomic_write_json(res_path, resources)
        for e in events:
            append_jsonl(mem_log, e, character=a.character)
        print(f'restored {len(events)} memories')
        return 0

    if a.apply:
        ids = [ln.strip() for ln in Path(a.apply).read_text().splitlines() if ln.strip()]
        events, skipped = [], []
        for nid in ids:
            p = (notes.get(nid) or {}).get('properties') or {}
            if p.get('kind') != 'memory' or not memory_is_live(p):
                skipped.append(nid)
                continue
            event = apply_memory_state(p, 'retire', reason=REASON)
            events.append({**event, 'note_id': nid, 'text': p.get('content'),
                           'trigger': PASS})
        atomic_write_json(res_path, resources)
        for e in events:
            append_jsonl(mem_log, e, character=a.character)
        print(f'retired {len(events)} memories; logged to {mem_log}')
        if skipped:
            print(f'skipped {len(skipped)} ids that are not live memories: '
                  + ', '.join(skipped))
        print(f'undo with: python3 src/scripts/{Path(__file__).name} --undo')
        return 0

    cands = candidates(resources, sensor_turns(trace))
    print(f'{len(cands)} live memories were written on sensor turns', file=sys.stderr)
    judge = make_judge(a.scenario, a.character, a.world)
    counts = {'arrival': 0, 'keep': 0, 'failed': 0}
    with open(a.out, 'w') as out:
        for i, c in enumerate(cands, 1):
            c['verdict'] = judge(c['text'])
            counts[c['verdict']] += 1
            out.write(json.dumps(c) + '\n')
            if i % 50 == 0:
                print(f'{i}/{len(cands)}: {counts}', file=sys.stderr)
    print(f"{counts['arrival']} arrival, {counts['keep']} keep, "
          f"{counts['failed']} not judged -> {a.out}")
    return 0


if __name__ == '__main__':
    sys.exit(main())
