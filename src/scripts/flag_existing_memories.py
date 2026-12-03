#!/usr/bin/env python3
"""One-time pass: run the contradiction check over memories already stored.

The check in chat/memories.py (`_flag_contradictions`) runs when a memory
is written, so memories stored before it shipped were never compared.
This pass compares each live memory, oldest first, with the live memories
written before it, exactly as the write-time check would have, and flags
the ones it may correct. It only flags: nothing is superseded, retired or
hidden. Agreed with Jill 2026-12-03, to run before the trial starts.

Run with the agent DOWN when applying: it saves the whole store, so a
concurrent write by the running agent would be lost.

Usage (from the repository root, with zenoh_venv/bin/python3):
    src/scripts/flag_existing_memories.py --out flags.jsonl            # dry run
    src/scripts/flag_existing_memories.py --out flags.jsonl --apply    # writes

The dry run makes the same model calls and writes only the --out report.
The model's answers vary between runs, so an applied run can differ from
the dry run it follows. Undo: each applied flag is logged to memories.jsonl
as a `flagged` event with trigger 'one-time pass'; clearing `flagged_by`
and `flagged_at` on those notes undoes it.
"""

import argparse
import json
import os
import sys
import threading
from pathlib import Path

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))

import yaml  # noqa: E402

from chat.chat_loop import ChatLoop  # noqa: E402
from chat.memories import memory_is_live  # noqa: E402
from infospace_resource_manager import InfospaceResourceManager  # noqa: E402


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    ap.add_argument('--scenario', default='scenarios/jill-chat.yaml')
    ap.add_argument('--world', default='jill_chat')
    ap.add_argument('--character', default='Jill')
    ap.add_argument('--out', required=True, help='report of flagged pairs (jsonl)')
    ap.add_argument('--apply', action='store_true', help='save the flags to the store')
    a = ap.parse_args()

    cfg = yaml.safe_load(open(a.scenario))
    char_cfg = (cfg.get('characters') or {}).get(a.character) or {}
    mgr = InfospaceResourceManager(a.world, world_config={'world_name': a.world},
                                   agent_name=a.character)
    if not mgr.load_from_file():
        print('ERROR: the store did not load; nothing done', file=sys.stderr)
        return 1
    mem_cid = next((cid for cid, r in mgr.resource_registry.items()
                    if cid.startswith('Collection_')
                    and (r.get('properties') or {}).get('collection_name') == 'memories'), None)
    if not mem_cid:
        print('ERROR: no memories collection', file=sys.stderr)
        return 1
    mgr.index_collection(a.character, mem_cid, index_type='semantic')

    loop = object.__new__(ChatLoop)
    loop.character_name = a.character
    loop.config = {'llm_config': char_cfg.get('llm_config') or cfg.get('llm_config') or {},
                   'world_config': {'world_name': a.world}}
    loop.backend = loop._make_backend()
    loop.resource_manager = mgr
    loop._memories_collection_id = mem_cid
    loop._faiss_lock = threading.Lock()
    memory_dir = Path('scenarios') / a.world / a.character / 'memory'
    loop._memory_dir = lambda: memory_dir
    events = []
    if not a.apply:
        loop._write_memory_event = events.append
    else:
        real = loop._write_memory_event
        loop._write_memory_event = lambda e: real({**e, 'trigger': 'one-time pass'})

    live = []
    for nid in (mgr.resource_registry.get(mem_cid, {}).get('properties') or {}).get('content') or []:
        p = (mgr.get_resource(nid) or {}).get('properties') or {}
        if p.get('kind') == 'memory' and memory_is_live(p):
            live.append((str(p.get('created_at') or ''), nid, str(p.get('content') or ''),
                         str(p.get('entity') or '')))
    live.sort()
    n_flags = 0
    with open(a.out, 'w') as out:
        for i, (created, nid, text, entity) in enumerate(live, 1):
            for old in loop._flag_contradictions(nid, text, entity, before=created):
                op = (mgr.get_resource(old) or {}).get('properties') or {}
                out.write(json.dumps({'old_id': old, 'old_text': op.get('content'),
                                      'old_entity': op.get('entity'), 'new_id': nid,
                                      'new_text': text, 'new_entity': entity}) + '\n')
                n_flags += 1
            if i % 100 == 0:
                print(f'{i}/{len(live)} memories, {n_flags} flags', file=sys.stderr)
    print(f'{len(live)} memories compared, {n_flags} flags -> {a.out}'
          + ('' if a.apply else ' (dry run: store not saved)'))
    if a.apply and not mgr.save_to_file():
        print('ERROR: save failed', file=sys.stderr)
        return 1
    return 0


if __name__ == '__main__':
    sys.exit(main())
