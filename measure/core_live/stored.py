#!/usr/bin/env python3
"""stored.py WORLD: how much each person of a test world has stored: turns,
memories, what is on their mind, views of others, things settled, calendar.
Counts only. Run it before and after a switch of the code: nothing may shrink
that no one retired."""
import json
import sys
from collections import Counter
from pathlib import Path

import yaml

WORLD = Path(__file__).resolve().parents[2] / 'scenarios' / sys.argv[1]
if not WORLD.name.startswith(('test_', 'term1', 'rehearsal1', 'dress1')):
    raise SystemExit('only a test world')
for name in json.loads((WORLD / 'world/people.json').read_text())['people']:
    memory, store = WORLD / name / 'memory', WORLD / 'resources' / name / 'resources.json'
    if not store.exists():
        continue
    trace = memory / 'reasoning_trace.jsonl'
    notes = json.loads(store.read_text())
    kinds = Counter()
    for n in notes['note_instances'].values():
        p = n['properties']
        status = p.get('status')
        kinds[str(p.get('kind') or p.get('note_name') or 'other').split(':seed')[0] + (f' {status}' if status not in (None, 'active') else '')] += 1
    views = {f.name: len(f.read_text()) for f in memory.glob('*_state_*.txt')}
    calendar = memory / 'calendar.yaml'
    print(f"{name}: turns {len(trace.read_text().splitlines()) if trace.exists() else 0}, "
          f"settled to {(memory / 'settled.json').read_text() if (memory / 'settled.json').exists() else '-'}, "
          f"calendar {len(yaml.safe_load(calendar.read_text()) or []) if calendar.exists() else 0}, "
          f"view and agreement files {len(views)} ({sum(views.values())} characters), {dict(sorted(kinds.items()))}")
