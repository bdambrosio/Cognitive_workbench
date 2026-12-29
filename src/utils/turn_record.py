"""Reading one turn from a character's reasoning_trace.jsonl."""
import json
import re

_ITER = re.compile(r'^--- iter (\d+) ---\n', re.M)


def steps(turn: dict) -> list:
    """Each step's action, as a dict, and what came back."""
    parts = _ITER.split(turn.get('working_log') or '')[1:]
    out = []
    for body in parts[1::2]:
        raw, _, back = body.partition('\n$step')
        raw = raw.removeprefix('ACTION: ').strip()
        try:
            action = json.loads(raw)
        except json.JSONDecodeError:
            action = {'action': raw}
        out.append((action, ('$step' + back).strip() if back else ''))
    return out
