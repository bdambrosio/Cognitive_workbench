"""Reading one turn from a character's reasoning_trace.jsonl."""
import re

from utils.json_utils import repair_json_string

_ITER = re.compile(r'^--- iter (\d+) ---\n', re.M)


def steps(turn: dict) -> list:
    """Each step's action, as a dict, and what came back."""
    parts = _ITER.split(turn.get('working_log') or '')[1:]
    out = []
    for body in parts[1::2]:
        raw, _, back = body.partition('\n$step')
        raw = raw.removeprefix('ACTION: ').strip()
        # Read as the loop reads it. A reply it could not use is in the record
        # too, and need not be a JSON object.
        action = repair_json_string(raw)
        if not isinstance(action, dict):
            action = {'action': raw}
        out.append((action, ('$step' + back).strip() if back else ''))
    return out
