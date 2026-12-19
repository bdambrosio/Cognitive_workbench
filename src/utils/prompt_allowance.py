"""How many prompts Jill's run-prompts tool may still send to hosted models.

One whole number in one file. Bruce sets it from the CLI (`/prompts N`); the
tool lowers it by one for each prompt it sends to a hosted model and refuses
when a call would take it below zero. A missing or unreadable file means
zero, so nothing is sent to a hosted model until Bruce has set a number.

A count of prompts stands in for a spend limit: tracking the actual cost per
provider is more machinery than the limit is worth (Bruce, 2026-12-19).
"""

import json
import logging
from pathlib import Path

logger = logging.getLogger(__name__)

_PATH = Path("~/.cache/cognitive/run-prompts/allowance.json").expanduser()


def remaining() -> int:
    """Hosted prompts still allowed; 0 when none has been set."""
    try:
        return max(0, int(json.loads(_PATH.read_text())["remaining"]))
    except FileNotFoundError:
        return 0
    except Exception as e:
        logger.warning(f"prompt allowance unreadable, treated as 0: {e}")
        return 0


def set_remaining(n: int) -> None:
    """Replace the allowance with `n`. Raises if it cannot be written."""
    _PATH.parent.mkdir(parents=True, exist_ok=True)
    _PATH.write_text(json.dumps({"remaining": max(0, int(n))}))


def spend(n: int) -> bool:
    """Take `n` from the allowance. False, with nothing taken, when fewer
    than `n` remain or the new value cannot be written."""
    left = remaining()
    if n > left:
        return False
    try:
        set_remaining(left - n)
    except OSError as e:
        logger.warning(f"prompt allowance not written, call refused: {e}")
        return False
    return True
