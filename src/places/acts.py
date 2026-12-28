"""How an act is settled and how long it takes the one who does it."""
import logging
import time
from datetime import datetime

logger = logging.getLogger(__name__)

#: The longest one act keeps a person, in seconds.
LONGEST = 45


def settle(world, backend, name: str, do: str, say: str, at, private) -> tuple:
    """Ask what comes of an act and enter that. The answer, and when it began.
    People's answers are worked out at the same time. One is entered only if
    the company it was given for is still so; the third time nobody else can
    enter anything meanwhile. (In a queue each of five waited about 50 seconds:
    rehearsals, 2026-12-27.)"""
    began = time.monotonic()
    for _ in range(2):
        with world.lock('-files'):
            record = world.record()
        a = world.what_comes_of(backend, name, do, say, record, at or datetime.now())
        with world.lock():
            if not _company_changed(world, name, a, record, world.record()):
                world.enter(name, say, private, a, at)
                return a, began
    with world.lock():
        a = world.what_comes_of(backend, name, do, say, world.record(), at or datetime.now())
        world.enter(name, say, private, a, at)
    return a, began


def _company_changed(world, name: str, a: dict, then: list, now: list) -> bool:
    """Whether somebody joined or left `name`, or those `name` goes to."""
    joins = set(a['near']) - set(world.with_(name, then))
    return any(set(world.with_(p, then)) != set(world.with_(p, now)) for p in {name, *joins})


def wait_out(answer: dict, began: float) -> None:
    """Return when the act is over for the person who did it. The time the
    world took to answer counts. Without this a remark of twenty seconds took
    none, five people did more than the world could keep up with, and each
    waited for the others (rehearsals, 2026-12-27)."""
    try:
        takes = float(answer.get('takes', 0))
    except (TypeError, ValueError):
        logger.warning('places: "takes" is not a number, so the act takes no time')
        return
    time.sleep(max(0.0, min(takes, LONGEST) - (time.monotonic() - began)))
