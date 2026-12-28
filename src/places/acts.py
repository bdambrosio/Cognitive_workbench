"""How an act is settled and how long it takes the one who does it."""
import logging
import time
from datetime import datetime

logger = logging.getLogger(__name__)

#: The longest one act keeps a person, in seconds.
LONGEST = 45


def settle(world, backend, name: str, do: str, say: str, at, private) -> tuple:
    """Ask what comes of an act and enter that. The answer, and when it began.
    People's answers are worked out at the same time, and nobody waits for
    another's. (In a queue each of five waited about 50 seconds: rehearsals,
    2026-12-27.)"""
    began = time.monotonic()
    for last in (False, True):
        with world.lock('-files'):
            then = world.record()
        a = world.what_comes_of(backend, name, do, say, then, at or datetime.now())
        with world.lock():
            if _fits(world, name, a, then, world.record()) or last:
                world.enter(name, say, private, a, at)
                return a, began


def _fits(world, name: str, a: dict, then: list, now: list) -> bool:
    """Put into the answer who came to `name` and who left while it was worked
    out. Who came takes in nothing of it, and who left nothing either. False if
    `name` goes to others and their company has changed: it is asked again."""
    old, new, near = set(world.with_(name, then)), set(world.with_(name, now)), set(a['near'])
    goes = near != old and f"{str(a['place']).strip()}, {str(a['at']).strip()}" != world.where(then)[name]
    if goes:
        return all(set(world.with_(p, then)) == set(world.with_(p, now)) for p in near - old)
    left = old - new
    a['near'] = [p for p in world.start if p in (near - left) | (new - old)]
    for h in a['happened'] + a['answers']:
        h['who'] = [p for p in h['who'] if p not in left]
    if 'words' in a:
        a['words']['heard_by'] = [p for p in a['words']['heard_by'] if p not in left]
    return True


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
