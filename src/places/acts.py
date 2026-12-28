"""What the model answers when somebody acts, and how long the act takes them."""
import logging
import time

logger = logging.getLogger(__name__)

#: The longest one act keeps a person, in seconds.
LONGEST = 45


def what_comes_of(world, backend, name: str, private, record: list, instruction: str, blocks: list, check) -> dict:
    """The model's answer to an act. First without thinking, which is several
    times quicker. That stands only if all was open, everyone there took it in
    and nobody came or went: without thinking the model let people notice what
    was hidden from them (rehearsals, 2026-12-27)."""
    from places.places import _PROMPTS
    here = {name, *world.with_(name, record)}
    if not private:
        a = world._ask(backend, f"{instruction}\n\n{_PROMPTS['quick'].replace('<<name>>', name)}", blocks, check, 'none')
        groups = [a['near'], *(h['who'] for h in a['happened']), *([a['words']['heard_by']] if 'words' in a else [])]
        if a.get('open') is True and all({name, *g} == here for g in groups):
            return a
    return world._ask(backend, instruction, blocks, check)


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
