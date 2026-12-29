"""Two questions put to the local model about an approach or a report: would
it give the person the answer they asked for, and is what it proposes allowed.

Neither question is asked by the reviewer, which tests whether findings and
figures hold. One reading finds only some of the faults: on a design with
known faults, the first question found the main one in 3 runs of 4 and the
second in 1 of 4 (2026-12-28). So each is asked three times and the answers
are merged.
"""
from __future__ import annotations

import logging
import re
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from typing import Tuple

logger = logging.getLogger("research")

METHOD = Path(__file__).resolve().parent / "method"
TIMES, TOKENS = 3, 16384

MERGE = """Below are several separate checks of one text. Merge the problems they name into one list
of at most six, most important first. Where two checks name the same problem, write it once.
Always keep a problem that says something is not allowed or needs permission. Give each in at
most three sentences, in plain words, with the words of the text that show it, and end it with
how many of the checks named it, for example "(2 of 6)". Add nothing of your own. Reply with the
list alone, or with the one word NONE if no check names a problem.

"""


def doubts(assignment: str, text: str, backend) -> Tuple[bool, str]:
    """(whether a problem was named, the merged list or why there is none)."""
    def ask(prompt: str) -> str:
        return (backend.chat([{"role": "user", "content": prompt}], max_tokens=TOKENS,
                             reasoning_effort="low") or "").strip()

    def check(name: str) -> str:
        try:
            answer = ask(f"{(METHOD / name).read_text()}\n\n# The assignment\n\n{assignment}"
                         f"\n\n# The text\n\n{text}")
        except Exception as e:                                   # noqa: BLE001
            logger.warning("%s: the check failed: %s", name, e)
            return ""
        # The form asked for: a last heading PROBLEMS, then the list or NONE.
        heads = list(re.finditer(r"^[\W\d]*(?:PROBLEMS\b(?: FOUND)?|(?i:problems)\W*$)",
                                 answer, re.M))
        if not heads:
            logger.warning("%s: the check gave no PROBLEMS heading", name)
        return answer[heads[-1].end():].strip(" \n*#:") if heads else ""

    names = ["FIT.md", "RULES.md"] * TIMES
    with ThreadPoolExecutor(len(names)) as pool:
        answers = [a for a in pool.map(check, names) if a]
    if not answers:
        return False, "The local model's check could not be made."
    def none(answer: str) -> bool:
        return answer.strip(" .*").upper() == "NONE"

    found = [a for a in answers if not none(a)]
    made = f"{len(answers)} of {len(names)} checks were made."
    nothing = False, f"The local model's checks named no problem. {made}"
    if not found:
        return nothing
    joined = "\n\n".join(f"--- Check {n}\n{a}" for n, a in enumerate(found, 1))
    try:
        merged = ask(MERGE + f"There were {len(answers)} checks; {len(answers) - len(found)} "
                             f"named no problem.\n\n{joined}")
    except Exception as e:                                       # noqa: BLE001
        logger.warning("merging the checks failed: %s", e)
        merged = ""
    if none(merged):
        return nothing
    return True, f"{merged or joined}\n\n{made}"
