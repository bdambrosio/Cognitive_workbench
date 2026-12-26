"""Find the numbers in a text that do not appear in the material it cites.

This compares numbers only. It catches a number that was invented or
miscopied. It does not catch a number that is in the material and is given
the wrong meaning.
"""
from __future__ import annotations

import re
from typing import Iterable, List, Set, Tuple

_DATE = re.compile(r"\b\d{4}-\d{2}-\d{2}\b")
# Numbers that are labels: a list marker at the start of a line, and a
# reference to a run or a notebook entry.
_LABEL = re.compile(r"(?m)^\s*(?:#+\s*)?\d+[.)]\s|\b(?:runs?|entry|entries)[ -]\d+"
                    r"(?:(?:, | and |, and )\d+)*", re.I)
# A number standing on its own: not part of a name (GPT-5.4, v2, #123), a
# path or a version (1.2.3).
_CLAIMED = re.compile(r"(?<![\w.,#])(?<![A-Za-z][-/])(\d{1,3}(?:,\d{3})++|\d++)(\.\d++)?+"
                      r"([kKM](?!\w))?+(\s?%)?+(?!\w|\.\d|[-/][A-Za-z])")
_PRESENT = re.compile(r"(?<![A-Za-z_])(\d{1,3}(?:,\d{3})+(?!\d)|\d+)(\.\d+)?(e[+-]?\d+)?", re.I)
_SCALE = {"k": 1e3, "K": 1e3, "M": 1e6}


def claimed(text: str) -> List[Tuple[str, float, float, bool]]:
    """(as written, value, half of its last decimal place, is a percentage)"""
    text = _LABEL.sub(" ", _DATE.sub(" ", text))
    out = []
    for m in _CLAIMED.finditer(text):
        scale = _SCALE.get(m[3] or "", 1.0)
        value = float(m[1].replace(",", "") + (m[2] or "")) * scale
        half = 0.5 * 10.0 ** -(len(m[2]) - 1 if m[2] else 0) * scale
        out.append((m[0].strip(), value, half, bool(m[4])))
    return out


def present(texts: Iterable[str]) -> Set[float]:
    found: Set[float] = set()
    for text in texts:
        for m in _PRESENT.finditer(text):
            found.add(float(m[1].replace(",", "") + (m[2] or "") + (m[3] or "")))
    return found


def missing(text: str, texts: Iterable[str]) -> List[str]:
    """The numbers in `text`, as written, that match nothing in `texts`.
    A number matches one that rounds to it; a percentage also matches the
    same value written as a fraction."""
    have = present(texts)
    out: List[str] = []
    for written, value, half, percent in claimed(text):
        slack = half * (1 + 1e-9)
        if not any(abs(v - value) <= slack or (percent and abs(v * 100 - value) <= slack)
                   for v in have) and written not in out:
            out.append(written)
    return out
