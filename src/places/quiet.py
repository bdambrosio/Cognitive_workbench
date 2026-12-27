#!/usr/bin/env python3
"""Remind Bruce, as director, when nobody has met for three days.

Run once a day by the user timer places-quiet.timer. One desktop popup: how
long it has been, and nothing about who did what. It suggests no event; what
happens, if anything, is his to decide.
"""
import subprocess
import sys
from datetime import datetime, timedelta
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from places.places import Places   # noqa: E402

QUIET = timedelta(days=3)


def reminder(world: Places, now: datetime) -> str:
    """The text for the popup, or '' if there is nothing to say."""
    record = world.record()
    if not record:
        return ''
    met = [ln for ln in record if len(ln['who']) > 1] or record[:1]
    since = now - datetime.fromisoformat(met[-1]['time'])
    if since < QUIET:
        return ''
    return (f'Nobody has met anybody in the places for {since.days} days. To make something '
            'happen, run src/places/bruce.py and type /happens and what it is. Or leave it.')


if __name__ == '__main__':
    text = reminder(Places(), datetime.now())
    if text:
        subprocess.run(['notify-send', '-a', 'The places', 'It has been quiet', text], check=True)
    print(text or 'nothing to say')
