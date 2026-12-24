#!/usr/bin/env python3
"""
Desktop popups for messages a chat-mode character sends unprompted.

Standalone subprocess, like telegram_bridge.py; the launcher starts it with
--popups. It subscribes to cognitive/{character}/action and calls notify-send.
The CLI shows every message in full whatever this process does.

The rule, agreed between Jill and Claude on 2026-12-24 (docs/proposals/
2026-12-24-desktop-popups.md):

  what started the turn          popup
  PV battery check, a finished   always, with the start of the message; the
    dispatch                     character's `popup` field is ignored
  a reminder                     the start of the message, unless `popup` is
                                   "suppress" (no popup)
  any other scheduled item, a    the label alone, unless `popup` is
    concern, a sensor              "suppress" (no popup) or
                                   "text" (the start of the message too)
  a person or another agent      never

A finished dispatch's result can reach the character in a turn something else
started. That turn keeps its own row, except that "suppress" then shows the
label alone.

A silent turn publishes no message, so it gets no popup.
"""

from __future__ import annotations

import argparse
import html
import json
import logging
import signal
import subprocess
import sys
import threading
from pathlib import Path
from typing import Any, Dict, NamedTuple, Optional

import zenoh

from utils.zenoh_utils import make_localhost_config

logger = logging.getLogger("desktop_popups")

# The part before the first colon of a message's `trigger`, which the chat
# loop writes when nobody asked for the turn. A turn someone sent carries the
# sender's name there instead ("User", "Claude", "User@telegram:Bruce").
UNPROMPTED = ("concern", "schedule", "dispatch", "reminder", "sensor")

# The exact trigger of the PV check: "schedule: " and the item's `text` in the
# character's schedule.yaml. If the item is renamed there, rename it here;
# until then it is treated like any other scheduled item.
PV_TRIGGER = "schedule: PV battery check"

LABEL_CHARS = 100
TEXT_CHARS = 200


class Popup(NamedTuple):
    label: str
    text: str       # empty when only the label is shown
    urgent: bool    # stays on screen until dismissed


def _short(text: Any, limit: int) -> str:
    line = " ".join(str(text or "").split())
    return line if len(line) <= limit else line[:limit - 1] + "…"


def popup_for(message: Dict[str, Any]) -> Optional[Popup]:
    """The popup a published message gets, or None."""
    if message.get("type") != "say":
        return None
    trigger = str(message.get("trigger") or "")
    kind, colon, _ = trigger.partition(":")
    if not colon or kind not in UNPROMPTED:
        return None
    label = _short(trigger, LABEL_CHARS)
    text = _short(message.get("text"), TEXT_CHARS)
    if trigger == PV_TRIGGER:
        return Popup(label, text, urgent=True)
    if kind == "dispatch":
        return Popup(label, text, urgent=False)
    choice = message.get("popup")
    if choice == "suppress":
        return Popup(label, "", urgent=False) if message.get("dispatch_result") else None
    show_text = choice == "text" or kind == "reminder"
    return Popup(label, text if show_text else "", urgent=False)


class Notifier:
    def __init__(self, character: str):
        self.character = character
        # trigger -> id of its last popup, so that a new popup replaces the
        # earlier one from the same source and no other.
        self._shown: Dict[str, str] = {}

    def on_action(self, sample: Any) -> None:
        try:
            message = json.loads(bytes(sample.payload).decode("utf-8"))
            popup = popup_for(message)
        except Exception as e:
            logger.warning(f"message not readable: {e}")
            return
        if popup is not None:
            self.show(str(message["trigger"]), popup)

    def show(self, trigger: str, popup: Popup) -> None:
        cmd = ["notify-send", "--print-id", f"--app-name={self.character}",
               f"--urgency={'critical' if popup.urgent else 'normal'}"]
        if trigger in self._shown:
            cmd.append(f"--replace-id={self._shown[trigger]}")
        # notify-send reads the body as markup and expands backslash escapes
        # in it, so both are escaped; it does neither to the title. "--" keeps
        # a message that starts with a dash from being read as an option.
        body = html.escape(popup.text, quote=False).replace("\\", "\\\\")
        cmd += ["--", popup.label, body]
        try:
            done = subprocess.run(cmd, capture_output=True, text=True, timeout=10)
        except Exception as e:
            logger.warning(f"notify-send did not run for {trigger!r}: {e}")
            return
        if done.returncode != 0:
            logger.warning(f"notify-send failed for {trigger!r}: {done.stderr.strip()}")
            return
        self._shown[trigger] = done.stdout.strip()
        logger.info(f"popup for {trigger!r} ({'text' if popup.text else 'label only'})")


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--character", default="Jill",
                    help="character name (matches cognitive/<name>/action)")
    args = ap.parse_args()

    log_dir = Path(__file__).resolve().parent.parent / "logs"
    log_dir.mkdir(parents=True, exist_ok=True)
    logging.basicConfig(
        level=logging.INFO,
        format="%(asctime)s - %(name)s - %(levelname)s - %(message)s",
        handlers=[logging.FileHandler(log_dir / "desktop_popups.log")])

    stop = threading.Event()
    for sig in (signal.SIGTERM, signal.SIGINT):
        signal.signal(sig, lambda *_: stop.set())

    notifier = Notifier(args.character)
    session = zenoh.open(make_localhost_config())
    subscriber = session.declare_subscriber(
        f"cognitive/{args.character}/action", notifier.on_action)
    logger.info(f"listening for {args.character}")
    try:
        stop.wait()
    finally:
        subscriber.undeclare()
        session.close()
        logger.info("stopped")


if __name__ == "__main__":
    sys.exit(main())
