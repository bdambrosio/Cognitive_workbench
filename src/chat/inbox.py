"""The chat loop's inbox: one queue, in which a person's message is taken
before anything else that is waiting.

Before 2026-11-27 the inbox was first-in-first-out, so a message from Bruce
waited behind any tick, sensor report or background wake-up that was queued
ahead of it. Within each of the two groups the order is still arrival order.
Agreed with Jill, 2026-11-27.
"""
import queue
import threading
import time
from collections import deque
from typing import Any, Deque, Dict, Iterable, Optional


class PersonFirstInbox:
    """`put`, `get(timeout=)`, `qsize` and `empty` behave as on
    `queue.Queue`, except for the order `get` returns messages in."""

    def __init__(self, human_sources: Iterable[str]):
        self._human = frozenset(human_sources)
        self._first: Deque[Dict[str, Any]] = deque()   # shutdown, then people
        self._rest: Deque[Dict[str, Any]] = deque()
        self._people = 0
        self._cond = threading.Condition()

    def _is_person(self, msg: Dict[str, Any]) -> bool:
        return (msg.get('kind', 'user') == 'user'
                and msg.get('source', 'User') in self._human)

    def put(self, msg: Dict[str, Any]) -> None:
        with self._cond:
            if msg.get('__shutdown__'):
                self._first.appendleft(msg)
            elif self._is_person(msg):
                self._first.append(msg)
                self._people += 1
            else:
                self._rest.append(msg)
            self._cond.notify()

    def get(self, timeout: Optional[float] = None) -> Dict[str, Any]:
        end = None if timeout is None else time.monotonic() + timeout
        with self._cond:
            while not self._first and not self._rest:
                left = None if end is None else end - time.monotonic()
                if left is not None and left <= 0:
                    raise queue.Empty
                self._cond.wait(left)
            if self._first:
                msg = self._first.popleft()
                if not msg.get('__shutdown__'):
                    self._people -= 1
                return msg
            return self._rest.popleft()

    def person_waiting(self) -> bool:
        """True while a person's message is queued and not yet taken."""
        with self._cond:
            return self._people > 0

    def qsize(self) -> int:
        with self._cond:
            return len(self._first) + len(self._rest)

    def empty(self) -> bool:
        return self.qsize() == 0
