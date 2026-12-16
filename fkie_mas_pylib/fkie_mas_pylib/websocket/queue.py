# ****************************************************************************
#
# Copyright (c) 2014-2024 Fraunhofer FKIE
# Author: Alexander Tiderko
# License: MIT
#
# ****************************************************************************

import threading
from collections import deque

from typing_extensions import override

from fkie_mas_pylib.logging.logging import Log


class Full(Exception):
    """Raised if the queue for a priority reached its maximal size."""


class QueueItem:
    """Queue entry with a payload and a priority (2 is the highest, 0 the lowest)."""

    def __init__(self, data: str | None, priority: int = 1):
        # data is None for the shutdown sentinel
        self.data = data
        self.priority = priority

    @override
    def __eq__(self, other: object) -> bool:
        if not isinstance(other, QueueItem):
            return False
        return self.priority == other.priority

    def __lt__(self, other: object) -> bool:
        if not isinstance(other, QueueItem):
            return False
        return self.priority < other.priority

    @override
    def __str__(self) -> str:
        return f"<QueueItem data={self.data}, priority={self.priority}/>"


class PQueue:
    def __init__(self, maxsize: int = 0, logger_name: str = "queue"):
        """
        :param int maxsize: The maximal queue length for each priority. No new items are added if this size is reached. Zero to disable the limit for each priority.
        :param str logger_name: the name of this priority queue used for logging or exceptions.
        """
        self._logger_name = logger_name
        self._cv = threading.Condition()
        self._maxsize = maxsize
        self._pq: dict[int, deque[QueueItem]] = {2: deque(), 1: deque(), 0: deque()}
        # priorities from the highest to the lowest
        self._idx = (2, 1, 0)

    def clear(self) -> None:
        """Remove all items from the queue."""
        Log.debug(f"Queue {self._logger_name}: clear queue")
        with self._cv:
            for queue in self._pq.values():
                queue.clear()

    def put(self, item: QueueItem) -> None:
        """
        Add an item to the queue.

        :raises Full: if the queue for the priority of the item is full
        :raises ValueError: if the priority is not 0, 1 or 2
        """
        if item.priority not in self._pq:
            raise ValueError(f"Queue `{self._logger_name}`: invalid priority {item.priority}, expected 0, 1 or 2")
        with self._cv:
            # check and insert under the same lock, otherwise the limit can be exceeded
            if self._maxsize > 0 and len(self._pq[item.priority]) >= self._maxsize:
                raise Full(f"Queue `{self._logger_name}` for priority {item.priority} is full")
            Log.debug(f"add {item}")
            self._pq[item.priority].append(item)
            self._cv.notify()

    def get(self, block: bool = True) -> QueueItem | None:
        """
        Return the oldest item with the highest priority.

        :param block: wait until an item is available. If False, None is returned for an empty queue.
        """
        with self._cv:
            if block:
                # wait_for repeats the check, so spurious wakeups do not return None
                _ = self._cv.wait_for(lambda: self.size() > 0)
            for priority in self._idx:
                if self._pq[priority]:
                    item = self._pq[priority].popleft()
                    Log.debug(f"Queue {self._logger_name}: get {item}")
                    return item
        return None

    def size(self, priority: int | None = None) -> int:
        """Return the number of items, optionally only for the given priority."""
        with self._cv:
            if priority is None:
                return sum(len(queue) for queue in self._pq.values())
            queue = self._pq.get(priority)
            return len(queue) if queue is not None else 0
