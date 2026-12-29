"""Collect one frame per sensor without holding a lock during point processing."""

from collections import deque
from math import isfinite
from threading import Lock


class SensorBuffer:
    def __init__(self, names, capacity=50):
        self._lock = Lock()
        self._queues = {name: deque(maxlen=capacity) for name in names}
        if not self._queues or capacity < 1:
            raise ValueError("Expected sensors and positive capacity")

    def add(self, name, timestamp, message):
        if not isfinite(timestamp):
            raise ValueError("Invalid sensor timestamp")
        with self._lock:
            self._queues[name].append((timestamp, message))

    def take(self):
        """Pick the newest timestamp per channel, nearest to the global latest time.

        Messages can arrive out of timestamp order. Equal stamps prefer the
        most recent arrival. Preserve partial batches until every sensor reports.
        """
        with self._lock:
            if not all(self._queues.values()):
                return None
            batch = {
                name: max(reversed(q), key=lambda item: item[0])
                for name, q in self._queues.items()
            }
            for queue in self._queues.values():
                queue.clear()
            return batch
