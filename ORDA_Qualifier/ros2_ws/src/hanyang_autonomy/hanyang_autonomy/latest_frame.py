"""A single pending sensor frame, with original stamp and bounded result age."""
from dataclasses import dataclass
from threading import Condition


@dataclass(frozen=True)
class Frame:
    message: object
    stamp_ns: int
    received_at: float


class LatestFrame:
    def __init__(self):
        self.condition = Condition()
        self.pending = None
        self.latest_stamp = -1
        self.closed = False
        self.replaced = 0

    def put(self, message, stamp_ns, now):
        with self.condition:
            if self.closed or stamp_ns <= self.latest_stamp:
                return False
            self.latest_stamp = stamp_ns
            self.replaced += self.pending is not None
            self.pending = Frame(message, stamp_ns, now)
            self.condition.notify()
            return True

    def take(self):
        with self.condition:
            self.condition.wait_for(lambda: self.closed or self.pending is not None)
            if self.closed:
                return None
            frame, self.pending = self.pending, None
            return frame

    def fresh(self, frame, now, max_age):
        with self.condition:
            return (not self.closed and 0 <= now - frame.received_at <= max_age
                    and 0 <= (self.latest_stamp - frame.stamp_ns) / 1e9 <= max_age)

    def close(self):
        with self.condition:
            self.closed = True
            self.pending = None
            self.condition.notify_all()
