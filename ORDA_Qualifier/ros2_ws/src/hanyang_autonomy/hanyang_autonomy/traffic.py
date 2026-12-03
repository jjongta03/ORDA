from collections import deque
from dataclasses import dataclass
from statistics import median

from .protocol import PerceptionResult


@dataclass(frozen=True)
class TrafficDecision:
    phase: str = 'CLEAR'
    color: str = 'none'
    height_ratio: float | None = None
    speed_limit_mps: float | None = None
    hold: bool = False


class TrafficController:
    def __init__(self, config):
        self.config = config
        self.target = None
        self.sizes = deque(maxlen=3)
        self.approaching = False
        self.hold = False
        self.green_since_ns = None
        self.last_stamp_ns = None
        self.decision = TrafficDecision()

    def interrupt(self):
        self.green_since_ns = None

    @staticmethod
    def overlap(first, second):
        width = max(0.0, min(first[2], second[2]) - max(first[0], second[0]))
        height = max(0.0, min(first[3], second[3]) - max(first[1], second[1]))
        intersection = width * height
        total = ((first[2] - first[0]) * (first[3] - first[1])
                 + (second[2] - second[0]) * (second[3] - second[1]) - intersection)
        return intersection / total if total > 0 else 0.0

    def update(self, frame):
        if self.last_stamp_ns is not None and frame.stamp_ns <= self.last_stamp_ns:
            return self.decision
        if not frame.valid:
            self.interrupt()
            return self.decision
        if (self.last_stamp_ns is not None
                and (frame.stamp_ns - self.last_stamp_ns) / 1e9 > self.config.result_timeout_sec):
            self.interrupt()
        self.last_stamp_ns = frame.stamp_ns
        candidates = []
        for obj in frame.objects:
            if obj.label != 'traffic_light' or obj.confidence < self.config.traffic_min_confidence:
                continue
            x1, y1, x2, y2 = obj.xyxy
            center = ((x1 + x2) / (2 * frame.image_width), (y1 + y2) / (2 * frame.image_height))
            size = (y2 - y1) / frame.image_height
            if (self.config.traffic_roi_left <= center[0] <= self.config.traffic_roi_right
                    and center[1] <= self.config.traffic_roi_bottom):
                box = (x1 / frame.image_width, y1 / frame.image_height,
                       x2 / frame.image_width, y2 / frame.image_height)
                candidates.append((box, size, obj.signal_color or 'unknown'))

        selected = None
        if self.target is not None:
            matching = [item for item in candidates if self.overlap(item[0], self.target) >= 0.1]
            if matching:
                selected = max(matching, key=lambda item: self.overlap(item[0], self.target))
        if selected is None and not (self.approaching or self.hold) and candidates:
            selected = max(candidates, key=lambda item: item[1])
            self.sizes.clear()
            self.interrupt()
        if selected is None:
            self.interrupt()
            if self.approaching or self.hold:
                self.hold = True
                self.decision = TrafficDecision('HOLD_LOST', hold=True, speed_limit_mps=0.0)
            else:
                self.target = None
                self.sizes.clear()
                self.decision = TrafficDecision()
            return self.decision

        box, size, color = selected
        self.target = box
        self.sizes.append(size)
        filtered_size = median(self.sizes)
        if color == 'green':
            if self.green_since_ns is None:
                self.green_since_ns = frame.stamp_ns
            if (frame.stamp_ns - self.green_since_ns) / 1e9 >= self.config.traffic_green_hold_sec:
                self.approaching = self.hold = False
                self.decision = TrafficDecision('GREEN', color, size)
                return self.decision
        else:
            self.interrupt()
            if size >= self.config.traffic_slow_height_ratio:
                self.approaching = True

        stop_ratio = self.config.traffic_target_height_ratio - self.config.traffic_brake_lead_ratio
        if self.approaching and max(size, filtered_size) + 1e-9 >= stop_ratio:
            self.hold = True
        if self.hold:
            self.decision = TrafficDecision('HOLD', color, size, 0.0, True)
        elif self.approaching:
            fraction = max(0.0, min(1.0, (filtered_size - self.config.traffic_slow_height_ratio)
                                   / (stop_ratio - self.config.traffic_slow_height_ratio)))
            speed = (self.config.traffic_approach_speed_mps * (1 - fraction)
                     + self.config.traffic_creep_speed_mps * fraction)
            self.decision = TrafficDecision('APPROACH', color, size, speed)
        else:
            self.decision = TrafficDecision('TRACKING', color, size)
        return self.decision


def interpret_detections(frame, traffic):
    hazard = any(obj.label in ('person', 'vehicle') and obj.confidence >= 0.5
                 for obj in frame.objects)
    signal = 'red' if traffic.hold else 'green' if traffic.phase == 'GREEN' else 'none'
    barriers = {obj.label[8:] for obj in frame.objects
                if obj.label in ('barrier_closed', 'barrier_open') and obj.confidence >= 0.5}
    barrier = next(iter(barriers)) if len(barriers) == 1 else 'unknown' if barriers else 'none'
    return PerceptionResult(
        stamp_ns=frame.stamp_ns, valid=frame.valid,
        start_allowed=not hazard and not traffic.hold,
        stop_required=hazard, traffic_signal=signal,
        speed_limit_mps=traffic.speed_limit_mps, barrier_state=barrier,
    )
