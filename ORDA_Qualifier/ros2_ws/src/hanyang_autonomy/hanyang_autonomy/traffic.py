from collections import deque
from dataclasses import dataclass
import json
import math
from statistics import median

from .protocol import _number


@dataclass(frozen=True)
class TrafficConfig:
    traffic_slow_height_ratio: float = 0.12
    traffic_target_height_ratio: float = 0.238994
    traffic_brake_lead_ratio: float = 0.0
    traffic_approach_speed_mps: float = 0.5
    traffic_creep_speed_mps: float = 0.15
    traffic_green_hold_sec: float = 0.3
    traffic_min_confidence: float = 0.5
    traffic_roi_left: float = 0.15
    traffic_roi_right: float = 0.90
    traffic_roi_bottom: float = 0.65
    # Optional braking profile (decel 0 = the approach -> creep ramp above): keep full speed and
    # brake only as needed to reach the stop size at creep speed. Distance to the light is
    # stop_distance * target / size (box height ~ 1 / distance).
    traffic_brake_decel_mps2: float = 0.0
    traffic_stop_distance_m: float = 8.8
    # Command-to-brake delay covered at the current speed before braking starts (0 = none).
    traffic_reaction_time_sec: float = 0.0
    # Light lost from view while approaching: stop only once it was this big (0 = always stop).
    traffic_lost_stop_height_ratio: float = 0.0
    frame_timeout_sec: float = 0.5

    def __post_init__(self):
        for name in self.__dataclass_fields__:
            value = getattr(self, name)
            if type(value) not in (int, float) or not math.isfinite(value) or value < 0:
                raise ValueError(f'{name} must be finite and nonnegative')
        stop = self.traffic_target_height_ratio - self.traffic_brake_lead_ratio
        if not 0 < self.traffic_slow_height_ratio < stop <= self.traffic_target_height_ratio <= 1:
            raise ValueError('Traffic ratios require 0 < slow < target - brake_lead <= target <= 1')
        if not 0 < self.traffic_creep_speed_mps <= self.traffic_approach_speed_mps:
            raise ValueError('Traffic speed requires 0 < creep <= approach')
        if self.traffic_green_hold_sec <= 0 or self.frame_timeout_sec <= 0 or self.traffic_min_confidence > 1:
            raise ValueError('Invalid traffic confirmation settings')
        if not 0 <= self.traffic_roi_left < self.traffic_roi_right <= 1 or not 0 < self.traffic_roi_bottom <= 1:
            raise ValueError('Traffic ROI must be inside the image')
        if self.traffic_brake_decel_mps2 > 0 and self.traffic_stop_distance_m <= 0:
            raise ValueError('Traffic braking profile requires a positive stop distance')
        if self.traffic_lost_stop_height_ratio > stop:
            raise ValueError('Traffic lost-stop ratio must not exceed the stop ratio')


@dataclass(frozen=True)
class SignalBox:
    confidence: float
    xyxy: tuple[float, float, float, float]
    signal_color: str | None = None


@dataclass(frozen=True)
class SignalFrame:
    stamp_ns: int
    valid: bool
    image_width: int
    image_height: int
    objects: tuple[SignalBox, ...]


def decode_signal_frame(payload):
    if len(payload) > 65536:
        raise ValueError('Detection frame exceeds 65536 characters')
    try:
        data = json.loads(payload)
    except RecursionError:
        raise ValueError('Detection JSON is nested too deeply') from None
    if not isinstance(data, dict) or type(data.get('schema_version')) is not int or data['schema_version'] != 1:
        raise ValueError('Expected detection schema_version 1')
    stamp = data.get('stamp')
    if not isinstance(stamp, dict):
        raise ValueError('Missing sensor stamp')
    sec, nanosec = stamp.get('sec'), stamp.get('nanosec')
    if (type(sec) is not int or not 0 <= sec <= 2147483647
            or type(nanosec) is not int or not 0 <= nanosec < 1_000_000_000):
        raise ValueError('Invalid sensor stamp')
    width, height = data.get('image_width'), data.get('image_height')
    if type(width) is not int or type(height) is not int or width <= 0 or height <= 0:
        raise ValueError('Image dimensions must be positive integers')
    if type(data.get('valid')) is not bool:
        raise ValueError('valid must be boolean')
    objects = data.get('objects')
    if not isinstance(objects, list) or len(objects) > 256:
        raise ValueError('objects must be a list with at most 256 entries')
    signals = []
    for obj in objects:
        if not isinstance(obj, dict):
            raise ValueError('Invalid detected object')
        if obj.get('label') != 'traffic_light':
            continue
        box = obj.get('xyxy')
        if not isinstance(box, list) or len(box) != 4:
            raise ValueError('xyxy must contain four coordinates')
        box = tuple(_number(value, 'xyxy', 0, width if i % 2 == 0 else height)
                    for i, value in enumerate(box))
        if box[0] >= box[2] or box[1] >= box[3]:
            raise ValueError('xyxy must have positive width and height')
        color = obj.get('signal_color')
        if color is not None and color not in ('none', 'unknown', 'red', 'yellow', 'green'):
            raise ValueError('Invalid signal_color')
        signals.append(SignalBox(_number(obj.get('confidence'), 'confidence', 0, 1), box, color))
    return SignalFrame(sec*1_000_000_000+nanosec, data['valid'], width, height, tuple(signals))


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
        self.last_size = 0.0
        self.decision = TrafficDecision()

    def interrupt(self):
        self.green_since_ns = None

    def lost_needs_stop(self):
        """A light we approach left the view: stop only if it was already near (or always, if 0)."""
        ratio = self.config.traffic_lost_stop_height_ratio
        return self.hold or ratio <= 0 or self.last_size >= ratio

    def stale_decision(self):
        """Missing boxes hold only a light we are approaching or stopped for; otherwise no override."""
        self.interrupt()
        if self.hold or (self.approaching and self.lost_needs_stop()):
            return TrafficDecision('HOLD_STALE', hold=True, speed_limit_mps=0.0)
        if self.approaching:
            return self.decision                     # still far: keep the last braking cap
        return None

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
                and (frame.stamp_ns - self.last_stamp_ns) / 1e9 > self.config.frame_timeout_sec):
            self.interrupt()
        self.last_stamp_ns = frame.stamp_ns
        candidates = []
        for obj in frame.objects:
            if obj.confidence < self.config.traffic_min_confidence:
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
        # Re-acquire the biggest box unless we are stopped for / close to the tracked light: a far
        # small box moves sideways too fast around curves to keep overlapping (run 222640 ran a
        # red light at 22 m/s while still locked on the first far box).
        if selected is None and candidates and not (
                self.hold or (self.approaching and self.lost_needs_stop())):
            selected = max(candidates, key=lambda item: item[1])
            self.sizes.clear()
            self.interrupt()
        if selected is None:
            self.interrupt()
            if self.approaching or self.hold:
                # Stop while the light is out of sight, but latch the stop only once the stop size
                # was reached: a box lost before that (e.g. while waiting for a pedestrian before
                # the crosswalk) must not keep the car short of the stop line, where the simulator
                # only turns the light green once the car has passed the crosswalk (2026-12-04).
                # A far light lost for a frame keeps the last braking cap instead of stopping.
                if self.lost_needs_stop():
                    self.decision = TrafficDecision('HOLD_LOST', hold=True, speed_limit_mps=0.0)
            else:
                self.target = None
                self.sizes.clear()
                self.last_size = 0.0
                self.decision = TrafficDecision()
            return self.decision

        box, size, color = selected
        self.target = box
        self.sizes.append(size)
        filtered_size = median(self.sizes)
        self.last_size = max(size, filtered_size)
        if color == 'green':
            if self.green_since_ns is None:
                self.green_since_ns = frame.stamp_ns
            if (frame.stamp_ns - self.green_since_ns) / 1e9 >= self.config.traffic_green_hold_sec:
                self.approaching = self.hold = False
                self.decision = TrafficDecision('GREEN', color, size)
                return self.decision
        else:
            self.interrupt()
            # A far box of unknown colour (a green light flickering between frames) does not start
            # the braking profile; red/yellow do, and unknown does once the light is near.
            near = self.config.traffic_lost_stop_height_ratio
            if size >= self.config.traffic_slow_height_ratio and (
                    color != 'unknown' or near <= 0 or size >= near):
                self.approaching = True

        stop_ratio = self.config.traffic_target_height_ratio - self.config.traffic_brake_lead_ratio
        if self.approaching and max(size, filtered_size) + 1e-9 >= stop_ratio:
            self.hold = True
        if self.hold:
            self.decision = TrafficDecision('HOLD', color, size, 0.0, True)
        elif self.approaching:
            if self.config.traffic_brake_decel_mps2 > 0:
                room = self.config.traffic_stop_distance_m * max(0.0, stop_ratio / self.last_size - 1.0)
                # Solve v*t + (v^2 - creep^2) / (2*decel) = room: full speed until the last moment,
                # then the planned (maximum) deceleration.
                a, t = self.config.traffic_brake_decel_mps2, self.config.traffic_reaction_time_sec
                speed = math.sqrt((a * t) ** 2 + self.config.traffic_creep_speed_mps ** 2
                                  + 2.0 * a * room) - a * t
                speed = max(speed, self.config.traffic_creep_speed_mps)
            else:
                fraction = max(0.0, min(1.0, (filtered_size - self.config.traffic_slow_height_ratio)
                                       / (stop_ratio - self.config.traffic_slow_height_ratio)))
                speed = (self.config.traffic_approach_speed_mps * (1 - fraction)
                         + self.config.traffic_creep_speed_mps * fraction)
            self.decision = TrafficDecision('APPROACH', color, size, speed)
        else:
            self.decision = TrafficDecision('TRACKING', color, size)
        return self.decision
