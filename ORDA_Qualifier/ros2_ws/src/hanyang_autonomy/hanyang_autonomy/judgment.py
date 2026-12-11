"""Raw detections + LiDAR -> PerceptionResult. Signals stay with traffic.py."""
from dataclasses import dataclass
import json
import math

from .protocol import PerceptionResult, _number

LABELS = ('finish_line', 'barrier_closed', 'barrier_open', 'person')

# Front camera model (same as lane/bev.py): vertical FOV 62 deg at 640x360, pitch 0, height 1.4 m.
CAMERA_F_PX = 180.0 / math.tan(math.radians(31.0))
CAMERA_HEIGHT_M = 1.40


@dataclass(frozen=True)
class JudgeConfig:
    min_confidence: float = 0.5
    max_scan_age_sec: float = 0.5
    stop_distance_m: float = 3.0
    stop_half_width_m: float = 0.9
    stop_min_points: int = 2
    barrier_min_height_ratio: float = 0.05
    barrier_path_margin_ratio: float = 0.1   # box must reach this far past the centre on both sides
    gate_min_width_ratio: float = 0.8
    gate_min_center_y_ratio: float = 0.7
    gate_confirm_frames: int = 2
    gate_rearm_sec: float = 5.0
    finish_lap_count: int = 2
    # Pedestrian stop: a person whose feet (box bottom on the ground) lie within this lateral band
    # of the car and within the current stopping distance stops the car; others are ignored.
    person_half_width_m: float = 2.2
    person_min_distance_m: float = 3.0
    person_reaction_sec: float = 0.4
    person_decel_mps2: float = 8.0
    person_max_distance_m: float = 40.0
    person_height_m: float = 1.7
    person_band_growth: float = 0.1   # extra lateral band per metre ahead

    def __post_init__(self):
        for name in self.__dataclass_fields__:
            value = getattr(self, name)
            if type(value) not in (int, float) or not math.isfinite(value) or value <= 0:
                raise ValueError(f'{name} must be finite and positive')
        for name in ('stop_min_points', 'gate_confirm_frames', 'finish_lap_count'):
            if type(getattr(self, name)) is not int:
                raise ValueError(f'{name} must be an integer')
        if max(self.min_confidence, self.barrier_min_height_ratio, self.gate_min_width_ratio,
               self.gate_min_center_y_ratio, 2 * self.barrier_path_margin_ratio) > 1:
            raise ValueError('Ratios and confidence must be <= 1')


@dataclass(frozen=True)
class Box:
    label: str
    confidence: float
    xyxy: tuple[float, float, float, float]


@dataclass(frozen=True)
class DetectionFrame:
    stamp_ns: int
    valid: bool
    image_width: int
    image_height: int
    objects: tuple[Box, ...]


def decode_detections(payload):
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
    boxes = []
    for obj in objects:
        if not isinstance(obj, dict):
            raise ValueError('Invalid detected object')
        if obj.get('label') not in LABELS:
            continue
        box = obj.get('xyxy')
        if not isinstance(box, list) or len(box) != 4:
            raise ValueError('xyxy must contain four coordinates')
        box = tuple(_number(value, 'xyxy', 0, width if i % 2 == 0 else height)
                    for i, value in enumerate(box))
        if box[0] >= box[2] or box[1] >= box[3]:
            raise ValueError('xyxy must have positive width and height')
        boxes.append(Box(obj['label'], _number(obj.get('confidence'), 'confidence', 0, 1), box))
    return DetectionFrame(sec * 1_000_000_000 + nanosec, data['valid'], width, height, tuple(boxes))


def path_blocked(config, ranges, angle_min, angle_increment, range_min, range_max):
    """Count LiDAR points in the straight corridor ahead (x forward, y left)."""
    hits = 0
    for i, distance in enumerate(ranges):
        if not math.isfinite(distance) or not range_min <= distance <= range_max:
            continue
        angle = angle_min + i * angle_increment
        x, y = distance * math.cos(angle), distance * math.sin(angle)
        if 0 < x <= config.stop_distance_m and abs(y) <= config.stop_half_width_m:
            hits += 1
    return hits >= config.stop_min_points


def person_limit(config, frame):
    """Pedestrians in the car's lateral band -> (stop now, speed cap or None).

    A person's feet (box bottom on the ground, camera model) at distance z ahead allow the speed
    v with v*t_react + v^2/(2 decel) = z - min_distance, so far pedestrians in the lane only slow
    the car and it stops before reaching them; people beside the lane are ignored."""
    scale = frame.image_height / 360.0
    focal = CAMERA_F_PX * scale
    a, t = config.person_decel_mps2, config.person_reaction_sec
    cap = None
    for b in frame.objects:
        if b.label != 'person' or b.confidence < config.min_confidence:
            continue
        if b.xyxy[2] <= frame.image_width / 2.0:
            continue  # The entire pedestrian box has cleared the image midpoint to the left.
        below = b.xyxy[3] - frame.image_height / 2.0
        if below <= 1.0:
            continue                                   # feet at/above the horizon: far away
        if b.xyxy[3] >= frame.image_height - 2.0:
            continue        # feet cut off: no ground point (run 225217: a wall boxed as a person)
        z = focal * CAMERA_HEIGHT_M / below
        expected = focal * config.person_height_m / z  # box height of a standing person at z
        if not 0.5 * expected <= b.xyxy[3] - b.xyxy[1] <= 2.5 * expected:
            continue                                   # size does not fit a person at that distance
        x = ((b.xyxy[0] + b.xyxy[2]) / 2.0 - frame.image_width / 2.0) * z / focal
        # The band widens with distance: a pedestrian beside the lane far ahead can walk into it
        # before the car gets there (run 234152 hit one crossing at the finish at 22 m/s).
        band = config.person_half_width_m + config.person_band_growth * z
        if z > config.person_max_distance_m or abs(x) > band:
            continue
        room = z - config.person_min_distance_m
        if room <= 0:
            return True, 0.0
        v = a * (math.sqrt(t * t + 2.0 * room / a) - t)
        cap = v if cap is None else min(cap, v)
    return False, cap


class PerceptionJudge:
    def __init__(self, config):
        self.config = config
        self.last_stamp_ns = None
        self.laps = 0
        self.armed = False
        self.away_since_ns = None
        self.gate_streak = 0
        self.gate_seen = False
        self.finished = False

    def _gate(self, stamp_ns, at_gate):
        """Count returns to the start/finish gate. The first gate visit (start) is not a lap,
        and the gate must be left for gate_rearm_sec before the next visit counts."""
        if not at_gate:
            self.gate_streak = 0
            if self.away_since_ns is None:
                self.away_since_ns = stamp_ns
            if self.gate_seen and (stamp_ns - self.away_since_ns) / 1e9 >= self.config.gate_rearm_sec:
                self.armed = True
            return
        self.away_since_ns = None
        self.gate_streak += 1
        if self.gate_streak < self.config.gate_confirm_frames:
            return
        if not self.gate_seen:
            self.gate_seen = True
        elif self.armed:
            self.armed = False
            self.laps += 1
            self.finished = self.finished or self.laps >= self.config.finish_lap_count

    def update(self, frame, scan_stamp_ns=None, blocked=False):
        """Returns None for an old or repeated frame; otherwise a result with the frame stamp."""
        if self.last_stamp_ns is not None and frame.stamp_ns <= self.last_stamp_ns:
            return None
        self.last_stamp_ns = frame.stamp_ns
        scan_ok = (scan_stamp_ns is not None
                   and abs(frame.stamp_ns - scan_stamp_ns) / 1e9 <= self.config.max_scan_age_sec)
        if not frame.valid or not scan_ok:
            self.gate_streak = 0
            return PerceptionResult(frame.stamp_ns, False, False, False, 'none',
                                    finish_confirmed=self.finished)

        w, h = frame.image_width, frame.image_height
        boxes = [b for b in frame.objects if b.confidence >= self.config.min_confidence]
        at_gate = any(b.label == 'finish_line'
                      and (b.xyxy[2] - b.xyxy[0]) / w >= self.config.gate_min_width_ratio
                      and (b.xyxy[1] + b.xyxy[3]) / (2 * h) >= self.config.gate_min_center_y_ratio
                      for b in boxes)
        self._gate(frame.stamp_ns, at_gate)

        closed = [b for b in boxes if b.label == 'barrier_closed']
        # In the path only if the box covers both sides of the image centre with a margin: the
        # lap-1 closed barrier lies along the left road edge and, seen around the right-hand bend,
        # its box reached just past the centre (x2 = 352 of 640) -> endless BARRIER_WAIT (run 133141).
        m = self.config.barrier_path_margin_ratio * w
        closed_in_path = any(b.xyxy[0] <= w / 2 - m and b.xyxy[2] >= w / 2 + m
                             and (b.xyxy[3] - b.xyxy[1]) / h >= self.config.barrier_min_height_ratio
                             for b in closed)
        if closed_in_path:
            barrier = 'closed'
        elif any(b.label == 'barrier_open' for b in boxes):
            barrier = 'open'
        else:
            barrier = 'closed' if closed else 'none'

        person_stop, person_cap = person_limit(self.config, frame)
        return PerceptionResult(
            frame.stamp_ns, True, start_allowed=True, stop_required=blocked or person_stop,
            speed_limit_mps=person_cap,
            traffic_signal='none', barrier_state=barrier, barrier_in_path=closed_in_path,
            finish_confirmed=self.finished)
