"""Planar LiDAR geometry only. No route state or vehicle command publisher."""
from dataclasses import dataclass, asdict
import json
import math

OBSERVATION_TOPIC = '/autonomy/cone/observations'


@dataclass(frozen=True)
class ConeConfig:
    max_distance_m: float = 12.0
    max_lateral_m: float = 7.0
    cluster_gap_m: float = 0.08
    cluster_max_gap_m: float = 0.45
    max_object_diameter_m: float = 0.8
    max_object_depth_m: float = 0.75
    min_points: int = 1
    max_candidates: int = 40
    min_width_m: float = 1.5
    max_width_m: float = 8.0
    expected_width_m: float = 6.0
    max_pair_forward_skew_m: float = 4.5
    max_gate_step_m: float = 4.0
    max_width_change_m: float = 0.9
    max_center_slope: float = 1.0
    entry_max_distance_m: float = 4.5
    entry_max_lateral_m: float = 2.0
    min_gate_count: int = 2
    # Official mount: Unity (0, 0.35, 0.3) m. Check signs on real scans.
    lidar_forward_offset_m: float = 0.3
    lidar_left_offset_m: float = 0.0
    scan_angle_sign: float = 1.0

    def __post_init__(self):
        for name, value in asdict(self).items():
            if type(value) not in (int, float) or not math.isfinite(value):
                raise ValueError(f'{name} must be finite')
        for name in ('min_points', 'max_candidates', 'min_gate_count'):
            if type(getattr(self, name)) is not int or getattr(self, name) < 1:
                raise ValueError(f'{name} must be a positive integer')
        for name in asdict(self):
            if name not in ('lidar_forward_offset_m', 'lidar_left_offset_m', 'scan_angle_sign'):
                if getattr(self, name) <= 0:
                    raise ValueError(f'{name} must be positive')
        if self.scan_angle_sign not in (-1.0, 1.0):
            raise ValueError('scan_angle_sign must be -1 or +1')
        if not self.min_width_m <= self.expected_width_m <= self.max_width_m:
            raise ValueError('expected_width_m must be within width bounds')
        if self.cluster_max_gap_m < self.cluster_gap_m:
            raise ValueError('cluster_max_gap_m must be >= cluster_gap_m')
        if self.max_candidates > 80:
            raise ValueError('max_candidates must be <= 80')


@dataclass(frozen=True)
class ConeCandidate:
    id: int
    x_m: float
    y_m: float
    point_count: int
    diameter_m: float
    quality: float
    side: str = 'unknown'


@dataclass(frozen=True)
class ConeGate:
    left_id: int
    right_id: int
    x_m: float
    y_m: float
    width_m: float


@dataclass(frozen=True)
class ConeObservation:
    stamp_ns: int
    valid: bool
    reason: str
    candidates: tuple[ConeCandidate, ...] = ()
    gates: tuple[ConeGate, ...] = ()
    corridor_valid: bool = False
    confidence: float = 0.0
    source_frame_id: str = ''
    raw_point_count: int = 0


def observation_dict(result, config):
    """Separate proposed measurement schema; NOT DrivingResult schema v1."""
    if type(result.stamp_ns) is not int or not 0 <= result.stamp_ns < 2**31 * 10**9:
        raise ValueError('stamp_ns must be a valid nonnegative ROS sensor stamp')
    data = asdict(result)
    stamp = data.pop('stamp_ns')
    data.update(
        schema='orda.cone_observations', schema_version=1,
        stamp={'sec': stamp // 10**9, 'nanosec': stamp % 10**9},
        frame_id='base_link', units='m', axes='x_forward_y_left',
        source='lidar_geometry_candidates',
        sensor_transform={
            'forward_offset_m': config.lidar_forward_offset_m,
            'left_offset_m': config.lidar_left_offset_m,
            'angle_sign': config.scan_angle_sign,
        },
    )
    return data


def encode_observation(result, config):
    return json.dumps(observation_dict(result, config), allow_nan=False,
                      separators=(',', ':'))


def scan_points(ranges, angle_min, angle_increment, range_min, range_max, config):
    """Keep beam index so a missing beam cannot silently join separate objects."""
    values = (angle_min, angle_increment, range_min, range_max)
    if any(type(v) not in (int, float) or not math.isfinite(v) for v in values):
        raise ValueError('nonfinite_scan_metadata')
    if angle_increment == 0 or range_min < 0 or range_max <= range_min:
        raise ValueError('invalid_scan_metadata')
    if not 2 <= len(ranges) <= 10000:
        raise ValueError('invalid_beam_count')
    if abs(angle_increment) * (len(ranges) - 1) > 2 * math.pi + 0.01:
        raise ValueError('invalid_scan_span')
    points = []
    for index, distance in enumerate(ranges):
        try:
            distance = float(distance)
        except (TypeError, ValueError, OverflowError):
            continue
        if not math.isfinite(distance) or not range_min <= distance <= range_max:
            continue
        angle = config.scan_angle_sign * (angle_min + index * angle_increment)
        x = distance * math.cos(angle) + config.lidar_forward_offset_m
        y = distance * math.sin(angle) + config.lidar_left_offset_m
        points.append((index, x, y, distance))
    return points


def _candidates(points, angle_increment, config):
    groups = []
    for point in points:
        if groups:
            previous = groups[-1][-1]
            gap = math.hypot(point[1] - previous[1], point[2] - previous[2])
            threshold = min(config.cluster_max_gap_m, config.cluster_gap_m
                            + 1.5 * min(point[3], previous[3]) * abs(angle_increment))
            if point[0] == previous[0] + 1 and gap <= threshold:
                groups[-1].append(point)
                continue
        groups.append([point])
    candidates = []
    # Cluster BEFORE cropping the ROI: a wall cut by the ROI is still a wall.
    for group in groups:
        if len(group) < config.min_points:
            continue
        xs, ys = [p[1] for p in group], [p[2] for p in group]
        diameter = math.hypot(max(xs) - min(xs), max(ys) - min(ys))
        if diameter > config.max_object_diameter_m:
            continue
        if max(xs) - min(xs) > config.max_object_depth_m:
            continue
        x, y = sum(xs) / len(xs), sum(ys) / len(ys)
        if not 0.25 <= x <= config.max_distance_m or abs(y) > config.max_lateral_m:
            continue
        # Evidence score, not a calibrated probability that this object is a cone.
        quality = min(0.95, 0.55 + 0.1 * (len(group) - 1))
        candidates.append(ConeCandidate(0, x, y, len(group), diameter, quality))
    candidates.sort(key=lambda p: (p.x_m, abs(p.y_m)))
    return tuple(ConeCandidate(i, p.x_m, p.y_m, p.point_count, p.diameter_m, p.quality)
                 for i, p in enumerate(candidates[:config.max_candidates]))


def _corridor(candidates, config):
    possible = []
    for i, first in enumerate(candidates):
        for second in candidates[i+1:]:
            dx, dy = first.x_m - second.x_m, first.y_m - second.y_m
            width = math.hypot(dx, dy)
            if (abs(dx) > config.max_pair_forward_skew_m or abs(dy) < config.min_width_m
                    or not config.min_width_m <= width <= config.max_width_m):
                continue
            left, right = (first, second) if dy > 0 else (second, first)
            possible.append(ConeGate(left.id, right.id,
                                     (left.x_m + right.x_m) / 2,
                                     (left.y_m + right.y_m) / 2, width))
    starts = [g for g in possible if 0.25 <= g.x_m <= config.entry_max_distance_m
              and abs(g.y_m) <= config.entry_max_lateral_m]
    if not starts:
        return ()
    lookup = {p.id: p for p in candidates}
    # Keep alternative seeds and pairings. A nearby isolated pair must not hide
    # a continuous corridor. Bound search independently of the sensor density.
    # A slanted cross-section already measures the local corridor heading.
    # Seeding every chain with a straight-ahead slope rejects a genuine bend
    # before a second cross-section can establish its direction.
    paths = [((g,), frozenset((g.left_id, g.right_id)),
              (lookup[g.right_id].x_m-lookup[g.left_id].x_m)
              / (lookup[g.left_id].y_m-lookup[g.right_id].y_m),
              0.15*g.x_m + 0.8*abs(g.y_m)
              + 0.5*abs(g.width_m-config.expected_width_m)) for g in starts]
    paths.sort(key=lambda p: p[3])
    paths = paths[:24]
    best = min(paths, key=lambda p: p[3])
    for _ in range(11):
        extended = []
        for chain, used, slope, cost in paths:
            previous = chain[-1]
            for gate in possible:
                dx = gate.x_m - previous.x_m
                if (gate.left_id in used or gate.right_id in used
                        or not 0.4 <= dx <= config.max_gate_step_m
                        or abs(gate.width_m-previous.width_m) > config.max_width_change_m):
                    continue
                # Both boundaries advance. This rejects crossed/reversed pairings.
                if (lookup[gate.left_id].x_m <= lookup[previous.left_id].x_m + 0.15
                        or lookup[gate.right_id].x_m <= lookup[previous.right_id].x_m + 0.15):
                    continue
                dy = gate.y_m - previous.y_m
                if abs(dy/dx) > config.max_center_slope:
                    continue
                prediction_error = abs(dy-slope*dx)
                if prediction_error > 1.2:
                    continue
                next_cost = (cost + prediction_error
                             + abs(gate.width_m-previous.width_m)
                             + 0.5*abs(gate.width_m-config.expected_width_m) + 0.05*dx)
                extended.append((chain+(gate,), used | {gate.left_id, gate.right_id},
                                 dy/dx, next_cost))
        if not extended:
            break
        extended.sort(key=lambda p: p[3])
        paths = extended[:24]
        best = paths[0]  # Every path here has one more supported gate.
    return best[0]


class ConeDetector:
    def __init__(self, config=None):
        self.config = config or ConeConfig()

    def detect(self, ranges, angle_min, angle_increment, range_min, range_max,
               stamp_ns, source_frame_id=''):
        if type(stamp_ns) is not int or not 0 <= stamp_ns < 2**31 * 10**9:
            raise ValueError('Invalid sensor stamp')
        try:
            points = scan_points(ranges, angle_min, angle_increment,
                                 range_min, range_max, self.config)
        except ValueError as error:
            return ConeObservation(stamp_ns, False, str(error), source_frame_id=source_frame_id)
        candidates = _candidates(points, angle_increment, self.config)
        gates = _corridor(candidates, self.config)
        sides = {g.left_id: 'left' for g in gates}
        sides.update({g.right_id: 'right' for g in gates})
        candidates = tuple(ConeCandidate(p.id, p.x_m, p.y_m, p.point_count,
                                         p.diameter_m, p.quality, sides.get(p.id, 'unknown'))
                           for p in candidates)
        usable = len(gates) >= self.config.min_gate_count
        confidence = 0.0
        if usable:
            selected = [p.quality for p in candidates if p.id in sides]
            confidence = sum(selected) / len(selected) * min(1.0, 0.65 + 0.1 * len(gates))
        reason = 'corridor_candidate' if usable else ('insufficient_gates' if candidates else 'no_candidates')
        return ConeObservation(stamp_ns, True, reason, candidates, gates, usable,
                               confidence, source_frame_id, len(points))


class ConeStream:
    """One session's arrival-order policy, shared by the ROS node and replay tools."""
    def __init__(self, config=None):
        self.detector = ConeDetector(config)
        self.last_stamp_ns = None

    def process(self, **scan):
        stamp = scan['stamp_ns']
        if type(stamp) is not int or not 0 <= stamp < 2**31 * 10**9:
            raise ValueError('Invalid sensor stamp')
        if self.last_stamp_ns is not None and stamp <= self.last_stamp_ns:
            return None
        result = self.detector.detect(**scan)
        self.last_stamp_ns = stamp
        return result
