"""Experimental LiDAR obstacle avoidance. Coordinates: X right, Z forward, metres."""
from dataclasses import dataclass
import math


@dataclass
class AvoidDecision:
    active: bool
    offset_m: float
    speed_limit_mps: float | None


@dataclass
class AvoidConfig:
    # These values are placeholders: measure vehicle and road before enabling.
    vehicle_half_width_m: float = 0.5
    margin_m: float = 0.3
    road_min_m: float = -2.5  # road edges relative to centre line
    road_max_m: float = 2.5
    lidar_behind_camera_m: float = 1.05
    angle_sign: float = -1.0  # X = angle_sign * r * sin(theta)
    detection_min_m: float = 2.5
    detection_max_m: float = 12.0
    min_points: int = 2
    confirm_scans: int = 3
    cluster_gap_m: float = 0.75
    offset_rate_mps: float = 0.35
    speed_limit_mps: float = 1.0
    pass_clearance_m: float = 3.0
    min_confidence: float = 0.5


class AvoidancePlanner:
    def __init__(self, config=None, base_offset_m=0.0):
        self.cfg = config or AvoidConfig()
        self.base_offset_m = base_offset_m
        self.reset()

    def reset(self):
        self.state = 'NORMAL'
        self.offset = 0.0
        self.target = 0.0
        self.confirm = 0
        self.last_candidate = None
        self.remaining = 0.0
        self.unclassified_stop = False
        self.clear_scans = 0

    def _clusters(self, ranges, angle_min, angle_inc, range_min, range_max):
        clusters, current = [], []
        for i, r in enumerate(ranges):
            if not math.isfinite(r) or r < range_min or r > range_max:
                if current:
                    clusters.append(current)
                    current = []
                continue
            angle = angle_min + i * angle_inc
            point = (self.cfg.angle_sign * r * math.sin(angle),
                     r * math.cos(angle) - self.cfg.lidar_behind_camera_m)
            if current and math.dist(point, current[-1]) > self.cfg.cluster_gap_m:
                clusters.append(current)
                current = []
            current.append(point)
        if current:
            clusters.append(current)
        return [c for c in clusters if len(c) >= self.cfg.min_points]

    def update(self, ranges, angle_min, angle_inc, fit, speed_mps, dt,
               range_min=0.15, range_max=35.0, *, vehicle_confirmed=False,
               passed_confirmed=False, vehicle_check=None):
        """Classification and pass confirmation must come from a trusted external source.

        vehicle_check(obstacle) may confirm the specific corridor obstacle
        (x_min_rel, x_max_rel, z_min, raw_points). Unclassified objects cause
        a stop; passing without rear-clearance evidence is never assumed.
        """
        c = self.cfg
        if not fit or not fit.valid or fit.confidence < c.min_confidence:
            return AvoidDecision(self.state != 'NORMAL', self.offset, 0.0)
        dt = max(0.0, min(float(dt), 0.5))
        clusters = self._clusters(ranges, angle_min, angle_inc, range_min, range_max)
        # Project each cluster into centre-line-relative coordinates.
        obstacles = []
        nearby = []
        for cluster in clusters:
            pts = [(x - fit.x_at(z), z) for x, z in cluster if z > -c.pass_clearance_m]
            nearby.extend((x, z) for x, z in pts if z <= c.detection_max_m)
            ahead = [(x, z) for x, z in pts if c.detection_min_m <= z <= c.detection_max_m]
            if ahead:
                raw = tuple((x, z) for x, z in cluster if c.detection_min_m <= z <= c.detection_max_m)
                obstacles.append((min(x for x, _ in ahead), max(x for x, _ in ahead),
                                  min(z for _, z in ahead), raw))
        half = c.vehicle_half_width_m + c.margin_m
        corridor = [o for o in obstacles if o[0] <= self.base_offset_m + half
                    and o[1] >= self.base_offset_m - half]
        obstacle = min(corridor, key=lambda o: o[2]) if corridor else None
        body = c.vehicle_half_width_m

        def near(lateral, width):
            """Points closer than detection_min_m (not tracked as obstacles) at this lateral position."""
            return any(abs(x - lateral) <= width for x, z in nearby if 0.0 < z < c.detection_min_m)

        if self.state == 'NORMAL':
            if near(self.base_offset_m, half):
                self.confirm, self.last_candidate = 0, None
                self.unclassified_stop = True
                self.clear_scans = 0
                return AvoidDecision(False, 0.0, 0.0)
            if obstacle is None:
                self.confirm, self.last_candidate = 0, None
                if self.unclassified_stop:
                    self.clear_scans += 1
                    if self.clear_scans < c.confirm_scans:
                        return AvoidDecision(False, 0.0, 0.0)
                    self.unclassified_stop = False
            else:
                if not (vehicle_confirmed or (vehicle_check is not None and vehicle_check(obstacle))):
                    self.confirm, self.last_candidate = 0, None
                    self.unclassified_stop = True
                    self.clear_scans = 0
                    return AvoidDecision(False, 0.0, 0.0)
                self.unclassified_stop = False
                center = (obstacle[0] + obstacle[1]) / 2
                if self.last_candidate is not None and abs(center - self.last_candidate) < 1.0:
                    self.confirm += 1
                else:
                    self.confirm = 1
                self.last_candidate = center
                if self.confirm < c.confirm_scans:
                    return AvoidDecision(False, 0.0, 0.0)      # still confirming: keep stopped
                if self.confirm >= c.confirm_scans:
                    candidates = [obstacle[0] - half - 0.05, obstacle[1] + half + 0.05]
                    feasible = []
                    for path in candidates:
                        if path - half < c.road_min_m or path + half > c.road_max_m:
                            continue
                        if any(o is not obstacle and o[0] <= path + half and o[1] >= path - half
                               for o in obstacles):
                            continue
                        feasible.append(path)
                    if not feasible:
                        return AvoidDecision(False, 0.0, 0.0)
                    path = min(feasible, key=lambda x: abs(x - self.base_offset_m))
                    self.target = path - self.base_offset_m
                    self.remaining = obstacle[2] + c.pass_clearance_m
                    self.state = 'AVOID_OUT'
        else:
            if not vehicle_confirmed:
                return AvoidDecision(True, self.offset, 0.0)
            # Conservative distance estimate; no return solely because LiDAR lost sight.
            self.remaining -= max(0.0, speed_mps) * dt
            # Stop if an obstacle is in the chosen path ahead. The vehicle body (no margin) is
            # used so the avoided target, cleared by margin + 0.05 m, does not block its own bypass.
            path = self.base_offset_m + self.target
            blocked = any(o[0] <= path + body and o[1] >= path - body for o in obstacles)
            if blocked:
                return AvoidDecision(True, self.offset, 0.0)
            # While still shifting out, never drive into something right in front of the car.
            if self.state == 'AVOID_OUT' and near(self.base_offset_m + self.offset, body):
                return AvoidDecision(True, self.offset, 0.0)
            if self.state == 'AVOID_OUT' and abs(self.offset - self.target) < 0.01:
                self.state = 'PASSING'
            base_clear = not any(abs(x - self.base_offset_m) <= half for x, _ in nearby)
            if self.state == 'PASSING' and self.remaining <= 0 and passed_confirmed and base_clear:
                self.state = 'RETURN'
            if self.state == 'RETURN':
                if not passed_confirmed or not base_clear:
                    return AvoidDecision(True, self.offset, 0.0)
                self.target = 0.0
        if self.state != 'NORMAL':
            step = c.offset_rate_mps * dt
            self.offset += max(-step, min(step, self.target - self.offset))
            if self.state == 'RETURN' and abs(self.offset) < 0.01:
                self.reset()
        # Keep moving beside the target; stop only once the planned distance is used up unconfirmed.
        if self.state == 'PASSING' and self.remaining <= 0 and (not passed_confirmed or not base_clear):
            return AvoidDecision(True, self.offset, 0.0)
        return AvoidDecision(self.state != 'NORMAL', self.offset,
                             c.speed_limit_mps if self.state != 'NORMAL' else None)
