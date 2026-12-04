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
    offset_rate_mps: float = 0.35    # minimum lateral shift rate
    lateral_per_m: float = 0.35      # lateral shift per metre travelled (same path shape at any speed)
    speed_limit_mps: float = 1.0
    pass_clearance_m: float = 3.0
    min_confidence: float = 0.5
    # Speed-aware look-ahead: obstacles are seen early enough to brake to standoff_m.
    brake_decel_mps2: float = 12.0   # planned deceleration (simulator limit 20)
    standoff_m: float = 6.0          # stop this far ahead of an unconfirmed obstacle
    latency_sec: float = 0.3         # scan + camera + command delay
    detection_far_m: float = 33.0    # LiDAR range is 35 m
    # True: bypass any obstacle in the path (no vehicle confirmation needed).
    all_obstacles: bool = False
    near_min_m: float = 0.5          # obstacles closer than detection_min_m are still planned around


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
        self.hold_limit = 0.0
        self.reach = self.cfg.detection_max_m
        self.extent = None       # centre-line-relative (x_min, x_max) of the avoided target
        self.side = 0            # -1 passing on its left, +1 on its right

    def brake_limit(self, z):
        """Speed from which the car can still stop standoff_m before an obstacle at z."""
        c = self.cfg
        return math.sqrt(2.0 * c.brake_decel_mps2 * max(0.0, z - c.standoff_m))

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
        (x_min_rel, x_max_rel, z_min, raw_points). Unclassified objects brake the
        car to a stop standoff_m behind them (immediate stop inside detection_min_m);
        passing without rear-clearance evidence is never assumed.
        """
        c = self.cfg
        if not fit or not fit.valid or fit.confidence < c.min_confidence:
            return AvoidDecision(self.state != 'NORMAL', self.offset, 0.0)
        dt = max(0.0, min(float(dt), 0.5))
        v = max(0.0, speed_mps)
        # Look far enough to brake to standoff_m from the current speed.
        self.reach = min(c.detection_far_m, max(
            c.detection_max_m, v * v / (2.0 * c.brake_decel_mps2) + v * c.latency_sec + c.standoff_m))
        clusters = self._clusters(ranges, angle_min, angle_inc, range_min, range_max)
        # Project each cluster into centre-line-relative coordinates.
        obstacles = []
        nearby = []
        for cluster in clusters:
            pts = [(x - fit.x_at(z), z) for x, z in cluster if z > -c.pass_clearance_m]
            nearby.extend((x, z) for x, z in pts if z <= c.detection_max_m)
            ahead = [(x, z) for x, z in pts if c.near_min_m <= z <= self.reach]
            if ahead:
                raw = tuple((x, z) for x, z in cluster if c.near_min_m <= z <= self.reach)
                obstacles.append((min(x for x, _ in ahead), max(x for x, _ in ahead),
                                  min(z for _, z in ahead), raw))
        # Path feasibility/blocking only uses the near range where the lane fit is reliable.
        local = [o for o in obstacles if o[2] <= c.detection_max_m]
        half = c.vehicle_half_width_m + c.margin_m
        corridor = [o for o in obstacles if o[0] <= self.base_offset_m + half
                    and o[1] >= self.base_offset_m - half]
        obstacle = min(corridor, key=lambda o: o[2]) if corridor else None
        body = c.vehicle_half_width_m

        def near(lateral, width):
            """Points closer than detection_min_m at this lateral position."""
            return any(abs(x - lateral) <= width for x, z in nearby if 0.0 < z < c.detection_min_m)

        def clear_path(path, target=None):
            """Inside the road and free of local obstacles other than the one being bypassed."""
            return (c.road_min_m <= path - half and path + half <= c.road_max_m
                    and not any(o is not target and o[0] <= path + half and o[1] >= path - half
                                for o in local))

        if self.state == 'NORMAL':
            if obstacle is None:
                self.confirm, self.last_candidate = 0, None
                if self.unclassified_stop:
                    self.clear_scans += 1
                    if self.clear_scans < c.confirm_scans:
                        return AvoidDecision(False, 0.0, self.hold_limit)
                    self.unclassified_stop = False
            else:
                # Brake towards standoff_m behind it until it is confirmed and bypassed.
                self.hold_limit = self.brake_limit(obstacle[2])
                # Confirmation may come from far away; planning waits for the accurate range below.
                if not (vehicle_confirmed or c.all_obstacles
                        or (vehicle_check is not None and vehicle_check(obstacle))):
                    self.confirm, self.last_candidate = 0, None
                    self.unclassified_stop = True
                    self.clear_scans = 0
                    return AvoidDecision(False, 0.0, self.hold_limit)
                self.unclassified_stop = False
                center = (obstacle[0] + obstacle[1]) / 2
                if self.last_candidate is not None and abs(center - self.last_candidate) < 1.0:
                    self.confirm += 1
                else:
                    self.confirm = 1
                self.last_candidate = center
                # Still confirming, or beyond detection_max_m where the lane fit is extrapolated and
                # LiDAR is sparse: brake only, plan the bypass from a near measurement.
                if self.confirm < c.confirm_scans or obstacle[2] > c.detection_max_m:
                    return AvoidDecision(False, 0.0, self.hold_limit)
                if self.confirm >= c.confirm_scans:
                    candidates = [obstacle[0] - half - 0.05, obstacle[1] + half + 0.05]
                    feasible = [path for path in candidates if clear_path(path, obstacle)]
                    if not feasible:
                        return AvoidDecision(False, 0.0, self.hold_limit)
                    path = min(feasible, key=lambda x: abs(x - self.base_offset_m))
                    self.target = path - self.base_offset_m
                    self.remaining = obstacle[2] + c.pass_clearance_m
                    self.extent = (obstacle[0], obstacle[1])
                    self.side = -1 if path < (obstacle[0] + obstacle[1]) / 2 else 1
                    self.state = 'AVOID_OUT'
        else:
            if not (vehicle_confirmed or c.all_obstacles):
                return AvoidDecision(True, self.offset, 0.0)
            # Conservative distance estimate; no return solely because LiDAR lost sight.
            self.remaining -= max(0.0, speed_mps) * dt
            # Keep tracking the target while it is ahead: widen the bypass (never narrow it)
            # and extend the pass distance from the newest, closer measurement.
            if self.state in ('AVOID_OUT', 'PASSING') and self.extent is not None:
                seen = [o for o in local if o[0] <= self.extent[1] + 0.5 and o[1] >= self.extent[0] - 0.5]
                if seen:
                    o = min(seen, key=lambda item: item[2])
                    self.extent = (o[0], o[1])
                    self.remaining = max(self.remaining, o[2] + c.pass_clearance_m)
                    path = (o[0] - half - 0.05) if self.side < 0 else (o[1] + half + 0.05)
                    if not clear_path(path, o):
                        # This side is closed (road edge or another obstacle): try the other side.
                        other = (o[1] + half + 0.05) if self.side < 0 else (o[0] - half - 0.05)
                        if not clear_path(other, o):
                            return AvoidDecision(True, self.offset, 0.0)      # no gap either side
                        self.side, self.target = -self.side, other - self.base_offset_m
                        self.state = 'AVOID_OUT'
                    else:
                        wanted = path - self.base_offset_m
                        if self.side * (wanted - self.target) > 0:
                            self.target = wanted
                            if abs(self.offset - self.target) >= 0.01:
                                self.state = 'AVOID_OUT'
            # Stop if an obstacle is in the chosen path ahead. The vehicle body (no margin) is
            # used so the avoided target, cleared by margin + 0.05 m, does not block its own bypass.
            path = self.base_offset_m + self.target
            blocked = [o for o in local if o[0] <= path + body and o[1] >= path - body]
            if blocked:
                # Bypass the nearest blocking obstacle on whichever side is open.
                o = min(blocked, key=lambda item: item[2])
                options = [p for p in (o[0] - half - 0.05, o[1] + half + 0.05) if clear_path(p, o)]
                if not options:
                    return AvoidDecision(True, self.offset, 0.0)
                p = min(options, key=lambda item: abs(item - path))
                self.target, self.side = p - self.base_offset_m, (-1 if p < (o[0] + o[1]) / 2 else 1)
                self.extent = (o[0], o[1])
                self.remaining = max(self.remaining, o[2] + c.pass_clearance_m)
                self.state = 'AVOID_OUT'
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
            step = max(c.offset_rate_mps, c.lateral_per_m * v) * dt
            self.offset += max(-step, min(step, self.target - self.offset))
            if self.state == 'RETURN' and abs(self.offset) < 0.01:
                self.reset()
        # Keep moving beside the target; stop only once the planned distance is used up unconfirmed.
        if self.state == 'PASSING' and self.remaining <= 0 and (not passed_confirmed or not base_clear):
            return AvoidDecision(True, self.offset, 0.0)
        return AvoidDecision(self.state != 'NORMAL', self.offset,
                             c.speed_limit_mps if self.state != 'NORMAL' else None)
