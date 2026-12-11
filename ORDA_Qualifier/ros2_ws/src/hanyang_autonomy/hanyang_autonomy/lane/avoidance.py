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
    detection_max_m: float = 14.0
    min_points: int = 2
    confirm_scans: int = 3
    confirmed_scans: int = 2    # consecutive scans after target confirmation
    cluster_gap_m: float = 0.75
    offset_rate_mps: float = 0.35    # minimum lateral shift rate
    lateral_per_m: float = 0.35      # lateral shift per metre travelled (same path shape at any speed)
    speed_limit_mps: float = 1.0
    curve_lat_accel_mps2: float = 0.0  # 0: retain the normal lane curve limit
    curve_preview_m: float = 12.0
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
    # Emergency brake on the predicted path of the car itself (from its measured offset to the
    # centre line), independent of where the plan assumes the car is.
    emergency_margin_m: float = 0.15
    emergency_decel_mps2: float = 15.0
    emergency_buffer_m: float = 1.5  # stop this far before the point
    creep_zone_m: float = 2.0        # front-corner points the arc turns away from allow a creep
    creep_mps: float = 1.0
    # While avoiding, the aim is pushed against the persistent drift from the plan (corner cutting):
    # the push accumulates correction_rate x error per scan, up to correction_max_m.
    correction_rate: float = 0.3
    correction_max_m: float = 1.0
    # Opt-in for the fast profile: planned offset zero is not measured alignment.
    return_confirm_sec: float = 0.0
    return_lateral_m: float = 0.35
    return_heading_rad: float = 0.12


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
        self.nearest = None      # nearest obstacle of the last scan (diagnostics)
        self.ego = None          # measured centre-line-relative position of the car
        self.raw_points = []
        self.correction = 0.0    # accumulated lateral push against drift while avoiding
        self.emergency = None    # (z, speed cap) of the last emergency brake, for logs
        self.limit_reason = None
        self.corridor_obstacle = None
        self.side = 0            # -1 passing on its left, +1 on its right
        self.return_aligned_sec = 0.0

    def brake_limit(self, z):
        """Speed from which the car can still stop standoff_m before an obstacle at z."""
        c = self.cfg
        return math.sqrt(2.0 * c.brake_decel_mps2 * max(0.0, z - c.standoff_m))

    def curve_speed_limit(self, fit):
        """Curve limit used only during active avoidance; None means no curve cap."""
        c = self.cfg
        if c.curve_lat_accel_mps2 <= 0:
            return None
        curvature = max(abs(fit.curvature_at(2.5 + i * (c.curve_preview_m - 2.5) / 5.0))
                        for i in range(6))
        return math.sqrt(c.curve_lat_accel_mps2 / curvature) if curvature > 1e-3 else None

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

    def band_at(self, z, ego, aim):
        """Centre-line-relative lateral span the car may occupy after z metres: from where it is
        now (it can keep cutting a corner) to where the plan moves it at lateral_per_m."""
        delta = aim - ego
        planned = ego + math.copysign(min(abs(delta), self.cfg.lateral_per_m * max(0.0, z)), delta)
        return min(ego, planned), max(ego, planned)

    def update(self, ranges, angle_min, angle_inc, fit, speed_mps, dt,
               range_min=0.15, range_max=35.0, *, vehicle_confirmed=False,
               passed_confirmed=False, vehicle_check=None, lookahead_m=8.0):
        """Plan, correct the car's lateral drift while avoiding, then cap the speed for anything on
        the arc the lane controller will actually drive (car frame, no centre-line extrapolation)."""
        self.ego = None
        self.limit_reason = None
        self.corridor_obstacle = None
        decision = self._plan(ranges, angle_min, angle_inc, fit, speed_mps, dt, range_min, range_max,
                              vehicle_confirmed=vehicle_confirmed, passed_confirmed=passed_confirmed,
                              vehicle_check=vehicle_check)
        if decision.speed_limit_mps == 0.0:
            self.return_aligned_sec = 0.0
        self.emergency = None
        if self.ego is None:
            return decision
        c, v = self.cfg, max(0.0, speed_mps)
        offset = decision.offset_m
        if self.state != 'NORMAL':
            # In corners the car runs inside its plan; accumulate a push of the aim the other way.
            error = self.base_offset_m + self.offset - self.ego
            if self.limit_reason != 'return_wait_clear':
                self.correction = max(-c.correction_max_m, min(c.correction_max_m,
                                                               self.correction + c.correction_rate * error))
            # Keep the corrected aim inside the same road bounds used when selecting a bypass.
            # Clamp the correction itself so accumulated error cannot wind up past the boundary.
            half = c.vehicle_half_width_m + c.margin_m
            left = c.road_min_m + half - self.base_offset_m - self.offset
            right = c.road_max_m - half - self.base_offset_m - self.offset
            if left <= right:
                self.correction = max(left, min(right, self.correction))
            offset = self.offset + self.correction
        else:
            self.correction = 0.0
        if decision.speed_limit_mps == 0.0:
            return AvoidDecision(decision.active, offset, 0.0)
        # The controller steers towards (x_L, L): approximate its path by the circle through it.
        L = max(1.0, lookahead_m)
        x_l = fit.x_at(L) + self.base_offset_m + offset
        k = 2.0 * x_l / (L * L + x_l * x_l)
        stop = v * c.latency_sec + v * v / (2.0 * c.emergency_decel_mps2) + c.emergency_buffer_m + 2.0
        width = c.vehicle_half_width_m + c.emergency_margin_m
        hits = []
        for x, z in self.raw_points:
            if z <= stop:
                kz = k * z
                arc = 0.0 if abs(k) < 1e-6 else (1.0 - math.sqrt(max(0.0, 1.0 - kz * kz))) / k
                if abs(x - arc) <= width:
                    cap = math.sqrt(2.0 * c.emergency_decel_mps2 * max(0.0, z - c.emergency_buffer_m))
                    # Something at the front corner that the arc is already turning away from: creep
                    # out instead of freezing beside it.
                    if z <= c.creep_zone_m and abs(k) > 1e-3 and (x - arc) * k < 0:
                        cap = max(cap, c.creep_mps)
                    hits.append((z, cap))
        if not hits:
            return AvoidDecision(decision.active, offset, decision.speed_limit_mps)
        z = min(h[0] for h in hits)
        limit = min(h[1] for h in hits)
        self.emergency = (z, limit)
        if decision.speed_limit_mps is not None and decision.speed_limit_mps <= limit:
            limit = decision.speed_limit_mps
        else:
            self.limit_reason = 'emergency_path'
        return AvoidDecision(decision.active, offset, limit)

    def _plan(self, ranges, angle_min, angle_inc, fit, speed_mps, dt,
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
            self.limit_reason = 'lane_unreliable'
            return AvoidDecision(self.state != 'NORMAL', self.offset, 0.0)
        dt = max(0.0, min(float(dt), 0.5))
        v = max(0.0, speed_mps)
        # Look far enough to brake to standoff_m from the current speed.
        self.reach = min(c.detection_far_m, max(
            c.detection_max_m, v * v / (2.0 * c.brake_decel_mps2) + v * c.latency_sec + c.standoff_m))
        clusters = self._clusters(ranges, angle_min, angle_inc, range_min, range_max)
        # Where the car really is: in corners it runs off the centre line (e.g. cuts inside).
        self.ego = -fit.x_at(0.0)
        self.raw_points = [(x, z) for cluster in clusters for x, z in cluster if 0.0 < z <= self.reach]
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
        self.nearest = min(obstacles, key=lambda o: o[2]) if obstacles else None   # for diagnostics
        # Path feasibility/blocking only uses the near range where the lane fit is reliable.
        local = [o for o in obstacles if o[2] <= c.detection_max_m]
        half = c.vehicle_half_width_m + c.margin_m
        # Corridor along the car's predicted span (from its measured position to the lane line).
        corridor = []
        for o in obstacles:
            # A long cluster may have its closest point beside the car while a
            # different, distant point lies in the path. Only points in the
            # predicted corridor can set the braking distance.
            in_path = []
            for x, z in o[3]:
                relative_x = x - fit.x_at(z)
                lo, hi = self.band_at(z, self.ego, self.base_offset_m)
                if lo - half <= relative_x <= hi + half:
                    in_path.append(z)
            if in_path:
                corridor.append((o[0], o[1], min(in_path), o[3]))
        obstacle = min(corridor, key=lambda o: o[2]) if corridor else None
        self.corridor_obstacle = obstacle
        body = c.vehicle_half_width_m

        def near(lateral, width):
            """Points closer than detection_min_m at this lateral position."""
            return any(abs(x - lateral) <= width for x, z in nearby if 0.0 < z < c.detection_min_m)

        # The car drifts off its plan in corners; keep that much more room on the obstacle side.
        drift = max(-1.0, min(1.0, self.ego - (self.base_offset_m + self.offset)))

        def left_of(o):
            return o[0] - half - 0.05 - max(0.0, drift)

        def right_of(o):
            return o[1] + half + 0.05 + max(0.0, -drift)

        def clear_path(path, target=None):
            """Inside the road and free of local obstacles other than the one being bypassed."""
            return (c.road_min_m <= path - half and path + half <= c.road_max_m
                    and not any((target is None or o[3] is not target[3]) and o[0] <= path + half and o[1] >= path - half
                                for o in local))

        if self.state == 'NORMAL':
            if obstacle is None:
                self.confirm, self.last_candidate = 0, None
                if self.unclassified_stop:
                    self.clear_scans += 1
                    if self.clear_scans < c.confirm_scans:
                        self.limit_reason = 'unclassified_clearance_wait'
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
                    self.limit_reason = 'unclassified_obstacle'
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
                if self.confirm < c.confirmed_scans or obstacle[2] > c.detection_max_m:
                    self.limit_reason = 'target_confirmation_or_range'
                    return AvoidDecision(False, 0.0, self.hold_limit)
                if self.confirm >= c.confirmed_scans:
                    candidates = [left_of(obstacle), right_of(obstacle)]
                    feasible = [path for path in candidates if clear_path(path, obstacle)]
                    if not feasible:
                        self.limit_reason = 'no_feasible_bypass'
                        return AvoidDecision(False, 0.0, self.hold_limit)
                    path = min(feasible, key=lambda x: abs(x - self.base_offset_m))
                    self.target = path - self.base_offset_m
                    self.remaining = obstacle[2] + c.pass_clearance_m
                    self.extent = (obstacle[0], obstacle[1])
                    self.side = -1 if path < (obstacle[0] + obstacle[1]) / 2 else 1
                    self.state = 'AVOID_OUT'
        else:
            if not (vehicle_confirmed or c.all_obstacles):
                self.limit_reason = 'target_confirmation_lost'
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
                    path = left_of(o) if self.side < 0 else right_of(o)
                    if not clear_path(path, o):
                        # This side is closed (road edge or another obstacle): try the other side.
                        other = right_of(o) if self.side < 0 else left_of(o)
                        if not clear_path(other, o):
                            self.limit_reason = 'both_bypass_sides_blocked'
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
            path = self.base_offset_m + (self.offset if self.state == 'RETURN' else self.target)
            blocked = [o for o in local if o[0] <= path + body and o[1] >= path - body]
            if blocked:
                # Bypass the nearest blocking obstacle on whichever side is open.
                o = min(blocked, key=lambda item: item[2])
                options = [p for p in (left_of(o), right_of(o)) if clear_path(p, o)]
                if not options:
                    self.limit_reason = 'new_obstacle_no_bypass'
                    return AvoidDecision(True, self.offset, 0.0)
                p = min(options, key=lambda item: abs(item - path))
                self.target, self.side = p - self.base_offset_m, (-1 if p < (o[0] + o[1]) / 2 else 1)
                self.extent = (o[0], o[1])
                self.remaining = max(self.remaining, o[2] + c.pass_clearance_m)
                self.state = 'AVOID_OUT'
            # Never drive into something right in front of where the car actually is.
            if near(self.ego, body):
                self.limit_reason = 'obstacle_immediately_ahead'
                return AvoidDecision(True, self.offset, 0.0)
            if self.state == 'AVOID_OUT' and abs(self.offset - self.target) < 0.01:
                self.state = 'PASSING'
            base_clear = not any(abs(x - self.base_offset_m) <= half for x, _ in nearby)
            if self.state == 'PASSING' and self.remaining <= 0 and passed_confirmed and base_clear:
                self.state = 'RETURN'
            if self.state == 'RETURN':
                if not passed_confirmed:
                    self.limit_reason = 'return_not_clear'
                    return AvoidDecision(True, self.offset, 0.0)
                if not base_clear:
                    # Hold the current line until the original lane clears. The
                    # emergency path check in update still stops for anything
                    # directly ahead; do not steer into the blocked return.
                    self.target = self.offset
                    self.limit_reason = 'return_wait_clear'
                    return AvoidDecision(True, self.offset, min(c.creep_mps, c.speed_limit_mps))
                self.target = 0.0
        if self.state != 'NORMAL':
            step = max(c.offset_rate_mps, c.lateral_per_m * v) * dt
            self.offset += max(-step, min(step, self.target - self.offset))
            if self.state == 'RETURN' and abs(self.offset) < 0.01:
                if c.return_confirm_sec <= 0:
                    self.reset()
                else:
                    aligned = (abs(self.ego - self.base_offset_m) <= c.return_lateral_m
                               and abs(fit.heading_at(0.0)) <= c.return_heading_rad
                               and abs(self.correction) <= c.return_lateral_m
                               and 0 < dt <= 0.2)
                    self.return_aligned_sec = self.return_aligned_sec + dt if aligned else 0.0
                    if self.return_aligned_sec >= c.return_confirm_sec:
                        self.reset()
                    else:
                        self.limit_reason = 'return_alignment_wait'
            else:
                self.return_aligned_sec = 0.0
        # Keep moving beside the target; stop only once the planned distance is used up unconfirmed.
        if self.state == 'PASSING' and self.remaining <= 0 and (not passed_confirmed or not base_clear):
            self.limit_reason = 'pass_not_confirmed'
            return AvoidDecision(True, self.offset, 0.0)
        return AvoidDecision(self.state != 'NORMAL', self.offset,
                             c.speed_limit_mps if self.state != 'NORMAL' else None)
