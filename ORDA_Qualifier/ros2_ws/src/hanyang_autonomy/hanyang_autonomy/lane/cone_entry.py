"""Turn from the main road into the cone area when its barrier is open (lap 2+).

Course (simulator captures 2026-12-04): the cone area is grass on the LEFT of the road. A
barrier pole stands on the left road edge; when open (camera label barrier_open) the car turns
left past it into the area. The cone module takes over once the observer sees the corridor
entry ahead (main route_mode becomes CONE). Distances come from speed integration.

Course (team, 2026-12-04): turn left right after the barrier; no curb; the winding cone path
starts about one car length from the road and leads back to the start road (traffic light).
Every quantity here is relative to what the sensors see now; no map or absolute position is
used. PASS triggers when the pole box is tall at the left edge (the pole then ~7-10 m ahead,
from its box bottom with the bev.py camera model). Full left lock turns tighter at low speed.

A manual entry recorded on 2026-12-04 shows the way in: ~16 m before the pole the driver drifts
to the left road edge, passes right beside the pole, then turns hard left across the sidewalk.
So the entry shifts the lane line left before the pole and turns just after it. Through the turn
it steers from the LiDAR cone candidates towards the corridor between the cone rows (full left
lock only while no cone is in view yet). The turn ends when main switches to the cone module
(the observer sees the corridor entry ahead), else after turn_m and search_m.

Excluded from tuning: runs where the car stalled at the road edge during the lap-2 entry with
nothing ahead on the LiDAR (215744, 220905, 223150, 223450). Other teams report an invisible wall
that sometimes appears at this entry in lap 2, so those runs say nothing about the manoeuvre.
"""
from dataclasses import dataclass
import math

from . import bev


@dataclass
class EntryConfig:
    min_confidence: float = 0.5
    confirm_frames: int = 2
    left_max_x_ratio: float = 0.5     # barrier box centre must be in the left half
    # The pole is beside the car when its box is tall (near) and at the left edge. Far away it can
    # also sit at the left edge while the road curves, so height is required (2026-12-04 run).
    passed_x_ratio: float = 0.25
    near_height_ratio: float = 0.45   # box height / image height
    lost_min_height_ratio: float = 0.4  # lost from view counts as passed only after it was this tall
    approach_max_m: float = 120.0     # pole never came near: give up and drive on
    speed_mps: float = 8.0            # speed when PASS triggers (pole ~pass_distance_m ahead)
    # Approach at full speed and brake late: cap = sqrt(speed^2 + 2 decel (d - pass_distance)),
    # d = ground distance of the pole box bottom (bev.py camera model) less the distance driven.
    approach_decel_mps2: float = 4.0
    pass_distance_m: float = 7.0
    # Drift to the left road edge before the pole: the lane line target moves by shift_offset_m
    # (left = negative, the lane controller drives on the centre line) at shift_rate metres per
    # metre driven, starting when the pole is shift_start_m ahead.
    shift_start_m: float = 20.0
    shift_offset_m: float = -2.5
    shift_rate: float = 0.2
    # Turn start relative to the pole (negative = before it). The pole distance at PASS comes
    # from its box bottom, since PASS itself fires anywhere 8-10 m before the pole. Faster turns
    # are wider, so above turn_offset_ref_mps the turn starts turn_offset_slope m earlier per
    # m/s: +0.5 m entered at 8 and 12 m/s, was late at 16 m/s (clipped cones), and -3 m at
    # 8 m/s was too early (next to the building) - runs 224307/224529/224741/225217.
    turn_offset_m: float = 0.5
    turn_offset_ref_mps: float = 12.0
    turn_offset_slope: float = 0.5
    turn_steering: float = -100.0     # full left lock while no cone is in view yet
    turn_speed_mps: float = 8.0       # entered cleanly at 8 m/s; 12-16 m/s swung into the cones
    turn_m: float = 20.0              # cap; normally the cone module takes over first
    search_m: float = 10.0            # then keep following the cones (or straight) this far
    lost_sec: float = 0.6             # pole gone from view this long: it is beside the car
    # Steering in the turn comes from the LiDAR cone candidates (cone observer, base_link x ahead,
    # y left): aim between the left and right cone rows at the look-ahead, or half a corridor
    # width beside the one row in view. The funnel row runs from the pole into the corridor's
    # left boundary and the right row appears as the car turns in (run 033830: rows ~6 m apart).
    follow_half_width_m: float = 3.0
    follow_lookahead_m: float = 4.0
    follow_lookahead_gain_s: float = 0.25
    follow_lookahead_max_m: float = 8.0
    follow_window_m: float = 10.0     # use cones 1 m .. this far ahead
    follow_match_m: float = 3.0       # a row counts at the look-ahead if a cone is this close to it
    cone_max_age_sec: float = 0.3
    wheelbase_m: float = 2.5
    max_wheel_angle_rad: float = 0.55
    # Entrance gap (team proposal 2026-12-05): the left entrance cone is the far end of the funnel
    # row (chained from the nearest cone on the left, steps <= funnel_step_m); the right one is
    # the cone 4-9 m from it further along and to its right. Seen from the road the entrance lies
    # almost across the car's heading, so a lateral split finds it too late. Steer for a point
    # gap_aim_left of the way from the right cone to the left one and keep the cone module out
    # until the right entrance cone is beside the car (run 133343 handed over early and grazed it).
    funnel_seed_y_m: tuple = (3.5, 7.5)
    funnel_seed_x_max_m: float = 6.0
    funnel_step_m: float = 2.6
    entrance_width_m: tuple = (4.0, 9.0)
    gap_aim_left: float = 0.7         # 0.6 still passed close to the right cone (runs 144020/144427)
    gap_passed_x_m: float = 1.0       # right entrance cone this close ahead: through the entrance
    # Raw LiDAR clusters reach the right entrance cone at ~16-19 m, ~5 m earlier than the cone
    # observer (12 m range): cone-sized clusters, broken walls (neighbours < 1.2 m) dropped.
    raw_max_range_m: float = 22.0
    # Once found, the two entrance cones are tracked scan to scan (moved by the driven distance
    # and the estimated yaw, then matched within track_gate_m): the angled rows otherwise make the
    # split pick other cones as the car turns.
    track_gate_m: float = 1.5
    track_max_misses: int = 5
    yaw_gain: float = 0.5             # the simulator yaws ~half the bicycle model (runs 214149/215400)
    # LiDAR check of the cone-based entry steering (lane_node): candidate arcs that pass within
    # lidar_half_width_m of a raw return are rejected (runs 154259..154856 clipped the left row).
    lidar_steer: bool = False
    lidar_half_width_m: float = 1.0
    lidar_clearance_m: float = 0.8


def cone_clusters(ranges, angle_min, angle_increment, max_range_m=22.0, forward_offset_m=0.3):
    """Cone-sized clusters (x ahead, y left) of a planar scan; walls and wall fragments dropped."""
    points = []
    for i, r in enumerate(ranges):
        if r is None or not math.isfinite(r) or not 0.2 < r <= max_range_m:
            points.append(None)
            continue
        a = angle_min + i * angle_increment
        points.append((forward_offset_m + r * math.cos(a), r * math.sin(a), r))
    clusters, current = [], []
    for p in points + [None]:
        if p is not None and current:
            gap = max(0.6, 3.0 * p[2] * abs(angle_increment))
            if math.dist(p[:2], current[-1][:2]) <= gap:
                current.append(p)
                continue
        if current:
            clusters.append(current)
        current = [p] if p is not None else []
    cones = []
    for k, c in enumerate(clusters):
        if len(c) > 4 or math.dist(c[0][:2], c[-1][:2]) > 0.9:
            continue                                            # wall or vehicle
        cx, cy = sum(q[0] for q in c) / len(c), sum(q[1] for q in c) / len(c)
        neighbours = [clusters[j] for j in (k - 1, k + 1) if 0 <= j < len(clusters)]
        if any(min(math.dist((cx, cy), q[:2]) for q in n) < 1.2 for n in neighbours):
            continue                                            # fragment of a broken wall
        cones.append((cx, cy))
    return cones


class ConeEntry:
    def __init__(self, config=None):
        self.cfg = config or EntryConfig()
        self.reset()

    def reset(self):
        self.phase = 'IDLE'
        self.seen = 0
        self.distance = 0.0
        self.last_seen_ns = None
        self.max_height = 0.0
        self.pole_m = None            # estimated distance ahead to the pole (APPROACH)
        self.turn_at = 0.0            # PASS: distance to drive before turning
        self.offset_m = 0.0           # lateral shift of the lane line target (left < 0)
        self.cones = None             # (stamp_ns, [(x, y), ...]) latest LiDAR cone candidates
        self.raw = None               # (stamp_ns, [(x, y), ...]) own clusters of the raw scan
        self.steer_source = '-'       # what the last turn command was based on (for the log)
        self.gap = None               # (centre, right cone) of the entrance last seen
        self.gap_passed = False       # the car is through the entrance gap
        self.travel = 0.0             # distance driven since the entry began
        self.gap_travel = None        # travel when the gap was last seen
        self.track = None             # tracked entrance cones {'L', 'R', 'stamp', 'misses'}
        self.merged = None            # observer + raw cone points of the current step
        self.last_steer = 0.0         # last steering command (for the yaw estimate)
        self.done = False             # entered (or gave up) once; never re-trigger

    def observe_cones(self, stamp_ns, points):
        """points: cone observer candidates (x ahead, y left) in metres from the scan at stamp_ns."""
        self.cones = (stamp_ns, list(points))

    def observe_scan(self, stamp_ns, ranges, angle_min, angle_increment):
        """Raw scan: cone-sized clusters out to raw_max_range_m, beyond the observer's reach."""
        self.raw = (stamp_ns, cone_clusters(ranges, angle_min, angle_increment, self.cfg.raw_max_range_m))

    def fresh_cones(self, now_ns):
        c = self.cfg
        if now_ns is None:
            return None

        def fresh(source):
            return source is not None and abs(now_ns - source[0]) / 1e9 <= c.cone_max_age_sec

        observed = self.cones[1] if fresh(self.cones) else None
        raw = self.raw[1] if fresh(self.raw) else None
        if observed is None and raw is None:
            return None
        merged = list(observed or [])
        merged += [p for p in raw or [] if all(math.dist(p, q) > 0.8 for q in merged)]
        return merged

    def cone_stamp(self):
        return max(s[0] for s in (self.cones, self.raw) if s is not None)

    def entrance_gap(self, points):
        """-> (aim point, right cone, left cone) of the entrance, or None."""
        c = self.cfg
        lo, hi = c.funnel_seed_y_m
        seeds = [p for p in points if lo < p[1] < hi and 0.0 < p[0] <= c.funnel_seed_x_max_m]
        if not seeds:
            return None
        chain = [min(seeds, key=lambda p: p[0])]
        while True:                                            # follow the funnel row outwards
            nxt = [p for p in points if p[0] > chain[-1][0] and p[1] >= lo
                   and math.dist(p, chain[-1]) <= c.funnel_step_m]
            if not nxt:
                break
            chain.append(min(nxt, key=lambda p: math.dist(p, chain[-1])))
        l = chain[-1]
        wmin, wmax = c.entrance_width_m
        rights = [p for p in points if p[0] > max(0.5, l[0] - 3.0) and -3.0 < p[1] < l[1] - 1.5
                  and wmin <= math.dist(p, l) <= wmax]
        if not rights:
            return None
        # The right row's nearest cone bounds the entrance; a farther one of the same row taken
        # instead let the car run into the nearer one (run 144209).
        r = min(rights, key=lambda p: p[0])
        a = c.gap_aim_left
        return (r[0] + a * (l[0] - r[0]), r[1] + a * (l[1] - r[1])), r, l

    def pursuit(self, x, y):
        c = self.cfg
        curvature = 2.0 * y / (x * x + y * y)                  # pure pursuit to (x, y)
        angle = math.atan(curvature * c.wheelbase_m)
        return max(-100.0, min(100.0, -angle / c.max_wheel_angle_rad * 100.0))

    def update_gap(self, speed_mps):
        """Find the entrance once, then track its two cones over new scans."""
        c = self.cfg
        stamp, points = self.cone_stamp(), self.merged
        if self.track is not None and stamp == self.track['stamp']:
            return
        if self.track is None:
            found = self.entrance_gap(points)
            if found is None or found[0][1] < 1.0:             # only an entrance ahead-left
                return
            _, r, l = found
            self.track = {'L': l, 'R': r, 'stamp': stamp, 'misses': 0}
            return
        dt = max(0.0, (stamp - self.track['stamp']) / 1e9)
        d = max(0.0, speed_mps) * dt
        steer_angle = -self.last_steer / 100.0 * c.max_wheel_angle_rad
        yaw = d * math.tan(steer_angle) / c.wheelbase_m * c.yaw_gain   # + = car turned left
        cos_y, sin_y = math.cos(yaw), math.sin(yaw)
        matched = 0
        for key in ('L', 'R'):
            x, y = self.track[key]
            x -= d
            px, py = x * cos_y + y * sin_y, -x * sin_y + y * cos_y   # into the new car frame
            near = min(points, key=lambda p: math.hypot(p[0] - px, p[1] - py), default=None)
            if near is not None and math.hypot(near[0] - px, near[1] - py) <= c.track_gate_m:
                self.track[key] = near
                matched += 1
            else:
                self.track[key] = (px, py)
        self.track['stamp'] = stamp
        self.track['misses'] = 0 if matched else self.track['misses'] + 1
        found = self.entrance_gap(points)                      # a nearer right cone came into view
        l = self.track['L']
        if (found is not None and found[1][0] < self.track['R'][0] - 1.0
                and found[1][1] < l[1] - 1.5 and math.dist(found[1], l) >= 3.0):
            self.track['R'] = found[1]
            self.track['misses'] = 0
        if self.track['misses'] > c.track_max_misses:
            self.track = None

    def gap_steering(self, speed_mps, now_ns):
        """Steering for the entrance gap, or None if none tracked; marks the gap passed."""
        if self.gap_passed:
            return None
        self.merged = self.fresh_cones(now_ns)
        if self.merged is None:
            return None
        self.update_gap(speed_mps)
        if self.track is None:
            return None
        (lx, ly), (rx, ry) = self.track['L'], self.track['R']
        a = self.cfg.gap_aim_left
        aim = (rx + a * (lx - rx), ry + a * (ly - ry))
        self.gap, self.gap_travel = (aim, (rx, ry)), self.travel
        if rx <= self.cfg.gap_passed_x_m:
            self.gap_passed = True                             # right entrance cone beside the car
            return None
        self.steer_source = 'entrance gap'
        gx, gy = self.gap[0]
        return self.pursuit(max(gx, 3.0), gy)

    @property
    def hold_cone_route(self):
        """Keep the cone module from taking over until the car is through the entrance gap; only
        while that gap was seen within the last few metres (never hold on a gap never seen)."""
        return (self.phase in ('PASS', 'TURN_IN', 'SEARCH') and not self.gap_passed
                and self.gap_travel is not None and self.travel - self.gap_travel <= 6.0)

    def cone_steering(self, speed_mps, now_ns):
        """Steering towards the corridor from fresh cone candidates, or None if none in view."""
        c = self.cfg
        steering = self.gap_steering(speed_mps, now_ns)
        if steering is not None:
            return steering
        points = self.fresh_cones(now_ns)
        if points is None:
            return None
        L = min(c.follow_lookahead_max_m, c.follow_lookahead_m + c.follow_lookahead_gain_s * max(0.0, speed_mps))
        ahead = [(x, y) for x, y in points if 1.0 <= x <= c.follow_window_m]

        def row_at(points):
            if not points:
                return None
            x, y = min(points, key=lambda p: abs(p[0] - L))
            return y if abs(x - L) <= c.follow_match_m else None

        left = row_at([p for p in ahead if p[1] > 0.3])
        right = row_at([p for p in ahead if p[1] < -0.3])
        if left is not None and right is not None and 2.0 < left - right < 10.0:
            aim, self.steer_source = (left + right) / 2.0, 'cones both sides'
        elif left is not None:
            aim, self.steer_source = left - c.follow_half_width_m, 'left cone row'
        elif right is not None:
            aim, self.steer_source = right + c.follow_half_width_m, 'right cone row'
        else:
            return None
        return self.pursuit(L, aim)

    @staticmethod
    def ground_distance(box, height):
        """Forward ground distance [m] of a box bottom (bev.py model, scaled to the image)."""
        scale = height / 360.0
        below = box[3] - bev.CY * scale
        return bev.F * scale * bev.CAM_H / below if below > 1.0 else None

    def observe(self, stamp_ns, width, height, boxes):
        """boxes: confident barrier_open xyxy from the camera frame at stamp_ns."""
        if self.done:
            return
        c = self.cfg
        left = [b for b in boxes if (b[0] + b[2]) / 2 <= c.left_max_x_ratio * width]
        distances = [d for d in (self.ground_distance(b, height) for b in left) if d is not None]
        if self.phase == 'IDLE':
            self.seen = self.seen + 1 if left else 0
            if self.seen >= c.confirm_frames:
                self.phase, self.last_seen_ns, self.distance = 'APPROACH', stamp_ns, 0.0
                self.max_height = 0.0
                self.pole_m = min(distances, default=None)
        elif self.phase == 'APPROACH':
            if left:
                self.last_seen_ns = stamp_ns
                if distances:
                    self.pole_m = min(distances)
                self.max_height = max(self.max_height, max((b[3] - b[1]) / height for b in left))
                if any((b[0] + b[2]) / 2 <= c.passed_x_ratio * width
                       and (b[3] - b[1]) / height >= c.near_height_ratio for b in left):
                    pole = min(distances) if distances else c.pass_distance_m
                    self.phase, self.distance = 'PASS', 0.0
                    self.turn_at = max(0.0, pole + c.turn_offset_m)
            elif ((stamp_ns - self.last_seen_ns) / 1e9 > c.lost_sec
                  and self.max_height >= c.lost_min_height_ratio):
                self.phase, self.distance = 'PASS', 0.0          # left the view beside the car
                self.turn_at = max(0.0, (self.pole_m or 0.0) + c.turn_offset_m)

    def route_is_cone(self):
        """Main switched to the cone module: the entry is complete."""
        if self.phase != 'IDLE':
            self.phase, self.done = 'IDLE', True
        self.offset_m = 0.0
        self.gap_passed = True

    def step(self, speed_mps, dt, now_ns=None):
        """-> (steering or None to keep lane steering, speed cap or None).
        offset_m is the lateral shift to add to the lane controller target meanwhile.
        now_ns: current sensor stamp, to judge whether the cone candidates are fresh."""
        c = self.cfg
        if self.phase == 'IDLE':
            self.offset_m = 0.0
            return None, None
        moved = max(0.0, speed_mps) * max(0.0, dt)
        self.distance += moved
        self.travel += moved
        shifting = self.phase == 'PASS' or (
            self.phase == 'APPROACH' and self.pole_m is not None and self.pole_m <= c.shift_start_m)
        target = c.shift_offset_m if shifting else 0.0
        limit = c.shift_rate * moved
        self.offset_m += max(-limit, min(limit, target - self.offset_m))
        if self.phase == 'APPROACH':
            if self.distance > c.approach_max_m:
                self.phase, self.done, self.offset_m = 'IDLE', True, 0.0   # never came near: drive on
                return None, None
            if self.pole_m is None:
                return None, c.speed_mps                          # no distance yet: be safe
            self.pole_m = max(0.0, self.pole_m - moved)
            room = max(0.0, self.pole_m - c.pass_distance_m)
            return None, math.sqrt(c.speed_mps ** 2 + 2.0 * c.approach_decel_mps2 * room)
        if self.phase == 'PASS':
            steering = self.gap_steering(speed_mps, now_ns)
            if steering is not None:
                self.phase, self.distance = 'TURN_IN', 0.0     # entrance in view ahead-left: go in
                self.last_steer = steering
                return steering, c.turn_speed_mps
            self.last_steer = 0.0
            early = c.turn_offset_slope * max(0.0, speed_mps - c.turn_offset_ref_mps)
            if self.distance >= self.turn_at - early:
                self.phase, self.distance = 'TURN_IN', 0.0
            return None, c.turn_speed_mps
        if self.phase in ('TURN_IN', 'SEARCH'):
            steering = self.cone_steering(speed_mps, now_ns)
            if steering is None:                              # no cone in view yet
                steering = c.turn_steering if self.phase == 'TURN_IN' else 0.0
                self.steer_source = 'no cones: full lock' if self.phase == 'TURN_IN' else 'no cones: straight'
            if self.phase == 'TURN_IN' and self.distance >= c.turn_m:
                self.phase, self.distance = 'SEARCH', 0.0
            elif self.phase == 'SEARCH' and self.distance >= c.search_m:
                self.phase, self.done = 'FAILED', True
            self.last_steer = steering
            return steering, c.turn_speed_mps
        return 0.0, 0.0                                       # FAILED: stop

    @property
    def active(self):
        return self.phase not in ('IDLE',)
