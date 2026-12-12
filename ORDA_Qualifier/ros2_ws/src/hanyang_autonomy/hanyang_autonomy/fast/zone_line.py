"""Parked-car zone at full speed: one smooth line through the gaps (fast 2026-12-12 22:10 directive).

Everything comes from this run's own sensors at the moment: LiDAR returns are put into the lane frame
through the current centre-line fit (X = metres right of the yellow centre line, s = distance travelled
by speed integration + forward distance). Returns are remembered only from ~8 m behind the car to the
LiDAR horizon, so a car seen from behind keeps bounding the line while the car drives past it. No map,
coordinates, times or distances of the course are stored.

Prior allowed by the team (2026-12-09, as zone_corridor.py): parked cars stand inside a lane, so a return
left of the yellow line bounds the free line on the left (X >= its X + half width + margin) and one right
of it on the right. A return is a rear face or a side: it is extended forward by vehicle_length_m (the
unseen body) and by the ego car's own length on both ends.

Plan (stations every step_m from the car to horizon_m):
  lo(s), hi(s)  hard bounds from the returns;
  lo'(s) = max_s' lo(s') - k|s - s'|, hi'(s) = min_s' hi(s') + k|s - s'|  (slope-limited envelopes, so a
           line inside them never needs more than k metres lateral per metre);
  the line starts where the car is and moves only as much as the envelopes force it; it drifts back to
  the base lane (at return_per_m) only while the next free_m metres hold no return.
Speed: no zone cap. Only (a) a closed gap (lo' > hi') ahead -> brake to stop before it, and (b) a return
on the planned line within stopping distance -> last-moment brake.
"""
from dataclasses import dataclass
import math


@dataclass
class ZoneLineConfig:
    half_width_m: float = 0.9
    margin_m: float = 0.3           # planned gap between the car side and a return
    road_min_m: float = -3.6
    road_max_m: float = 3.6
    roadside_m: float = 0.3         # returns beyond road_min/max by more than this are roadside, ignored
    vehicle_length_m: float = 4.0   # unseen body ahead of a rear-face return
    ego_front_m: float = 1.5        # camera -> front bumper (+ buffer)
    ego_rear_m: float = 4.0         # camera -> rear bumper (+ buffer)
    horizon_m: float = 40.0
    trust_m: float = 16.0           # returns are remembered only this far ahead (lane fit range; farther the
                                    # extrapolated centre line misplaces them by up to 2 m in curves)
    # Home line while the zone is on (lane frame, right of the yellow line): between a lane-1 parked car's right
    # side (~-1.0) and a lane-2 car's left side (~+1.5..+2.0), so the alternating cars need no swings. NaN = base lane.
    home_X: float = float('nan')
    home_per_m: float = 0.07        # approach to the home line
    # Once a left-side (lane-1) car is behind and none is ahead, the next one stands in lane 2: home moves here.
    home_after_left_X: float = float('nan')
    # Until a right-side (lane-2) car has been passed the line stays on the lane-1 side (the zone starts at the
    # blue lane-2 car; ZL9_3 entered still shifted by the crosswalk and hit it). NaN = off.
    home_before_right_X: float = float('nan')
    behind_m: float = 8.0           # returns kept this far behind the camera
    step_m: float = 1.0
    cell_s_m: float = 0.5
    cell_x_m: float = 0.25
    min_hits: int = 2               # a cell counts as an obstacle after this many returns
    beam_rad: float = 0.0262        # LiDAR beam spacing (1.5 deg): the unseen edge between beams
    beam_share: float = 0.5         # inner edge widened by this share of range x beam spacing (closest range seen)
    slope_per_m: float = 0.15       # lateral metres per metre travelled (envelopes)
    return_per_m: float = 0.08      # drift back to the base lane
    free_m: float = 30.0            # ... only while this far ahead holds no return
    lead_m: float = 4.0             # aim beyond the controller look-ahead (the car follows ~0.6 s late)
    speed_mps: float = 22.2
    brake_mps2: float = 15.0
    standoff_m: float = 3.0
    latency_sec: float = 0.25
    lag_decay_m: float = 15.0
    near_m: float = 6.0             # closures / returns nearer than this are beside the car: braking cannot help
    path_half_width_m: float = 0.95  # emergency: returns inside the car body on the planned line
    correction_rate: float = 0.15   # push against a persistent tracking error, per 0.1 s
    correction_max_m: float = 1.0
    correction_leak_per_s: float = 0.5   # the bend's correction must not carry onto the straight (ZL5: +1.2 -> red car)
    # The lane controller cuts ~0.8 m inside in the zone's left bend (ZL2_1 hit the yellow car at aim +0.3,
    # car at -0.6): correct all the time, not only once the plan is steady.
    correction_always: bool = True
    steady_m: float = 0.3


class ZoneLine:
    def __init__(self, config=None):
        self.cfg = config or ZoneLineConfig()
        self.reset()

    def reset(self):
        self.odo = 0.0
        self.cells = {}             # (s index, X index) -> [hits, closest range seen]
        self.started = False
        self.plan = []              # [(s rel. camera, X)]
        self.correction = 0.0
        self.reason = ''
        self.ego = None
        self.ego_X = 0.0
        self.passed_left = False
        self.passed_right = False
        self.closed_at = None

    # -- memory -------------------------------------------------------------------------------
    def add(self, points, side=0):
        """points: lane-frame (X, Z) with Z forward of the camera now; side: -1 / +1 vote of the cluster they
        belong to (its mean X), 0 = by each point's own sign."""
        c = self.cfg
        for X, Z in points:
            if Z < -c.behind_m or Z > min(c.horizon_m, c.trust_m):
                continue
            if X < c.road_min_m - c.roadside_m or X > c.road_max_m + c.roadside_m:
                continue
            k = (int(math.floor((self.odo + Z) / c.cell_s_m)), int(math.floor(X / c.cell_x_m)))
            r = math.hypot(Z, X - self.ego_X)
            vote = side if side else (-1 if X < 0.0 else 1)
            cell = self.cells.get(k)
            if cell is None:
                self.cells[k] = [1, r, vote]
            else:
                cell[0] += 1
                cell[1] = min(cell[1], r)
                cell[2] += vote
        keep = int(math.floor((self.odo - c.behind_m - c.vehicle_length_m) / c.cell_s_m))
        if self.cells and min(k[0] for k in self.cells) < keep:
            self.cells = {k: n for k, n in self.cells.items() if k[0] >= keep}

    def obstacles(self):
        """-> [(s rel. camera, X, side)] of confirmed cells (cell centres), the inner edge (towards the free
        line) widened by the beam gap at the closest range the cell was seen from."""
        c = self.cfg
        out = []
        for (si, xi), (n, r, votes) in self.cells.items():
            if n >= c.min_hits:
                X = (xi + 0.5) * c.cell_x_m
                side = -1 if votes < 0 else 1
                w = c.beam_share * r * c.beam_rad
                X = X + w if side < 0 else X - w
                out.append(((si + 0.5) * c.cell_s_m - self.odo, X, side))
        return out

    # -- plan ---------------------------------------------------------------------------------
    def bounds(self, obstacles, n):
        """Hard bounds per station (index i -> s = i * step) -> (lo, hi) lists."""
        c = self.cfg
        lo = [-1e9] * n
        hi = [1e9] * n
        reach = c.half_width_m + c.margin_m
        for s_o, X, side in obstacles:
            a = s_o - c.ego_front_m
            b = s_o + c.vehicle_length_m + c.ego_rear_m
            i0 = max(0, int(math.ceil(a / c.step_m)))
            i1 = min(n - 1, int(math.floor(b / c.step_m)))
            for i in range(i0, i1 + 1):
                if side < 0:
                    lo[i] = max(lo[i], X + reach)
                else:
                    hi[i] = min(hi[i], X - reach)
        road_lo = c.road_min_m + c.half_width_m
        road_hi = c.road_max_m - c.half_width_m
        lo = [max(v, road_lo) for v in lo]
        hi = [min(v, road_hi) for v in hi]
        return lo, hi

    def envelopes(self, lo, hi):
        k = self.cfg.slope_per_m * self.cfg.step_m
        n = len(lo)
        lo2, hi2 = list(lo), list(hi)
        for i in range(1, n):                       # forward then backward sweeps = max over s' of lo - k|s-s'|
            lo2[i] = max(lo2[i], lo2[i - 1] - k)
            hi2[i] = min(hi2[i], hi2[i - 1] + k)
        for i in range(n - 2, -1, -1):
            lo2[i] = max(lo2[i], lo2[i + 1] - k)
            hi2[i] = min(hi2[i], hi2[i + 1] + k)
        return lo2, hi2

    def line(self, start_X, base_X, lo2, hi2, obstacles, home=False):
        c = self.cfg
        n = len(lo2)
        occupied = sorted(o[0] for o in obstacles)
        X = start_X
        out = []
        closed = None
        for i in range(n):
            s = i * c.step_m
            if i > 0:
                if home:
                    r = c.home_per_m * c.step_m
                    X += max(-r, min(r, self.home_target() - X))
                else:
                    ahead = [o for o in occupied if s - c.ego_rear_m - c.vehicle_length_m <= o <= s + c.free_m]
                    if not ahead:
                        r = c.return_per_m * c.step_m
                        X += max(-r, min(r, base_X - X))
            if lo2[i] > hi2[i]:
                if s < c.near_m:
                    out.append((s, X))         # beside the car (frame noise near the line): keep the line
                    continue
                if closed is None:
                    closed = s
                X = 0.5 * (lo2[i] + hi2[i])
            else:
                X = max(lo2[i], min(hi2[i], X))
            out.append((s, X))
        return out, closed

    def home_target(self):
        c = self.cfg
        if not self.passed_right and not math.isnan(c.home_before_right_X):
            return c.home_before_right_X
        if self.passed_left and not math.isnan(c.home_after_left_X):
            return c.home_after_left_X
        return c.home_X

    def update(self, clusters, fit, speed_mps, dt, base_offset_m, lookahead_m, zone_on=False):
        """clusters: camera-frame [[(x right, z forward), ...], ...] from AvoidancePlanner._clusters.
        Returns (offset relative to base, speed cap or None)."""
        c = self.cfg
        v = max(0.0, float(speed_mps))
        self.odo += v * max(0.0, min(float(dt), 0.5))
        self.ego = -fit.x_at(0.0)
        self.ego_X = self.ego
        pts = []
        for cl in clusters:
            lp = [(x - fit.x_at(max(0.0, z)), z) for x, z in cl]
            mean = sum(X for X, _ in lp) / len(lp) if lp else 0.0
            self.add(lp, -1 if mean < 0.0 else 1)
            pts.extend(lp)
        obstacles = self.obstacles()
        right = [o[0] for o in obstacles if o[2] > 0]
        if right and max(right) < -c.ego_rear_m and not self.passed_right:
            self.passed_right = True       # a lane-2 car is fully behind and none ahead
        left = [o[0] for o in obstacles if o[2] < 0 and (self.passed_right or math.isnan(c.home_before_right_X))]
        if left and max(left) < -c.ego_rear_m and not self.passed_left:
            self.passed_left = True        # a lane-1 car is fully behind and none ahead
        n = int(c.horizon_m / c.step_m) + 1
        lo, hi = self.bounds(obstacles, n)
        lo2, hi2 = self.envelopes(lo, hi)
        if not self.started:
            self.started = True
            self.start_X = self.ego
        # Start from the previous plan near the car (continuity), else from where the car is.
        start = self.ego
        if self.plan:
            start = min(self.plan, key=lambda p: abs(p[0] - v * dt))[1] if dt > 0 else self.plan[0][1]
        home = zone_on and not math.isnan(c.home_X)
        self.plan, closed = self.line(start, base_offset_m, lo2, hi2, obstacles, home)
        self.closed_at = closed
        cap = None
        self.reason = 'free' if not obstacles else 'line'
        if closed is not None:
            room = closed - c.standoff_m - v * c.latency_sec
            cap = math.sqrt(2.0 * c.brake_mps2 * max(0.0, room))
            self.reason = f'closed s={closed:.0f}'
        # Last-moment brake: a return on the planned line within stopping distance.
        stop = v * c.latency_sec + v * v / (2.0 * c.brake_mps2) + c.standoff_m
        for X, Z in pts:
            if c.near_m <= Z <= min(stop, c.trust_m) and c.road_min_m <= X <= c.road_max_m:
                i = min(len(self.plan) - 1, max(0, int(round(Z / c.step_m))))
                # The car lags the plan: predicted position = plan + today's tracking error, fading over lag_decay_m.
                Xp = self.plan[i][1] + (self.ego - self.plan[0][1]) * max(0.0, 1.0 - Z / c.lag_decay_m)
                lo_b = min(Xp, self.plan[i][1]) - c.path_half_width_m
                hi_b = max(Xp, self.plan[i][1]) + c.path_half_width_m
                if lo_b <= X <= hi_b:
                    e = math.sqrt(2.0 * c.brake_mps2 * max(0.0, Z - c.standoff_m))
                    if cap is None or e < cap:
                        cap, self.reason = e, f'path z={Z:.1f} X={X:+.2f}'
        # Aim: planned X at the look-ahead (+ lead), corrected for a persistent tracking error.
        i_aim = min(len(self.plan) - 1, int(round((lookahead_m + c.lead_m) / c.step_m)))
        aim_X = self.plan[i_aim][1]
        here = self.plan[0][1]
        error = here - self.ego
        self.correction *= max(0.0, 1.0 - c.correction_leak_per_s * dt)
        if c.correction_always or abs(self.plan[min(len(self.plan) - 1, 5)][1] - here) <= c.steady_m:
            self.correction += c.correction_rate * error * dt * 10.0
            self.correction = max(-c.correction_max_m, min(c.correction_max_m, self.correction))
        else:
            self.correction *= 0.9
        if c.speed_mps < 22.2:
            cap = c.speed_mps if cap is None else min(cap, c.speed_mps)
        return aim_X + self.correction - base_offset_m, cap
