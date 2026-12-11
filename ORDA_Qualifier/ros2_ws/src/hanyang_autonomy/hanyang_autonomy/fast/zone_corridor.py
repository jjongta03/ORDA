"""Parked-car zone: drive the centre of the free corridor measured by LiDAR.

Prior (allowed by the team, 2026-12-09): the parked cars stand inside a lane, so an obstacle left of
the yellow centre line bounds the corridor on the left and one right of it bounds it on the right.
Everything else comes from the current scan: obstacle points within `window_m` ahead (lane-relative
through the lane fit) give the free gap; the car keeps its base lane while that lane is free and
otherwise aims inside the gap (the middle when tight). No positions, times or distances are stored:
when nothing is seen the target is the base lane.

Coordinates: X right of the yellow centre line, Z forward, metres (camera frame, as AvoidancePlanner).
"""
from dataclasses import dataclass
import math


@dataclass
class CorridorConfig:
    half_width_m: float = 0.9
    margin_m: float = 0.4           # wanted gap to an obstacle on each side
    min_margin_m: float = 0.2       # below this the gap is closed: brake to stop before it
    road_min_m: float = -3.6
    road_max_m: float = 3.6
    window_m: float = 25.0          # obstacles this far ahead shape the target
    behind_m: float = 1.0           # points beside the car (LiDAR 180 deg) still count
    lateral_per_m: float = 0.35     # lateral move per metre travelled
    min_rate_mps: float = 1.0
    speed_mps: float = 15.0         # zone speed with an open corridor
    brake_mps2: float = 12.0
    standoff_m: float = 4.0
    latency_sec: float = 0.3
    correction_rate: float = 0.3    # push against drift, per 0.1 s, only once on the line
    steady_m: float = 0.3           # 'on the line': |target - offset| below this
    correction_max_m: float = 1.0
    path_half_width_m: float = 1.05  # emergency check: points on the car's straight path
    emergency_decel_mps2: float = 15.0


class ZoneCorridor:
    def __init__(self, config=None):
        self.cfg = config or CorridorConfig()
        self.reset()

    def reset(self):
        self.started = False
        self.hold_X = None          # sticky lateral line (lane frame): moved only when the corridor forces it
        self.offset = 0.0           # relative to the base lane offset
        self.target = 0.0
        self.correction = 0.0
        self.bounds = None
        self.reason = ''
        self.ego = None

    def bounds_from(self, points):
        """points: lane-relative (X, Z). Returns (left, right, nearest z of a bounding obstacle)."""
        c = self.cfg
        left, right, z_near = c.road_min_m, c.road_max_m, None
        for X, Z in points:
            if not -c.behind_m <= Z <= c.window_m or not c.road_min_m <= X <= c.road_max_m:
                continue
            if X < 0.0:
                if X > left:
                    left = X
            elif X < right:
                right = X
            if z_near is None or Z < z_near:
                z_near = Z
        return left, right, z_near

    def update(self, clusters, fit, speed_mps, dt, base_offset_m):
        """clusters: car-frame [(x, z), ...] lists. Returns (offset relative to base, speed cap)."""
        c = self.cfg
        v = max(0.0, speed_mps)
        dt = max(0.0, min(float(dt), 0.5))
        self.ego = -fit.x_at(0.0)
        pts = [(x - fit.x_at(max(0.0, z)), z) for cl in clusters for x, z in cl]
        left, right, z_near = self.bounds_from(pts)
        self.bounds = (left, right)
        lo = left + c.half_width_m + c.margin_m
        hi = right - c.half_width_m - c.margin_m
        cap = c.speed_mps
        if not self.started:
            # Start from where the car is (e.g. still shifted for a crosswalk): no swing back first.
            self.started = True
            self.offset = self.ego - base_offset_m
            self.hold_X = self.ego
        home = base_offset_m if self.hold_X is None else self.hold_X
        if lo <= hi:
            X = max(lo, min(hi, home))
            self.reason = 'corridor' if (lo > c.road_min_m + c.half_width_m + c.margin_m
                                          or hi < c.road_max_m - c.half_width_m - c.margin_m) else 'free'
        else:
            X = 0.5 * (left + right)
            room = 0.5 * (right - left) - c.half_width_m
            if room < c.min_margin_m:
                self.reason = f'closed room={room:.2f}'
                if z_near is not None:
                    cap = min(cap, math.sqrt(2.0 * c.brake_mps2 * max(0.0, z_near - c.standoff_m - v * c.latency_sec)))
            else:
                self.reason = f'tight room={room:.2f}'
        if clusters:
            self.hold_X = X
        else:
            self.hold_X = None      # nothing seen at all (zone over): back to the base lane
        self.target = X - base_offset_m
        step = max(c.min_rate_mps, c.lateral_per_m * v) * dt
        self.offset += max(-step, min(step, self.target - self.offset))
        # Corner cutting: push the aim against the persistent error between plan and measured position.
        error = base_offset_m + self.offset - self.ego
        if abs(self.target - self.offset) <= c.steady_m:
            # The lane controller cuts inside in curves (0.4-0.8 m towards the yellow car, run 224420).
            self.correction = max(-c.correction_max_m, min(c.correction_max_m,
                                                           self.correction + c.correction_rate * error * dt * 10))
        aim = self.offset + self.correction
        # Emergency: points on the planned path (lane frame) within stopping distance.
        path = base_offset_m + aim
        stop = v * c.latency_sec + v * v / (2.0 * c.emergency_decel_mps2) + 3.0
        for X, Z in pts:
            if 0.0 < Z <= stop and abs(X - path) <= c.path_half_width_m:
                e = math.sqrt(2.0 * c.emergency_decel_mps2 * max(0.0, Z - 2.0))
                if e < cap:
                    cap, self.reason = e, f'path z={Z:.1f} X={X:+.2f}'
        return aim, cap
