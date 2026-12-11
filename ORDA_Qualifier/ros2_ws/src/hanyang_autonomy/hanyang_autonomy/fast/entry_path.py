"""Outside approach and a heading-constrained curve through the observed cone gate.

Only the entry geometry changes. ConeEntry still owns the gate, speed envelope,
stale-data handling, search budget and handoff. Coordinates: x forward, y left.
"""
from dataclasses import replace
import math
import time

from ..lane.cone_entry import ConeEntry
from .entry_optimization import optimize_entry,curvature,clearance_to_returns
from .entry_time import optimize_entry_time,quintic_path


def smoothstep(t):
    t = max(0.0, min(1.0, t))
    return t*t*t*(10.0 + t*(-15.0 + 6.0*t))


def gate_curve(left, right, handle_ratio=0.45):
    """Cubic with forward initial tangent and a tangent normal to the cone gate."""
    gx, gy = (left[0]+right[0])*0.5, (left[1]+right[1])*0.5
    dx, dy = left[0]-right[0], left[1]-right[1]
    width = math.hypot(dx, dy)
    if width < 3.0 or gx < 1.0:
        return ()
    nx, ny = dy/width, -dx/width
    if nx*gx + ny*gy < 0:
        nx, ny = -nx, -ny
    length = math.hypot(gx, gy)
    h = length*handle_ratio
    p1, p2 = (h, 0.0), (gx-h*nx, gy-h*ny)
    points = []
    for i in range(41):
        t = i/40.0
        u = 1.0-t
        points.append((3*u*u*t*p1[0]+3*u*t*t*p2[0]+t*t*t*gx,
                       3*u*u*t*p1[1]+3*u*t*t*p2[1]+t*t*t*gy))
    return tuple(points)


def path_target(path, lookahead):
    remaining = lookahead
    for a, b in zip(path, path[1:]):
        length = math.dist(a, b)
        if remaining <= length:
            t = remaining/max(length, 1e-9)
            return a[0]+t*(b[0]-a[0]), a[1]+t*(b[1]-a[1])
        remaining -= length
    return path[-1]


class OutsideEntry(ConeEntry):
    def __init__(self, config, outside_m=2.0, start_m=55.0, settled_m=30.0):
        self.outside_m = max(0.0, outside_m)
        self.start_m, self.settled_m = start_m, settled_m
        super().__init__(config)

    def reset(self):
        super().reset()
        self.path = ()
        self.optimization = {}
        self.returns = ()
        self.applied_curvature = 0.0
        self.command_at = None
        self.command_steering = 0.0
        self.time_scan = None
        self.time_parameters = None
        self.time_diagnostics = {}

    def observe_command(self,command):
        self.command_at=time.monotonic()
        self.command_steering=float(command)

    def current_steering(self):
        return (self.command_steering if self.command_at is not None
                and time.monotonic()-self.command_at<=.2 else self.last_steer)

    def on_applied_steering(self, command):
        # The LiDAR arc guard may change the requested steering. Predict the
        # next gate observation from the final main command when available;
        # otherwise use this guarded request sent to main, before its limiter.
        self.last_steer = (self.current_steering() if self.command_at is not None
                           and time.monotonic()-self.command_at<=.2 else float(command))
        self.applied_curvature = (self.cfg.yaw_gain*math.tan(-self.last_steer/100.*self.cfg.max_wheel_angle_rad)
                                  /self.cfg.wheelbase_m)

    def observe_scan(self, stamp_ns, ranges, angle_min, angle_increment):
        super().observe_scan(stamp_ns,ranges,angle_min,angle_increment)
        self.returns = (stamp_ns, tuple((.3+r*math.cos(angle_min+i*angle_increment),
                                        r*math.sin(angle_min+i*angle_increment))
            for i,r in enumerate(ranges) if math.isfinite(r) and .2<r<=self.cfg.raw_max_range_m))

    def entrance_gap(self, points):
        # Moving right makes the same left funnel appear farther to the left.
        original = self.cfg
        self.cfg = replace(original, funnel_seed_y_m=(original.funnel_seed_y_m[0],
                           original.funnel_seed_y_m[1]+self.outside_m))
        try:
            return super().entrance_gap(points)
        finally:
            self.cfg = original

    def gap_steering(self, speed_mps, now_ns):
        legacy = super().gap_steering(speed_mps, now_ns)
        self.path = ()
        if legacy is None or self.track is None:
            return legacy
        path = gate_curve(self.track['L'], self.track['R'])
        if not path:
            return legacy
        obstacles = self.merged or []
        if self.returns and abs(now_ns-self.returns[0])/1e9<=self.cfg.cone_max_age_sec:
            obstacles = self.returns[1]
        optimized = optimize_entry(self.track['L'],self.track['R'],path,obstacles,
            half_width=self.cfg.lidar_half_width_m,margin=self.cfg.lidar_clearance_m,
            start_curvature=self.applied_curvature,
            max_curvature=self.cfg.yaw_gain*math.tan(self.cfg.max_wheel_angle_rad)/self.cfg.wheelbase_m)
        self.optimization = optimized.diagnostics
        if optimized.points:
            path = optimized.points
        L = min(self.cfg.follow_lookahead_max_m,
                self.cfg.follow_lookahead_m+self.cfg.follow_lookahead_gain_s*max(0.,speed_mps))
        scan_stamp=self.returns[0] if self.returns else self.track['stamp']
        # Once the gate is inside one preview horizon, finish the selected
        # maneuver rather than spending another control period searching it.
        # Current geometry/clearance and the existing LiDAR guard still apply.
        distance_to_gate=math.hypot((self.track['L'][0]+self.track['R'][0])*.5,
                                    (self.track['L'][1]+self.track['R'][1])*.5)
        if scan_stamp!=self.time_scan and distance_to_gate>L:
            timed=optimize_entry_time(self.track['L'],self.track['R'],path,obstacles,
                speed=self.cfg.turn_speed_mps,initial_steering=self.current_steering(),
                start_curvature=self.applied_curvature,wheelbase=self.cfg.wheelbase_m,
                max_angle=self.cfg.max_wheel_angle_rad,yaw_gain=self.cfg.yaw_gain,
                steering_rate=180.,lookahead=L,half_width=self.cfg.lidar_half_width_m,
                margin=self.cfg.lidar_clearance_m,preferred=self.time_parameters)
            self.time_scan=scan_stamp
            self.time_diagnostics=timed.diagnostics
            self.time_diagnostics['scan_stamp']=scan_stamp
            self.time_parameters=timed.diagnostics['candidate_parameters'] if timed.points else None
            if timed.points:path=timed.points
        elif self.time_parameters is not None:
            # Re-express the selected shape in the newest gate frame between scans.
            length=sum(math.dist(a,b) for a,b in zip(path,path[1:]))
            candidate=quintic_path(self.track['L'],self.track['R'],length,self.applied_curvature,
                                   *self.time_parameters)
            import numpy as np
            if (np.max(np.abs(curvature(candidate)))<=self.cfg.yaw_gain*math.tan(self.cfg.max_wheel_angle_rad)/self.cfg.wheelbase_m
                    and clearance_to_returns(candidate,np.asarray(obstacles).reshape(-1,2))
                    >=self.cfg.lidar_half_width_m+self.cfg.lidar_clearance_m):
                path=candidate
            else:self.time_parameters=None
        self.optimization=dict(self.optimization,time_search=self.time_diagnostics)
        self.path = tuple(map(tuple,path))
        # Track the curve rather than aiming directly at the gate midpoint.
        # The same measured steering/yaw mapping already used by the LiDAR guard
        # and gate tracker is used here; no speed or acceleration bound is added.
        L = min(self.cfg.follow_lookahead_max_m,
                self.cfg.follow_lookahead_m+self.cfg.follow_lookahead_gain_s*max(0., speed_mps))
        x, y = path_target(path, L)
        target_curvature = 2.0*y/max(x*x+y*y, 1e-9)
        wheel = math.atan(target_curvature*self.cfg.wheelbase_m/max(self.cfg.yaw_gain, 0.1))
        self.steer_source = ('minimum-entry-time' if self.time_parameters is not None else
                             'arc+minimum-curvature' if optimized.points else 'outside-in-out fallback')
        return max(-100.0, min(100.0, -100.0*wheel/self.cfg.max_wheel_angle_rad))

    def step(self, speed_mps, dt, now_ns=None):
        previous_offset = self.offset_m
        result = super().step(speed_mps, dt, now_ns)
        if self.phase in ('APPROACH', 'PASS'):
            if self.pole_m is None:
                target = 0.0
            else:
                fraction = (self.start_m-self.pole_m)/max(1.0, self.start_m-self.settled_m)
                target = self.outside_m*smoothstep(fraction)
            limit = self.cfg.shift_rate*max(0., speed_mps)*max(0., dt)
            self.offset_m = previous_offset+max(-limit, min(limit, target-previous_offset))
        return result
