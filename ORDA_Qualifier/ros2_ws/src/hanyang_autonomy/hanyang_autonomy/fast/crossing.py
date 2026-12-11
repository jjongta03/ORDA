"""Crosswalk strategies on top of the pedestrian tracker (pedestrians.PedestrianPlanner).

Every person is tracked from camera boxes (bearing + range, ego odometry): lane-relative x, lateral
speed vx, distance z to their line. For a lane (shift 0 = lane 1, shift L2 = lane 2) and a speed
profile the planner predicts the window in which each person is inside the car's band and the window
in which the car's front..rear passes their line; the option is safe when the windows are apart by
window_margin_sec. Methods (CrossingConfig.method):
  legacy  the original planner (pass-before rule + crossing cap + shift behind runners)
  m1      people ahead -> approach cap; full speed when lane 1 is safe at full speed, else brake
  m2      people ahead -> lane 2 at full speed; if lane 2 is not safe, stop; go wait_sec after stopping
  win     (a) lane 1 full speed, (b) lane 2 full speed, (c) brake in the current lane (never b+c)
All methods brake fully when a conflict is closer than ttc_sec (car front reaching the line).
The car returns to lane 1 as soon as lane 1 is safe at full speed (options are tried lane 1 first).
"""
from dataclasses import dataclass
import math

from .pedestrians import PedestrianPlanner


@dataclass(frozen=True)
class CrossingConfig:
    method: str = 'legacy'
    full_speed_mps: float = 22.22
    accel_mps2: float = 4.5
    band_gap_m: float = 0.6            # gap to the car side (half width 0.9 + gap)
    window_margin_sec: float = 0.3
    runner_fast_factor: float = 1.15   # earliest entry: measured |vx| x factor (>= runner_min_mps)
    runner_min_mps: float = 5.5
    runner_max_mps: float = 9.0
    runner_slow_factor: float = 0.85   # latest exit: measured |vx| x factor (>= 4)
    moving_mps: float = 2.5
    min_points: int = 3
    horizon_m: float = 45.0
    max_lateral_m: float = 10.0
    line_margin_m: float = 2.0         # brake: front bumper this far before the person's line
    stop_brake_mps2: float = 12.0
    ttc_sec: float = 0.8
    lane2_min_m: float = 2.4           # lane 2 only if the shift range reaches this far
    m1_approach_mps: float = 15.0
    m2_wait_sec: float = 1.0


class CrossingPlanner(PedestrianPlanner):
    def __init__(self, config, xconfig=CrossingConfig()):
        super().__init__(config)
        self.xc = xconfig
        self.stopped_at = None
        self.option = ''

    # ---- timing -------------------------------------------------------------------------------
    def car_time(self, dist, v0):
        xc = self.xc
        if dist <= 0:
            return 0.0
        vmax = max(v0, xc.full_speed_mps)
        a = xc.accel_mps2
        d_acc = max(0.0, (vmax * vmax - v0 * v0) / (2 * a))
        if dist <= d_acc:
            return (math.sqrt(v0 * v0 + 2 * a * dist) - v0) / a
        return (vmax - v0) / a + (dist - d_acc) / vmax

    def people_for(self, t, v, shift, target):
        self.plan(t, v, shift, target)        # x relative to the car where it meets each line
        return list(self.people)

    def conflicts(self, people, v):
        """Unsafe people at full speed: list of (reach, t_out, t_front, standing)."""
        c, xc = self.config, self.xc
        band = c.half_width_m + xc.band_gap_m
        out = []
        for z, x, vx, n in people:
            reach = z - c.front_offset_m
            if z + c.rear_offset_m < 0 or z > xc.horizon_m or abs(x) > xc.max_lateral_m:
                continue
            t_front = self.car_time(reach, v)
            moving = n >= xc.min_points and abs(vx) >= xc.moving_mps
            if not moving:
                if abs(x) <= band and reach > -c.front_offset_m:
                    out.append((reach, float('inf'), t_front, True))
                continue
            t_rear = self.car_time(z + c.rear_offset_m, v)
            fast = min(xc.runner_max_mps, max(xc.runner_min_mps, xc.runner_fast_factor * abs(vx)))
            slow = max(4.0, xc.runner_slow_factor * abs(vx))
            s = 1.0 if vx > 0 else -1.0
            if abs(x) <= band:
                t_in = 0.0
            elif s * x < -band:
                t_in = (-band - s * x) / fast
            else:
                continue                              # beyond the band, moving away
            t_out = (band - s * x) / slow
            if t_out + xc.window_margin_sec <= t_front or t_in >= t_rear + xc.window_margin_sec:
                continue
            out.append((reach, t_out, t_front, False))
        return out

    def brake_cap(self, conf):
        """Lane kept, speed cut so the front reaches each line only after the person left the band."""
        xc = self.xc
        cap = None
        for reach, t_out, t_front, standing in conf:
            if standing or t_front <= xc.ttc_sec:
                v = math.sqrt(2.0 * xc.stop_brake_mps2 * max(0.0, reach - xc.line_margin_m))
                if t_front <= xc.ttc_sec and not standing:
                    v = 0.0
            else:
                v = max(0.0, reach - xc.line_margin_m) / (t_out + xc.window_margin_sec)
            cap = v if cap is None else min(cap, v)
        return cap

    # ---- decision -----------------------------------------------------------------------------
    def choose(self, t, ego_speed, shift, shift_allowed):
        xc = self.xc
        if xc.method == 'legacy':
            return super().choose(t, ego_speed, shift, shift_allowed)
        if xc.method == 'hybrid':
            return self.choose_hybrid(t, ego_speed, shift, shift_allowed)
        v = max(0.0, ego_speed)
        l2 = self.shift_bounds[1] if shift_allowed and self.shift_bounds[1] >= xc.lane2_min_m else None
        cur = self.shift_request if (l2 is not None and self.shift_request > 0) else 0.0
        p1 = self.people_for(t, v, shift, 0.0)
        ahead = [p for p in p1 if 0 < p[0] <= xc.horizon_m and abs(p[1]) <= xc.max_lateral_m]
        c1 = self.conflicts(p1, v)
        p2 = c2 = None
        if l2 is not None:
            p2 = self.people_for(t, v, shift, l2)
            c2 = self.conflicts(p2, v)
        cap, target, reason, people = None, 0.0, '', p1
        if xc.method == 'm2' and ahead and l2 is not None:
            target, people = l2, p2
            if c2:
                cap = self.brake_cap(c2)
                reason = f'm2 brake n={len(c2)}'
                if v < 0.3:
                    self.stopped_at = t if self.stopped_at is None else self.stopped_at
                    if t - self.stopped_at >= xc.m2_wait_sec and not any(s for *_, s in c2):
                        cap, reason = None, 'm2 go after wait'
            else:
                reason = 'm2 lane2 full'
        elif (cur > 0.0 and c2 is not None and not c2
              and any(x1 >= -(self.config.half_width_m + xc.band_gap_m) and z > 0 for z, x1, _, _ in p1
                      if z <= xc.horizon_m and abs(x1) <= xc.max_lateral_m)):
            # In lane 2 and safe there: stay until nobody ahead is still right of lane 1's far side
            # (replay of run 201128 flipped lane 2 -> 1 -> 2 -> 1 within a second).
            target, people, reason = cur, p2, 'lane2 hold'
        elif not c1:
            target, reason = 0.0, ('lane1 full' if ahead else '')
            if xc.method == 'm1' and ahead and not ahead_clear_far(ahead):
                cap, reason = xc.m1_approach_mps, 'm1 approach'
        elif xc.method == 'win' and l2 is not None and not c2:
            target, people, reason = l2, p2, 'lane2 full'
        else:
            target = cur
            conf = c1 if cur == 0.0 else (c2 or [])
            people = p1 if cur == 0.0 else p2
            cap = self.brake_cap(conf) if conf else None
            reason = f'brake lane{1 if cur == 0.0 else 2} n={len(conf)}'
        if cap is None or v >= 0.3:
            if not (xc.method == 'm2' and v < 0.3):
                self.stopped_at = None
        self.cap, self.reason, self.people, self.passing = cap, reason, people, []
        self.shift_request = target
        self.option = reason


    def choose_hybrid(self, t, ego_speed, shift, shift_allowed):
        """Legacy plan; but while it moves the car to lane 2 behind runners, no speed cap when the
        window check says lane 2 is safe at full speed (no braking during a lane change). Legacy
        TTC / in-path caps stay."""
        super().choose(t, ego_speed, shift, shift_allowed)
        target = self.shift_request
        if (self.cap is None or target <= 0.0 or not shift_allowed
                or self.reason.startswith(('ttc', 'in_path'))):
            return
        keep = ([tr.committed for tr in self.tracks], self.people, self.passing, self.cap, self.reason)
        v = max(0.0, ego_speed)
        conf = self.conflicts(self.people_for(t, v, shift, target), v)
        for tr, flag in zip(self.tracks, keep[0]):
            tr.committed = flag
        self.people, self.passing = keep[1], keep[2]
        if conf:
            self.cap, self.reason = keep[3], keep[4]
        else:
            self.cap, self.reason = None, f'lane2 full ({keep[4][:20]})'
        self.option = self.reason


def ahead_clear_far(people):
    """m1: no cap when every person seen is already far to the left of the car (moving away)."""
    return all(x < -6.0 for _, x, _, _ in people)
