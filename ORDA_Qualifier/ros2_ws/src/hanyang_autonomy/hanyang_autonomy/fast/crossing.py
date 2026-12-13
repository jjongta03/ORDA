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
    # dodge (2026-12-11): full speed; shift only as far as needed to pass behind the people's predicted
    # positions while the car is on their line, starting at the latest point the shift can still be made.
    dodge_gap_m: float = 0.5           # car side (half width 0.9) to person body
    dodge_body_m: float = 0.3          # person radius
    dodge_time_margin_sec: float = 0.15
    dodge_fast_factor: float = 1.15    # person speed range: measured |vx| x [slow, fast]
    dodge_slow_factor: float = 0.85
    dodge_slow_min_mps: float = 4.0
    dodge_slow_max_mps: float = 5.0    # back edge never faster than this (close-range |vx| reads -10..-12)
    dodge_latency_sec: float = 0.6     # the car follows the requested shift ~0.6 s late (lane fit, run 1211 B0)
    dodge_rate_m_per_m: float = 0.15   # fast_lane shift rate (lateral metres per metre travelled)
    dodge_lead_m: float = 8.0          # start this far before the latest point
    dodge_step_m: float = 0.1
    dodge_return_gap_m: float = 0.3    # back to lane 1 only with this extra gap (no weaving)
    dodge_brake_step_mps: float = 1.0  # no shift clears: smallest speed cut that does (0 = hybrid brake)
    dodge_brake_min_mps: float = 8.0
    dodge_front_extra_m: float = 1.0   # passing in front of a runner's whole predicted path: extra gap
    # Hybrid: drop a legacy 'crossing' cap when the window check finds every person clear of the car's band at
    # full speed in the lane the car is in ('lane2': only while shifted >= lane2_min_m, e.g. lane 2 after the
    # cones where the CW4 runner from the right is capped by the 5.5 m standoff + 0.45 s margin although it has
    # left lane 2 before the car arrives; 'any': every lane; 'off').
    release_full: str = 'off'
    # 12-12 22:10 directive: while the car moves to lane 2 behind runners, no crossing cap at all (full speed);
    # only the in-path / TTC brakes remain.
    shift_full: bool = False
    # Lane-2 commitment: once the applied shift is at least this far (m) towards lane 2 and a moving person is still
    # ahead, do not go back to lane 1 (brake in lane 2 instead). 1213_040750 / 153210: the CW1 shift was dropped at
    # 1.9 m because noisy runner speeds (-11..-13 m/s) predicted lane 1 clear; the runners slowed in lane 1 -> PED. 0 = off.
    shift_commit_m: float = 0.0
    group_margin_sec: float = 0.0  # additional clearance after cone exit, 0 disables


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
        cap = self.ceiling_at(dist)
        if cap is not None and v0 >= cap:
            return dist / cap
        vmax = max(v0, xc.full_speed_mps) if cap is None else min(max(v0, xc.full_speed_mps), cap)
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
        if xc.method == 'dodge':
            return self.choose_dodge(t, ego_speed, shift, shift_allowed)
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


    def guard_group(self, speed):
        """Retain braking for a crossing pack even when shift_full releases the lane-change cap."""
        margin = self.xc.group_margin_sec
        if margin <= 0 or speed < 1.0:
            return
        # Three consistent tracks allow one missed detection in a group of four.
        # Assess the trailing edge of every observed group, irrespective of its size.
        for direction in (-1, 1):
            movers = [(z, -direction*x, direction*vx) for z, x, vx, n in self.people
                      if n >= self.xc.min_points and direction*vx >= self.xc.moving_mps
                      and self.config.front_offset_m < z < self.xc.horizon_m
                      and abs(x) < self.xc.max_lateral_m]
            for z, x, vx in movers:
                peers = [(a, b, c) for a, b, c in movers if abs(a-z) <= 3.0 and abs(c-vx) <= 2.0]
                if len(peers) < 3 or max(b for _, b, _ in peers) != x:
                    continue
                reach = min(a for a, _, _ in peers) - self.config.front_offset_m
                band = self.config.corridor_half_width_m
                if x <= -band:
                    continue
                clear = (x + band) / vx + margin
                if reach / speed >= clear:
                    continue
                cap = max(0.0, (reach - 1.0) / clear)
                if self.cap is None or cap < self.cap:
                    self.cap = cap
                    self.reason = f'group n={len(peers)} reach={reach:.1f} tail={x:.1f} clear={clear:.2f}'

    def choose_hybrid(self, t, ego_speed, shift, shift_allowed):
        """Legacy plan; but while it moves the car to lane 2 behind runners, no speed cap when the
        window check says lane 2 is safe at full speed (no braking during a lane change). Legacy
        TTC / in-path caps stay."""
        before = self.shift_request
        super().choose(t, ego_speed, shift, shift_allowed)
        if self.lane2_commit(t, ego_speed, shift, shift_allowed, before):
            return
        target = self.shift_request
        if self.release_window(t, ego_speed, shift, target):
            return
        if (self.xc.shift_full and self.cap is not None and target > 0.0 and shift_allowed
                and self.reason.startswith('crossing')):
            self.cap, self.reason = None, f'shift full ({self.reason[:24]})'
            self.option = self.reason
            return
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


    def lane2_commit(self, t, ego_speed, shift, shift_allowed, before):
        """shift_commit_m: keep a lane-2 shift that is well under way while moving people are still ahead (brake in
        lane 2 for its own conflicts instead of swinging back into lane 1). True when it overrode the plan."""
        xc = self.xc
        if (xc.shift_commit_m <= 0 or before <= 0.0 or self.shift_request > 0.0 or not shift_allowed
                or shift < xc.shift_commit_m or self.reason.startswith(('ttc', 'in_path'))):
            return False
        v = max(0.0, ego_speed)
        keep = [tr.committed for tr in self.tracks]
        people = self.people_for(t, v, shift, before)
        movers = [p for p in people if p[3] >= xc.min_points and abs(p[2]) >= xc.moving_mps
                  and 0 < p[0] <= xc.horizon_m and abs(p[1]) <= xc.max_lateral_m]
        if not movers:
            for tr, flag in zip(self.tracks, keep):
                tr.committed = flag
            return False
        conf = self.conflicts(people, v)
        for tr, flag in zip(self.tracks, keep):
            tr.committed = flag
        self.shift_request, self.people, self.passing = before, people, []
        self.cap = self.brake_cap(conf) if conf else None
        self.reason = self.option = f'lane2 commit n={len(conf)}'
        return True

    def release_window(self, t, ego_speed, shift, target):
        """release_full: no cap when the crossing cap's people are all clear at full speed where the car is."""
        xc = self.xc
        if (xc.release_full not in ('lane2', 'any') or self.cap is None or not self.reason.startswith('crossing')
                or target != 0.0 and target != shift):
            return False
        if xc.release_full == 'lane2' and shift < xc.lane2_min_m:
            return False
        keep = ([tr.committed for tr in self.tracks], self.people, self.passing)
        v = max(0.0, ego_speed)
        conf = self.conflicts(self.people_for(t, v, shift, shift), v)
        for tr, flag in zip(self.tracks, keep[0]):
            tr.committed = flag
        self.people, self.passing = keep[1], keep[2]
        if conf:
            return False
        self.cap, self.reason = None, f'window full ({self.reason[:24]})'
        self.option = self.reason
        return True

    # ---- dodge --------------------------------------------------------------------------------
    def dodge_intervals(self, people, v, hold=None):
        """Lane-relative lateral intervals the people may occupy while the car is on their line:
        [(reach, lo, hi, side)], side = +1 pass right of them, -1 left, 0 either."""
        c, xc = self.config, self.xc
        out = []
        movers = sorted(vx for z, x, vx, n in people if n >= xc.min_points and abs(vx) >= xc.moving_mps)
        group_vx = movers[len(movers) // 2] if movers else None
        for z, x, vx, n in people:
            reach = z - c.front_offset_m
            if n < xc.min_points and group_vx is not None and reach > 12.0:
                vx, n = group_vx, xc.min_points     # a new track among runners (split track): runs with them
            if z + c.rear_offset_m < 0 or z > xc.horizon_m or abs(x) > xc.max_lateral_m:
                continue
            if hold is None:
                ta, tb = self.car_time(reach, v), self.car_time(z + c.rear_offset_m, v)
            else:                                     # braked to `hold` (20 m/s^2: within ~0.1-0.3 s)
                ta, tb = max(0.0, reach) / hold, (z + c.rear_offset_m) / hold
            t1 = max(0.0, ta - xc.dodge_time_margin_sec)
            t2 = tb + xc.dodge_time_margin_sec
            body = xc.dodge_body_m
            if n >= xc.min_points and abs(vx) >= xc.moving_mps:
                fast = min(xc.runner_max_mps, max(xc.runner_min_mps, xc.dodge_fast_factor * abs(vx)))
                slow = min(xc.dodge_slow_max_mps, max(xc.dodge_slow_min_mps, xc.dodge_slow_factor * abs(vx)))
                if vx < 0:
                    lo, hi, side = x - fast * t2, x - slow * t1, 1
                else:
                    lo, hi, side = x + slow * t1, x + fast * t2, -1
            else:
                lo, hi, side = x, x, 0
            out.append((reach, lo - body, hi + body, side))
        return out

    def dodge_feasible(self, o, shift, v, intervals, extra=0.0):
        c, xc = self.config, self.xc
        half = c.half_width_m + xc.dodge_gap_m + extra
        for reach, lo, hi, side in intervals:
            move = xc.dodge_rate_m_per_m * max(0.0, reach - xc.dodge_latency_sec * v)
            s_line = shift + max(-move, min(move, o - shift))
            if s_line + half < lo or s_line - half > hi:
                front = side > 0 and s_line - half <= hi or side < 0 and s_line + half >= lo
                if front and not (s_line + half + xc.dodge_front_extra_m < lo
                                  or s_line - half - xc.dodge_front_extra_m > hi):
                    return False                      # in front of a runner only with a wide gap
                continue
            return False
        return True

    def dodge_search(self, shift, v, iv, lo_b, hi_b):
        xc = self.xc
        k = 0
        while True:
            o = k * xc.dodge_step_m
            if o > max(abs(lo_b), abs(hi_b)) + 1e-6:
                return []
            cands = [sgn * o for sgn in (1.0, -1.0)
                     if lo_b - 1e-6 <= sgn * o <= hi_b + 1e-6 and self.dodge_feasible(sgn * o, shift, v, iv)]
            if cands:
                return cands
            k += 1

    def choose_dodge(self, t, ego_speed, shift, shift_allowed):
        """Full speed; the smallest lane shift whose car band stays clear of every person's predicted
        interval while the car is on their line. Latest start: the shift is requested only when the
        remaining distance is just enough for it. No feasible shift -> the hybrid plan (brakes)."""
        c, xc = self.config, self.xc
        v = max(0.0, ego_speed)
        people = self.people_for(t, v, shift, shift)          # x relative to the car now
        lane_people = [(z, x + shift, vx, n) for z, x, vx, n in people]
        iv = self.dodge_intervals(lane_people, v)
        cur = self.shift_request if shift_allowed else 0.0
        lo_b, hi_b = (self.shift_bounds if shift_allowed else (0.0, 0.0))
        extra = xc.dodge_return_gap_m if cur != 0.0 else 0.0
        band1 = c.half_width_m + xc.dodge_gap_m + xc.dodge_body_m
        in_lane1 = cur != 0.0 and any(z - c.front_offset_m > 0 and abs(x) <= band1 for z, x, vx, n in lane_people
                                      if z <= xc.horizon_m)
        brake = None
        if (not in_lane1 and self.dodge_feasible(0.0, shift, v, iv, extra)
                and (cur == 0.0 or self.dodge_feasible(0.0, shift, v, iv))):
            target = 0.0
        elif in_lane1 and lo_b - 1e-6 <= cur <= hi_b + 1e-6 and self.dodge_feasible(cur, shift, v, iv):
            target = cur                              # someone still in lane 1 ahead: stay out
            self.reason = f'dodge hold {cur:+.1f}'
        else:
            cands = self.dodge_search(shift, v, iv, lo_b, hi_b)
            brake = None
            if not cands and xc.dodge_brake_step_mps > 0:
                # Smallest speed cut that, with the reachable shift, clears everyone (no full stop).
                hold = v - xc.dodge_brake_step_mps
                while hold >= xc.dodge_brake_min_mps and not cands:
                    ivh = self.dodge_intervals(lane_people, v, hold)
                    cands = self.dodge_search(shift, hold, ivh, lo_b, hi_b)
                    if cands:
                        brake, iv = hold, ivh
                    hold -= xc.dodge_brake_step_mps
            if not cands:
                self.choose_hybrid(t, ego_speed, shift, shift_allowed)
                self.reason = 'dodge none: ' + self.reason
                self.option = self.reason
                return
            target = min(cands, key=lambda o: (abs(o), -o))
            if cur != 0.0 and self.dodge_feasible(cur, shift, v, iv) and abs(cur) >= abs(target):
                target = cur if abs(cur - target) < 0.5 else target
            # Latest point: hold the current request while the shift can still be made later.
            conf = [r for r, lo, hi, _ in iv if not (shift + c.half_width_m + xc.dodge_gap_m < lo
                                                     or shift - c.half_width_m - xc.dodge_gap_m > hi)]
            reach = min(conf) if conf else min(r for r, *_ in iv)
            need = abs(target - shift) / max(1e-3, xc.dodge_rate_m_per_m) + xc.dodge_latency_sec * v + xc.dodge_lead_m
            if cur == 0.0 and reach > need:
                target = 0.0
                self.reason = f'dodge wait reach={reach:.1f} need={need:.1f}'
            else:
                self.reason = f'dodge {target:+.1f} reach={reach:.1f}'
            if brake is not None:
                target = min(cands, key=lambda o: (abs(o), -o))
                self.reason = f'dodge {target:+.1f} brake {brake:.1f} reach={reach:.1f}'
        if target == 0.0 and not self.reason.startswith(('dodge wait', 'dodge hold')):
            self.reason = 'lane1 full' if iv else ''
        # TTC safety: planned position at each line; a person predicted in the band -> full brake.
        self.cap = brake
        if c.ttc_brake_sec > 0:
            cap, why = self.plan(t, v, shift, target)
            if why.startswith('ttc'):
                self.cap, self.reason = cap, why
        self.passing = []
        self.people = people
        self.shift_request = target
        self.option = self.reason


def ahead_clear_far(people):
    """m1: no cap when every person seen is already far to the left of the car (moving away)."""
    return all(x < -6.0 for _, x, _, _ in people)
