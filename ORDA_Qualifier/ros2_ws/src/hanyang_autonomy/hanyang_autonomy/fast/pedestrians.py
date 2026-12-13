"""Pedestrian timing: pass the crosswalk after the people have left the car's path (pure logic).

Measured (runs 1209_162603, 1209_163322): pedestrians wait on the right-hand sidewalk, then run
left across the road at ~6 m/s when the car is ~30-35 m from the crosswalk, and leave the car's
path ~1.4-1.6 s later. Braking to a full stop in front of them cost ~3 s per crosswalk.

Everything comes from the current camera detections (YOLO person boxes) and the car's speed:
each person's bearing (box centre) and range (box bottom on flat ground) are tracked; a
least-squares fit over the last frames, using the car's own travelled distance, gives the
person's position (z ahead, x right) and lateral speed. The speed cap is the highest speed at
which the car reaches that person's crossing line only after the person has left the car's
corridor, plus a margin. People standing in the corridor are stopped for; people standing beside
it are ignored. Nothing is stored between runs or laps (no positions, no times).
"""
from dataclasses import dataclass
import math

import numpy as np

from ..judgment import CAMERA_F_PX, CAMERA_HEIGHT_M


@dataclass(frozen=True)
class PedestrianConfig:
    min_confidence: float = 0.45
    max_distance_m: float = 45.0
    corridor_half_width_m: float = 1.7     # ego half width ~0.9 + margin
    time_margin_sec: float = 0.45          # arrive this long after the corridor is clear
    moving_speed_mps: float = 2.5          # |fitted lateral speed| above this = crossing
    assumed_min_speed_mps: float = 4.0     # crossing people are assumed no faster to clear than this
    assumed_max_speed_mps: float = 8.0
    # Pass before: people at the 2nd crosswalk appear from behind a building ~13-16 m ahead; braking
    # for them put the car on the crosswalk when they arrived (runs 171833, 172636: PEDESTRIAN +15 s),
    # while keeping 22 m/s passes ~1.6 m ahead of them. A person sets no cap when, running at their
    # measured speed x 1.15 (>= 5.5), they are still pass_gap_m clear of the car's side when its rear
    # passes their line, and stopping would leave less than stop_room_m (or the gap is wide).
    entry_speed_mps: float = 5.5           # at least; measured lateral speed x entry_speed_factor
    entry_speed_factor: float = 1.15
    pass_before_min_speed_mps: float = 8.0
    rear_offset_m: float = 3.5             # camera to rear bumper
    half_width_m: float = 0.9
    pass_gap_m: float = 0.6
    pass_gap_wide_m: float = 1.5
    stop_room_m: float = 4.0
    # Measured stop from a zero cap: ~15-17 m/s^2 after ~0.15 s (run 183346: braking from 21.4 m/s
    # for a person 19 m ahead hit them, PEDESTRIAN +15 s; passing had a 0.6 m gap).
    commit_brake_mps2: float = 15.0
    # Crossing cap plan: 0 = constant speed to the line (crawled at ~12 m/s, run 182248).
    crossing_accel_mps2: float = 4.0
    stop_line_margin_m: float = 0.5        # can stop with the bumper this far before the person's line
    no_stop_min_gap_m: float = -1.0        # cannot stop: pass unless the person is surely in front
    commit_latency_sec: float = 0.2
    stop_gap_m: float = 3.0
    brake_mps2: float = 15.0
    front_offset_m: float = 1.0            # camera to front bumper
    # The lane node's LiDAR check stops the car 6 m (standoff) short of anything in its corridor and
    # then waits 0.3 s after it clears (run 164046: a column of 4 crossing people -> full stop).
    # Plan to be this far short of a crossing person's line when the corridor clears.
    crossing_standoff_m: float = 6.5
    track_gate_bearing: float = 0.06       # rad
    track_keep_sec: float = 0.4
    fit_window_sec: float = 0.4
    min_track_points: int = 4
    range_weight: float = 0.15             # range is much noisier than bearing
    person_height_m: float = 1.7
    # People farther to the side are not considered (turning makes standing objects look like they
    # cross: a cone at x=-39 m capped the corridor at 5.8 m/s, run 170019).
    max_lateral_m: float = 10.0
    # Pass behind crossing people by shifting the lane (fast_lane): candidates k * shift_step_m
    # towards the side they came from; taken when it raises the cap by shift_min_gain_mps.
    shift_enabled: bool = True
    shift_step_m: float = 1.2
    shift_steps: int = 3
    shift_rate_m_per_m: float = 0.12       # planning rate (lane node shifts at 0.15 m/m)
    shift_lag_m: float = 6.0
    # Team rule (2026-12-09): full speed in the current lane if safe, else a lane change at full speed
    # (smallest shift that is safe), else brake in the current lane; never shift and brake together.
    ordered_choice: bool = False
    full_speed_mps: float = 21.5           # a cap at or above this counts as full speed
    # Time-to-collision brake: a person predicted inside the car band (half_width + ttc_margin_m)
    # when the car arrives within ttc_brake_sec -> full brake, whatever else the plan says.
    ttc_brake_sec: float = 0.0
    ttc_margin_m: float = 0.4
    # Brake only for a person predicted in the band at the car FRONT's arrival (not at the rear): a runner
    # appearing 9 m ahead who reaches the band only after the front passed was braked for, the car stopped in
    # front of them, PEDESTRIAN +15 s (run 1211 D1_1, CW2); passing cleared them by the rear.
    ttc_front_only: bool = False
    # Window check for "full speed" options: the person must be out of the car band (half_width +
    # window_gap_m) window_margin_sec before the front bumper reaches their line, or enter it only
    # window_margin_sec after the rear bumper passed it.
    window_gap_m: float = 0.6
    window_margin_sec: float = 0.35
    full_accel_mps2: float = 4.5
    shift_min_gain_mps: float = 1.0
    shift_hold_m: float = 15.0             # keep the shift this far after the last reason for it
    # Runners only: turning onto the road after the cones made everything "move" at -25..+79 m/s and
    # held a +3.6 m shift into the last crosswalk, where people came from that side (run 194235).
    shift_min_points: int = 6
    shift_max_runner_mps: float = 9.0
    # Bearing correction by the lane slope (car yaw). 1.0 turned -6 m/s runners into -1.7 m/s during
    # the shift (run 194402) and the car braked; 0 leaves them at ~-10 m/s (run 193554, passes).
    slope_factor: float = 0.0
    # Crossing cap never below the speed from which the car can still stop stop_gap_m before the person's
    # line (brake_mps2 after commit_latency_sec): the time-window cap alone went to 0 several metres early
    # and the car stood, then re-accelerated (gs v10 CW3: 22.2 -> 0 m/s, ~2.5 s). Standing / in-path /
    # TTC caps unchanged.
    crossing_stop_curve: bool = False
    # Return to lane 1 once the reason for a shift is shift_hold_m behind and lane 1 is full-speed safe.
    # Without it the legacy choice keeps the current shift whenever that is safe and renews the hold every
    # frame, so the shift ended only when the parked-car zone revoked it: the car entered the zone in lane 2
    # and had to dodge the blue car (1211 runs: +3.6 m from the CW1 runners until zone ON ~30 m later).
    return_when_clear: bool = False
    # Keep a started shift (no way back towards lane 1) while anyone is tracked less than this far ahead who has not
    # yet run shift_keep_side_m past the base lane on the side they run to. 0 = off. gs 1213: 12 of 255 runs turned
    # back in the middle of the CW1 shift, towards the runners: 4 hits (+15 s) and 6 stops to 6-11 m/s.
    shift_keep_ahead_m: float = 0.0
    shift_keep_side_m: float = 3.0


def observe(box, image_width, image_height, config):
    """(bearing tan, range z) of a person box, or None."""
    x1, y1, x2, y2 = box
    focal = CAMERA_F_PX * image_height / 360.0
    below = y2 - image_height / 2.0
    if below <= 1.0 or y2 >= image_height - 2.0:
        return None
    z = focal * CAMERA_HEIGHT_M / below
    expected = focal * config.person_height_m / z
    if not 0.4 * expected <= y2 - y1 <= 2.5 * expected:
        return None
    return ((x1 + x2) / 2.0 - image_width / 2.0) / focal, z


class Track:
    def __init__(self, t, s, b, r, lat=0.0, slope=0.0):
        # time, ego odometer, bearing (tan), range, ego lateral shift, lane slope (car yaw)
        self.obs = [(t, s, b, r, lat, slope)]
        self.committed = False      # passing before this person (kept while the gap stays >= 0)

    @property
    def last_t(self):
        return self.obs[-1][0]

    def fit(self, window, range_weight, slope_factor=0.0):
        """Least squares for (Z, X, vx) at the last observation: b_i (Z + d_i) + l_i = X + vx tau_i,
        Z = r_i - d_i, with d_i the ego travel from obs i to the last one, tau_i = t_i - t_last and
        l_i the car's lateral shift (X is lane-relative, not car-relative)."""
        t_last, s_last = self.obs[-1][0], self.obs[-1][1]
        rows, rhs = [], []
        for t, s, b, r, lat, slope in self.obs:
            if t_last - t > window:
                continue
            d, tau = s_last - s, t - t_last
            b = b - slope_factor * slope   # lane-frame bearing (yaw); full correction overshot (run 194402)
            rows.append((b, -1.0, -tau)); rhs.append(-b * d - lat)
            rows.append((range_weight, 0.0, 0.0)); rhs.append(range_weight * (r - d))
        a, y = np.array(rows), np.array(rhs)
        sol, *_ = np.linalg.lstsq(a, y, rcond=None)
        z, x, vx = (float(v) for v in sol)
        return z, x, vx, len(rows) // 2


class PedestrianPlanner:
    def __init__(self, config=PedestrianConfig()):
        self.config = config
        self.tracks = []
        self.odometer = 0.0
        self.last_t = None
        self.cap = None
        self.reason = ''
        self.people = []
        self.passing = []
        self.shift_request = 0.0
        self.shift_hold_until = 0.0
        self.shift_reason_odo = None       # odometer of the last frame that needed the shift
        self.shift_bounds = (0.0, 0.0)     # feasible lane shift range from fast_lane
        # Optional callable: distance ahead [m] -> speed [m/s] another limiter will hold the car to there
        # (cone entry brake, zone cap), or None. The timing of passing people uses it; braking does not.
        self.speed_ceiling = None

    def ceiling_at(self, distance_m):
        if self.speed_ceiling is None:
            return None
        try:
            v = self.speed_ceiling(distance_m)
        except (TypeError, ValueError):
            return None
        return None if v is None or not math.isfinite(v) else max(0.5, float(v))

    def update(self, t, frame, ego_speed, shift=0.0, shift_allowed=False, slope=0.0):
        """t: frame sensor time [s]; frame: judgment.DetectionFrame; shift: the car's applied lateral
        shift [m, + right] (fast_lane). Returns a speed cap or None; self.shift_request is the
        lateral shift to request (0 unless a shift behind crossing people avoids braking)."""
        c = self.config
        if self.last_t is not None and t > self.last_t:
            self.odometer += max(0.0, ego_speed) * min(0.3, t - self.last_t)
        self.last_t = t
        obs = []
        if frame.valid:
            for b in frame.objects:
                if b.label == 'person' and b.confidence >= c.min_confidence:
                    o = observe(b.xyxy, frame.image_width, frame.image_height, c)
                    if o is not None and o[1] <= c.max_distance_m:
                        obs.append(o)
        free = list(range(len(self.tracks)))
        for bearing, rng in sorted(obs, key=lambda o: o[1]):
            best, best_d = None, c.track_gate_bearing
            for i in free:
                tr = self.tracks[i]
                prev_b = tr.obs[-1][2]
                if len(tr.obs) >= 3:   # extrapolate the bearing rate
                    (t0, _, b0, *_), (t1, _, b1, *_) = tr.obs[-3], tr.obs[-1]
                    if t1 > t0:
                        prev_b = b1 + (b1 - b0) / (t1 - t0) * (t - t1)
                d = abs(bearing - prev_b) + 0.01 * abs(rng - tr.obs[-1][3])
                if d < best_d:
                    best, best_d = i, d
            if best is None:
                self.tracks.append(Track(t, self.odometer, bearing, rng, shift, slope))
            else:
                self.tracks[best].obs = (self.tracks[best].obs + [(t, self.odometer, bearing, rng, shift, slope)])[-15:]
                free.remove(best)
        self.tracks = [tr for tr in self.tracks if t - tr.last_t <= c.track_keep_sec]
        self.choose(t, ego_speed, shift, shift_allowed)
        return self.cap

    def shift_needed(self, t, ego_speed, current):
        """True while somebody ahead (shift_keep_ahead_m) has not yet cleared the base lane, away from the shift."""
        c = self.config
        if c.shift_keep_ahead_m <= 0:
            return False
        side = 1.0 if current > 0 else -1.0
        for tr in self.tracks:
            if len(tr.obs) < 2:
                z, x = tr.obs[-1][3], tr.obs[-1][2] * tr.obs[-1][3] + tr.obs[-1][4]
            else:
                z, x, _, _ = tr.fit(c.fit_window_sec, c.range_weight, c.slope_factor)
            z -= ego_speed * max(0.0, t - tr.last_t)
            if c.front_offset_m < z <= c.shift_keep_ahead_m and -c.shift_keep_side_m < side * x <= c.max_lateral_m:
                return True
        return False

    def choose(self, t, ego_speed, shift, shift_allowed):
        """Plan for the current request and for shifts behind crossing people; keep the best."""
        c = self.config
        before = [tr.committed for tr in self.tracks]

        def evaluate(target):
            for tr, flag in zip(self.tracks, before):
                tr.committed = flag
            res = self.plan(t, ego_speed, shift, target)
            return (res, target, self.people, self.passing, [tr.committed for tr in self.tracks])

        current = self.shift_request if shift_allowed else 0.0
        best = evaluate(current)
        def full(res):
            if res[0][1].startswith('ttc') or res[0][1].startswith('in_path'):
                return False
            # Always the window check: the pass-before rule alone let the car run into people
            # (runs 214046, 234117).
            return self.full_speed_safe(t, ego_speed, shift, res[1])
        keep = current != 0.0 and self.shift_needed(t, ego_speed, current)
        if keep:
            self.shift_reason_odo = self.odometer
        elif c.return_when_clear and current != 0.0:
            # Shift kept by inertia: release it once nothing needs it any more.
            back = evaluate(0.0)
            if not full(back):
                self.shift_reason_odo = self.odometer
            elif (self.shift_reason_odo is None
                  or self.odometer - self.shift_reason_odo >= c.shift_hold_m):
                best = back
        if c.ordered_choice and shift_allowed and c.shift_enabled and not full(best):
            movers = [vx for (z, _, vx, n) in best[2]
                      if n >= c.shift_min_points and c.moving_speed_mps <= abs(vx) <= c.shift_max_runner_mps and z > 0]
            if movers:
                direction = -1.0 if sum(movers) > 0 else 1.0
                for k in range(1, c.shift_steps + 1):
                    target = current + direction * k * c.shift_step_m
                    if not self.shift_bounds[0] - 1e-6 <= target <= self.shift_bounds[1] + 1e-6:
                        break
                    res = evaluate(target)
                    if full(res):
                        best = res              # lane change only, at full speed
                        break
            # else: no safe full-speed shift -> brake in the current lane (best = current)
        if c.ordered_choice:
            if full(best):
                if best[0][0] is not None:
                    best = ((None, 'window_clear ' + best[0][1]),) + best[1:]
            elif best[0][0] is None or best[0][0] >= c.full_speed_mps:
                # Unsafe at full speed but the plan set no cap: brake to stop short of the conflict.
                self.full_speed_safe(t, ego_speed, shift, best[1])
                r = self.conflict_reach if self.conflict_reach is not None else 0.0
                v = math.sqrt(2.0 * c.brake_mps2 * max(0.0, r - c.stop_gap_m))
                best = ((v, f'window_brake reach={r:.1f}'),) + best[1:]
        elif not c.ordered_choice and shift_allowed and c.shift_enabled:
            movers = [vx for (z, _, vx, n) in best[2]
                      if n >= c.shift_min_points and c.moving_speed_mps <= abs(vx) <= c.shift_max_runner_mps and z > 0]
            if movers:
                direction = -1.0 if sum(movers) > 0 else 1.0      # behind them: the side they came from
                for k in range(0, c.shift_steps + 1):
                    target = direction * k * c.shift_step_m
                    if target == current or not self.shift_bounds[0] - 1e-6 <= target <= self.shift_bounds[1] + 1e-6:
                        continue
                    if keep and (target * current <= 0.0 or abs(target) < abs(current)):
                        continue
                    res = evaluate(target)
                    cap_b = float('inf') if best[0][0] is None else best[0][0]
                    cap_r = float('inf') if res[0][0] is None else res[0][0]
                    gain = c.shift_min_gain_mps if abs(target) > abs(best[1]) else 0.0
                    if cap_r > cap_b + gain:
                        best = res
        for tr, flag in zip(self.tracks, best[4]):
            tr.committed = flag
        best = best[:4]
        (self.cap, self.reason), target, self.people, self.passing = best
        if target != 0.0 and target != current:
            self.shift_reason_odo = self.odometer       # a new shift was chosen for people
        if target != 0.0:
            self.shift_hold_until = self.odometer + c.shift_hold_m
        elif c.return_when_clear and current != 0.0:
            pass                                          # released above after shift_hold_m
        elif self.shift_request != 0.0 and self.odometer < self.shift_hold_until and shift_allowed:
            target = self.shift_request                       # people beside the car: do not swing back yet
        self.shift_request = target
        if target != 0.0 and self.reason == '':
            self.reason = f'shift {target:+.1f}'

    def car_time(self, dist, v0):
        """Time to cover dist accelerating from v0 at full_accel up to max speed."""
        c = self.config
        if dist <= 0:
            return 0.0
        cap = self.ceiling_at(dist)
        if cap is not None and v0 >= cap:
            return dist / cap                                    # held at (or braked to) the ceiling
        vmax = max(v0, c.full_speed_mps) if cap is None else min(max(v0, c.full_speed_mps), cap)
        a = c.full_accel_mps2
        d_acc = max(0.0, (vmax * vmax - v0 * v0) / (2 * a))
        if dist <= d_acc:
            return (math.sqrt(v0 * v0 + 2 * a * dist) - v0) / a
        return (vmax - v0) / a + (dist - d_acc) / vmax

    def full_speed_safe(self, t, ego_speed, shift, target):
        """True when driving at full speed towards `target` passes every tracked person (time windows)."""
        c = self.config
        self.plan(t, ego_speed, shift, target)          # fills self.people (z, car-relative x, vx, n)
        band = c.half_width_m + c.window_gap_m
        self.conflict_reach = None
        for z, x, vx, n in self.people:
            reach = z - c.front_offset_m
            if reach + c.front_offset_m + c.rear_offset_m < 0 or abs(x) > c.max_lateral_m:
                continue
            moving = n >= c.min_track_points and abs(vx) >= c.moving_speed_mps
            if not moving:
                if abs(x) <= band:
                    self.conflict_reach = reach
                    return False
                continue
            t_front = self.car_time(reach, ego_speed)
            t_rear = self.car_time(z + c.rear_offset_m, ego_speed)
            run = min(c.assumed_max_speed_mps, max(c.entry_speed_mps, c.entry_speed_factor * abs(vx)))
            slow = max(c.assumed_min_speed_mps, abs(vx))
            sgn = 1.0 if vx > 0 else -1.0
            # earliest entry (fast runner), latest exit (slow runner) of the band
            t_in = max(0.0, (-band - sgn * x) / run) if sgn * x < -band else (0.0 if abs(x) <= band else None)
            if t_in is None:
                continue                                    # beyond the band, moving away
            t_out = (band - sgn * x) / slow
            if t_out + c.window_margin_sec <= t_front or t_in >= t_rear + c.window_margin_sec:
                continue
            self.conflict_reach = reach
            return False
        return True

    def plan(self, t, ego_speed, shift=0.0, target=None):
        """Cap for driving towards lateral shift `target` (lane-relative, from `shift` now)."""
        c = self.config
        W = c.corridor_half_width_m
        target = shift if target is None else target
        cap, reason = None, ''
        self.people = []
        self.passing = []
        for tr in self.tracks:
            if len(tr.obs) < 2:
                b, r = tr.obs[-1][2], tr.obs[-1][3]
                z, x, vx, n = r, (b - c.slope_factor * tr.obs[-1][5]) * r + tr.obs[-1][4], 0.0, 1
            else:
                z, x, vx, n = tr.fit(c.fit_window_sec, c.range_weight, c.slope_factor)
            age = max(0.0, t - tr.last_t)
            z -= ego_speed * age
            x += vx * age
            # Car position when it reaches this person's line (shift rate with lag), car-relative x.
            move = c.shift_rate_m_per_m * max(0.0, z - c.shift_lag_m)
            s_line = shift + max(-move, min(move, target - shift))
            x -= s_line
            self.people.append((round(z, 1), round(x, 1), round(vx, 1), n))
            if abs(x) > c.max_lateral_m:
                continue
            reach = z - c.front_offset_m
            if reach < 0.0:
                continue        # beside or behind the bumper: braking cannot help (run 173020)
            moving = n >= c.min_track_points and abs(vx) >= c.moving_speed_mps
            if c.ttc_brake_sec > 0 and ego_speed > 1.0:
                t_a = reach / ego_speed
                t_r = (z + c.rear_offset_m) / ego_speed + 0.2
                xa, xr = x + vx * t_a, x + vx * t_r
                band_t = c.half_width_m + c.ttc_margin_m
                lo_x, hi_x = (xa, xa) if c.ttc_front_only else (min(xa, xr), max(xa, xr))
                if moving and t_a <= c.ttc_brake_sec and lo_x <= band_t and hi_x >= -band_t:
                    if cap is None or 0.0 < cap:
                        cap, reason = 0.0, f'ttc z={z:.1f} x={x:+.1f} vx={vx:+.1f} t={t_a:.2f}'
                    continue
            if not moving:
                if abs(x) > W or n < 2 and abs(x) > 0.6 * W:
                    continue                                    # standing beside the path
                v = math.sqrt(2.0 * c.brake_mps2 * max(0.0, reach - c.stop_gap_m))
                why = f'in_path z={z:.1f} x={x:+.1f}'
            else:
                if x * vx > 0 and abs(x) > W:
                    continue                                    # beyond the path, moving away
                if abs(x) > W and ego_speed >= c.pass_before_min_speed_mps:
                    # Pass before: where is the person (running at entry_speed_mps) when the car's rear
                    # clears their line? Compare with the room left for stopping instead.
                    v_line = ego_speed
                    ceiling = self.ceiling_at(z + c.rear_offset_m)
                    if ceiling is not None and ceiling < v_line:
                        v_line = ceiling                         # the car will be slower when it gets there
                    t_rear = (z + c.rear_offset_m) / v_line
                    run = min(c.assumed_max_speed_mps, max(c.entry_speed_mps, c.entry_speed_factor * abs(vx)))
                    gap = abs(x) - run * t_rear - c.half_width_m
                    stop_dist = ego_speed ** 2 / (2.0 * c.commit_brake_mps2) + ego_speed * c.commit_latency_sec
                    stop_room = reach - c.stop_gap_m - stop_dist
                    can_stop = stop_dist <= reach - c.stop_line_margin_m
                    if not can_stop:
                        need = c.no_stop_min_gap_m        # braking would arrive later, into the path
                    elif tr.committed:
                        need = 0.0
                    else:
                        need = c.pass_gap_m if stop_room < c.stop_room_m else c.pass_gap_wide_m
                    if gap >= need:
                        tr.committed = True
                        self.passing.append(f'pass_before z={z:.1f} x={x:+.1f} gap={gap:.1f} room={stop_room:.1f}')
                        continue
                tr.committed = False
                speed = min(c.assumed_max_speed_mps, max(c.assumed_min_speed_mps, abs(vx)))
                exit_x = -W if vx < 0 else W
                t_clear = abs(exit_x - x) / speed
                d, T = max(0.0, reach - c.crossing_standoff_m), t_clear + c.time_margin_sec
                # Same arrival time as a constant d/T, but slower now and accelerating at most
                # crossing_accel_mps2 (the simulator allows 5), so the car crosses the line faster.
                v = max(0.0, d - 0.5 * c.crossing_accel_mps2 * T * T) / T
                why = f'crossing z={z:.1f} x={x:+.1f} vx={vx:+.1f} clear={t_clear:.2f}'
                if c.crossing_stop_curve:
                    room = max(0.0, reach - c.stop_gap_m)
                    bl = c.brake_mps2 * c.commit_latency_sec
                    v_stop = -bl + math.sqrt(bl * bl + 2.0 * c.brake_mps2 * room)
                    if v_stop > v:
                        v, why = v_stop, why + f' stopcurve={v_stop:.1f}'
            if cap is None or v < cap:
                cap, reason = v, why
        return cap, reason
