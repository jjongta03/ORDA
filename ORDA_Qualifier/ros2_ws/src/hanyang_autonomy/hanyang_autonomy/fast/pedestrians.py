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
    def __init__(self, t, s, b, r):
        self.obs = [(t, s, b, r)]   # time, ego odometer, bearing (tan), range
        self.committed = False      # passing before this person (kept while the gap stays >= 0)

    @property
    def last_t(self):
        return self.obs[-1][0]

    def fit(self, window, range_weight):
        """Least squares for (Z, X, vx) at the last observation: b_i (Z + d_i) = X + vx tau_i,
        Z = r_i - d_i, with d_i the ego travel from obs i to the last one, tau_i = t_i - t_last."""
        t_last, s_last = self.obs[-1][0], self.obs[-1][1]
        rows, rhs = [], []
        for t, s, b, r in self.obs:
            if t_last - t > window:
                continue
            d, tau = s_last - s, t - t_last
            rows.append((b, -1.0, -tau)); rhs.append(-b * d)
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

    def update(self, t, frame, ego_speed):
        """t: frame sensor time [s]; frame: judgment.DetectionFrame. Returns a speed cap or None."""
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
                    (t0, _, b0, _), (t1, _, b1, _) = tr.obs[-3], tr.obs[-1]
                    if t1 > t0:
                        prev_b = b1 + (b1 - b0) / (t1 - t0) * (t - t1)
                d = abs(bearing - prev_b) + 0.01 * abs(rng - tr.obs[-1][3])
                if d < best_d:
                    best, best_d = i, d
            if best is None:
                self.tracks.append(Track(t, self.odometer, bearing, rng))
            else:
                self.tracks[best].obs = (self.tracks[best].obs + [(t, self.odometer, bearing, rng)])[-15:]
                free.remove(best)
        self.tracks = [tr for tr in self.tracks if t - tr.last_t <= c.track_keep_sec]
        self.cap, self.reason = self.plan(t, ego_speed)
        return self.cap

    def plan(self, t, ego_speed):
        c = self.config
        W = c.corridor_half_width_m
        cap, reason = None, ''
        self.people = []
        self.passing = []
        for tr in self.tracks:
            if len(tr.obs) < 2:
                b, r = tr.obs[-1][2], tr.obs[-1][3]
                z, x, vx, n = r, b * r, 0.0, 1
            else:
                z, x, vx, n = tr.fit(c.fit_window_sec, c.range_weight)
            age = max(0.0, t - tr.last_t)
            z -= ego_speed * age
            x += vx * age
            self.people.append((round(z, 1), round(x, 1), round(vx, 1), n))
            if abs(x) > c.max_lateral_m:
                continue
            reach = z - c.front_offset_m
            if reach < 0.0:
                continue        # beside or behind the bumper: braking cannot help (run 173020)
            moving = n >= c.min_track_points and abs(vx) >= c.moving_speed_mps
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
                    t_rear = (z + c.rear_offset_m) / ego_speed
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
            if cap is None or v < cap:
                cap, reason = v, why
        return cap, reason
