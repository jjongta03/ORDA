"""Lap-2 cone entry and avoidance-return helpers for fast_lane / fast_main (pure logic, no ROS).

- scaled_pursuit: the entry's pure pursuit (lane/cone_entry.py) maps curvature to steering with the plain
  bicycle model, but the simulator yaws about half of that (cone_entry.EntryConfig.yaw_gain 0.5, runs
  214149/215400). The entrance-gap steering therefore started at -22..-25 (half the planned arc), fell
  behind, ended at full lock and swung wide towards the right entrance cone (gs runs 12-10 17:36-17:43).
  Dividing the curvature by the yaw gain makes the commanded arc the one the car drives.
- ReturnSmoother: after a bypass the avoidance planner moves its offset back at 0.5 m per metre (7.5 m/s at
  15 m/s) and drops its corner correction (up to 1 m) to 0 when it resets: a near step in the lane target
  at the zone end, followed by a left-right weave (gs run 17:43: ego -4.8 m, lane lost). Offsets moving back
  towards the base lane are rate-limited; outward moves (a new bypass, either side) pass unchanged.
- entry_speed_ceiling: the speed the car will be held to at a distance ahead by the cone entry (APPROACH
  brake profile, then the turn speed), for the pedestrian timing (gs run 17:42: pass-before decided at
  22 m/s, the entry braked to 10 m/s, PEDESTRIAN +15 s at the crosswalk before the barrier).
Only current sensor-derived quantities are used (no positions, times or course coordinates).
"""
import math


def scaled_pursuit(x, y, gain, wheelbase_m, max_wheel_angle_rad):
    """Steering (-100 left .. +100 right) for a constant-curvature arc to (x ahead, y left), with the
    curvature multiplied by gain (1 / simulator yaw gain)."""
    curvature = gain * 2.0 * y / (x * x + y * y)
    angle = math.atan(curvature * wheelbase_m)
    return max(-100.0, min(100.0, -angle / max_wheel_angle_rad * 100.0))


class ReturnSmoother:
    def __init__(self, per_m=0.12, min_rate_mps=0.5):
        self.per_m = per_m
        self.min_rate_mps = min_rate_mps
        self.offset = 0.0

    def reset(self):
        self.offset = 0.0

    def apply(self, wanted, speed_mps, dt, episode_over=True):
        """Returns the offset to use. Only the final return to the base lane (planner NORMAL, zone over:
        episode_over) is rate-limited; inside the zone every planner offset passes unchanged (gs run 17:54:
        smoothing the +3.2 -> +2.0 step between two parked cars held the car at +3.7 m, off the road)."""
        last = self.offset
        returning = episode_over and wanted * last >= 0.0 and abs(wanted) < abs(last)
        if self.per_m <= 0 or not returning:
            self.offset = wanted
            return wanted
        step = max(self.min_rate_mps, self.per_m * max(0.0, speed_mps)) * max(0.0, dt)
        self.offset = last + max(-step, min(step, wanted - last))
        return self.offset


def entry_speed_ceiling(entry, distance_m):
    """Speed limit the cone entry will impose `distance_m` ahead, or None when it does not limit.
    entry: dict published by fast_lane {'phase', 'pole_m', 'v', 'a', 'pass'}."""
    if not entry:
        return None
    phase = entry.get('phase', 'IDLE')
    v = float(entry.get('v', 10.0))
    if phase in ('PASS', 'TURN_IN', 'SEARCH'):
        return v
    if phase != 'APPROACH':
        return None
    pole = entry.get('pole_m')
    if pole is None:
        return v
    room = max(0.0, float(pole) - float(entry.get('pass', 7.0)) - max(0.0, distance_m))
    return math.sqrt(v * v + 2.0 * float(entry.get('a', 15.0)) * room)


def sight_speed_cap(centers, end_speed_mps, decel_mps2, margin_m, max_speed_mps, fallback_mps):
    """Cone corridor speed from how far it is seen: brake to end_speed by the farthest visible gate
    centre (less margin_m). Long visible corridor -> up to max_speed; its end (or a bend that hides the
    far gates) near -> down to end_speed, so the exit pair is met slowly (corridor-cap 19 runs lost the
    corridor end and merged at 19 m/s). No gates -> fallback_mps. centers: ((x ahead, y left), ...)."""
    ahead = [x for x, _ in (centers or ()) if x > 0.0]
    if not ahead:
        return fallback_mps
    room = max(0.0, max(ahead) - margin_m)
    return min(max_speed_mps, math.sqrt(end_speed_mps ** 2 + 2.0 * decel_mps2 * room))


class SightMemory:
    """Remembers the farthest corridor point seen (in odometry) for hold_sec, so a gate hidden for a
    moment (cone occlusion, horizon 17 -> 10 -> 15 m within 0.3 s) does not brake the corridor.
    hold_sec <= 0: off (returns the current view). Distances are ahead of the car, m."""

    def __init__(self, hold_sec=0.0):
        self.hold_sec = float(hold_sec)
        self.reset()

    def reset(self):
        self.odo = 0.0
        self.far_odo = None
        self.far_at = None

    def update(self, centers, travelled_m, now):
        self.odo += max(0.0, float(travelled_m))
        ahead = [x for x, _ in (centers or ()) if x > 0.0]
        seen = max(ahead) if ahead else None
        if self.hold_sec <= 0.0:
            return seen
        if seen is not None and (self.far_odo is None or self.odo + seen >= self.far_odo
                                 or now - self.far_at > self.hold_sec):
            self.far_odo, self.far_at = self.odo + seen, now
        if self.far_odo is None or now - self.far_at > self.hold_sec:
            return seen
        return max(seen or 0.0, self.far_odo - self.odo)


def curve_overshoot_correction(kappa, lookahead_m, k_e, k_psi, need_per_curvature, gain=1.0, max_abs=25.0):
    """Steering to add so a bend gets the steering it needs and no more. Aiming at the line point L ahead
    puts ~kappa (k_e L^2 / 2 + k_psi L) of bend steering in implicitly: at 22 m/s (L 9.5 m) ~1200 kappa
    against ~900 kappa needed (wheelbase / (yaw gain 0.5 x max wheel angle)), so the car cuts inside
    (left white line with k_ff 400, v7). Only removes the excess (never adds steering)."""
    implicit = k_e * lookahead_m * lookahead_m / 2.0 + k_psi * lookahead_m
    excess = implicit - need_per_curvature
    if gain <= 0 or excess <= 0:
        return 0.0
    return max(-max_abs, min(max_abs, -gain * excess * kappa))


def merge_lead_scale(angle_rad, speed_mps, steering, capture_deg=25.0, latency_sec=0.15, slew_per_sec=200.0,
                     wheelbase_m=2.5, max_wheel_angle_rad=0.55, yaw_gain=0.5):
    """Factor (0.2..1) for the cone-exit capture steering: start unwinding before the car is aligned.
    Unwinding |steering| at slew_per_sec takes |steering|/slew s, during which the car still turns about half
    as much as at the current lock, plus latency_sec at the full rate: at 12 m/s and full lock ~30 deg past
    the road direction (gs v9: +100 held in MERGE, lane lost, stop / building). Inside capture_deg + that lead
    the steering scales down linearly; angle_rad is the measured heading error to the road tangent."""
    yaw_rate = abs(max(0.0, speed_mps) * math.tan(abs(steering) / 100.0 * max_wheel_angle_rad) / wheelbase_m) * yaw_gain
    lead = math.degrees(yaw_rate * (latency_sec + 0.5 * abs(steering) / slew_per_sec))
    a = abs(math.degrees(angle_rad))
    if lead <= 1e-6 or a >= capture_deg + lead or a <= capture_deg:
        return 1.0          # below capture_deg the original uses its own pursuit branch: left unchanged
    return max(0.2, min(1.0, (a - capture_deg) / lead))


def preview_offset(offset, target, lateral_per_m, lookahead_m, gain=1.0):
    """Lateral offset the bypass plan will have when the car reaches the controller's look-ahead point:
    the plan moves lateral_per_m per metre towards target. Aiming the lane controller there instead of at the
    current offset removes the structural lag (yellow car: plan +0.7 m while the car was still at -2.25 m)."""
    if gain <= 0:
        return offset
    room = target - offset
    step = min(abs(room), max(0.0, lateral_per_m) * max(0.0, lookahead_m) * gain)
    return offset + math.copysign(step, room)


def mask_boxes(image, boxes, src_size, pad=0.1, min_conf=0.35):
    """Copy of image with the given detection boxes blacked out. boxes: (x1, y1, x2, y2, conf) in a
    src_size=(width, height) frame; padded by pad x box size. Used to keep vehicle bodies out of the yellow
    centre-line mask: the yellow parked car has the line's hue (H 20-26 vs 15-24) and pieces of it passed the
    size filter (zone entry: lane-fit car position jumped +1.57 -> -1.97 m within 1 s)."""
    h, w = image.shape[:2]
    sw, sh = src_size
    out = None
    for x1, y1, x2, y2, conf in boxes:
        if conf < min_conf:
            continue
        bw, bh = x2 - x1, y2 - y1
        a = int(max(0, (x1 - pad * bw) * w / sw)); b = int(min(w, (x2 + pad * bw) * w / sw))
        c = int(max(0, (y1 - pad * bh) * h / sh)); d = int(min(h, (y2 + pad * bh) * h / sh))
        if b <= a or d <= c:
            continue
        if out is None:
            out = image.copy()
        out[c:d, a:b] = 0
    return image if out is None else out


def make_merge_steering(ct, road_target, offset_m):
    """(road_target, merge_steering) for the cone-exit merge with the target offset_m right of the road's centre
    line; cone_transition.merge_steering hard-codes 1.2 m (inner part of lane 2). With offset_m 1.2 the result is
    identical to the original (test_entry_tune)."""
    def target_fn(road, heading=(1., 0.), offset=1.2, ahead_m=4.):
        return road_target(road, heading, offset_m=offset_m if abs(offset - 1.2) < 1e-9 else offset, ahead_m=ahead_m)

    def steering(road, heading, config):
        _, (tx, ty) = target_fn(road, heading)
        angle = math.atan2(ty, tx)
        distance = ty * road.center[0] - tx * road.center[1] + offset_m
        if abs(angle) > math.radians(25) and distance * angle > 0 and abs(distance) > .2:
            curvature = (1 - math.cos(angle)) / distance
            return max(-100., min(100., -100 * config.cone_merge_steering_gain
                                  * math.atan(config.cone_wheelbase_m * curvature) / config.cone_max_wheel_angle_rad))
        target = ct.bezier_target(road, heading)
        if target[0] <= .2:
            return None
        return ct.pursuit_command((target,), 2.8, config.cone_wheelbase_m, config.cone_max_wheel_angle_rad)

    def road_target_compat(road, heading=(1., 0.), offset_m=1.2, ahead_m=4.):
        return target_fn(road, heading, offset_m, ahead_m)
    return road_target_compat, steering


def lost_merge_direction(tangent, last_steering, min_steering=15.0, max_forward=0.65):
    """Road direction to take after a corridor-lost merge. The road crosses the corridor's end at about 90 degrees, so
    picking the tangent by the corridor heading (road_detection.road_target) flips to the opposite direction when
    the heading is a few degrees past it (gs 1213: merge +100 right after steering -50 left, lane lost, RESPAWN).
    When the road is that close to perpendicular (|forward part| <= max_forward), keep the side the corridor was
    already turning to (last_steering < 0 = left = +y); otherwise the tangent is returned unchanged."""
    tx, ty = tangent
    if abs(last_steering) < min_steering or abs(tx) > max_forward:
        return tx, ty
    return (-tx, -ty) if ty * last_steering > 0 else (tx, ty)


class BarrierFilter:
    """The engine latches BARRIER_WAIT from a single frame with the closed barrier "in the path" and only an open
    barrier releases it. In lap 1 the barrier never opens and the road bends past it: gs run 1213-1821 def-3 stood
    there for good. The barrier counts only after persist_sec in view, and no longer once the car has stood
    release_sec in that wait; lane driving and the LiDAR obstacle checks stay active."""

    def __init__(self, persist_sec, release_sec):
        self.persist_sec, self.release_sec = persist_sec, release_sec
        self.since = self.still_since = None
        self.released = False

    def update(self, in_path, waiting, speed, now):
        """-> (ignore the barrier now, end a running wait)."""
        self.since = (now if self.since is None else self.since) if in_path else None
        if waiting and abs(speed) < 0.3:
            self.still_since = now if self.still_since is None else self.still_since
        else:
            self.still_since = None
        end = self.still_since is not None and now - self.still_since >= self.release_sec
        self.released = self.released or end
        return self.released or (in_path and now - self.since < self.persist_sec), end


def people_leaving_path(people, age, speed, obstacle_z, match_m, clear_m, min_vx=2.0, max_x=4.5, before_m=0.0,
                        front=1.0):
    """True when every tracked person near a close LiDAR obstacle runs out of the car's path: past the middle of it,
    still moving outward and at least clear_m beside it when the car gets there. people = (z, x, vx, observations),
    car-relative, seen age seconds ago. before_m > 0: a steady runner (>= 5 observations) up to that far before the
    middle counts too when clear_m is already reached as the front bumper arrives."""
    found = False
    for z, x, vx, n in people:
        z, x = z - speed * age, x + vx * age
        if abs(z - obstacle_z) > match_m or abs(x) > max_x:
            continue
        if n < 3 or abs(vx) < min_vx:
            return False                       # standing or slow
        if x * vx <= 0.0:                      # still coming towards the middle
            run = abs(vx) * max(0.0, min(z, obstacle_z) - front) / max(speed, 1.0) - abs(x)
            if abs(x) > before_m or n < 5 or run < clear_m:
                return False
            found = True
            continue
        if abs(x + vx * max(0.0, min(z, obstacle_z)) / max(speed, 1.0)) < clear_m:
            return False
        found = True
    return found


def release_stays(obstacle_z, speed, decel=15.0, latency=0.15, front=1.0):
    """True when full braking could no longer stop the front bumper before the obstacle."""
    return speed * latency + speed * speed / (2.0 * decel) > max(0.0, obstacle_z - front)


def base_passes(extent, side, target, base_offset, clearance, spare_m=0.3):
    """True when a bypass holds the car between the base lane and an obstacle although the base lane itself is clear
    of it: passing on the base lane's side, with clearance + spare_m left there."""
    if side < 0:
        return target > 0.05 and extent[0] - clearance - spare_m >= base_offset
    return target < -0.05 and extent[1] + clearance + spare_m <= base_offset


def zone_exit_after_emergency(emergency_at, now, window_sec=1.0):
    """True when the LiDAR emergency brake in the parked-car zone was active within the last window_sec."""
    return emergency_at is not None and 0.0 <= now - emergency_at <= window_sec


def leaving_left(ego_m, slope, preview_m, limit_m, active=False, release_m=0.5):
    """True while the car, kept on its heading for preview_m, ends left of limit_m (right of the centre line +;
    slope = centre line dX/dZ, + when the car points left of the line). Released release_m inside the limit."""
    ahead = ego_m - slope * preview_m
    return ahead < limit_m + (release_m if active else 0.0)
