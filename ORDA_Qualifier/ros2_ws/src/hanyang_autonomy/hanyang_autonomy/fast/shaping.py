"""Decision shaping for the fast main node (pure logic, no ROS).

Applied after the existing DecisionEngine:
- glitch hold: a lane result that is invalid/low-confidence/late for a moment (one camera frame)
  re-uses the last driving decision for at most `glitch_hold_sec` instead of commanding 0 m/s
  (the simulator brakes at 20 m/s^2 for every zero command). Never for perception, signal,
  barrier or sensor problems.
- cone exit cap: while the cone module is following the last cone pair (TAIL) or turning onto the
  road (MERGE), and for `post_cone_m` metres after the hand-off, cap the speed: the 90-degree turn
  onto the road at 22 m/s overshot off the road (RESPAWN +10 s, runs 160434/160639).
- the speed command is passed straight through: the simulator already limits acceleration to 5 m/s^2;
  the old limiter re-ramped from 0 after any brief stop even when the car was still fast.
"""
from dataclasses import dataclass, replace

from ..decision import Decision, Mode

GLITCH_REASONS = ('lane_invalid', 'lane_low_confidence', 'lane_timeout', 'lane_sensor_stamp_stale_or_future')


@dataclass(frozen=True)
class ShapingConfig:
    glitch_hold_sec: float = 0.25
    cone_exit_speed_mps: float = 12.0
    # Inside the corridor (TRACK): at 22 m/s the corridor was lost before the exit logic engaged and
    # the car crossed the road into a building (runs 164300, 164556).
    cone_track_speed_mps: float = 16.0
    post_cone_m: float = 15.0
    post_cone_speed_mps: float = 14.0
    steering_rate_per_sec: float = 200.0
    # False: keep the original CommandLimiter (5 m/s^2 ramp from its own last command, 180/s steering).
    pass_speed: bool = True
    max_speed_mps: float = 22.22
    # After a brief zero command (e.g. the lane node's 2-frame LiDAR stop in the parked-car curve, run
    # 174855) the original limiter re-ramps from 0 at 5 m/s^2 although the car still moves at 2.5+ m/s
    # (and steering from 0 at 180/s although the simulator only lost ~20 units). Resume from the
    # measured speed and, within resume_steering_sec, from the last steering command.
    resume_from_measured: bool = True
    # Weave damping: after the parked-car curve the lane controller can enter a growing steering
    # oscillation while accelerating to 22 m/s (+-70..98, runs 174559, 175309: off road, RESPAWN +10 s).
    # Clean runs stay <= ~41 above 17 m/s, one-sided (a single -64 at the curve exit; capping on that
    # made the car reach the 2nd crosswalk too slow to pass before the pedestrians, lap 1 +4 s, runs
    # 1758-1805). Cap LANE speed at steer_cap_speed_mps for steer_cap_hold_sec once lane steering
    # exceeded +threshold and -threshold within steer_cap_window_sec (an oscillation).
    steer_cap_threshold: float = 42.0
    steer_cap_window_sec: float = 1.2
    steer_cap_hold_sec: float = 1.0
    steer_cap_speed_mps: float = 16.0
    # Only samples at speed: the 90-degree merge after the cone area swings both ways at ~14 m/s and
    # the cap then held 16 m/s into the last crosswalk (run 181813, pedestrians crossing, +4.5 s).
    steer_cap_min_speed_mps: float = 16.5
    resume_steering_sec: float = 0.3


class DecisionShaper:
    def __init__(self, config):
        self.config = config
        self.last_good = None
        self.last_good_at = None
        self.post_cone_distance = None
        self.cap_reason = ''
        self.left_at = self.right_at = self.weave_at = None

    def shape(self, decision, now, cone_phase, cone_completed, distance_step, ego_speed=None):
        c = self.config
        self.cap_reason = ''
        if cone_completed:
            if self.post_cone_distance is None:
                self.post_cone_distance = 0.0
            self.post_cone_distance += max(0.0, distance_step)
        if decision.mode in (Mode.LANE, Mode.CONE):
            self.last_good, self.last_good_at = decision, now
        elif (decision.mode == Mode.SAFE_STOP and decision.reason in GLITCH_REASONS
              and self.last_good is not None and now - self.last_good_at <= c.glitch_hold_sec):
            decision = replace(self.last_good, reason='glitch_hold:' + decision.reason)
            self.cap_reason = 'glitch_hold'
        if decision.mode not in (Mode.LANE, Mode.CONE):
            return decision
        speed = decision.target_speed_mps
        if decision.mode == Mode.LANE and (ego_speed is None or ego_speed >= c.steer_cap_min_speed_mps):
            if decision.steering_command > c.steer_cap_threshold:
                self.right_at = now
            elif decision.steering_command < -c.steer_cap_threshold:
                self.left_at = now
            if (self.left_at is not None and self.right_at is not None
                    and now - min(self.left_at, self.right_at) <= c.steer_cap_window_sec):
                self.weave_at = now
        if (decision.mode == Mode.LANE and self.weave_at is not None
                and now - self.weave_at <= c.steer_cap_hold_sec and speed > c.steer_cap_speed_mps):
            speed, self.cap_reason = c.steer_cap_speed_mps, 'steer_cap'
        if decision.mode == Mode.CONE and cone_phase in ('TAIL', 'MERGE'):
            if speed > c.cone_exit_speed_mps:
                speed, self.cap_reason = c.cone_exit_speed_mps, 'cone_exit'
        elif decision.mode == Mode.CONE and speed > c.cone_track_speed_mps:
            speed, self.cap_reason = c.cone_track_speed_mps, 'cone_track'
        if (decision.mode == Mode.LANE and self.post_cone_distance is not None
                and self.post_cone_distance < c.post_cone_m and speed > c.post_cone_speed_mps):
            speed, self.cap_reason = c.post_cone_speed_mps, 'post_cone'
        return replace(decision, target_speed_mps=speed)


class FastLimiter:
    """Pass speed through (the simulator limits acceleration); slew steering at the simulator rate."""

    def __init__(self, config):
        self.config = config
        self.speed = self.steering = 0.0
        self.last_tick = None

    def apply(self, decision, now):
        import math
        dt = 0.0 if self.last_tick is None else max(0.0, min(now - self.last_tick, 0.1))
        self.last_tick = now
        speed, steering = decision.target_speed_mps, decision.steering_command
        if (decision.mode not in (Mode.CONE, Mode.LANE) or speed <= 0
                or not math.isfinite(speed) or not math.isfinite(steering)):
            self.speed = self.steering = 0.0
            return 0.0, 0.0
        self.speed = min(speed, self.config.max_speed_mps)
        step = self.config.steering_rate_per_sec * dt
        target = max(-100.0, min(100.0, steering))
        self.steering += max(-step, min(step, target - self.steering))
        return self.speed, self.steering


class ResumeLimiter:
    """Wraps the original CommandLimiter: after a zero command, ramps from the measured speed."""

    def __init__(self, base, config, measured_speed):
        self.base = base
        self.config = config
        self.measured_speed = measured_speed
        self.last_drive_steering = None
        self.last_drive_at = None

    @property
    def steering(self):
        return self.base.steering

    @property
    def speed(self):
        return self.base.speed

    def apply(self, decision, now):
        import math
        driving = (decision.mode in (Mode.CONE, Mode.LANE) and decision.target_speed_mps > 0
                   and math.isfinite(decision.target_speed_mps) and math.isfinite(decision.steering_command))
        if driving:
            measured = self.measured_speed()
            if measured is not None and math.isfinite(measured):
                self.base.speed = max(self.base.speed, min(measured, decision.target_speed_mps))
            if (self.base.steering == 0.0 and self.last_drive_at is not None
                    and now - self.last_drive_at <= self.config.resume_steering_sec):
                self.base.steering = self.last_drive_steering
        speed, steering = self.base.apply(decision, now)
        if driving and speed > 0:
            self.last_drive_steering, self.last_drive_at = steering, now
        return speed, steering


@dataclass(frozen=True)
class StuckConfig:
    # Runs 171044/173143/180903/183641/184505 (5 of ~70): at the same spot of lap 1 the camera image
    # froze for good while the command and the reported speed stayed 22.2 m/s (car held, race never
    # finished). Detect: image unchanged for still_sec while commanding > min_cmd_mps; then stop for
    # stop_sec and reverse at reverse_mps for reverse_sec, then drive again. Sensor-based only.
    enabled: bool = True
    still_sec: float = 1.0
    still_diff: float = 0.5        # mean abs difference of sampled bytes
    min_cmd_mps: float = 8.0
    stop_sec: float = 0.4
    reverse_sec: float = 1.6           # by time: the image moves while reversing (run 190508 ended at -0.9 m/s)
    reverse_mps: float = -4.0
    retry_bias: float = 20.0           # steering added (right) while driving off again, ~1 m at k_e 20
    retry_sec: float = 2.0
    retry_speed_mps: float = 10.0
    # Pushing against a curb (run 232016: 22 m/s command, 0.5-1.5 m/s measured for 20 s, no respawn).
    slow_sec: float = 1.5
    slow_mps: float = 2.0


class StuckGuard:
    """Image-based stuck detection with a stop-and-reverse recovery; wraps the limiter."""

    def __init__(self, base, config, log=None, measured_speed=None):
        self.base = base
        self.config = config
        self.log = log
        self.measured_speed = measured_speed
        self.slow_since = None
        self.sig = None
        self.still_since = None
        self.last_cmd = 0.0
        self.phase = None
        self.phase_at = None
        self.events = 0

    @property
    def steering(self):
        return self.base.steering

    @property
    def speed(self):
        return self.base.speed

    def on_image_signature(self, sig, now):
        import numpy as np
        if self.sig is not None and sig.shape == self.sig.shape:
            diff = float(np.abs(sig.astype(np.int16) - self.sig.astype(np.int16)).mean())
            if diff < self.config.still_diff:
                if self.still_since is None:
                    self.still_since = now
            else:
                self.still_since = None
        self.sig = sig

    def apply(self, decision, now):
        c = self.config
        if self.measured_speed is not None and self.phase is None:
            if self.last_cmd >= c.min_cmd_mps and abs(self.measured_speed()) < c.slow_mps:
                self.slow_since = now if self.slow_since is None else self.slow_since
            else:
                self.slow_since = None
        slow = self.slow_since is not None and now - self.slow_since >= c.slow_sec
        if c.enabled and self.phase is None and (slow or (self.still_since is not None
                and now - self.still_since >= c.still_sec)) and self.last_cmd >= c.min_cmd_mps:
            self.slow_since = None
            self.phase, self.phase_at = 'stop', now
            self.events += 1
            if self.log:
                self.log(f'fast: stuck detected (image still {now - self.still_since:.1f} s at command '
                         f'{self.last_cmd:.1f}), stop and reverse')
        if self.phase == 'stop':
            if now - self.phase_at >= c.stop_sec:
                self.phase, self.phase_at = 'reverse', now
            self.base.apply(decision, now)
            return 0.0, 0.0
        if self.phase == 'reverse':
            if now - self.phase_at >= c.reverse_sec:
                self.phase, self.phase_at = 'retry', now
                self.still_since = None
                self.last_cmd = 0.0
                if self.log:
                    self.log('fast: stuck reverse done, driving off with right bias')
            else:
                self.base.apply(decision, now)
                return c.reverse_mps, 0.0
        speed, steering = self.base.apply(decision, now)
        if self.phase == 'retry':
            if now - self.phase_at >= c.retry_sec:
                self.phase = None
            elif speed > 0:
                speed = min(speed, c.retry_speed_mps)
                steering = max(-100.0, min(100.0, steering + c.retry_bias))
        self.last_cmd = speed
        return speed, steering


@dataclass
class SearchConfig:
    enabled: bool = True
    wait_sec: float = 1.0          # stopped this long on a lost lane before searching
    stopped_mps: float = 0.5
    creep_mps: float = 3.0
    creep_steering: float = 70.0
    creep_sec: float = 2.5
    back_mps: float = -3.0
    back_sec: float = 1.5
    # Pinned against a parked car (runs 204359, 213533: avoidance limit 0 'obstacle_immediately_ahead',
    # main LANE with target 0 for good): back up straight so the planner can go round it again.
    blocked_wait_sec: float = 2.0
    reacquire_sec: float = 0.3
    reacquire_frames: int = 3
    reacquire_lateral_m: float = 0.5
    reacquire_heading_rad: float = 0.15
    reacquire_max_age_sec: float = 0.2


class LaneSearch:
    """Lost-lane recovery (run 201736: the slalom left the car facing the road edge with the centre
    line out of view and main waited in SAFE_STOP for good). Only for a live lane node that cannot see
    the line (lane_invalid / lane_low_confidence) while the car stands still: creep towards the side the
    line was last seen on, back up straight if it is still lost, repeat. Any other reason wins at once."""

    REASONS = ('lane_invalid', 'lane_low_confidence')
    # Unblock only for the avoidance planner's own "pinned" holds: other zero limits (cone entry,
    # run 232353 backed up again and again there) are left alone.
    PINNED = ('obstacle_immediately_ahead', 'new_obstacle_no_bypass', 'both_bypass_sides_blocked')

    def __init__(self, base, config, measured_speed, line_side, log=None, pinned=None, alignment=None):
        self.pinned = pinned
        self.base = base
        self.config = config
        self.measured_speed = measured_speed
        self.line_side = line_side          # callable: last seen centre-line x (m, right +)
        self.log = log
        self.lost_since = None
        self.phase = None
        self.phase_at = None
        self.events = 0
        self.alignment = alignment
        self.reacquire_since = None
        self.reacquire_stamp = None
        self.reacquire_count = 0
        self.reacquire_at = None

    def reset_reacquire(self):
        self.reacquire_since = self.reacquire_stamp = self.reacquire_at = None
        self.reacquire_count = 0

    def reacquired(self, now):
        """Distinct, fresh observations must stay physically aligned; timer ticks do not count."""
        import math
        c = self.config
        e = self.alignment(now) if self.alignment else None
        good = (e and e.get('valid') and e.get('confidence', 0.0) >= 0.5
                and math.isfinite(self.measured_speed())
                and self.measured_speed() > c.stopped_mps
                and math.isfinite(e.get('lateral_m', float('nan')))
                and math.isfinite(e.get('heading_rad', float('nan')))
                and abs(e['lateral_m']) <= c.reacquire_lateral_m
                and abs(e['heading_rad']) <= c.reacquire_heading_rad)
        if not good or (self.reacquire_at is not None
                        and now-self.reacquire_at > c.reacquire_max_age_sec):
            self.reset_reacquire()
        if not good:
            return False
        stamp = e.get('stamp_ns')
        if stamp is None:
            return False
        if self.reacquire_stamp is not None and stamp <= self.reacquire_stamp:
            return False
        self.reacquire_stamp, self.reacquire_at = stamp, now
        self.reacquire_since = now if self.reacquire_since is None else self.reacquire_since
        self.reacquire_count += 1
        return (self.reacquire_count >= c.reacquire_frames
                and now-self.reacquire_since >= c.reacquire_sec)

    @property
    def steering(self):
        return self.base.steering

    @property
    def speed(self):
        return self.base.speed

    def apply(self, decision, now):
        c = self.config
        recovering = self.alignment is not None and self.phase in ('creep', 'back', 'verify', 'align_back')
        limited = (replace(decision, target_speed_mps=min(decision.target_speed_mps, c.creep_mps))
                   if recovering and decision.mode == Mode.LANE and decision.target_speed_mps > 0
                   else decision)
        # Feed the verification target through the original limiter too, so
        # releasing verification cannot bypass its existing acceleration ramp.
        speed, steering = self.base.apply(limited, now)
        if (recovering
                and getattr(self.base, 'phase', None) is not None):
            # The inner stuck guard owns its stop/reverse/retry sequence.
            self.phase = 'verify'
            self.reset_reacquire()
            return speed, steering
        lost = (c.enabled and decision.mode == Mode.SAFE_STOP and decision.reason in self.REASONS)
        if self.phase == 'align_back':
            if lost or (decision.mode == Mode.LANE and decision.reason == 'lane_selected'
                        and decision.target_speed_mps > 0):
                if now-self.phase_at < c.back_sec:
                    return c.back_mps, 0.0
                self.phase, self.phase_at = 'verify', now
            else:
                self.phase = 'verify'
                self.reset_reacquire()
                return speed, steering
        blocked = (c.enabled and c.blocked_wait_sec > 0 and decision.mode == Mode.LANE
                   and decision.reason == 'lane_selected' and decision.target_speed_mps <= 0.0
                   and (self.pinned is None or self.pinned()))
        if blocked or self.phase == 'unblock':
            if self.phase == 'unblock':
                if now - self.phase_at < c.back_sec:
                    return c.back_mps, 0.0
                self.phase, self.lost_since = None, None
                return speed, steering
            if abs(self.measured_speed()) > c.stopped_mps:
                self.lost_since = None
            elif self.lost_since is None:
                self.lost_since = now
            elif now - self.lost_since >= c.blocked_wait_sec:
                self.phase, self.phase_at = 'unblock', now
                self.events += 1
                if self.log:
                    self.log('fast: blocked in LANE at target 0, backing up')
                return c.back_mps, 0.0
            return speed, steering
        if not lost:
            if (self.alignment is not None and self.phase in ('creep', 'back', 'verify')
                    and decision.mode not in (Mode.CONE, Mode.FINISHED, Mode.WAIT)
                    and (decision.mode != Mode.LANE or decision.reason != 'lane_selected'
                         or decision.target_speed_mps <= 0)):
                # A signal/pedestrian/sensor stop must win, without erasing the
                # pending verification and allowing an unchecked restart later.
                self.phase = 'verify'
                self.reset_reacquire()
                return min(speed, c.creep_mps) if speed > 0 else speed, steering
            if (self.alignment is not None and self.phase in ('creep', 'back', 'verify')
                    and decision.mode == Mode.LANE and decision.reason == 'lane_selected'
                    and decision.target_speed_mps > 0):
                if not self.reacquired(now):
                    if self.phase != 'verify':
                        self.phase, self.phase_at = 'verify', now
                        if self.log:
                            self.log('fast: lane reacquired, checking alignment and stability')
                    elif now-self.phase_at >= c.creep_sec:
                        self.phase, self.phase_at = 'align_back', now
                        self.reset_reacquire()
                        self.events += 1
                        if self.log:
                            self.log('fast: lane alignment/progress not stable, backing up to retry')
                        return c.back_mps, 0.0
                    # Use the lane controller to align, at the already configured
                    # search creep speed. No one-frame jump to normal lane speed.
                    return min(max(0.0, speed), c.creep_mps), steering
            if self.phase is not None and self.log:
                self.log(f'fast: lane search ended ({decision.mode.name} {decision.reason})')
            self.lost_since, self.phase = None, None
            self.reset_reacquire()
            return speed, steering
        self.reset_reacquire()
        if self.phase == 'verify':
            self.phase, self.phase_at = 'creep', now
        if self.phase is None:
            if abs(self.measured_speed()) > c.stopped_mps:
                self.lost_since = None
                return speed, steering
            if self.lost_since is None:
                self.lost_since = now
            if now - self.lost_since < c.wait_sec:
                return speed, steering
            self.phase, self.phase_at = 'creep', now
            self.events += 1
            if self.log:
                self.log(f'fast: lane search, creeping towards line x={self.line_side():+.2f}')
        if self.phase == 'creep' and now - self.phase_at >= c.creep_sec:
            self.phase, self.phase_at = 'back', now
        elif self.phase == 'back' and now - self.phase_at >= c.back_sec:
            self.phase, self.phase_at = 'creep', now
        if self.phase == 'back':
            return c.back_mps, 0.0
        side = -1.0 if self.line_side() < 0 else 1.0
        return c.creep_mps, side * c.creep_steering
