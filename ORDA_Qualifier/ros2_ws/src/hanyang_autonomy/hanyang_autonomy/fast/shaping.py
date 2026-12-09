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
    post_cone_m: float = 15.0
    post_cone_speed_mps: float = 14.0
    steering_rate_per_sec: float = 200.0
    # False: keep the original CommandLimiter (5 m/s^2 ramp from its own last command, 180/s steering).
    pass_speed: bool = True
    max_speed_mps: float = 22.22


class DecisionShaper:
    def __init__(self, config):
        self.config = config
        self.last_good = None
        self.last_good_at = None
        self.post_cone_distance = None
        self.cap_reason = ''

    def shape(self, decision, now, cone_phase, cone_completed, distance_step):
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
        if decision.mode == Mode.CONE and cone_phase in ('TAIL', 'MERGE'):
            if speed > c.cone_exit_speed_mps:
                speed, self.cap_reason = c.cone_exit_speed_mps, 'cone_exit'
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
