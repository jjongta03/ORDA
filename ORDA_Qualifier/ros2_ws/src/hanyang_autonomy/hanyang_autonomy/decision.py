from dataclasses import dataclass, replace
from enum import Enum
import math

from .protocol import DrivingResult, PerceptionResult


class Mode(str, Enum):
    WAIT = 'WAIT'
    CONE = 'CONE'
    LANE = 'LANE'
    SIGNAL_WAIT = 'SIGNAL_WAIT'
    SAFE_STOP = 'SAFE_STOP'
    BARRIER_WAIT = 'BARRIER_WAIT'
    FINISHED = 'FINISHED'


@dataclass(frozen=True)
class MainConfig:
    control_rate_hz: float = 20.0
    initial_drive_mode: str = 'lane'
    require_start_signal: bool = True
    perception_source: str = 'detections'
    lane_speed_mps: float = 1.0
    cone_speed_mps: float = 0.6
    max_speed_mps: float = 1.5
    curve_speed_reduction: float = 0.6
    min_confidence: float = 0.5
    sensor_timeout_sec: float = 0.5
    result_timeout_sec: float = 0.5
    result_max_sensor_age_sec: float = 0.5
    future_stamp_tolerance_sec: float = 0.1
    max_acceleration_mps2: float = 0.5
    max_steering_rate_per_sec: float = 180.0
    traffic_slow_height_ratio: float = 0.12
    traffic_target_height_ratio: float = 0.238994
    traffic_brake_lead_ratio: float = 0.0
    traffic_approach_speed_mps: float = 0.5
    traffic_creep_speed_mps: float = 0.15
    traffic_green_hold_sec: float = 0.3
    traffic_min_confidence: float = 0.5
    traffic_roi_left: float = 0.15
    traffic_roi_right: float = 0.90
    traffic_roi_bottom: float = 0.65

    def __post_init__(self):
        if self.initial_drive_mode not in ('cone', 'lane'):
            raise ValueError('initial_drive_mode must be cone or lane')
        if type(self.require_start_signal) is not bool:
            raise ValueError('require_start_signal must be boolean')
        if self.perception_source not in ('detections', 'legacy'):
            raise ValueError('perception_source must be detections or legacy')
        for name in self.__dataclass_fields__:
            if name in ('initial_drive_mode', 'require_start_signal', 'perception_source'):
                continue
            value = getattr(self, name)
            if type(value) not in (int, float) or not math.isfinite(value) or value < 0:
                raise ValueError(f'{name} must be finite and nonnegative')
        for name in ('control_rate_hz', 'max_speed_mps', 'sensor_timeout_sec',
                     'result_timeout_sec', 'result_max_sensor_age_sec',
                     'max_acceleration_mps2', 'max_steering_rate_per_sec'):
            if getattr(self, name) == 0:
                raise ValueError(f'{name} must be positive')
        if self.curve_speed_reduction > 1 or self.min_confidence > 1:
            raise ValueError('curve_speed_reduction and min_confidence must be <= 1')
        stop_ratio = self.traffic_target_height_ratio - self.traffic_brake_lead_ratio
        if not 0 < self.traffic_slow_height_ratio < stop_ratio <= self.traffic_target_height_ratio <= 1:
            raise ValueError('Traffic ratios require 0 < slow < target - brake_lead <= target <= 1')
        if not 0 < self.traffic_creep_speed_mps <= self.traffic_approach_speed_mps:
            raise ValueError('Traffic speed requires 0 < creep <= approach')
        if self.traffic_green_hold_sec <= 0 or self.traffic_min_confidence > 1:
            raise ValueError('Invalid traffic confirmation settings')
        if not 0 <= self.traffic_roi_left < self.traffic_roi_right <= 1 or not 0 < self.traffic_roi_bottom <= 1:
            raise ValueError('Traffic ROI must be inside the image')


@dataclass(frozen=True)
class Sample:
    value: DrivingResult | PerceptionResult
    received_at: float


@dataclass(frozen=True)
class Decision:
    mode: Mode
    target_speed_mps: float = 0.0
    steering_command: float = 0.0
    reason: str = ''


class DecisionEngine:
    def __init__(self, config):
        self.config = config
        self.route_mode = Mode(config.initial_drive_mode.upper())
        self.started = not config.require_start_signal
        self.signal_wait = False
        self.barrier_wait = False
        self.finished = False
        self.cone_completed = False
        self.samples = {'lane': None, 'cone': None, 'perception': None}

    def update(self, source, result, now, sensor_stamp_ns):
        if (result.stamp_ns - sensor_stamp_ns) / 1e9 > self.config.future_stamp_tolerance_sec:
            raise ValueError('Result stamp is ahead of the latest sensor; do not use Unix time')
        previous = self.samples[source]
        if previous is not None and result.stamp_ns < previous.value.stamp_ns:
            return

        received_at = (previous.received_at if previous is not None
                       and result.stamp_ns == previous.value.stamp_ns else now)
        self.samples[source] = Sample(result, received_at)

    def invalidate(self, source):
        sample = self.samples[source]
        if sample is not None:
            self.samples[source] = replace(sample, value=replace(sample.value, valid=False))

    def _problem(self, source, now, sensor_stamp_ns):
        sample = self.samples[source]
        if sample is None:
            return f'{source}_missing'
        if not 0 <= now - sample.received_at <= self.config.result_timeout_sec:
            return f'{source}_timeout'
        age = (sensor_stamp_ns - sample.value.stamp_ns) / 1e9
        if not -self.config.future_stamp_tolerance_sec <= age <= self.config.result_max_sensor_age_sec:
            return f'{source}_sensor_stamp_stale_or_future'
        if not sample.value.valid:
            return f'{source}_invalid'
        if source != 'perception' and sample.value.confidence < self.config.min_confidence:
            return f'{source}_low_confidence'
        return ''

    def decide(self, now, sensor_stamp_ns, sensor_problem=''):
        if self.finished:
            return Decision(Mode.FINISHED, reason='arrival_confirmed')
        if sensor_problem or sensor_stamp_ns is None:
            return Decision(Mode.SAFE_STOP, reason=sensor_problem or 'sensor_stamp_missing')
        problem = self._problem('perception', now, sensor_stamp_ns)
        if problem:
            return Decision(Mode.SAFE_STOP, reason=problem)
        perception = self.samples['perception'].value

        if perception.traffic_signal in ('red', 'yellow', 'unknown'):
            self.signal_wait = True
        elif perception.traffic_signal == 'green':
            self.signal_wait = False
        if perception.barrier_in_path and perception.barrier_state != 'open':
            self.barrier_wait = True
        elif perception.barrier_state == 'open':
            self.barrier_wait = False
        if self.started and perception.finish_confirmed:
            self.finished = True
            return Decision(Mode.FINISHED, reason='arrival_confirmed')
        if perception.stop_required:
            return Decision(Mode.SAFE_STOP, reason='perception_stop_required')
        if not self.started:
            if not perception.start_allowed:
                return Decision(Mode.WAIT, reason='waiting_for_start')
            self.started = True
        if self.signal_wait:
            return Decision(Mode.SIGNAL_WAIT, reason='waiting_for_green')
        if self.barrier_wait:
            return Decision(Mode.BARRIER_WAIT, reason='waiting_for_barrier_open')

        if self.route_mode == Mode.LANE and not self.cone_completed:
            if not self._problem('cone', now, sensor_stamp_ns):
                cone = self.samples['cone'].value
                if cone.active and not cone.completed:
                    self.route_mode = Mode.CONE

        source = self.route_mode.value.lower()
        problem = self._problem(source, now, sensor_stamp_ns)
        if not problem and self.route_mode == Mode.CONE:
            cone = self.samples['cone'].value
            if cone.completed:
                self.cone_completed = True
                self.route_mode = Mode.LANE
                source = 'lane'
                problem = self._problem(source, now, sensor_stamp_ns)
            elif not cone.active:
                problem = 'cone_inactive'
        if problem:
            return Decision(Mode.SAFE_STOP, reason=problem)
        driving = self.samples[source].value
        base_speed = (self.config.cone_speed_mps if self.route_mode == Mode.CONE
                      else self.config.lane_speed_mps)
        steering = max(-100.0, min(100.0, driving.steering_command))
        speed = min(base_speed, self.config.max_speed_mps)
        speed *= 1.0 - self.config.curve_speed_reduction * abs(steering) / 100.0
        for limit in (driving.speed_limit_mps, perception.speed_limit_mps):
            if limit is not None:
                speed = min(speed, limit)
        return Decision(self.route_mode, speed, steering, f'{source}_selected')


class CommandLimiter:
    def __init__(self, config):
        self.config = config
        self.speed = self.steering = 0.0
        self.last_tick = None

    def apply(self, decision, now):
        dt = 0.0 if self.last_tick is None else max(0.0, min(now - self.last_tick, 0.1))
        self.last_tick = now
        speed, steering = decision.target_speed_mps, decision.steering_command
        if (decision.mode not in (Mode.CONE, Mode.LANE) or speed <= 0
                or not math.isfinite(speed) or not math.isfinite(steering)):
            self.speed = self.steering = 0.0
            return 0.0, 0.0
        self.speed = min(speed, self.config.max_speed_mps,
                         self.speed + self.config.max_acceleration_mps2 * dt)
        step = self.config.max_steering_rate_per_sec * dt
        target = max(-100.0, min(100.0, steering))
        self.steering += max(-step, min(step, target - self.steering))
        return self.speed, self.steering
