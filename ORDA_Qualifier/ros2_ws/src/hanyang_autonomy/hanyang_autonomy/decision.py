from dataclasses import dataclass, replace
from enum import Enum
import math

from .protocol import DrivingResult, PerceptionResult, SIM_FORWARD_SPEED_MPS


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
    cone_input_mode: str = 'legacy'
    cone_lookahead_m: float = 4.0
    cone_wheelbase_m: float = 2.5
    cone_max_wheel_angle_rad: float = 0.55
    cone_test_mode: bool = False
    cone_test_stop_distance_m: float = 2.0
    cone_exit_enabled: bool = True
    cone_exit_min_distance_m: float = 6.0
    cone_exit_turn_lead_m: float = 1.8
    cone_tail_speed_mps: float = 0.35
    cone_merge_speed_mps: float = 0.35
    cone_handoff_speed_mps: float = 0.35
    cone_tail_max_distance_m: float = 8.0
    cone_merge_max_distance_m: float = 24.0
    cone_merge_timeout_sec: float = 90.0
    cone_merge_steering_gain: float = 2.0
    cone_road_entry_clearance_m: float = 3.5
    cone_adaptive_enabled: bool = False
    cone_use_simulator_dynamics: bool = False
    cone_virtual_lane_enabled: bool = False
    cone_lane_k_e: float = 20.0
    cone_lane_k_psi: float = 30.0
    cone_lane_k_ff: float = 0.0
    cone_lookahead_gain_sec: float = 0.35
    cone_lookahead_max_m: float = 10.0
    cone_lateral_accel_mps2: float = 3.0
    cone_braking_mps2: float = 6.0
    cone_reaction_time_sec: float = 0.2
    cone_horizon_margin_m: float = 1.5
    # Upcoming-bend curvature from gate centres at least this far apart along the measured path
    # (0: adjacent gates). Gates ~1.5 m apart turn centimetre errors into full-lock curvatures.
    cone_curvature_min_chord_m: float = 0.0
    # LiDAR clear-path driving (2026-12-05 team request): steer away from cones that come inside
    # cone_clear_side_m of the driven line, and when the arc the car is steering along is free of
    # LiDAR returns, the free distance (braking at cone_clear_braking_mps2) replaces the
    # observed-horizon and bend-curvature caps, so an open corridor runs at full speed.
    cone_clear_path_enabled: bool = False
    cone_clear_half_width_m: float = 1.1
    cone_clear_side_m: float = 1.3
    cone_clear_max_shift_m: float = 1.5
    cone_clear_braking_mps2: float = 12.0
    cone_clear_max_range_m: float = 30.0
    # LiDAR-checked steering: every candidate command (step below) is driven along its real arc
    # (simulator yaw ~ gain x bicycle model) out to a speed-dependent horizon; arcs that come
    # within cone_steer_half_width_m of a return are rejected, and of the rest the one closest to
    # the gate-centre pursuit command (and with cone_steer_clearance_m to spare) is chosen.
    cone_steer_yaw_gain: float = 0.5
    cone_steer_half_width_m: float = 1.1
    cone_steer_clearance_m: float = 0.7
    cone_steer_clearance_weight: float = 1.5   # cost per metre of missing clearance (command cost: 1 per 100)
    cone_steer_horizon_sec: float = 0.6
    cone_steer_min_horizon_m: float = 4.0
    cone_steer_max_horizon_m: float = 10.0
    cone_steer_step: float = 5.0
    cone_vehicle_half_width_m: float = 0.6
    cone_boundary_margin_m: float = 0.4
    cone_full_speed_confidence: float = 0.8
    # Fast cone exit (team rule 2026-12-04): once the road is in view (MERGE) keep the merge
    # steering but drop its low speed caps for cone_merge_fast_speed_mps, and hand over to lane
    # driving as soon as the centre line is found (TAIL/MERGE). Straight ahead does not work:
    # the corridor meets the road at ~90 deg and run 225529 crossed it into the far kerb.
    cone_merge_fast_enabled: bool = False
    cone_merge_fast_speed_mps: float = 8.0
    cone_lane_handoff_enabled: bool = False
    cone_lane_handoff_confidence: float = 0.7
    cone_lane_handoff_frames: int = 3

    def __post_init__(self):
        if self.initial_drive_mode not in ('cone', 'lane'):
            raise ValueError('initial_drive_mode must be cone or lane')
        if any(type(v) is not bool for v in (self.require_start_signal,self.cone_test_mode,self.cone_exit_enabled,self.cone_adaptive_enabled,self.cone_use_simulator_dynamics,self.cone_virtual_lane_enabled,self.cone_merge_fast_enabled,self.cone_lane_handoff_enabled,self.cone_clear_path_enabled)):
            raise ValueError('require_start_signal and cone_test_mode must be boolean')
        if self.cone_input_mode not in ('legacy','observations'):
            raise ValueError('cone_input_mode must be legacy or observations')
        if self.cone_test_mode and self.cone_input_mode!='observations':
            raise ValueError('Cone test requires observation input')
        if self.cone_virtual_lane_enabled and self.cone_input_mode!='observations':
            raise ValueError('Virtual lane requires cone observations')
        if self.cone_adaptive_enabled and self.cone_use_simulator_dynamics:
            raise ValueError('Choose adaptive speed planning or simulator dynamics, not both')
        for name in self.__dataclass_fields__:
            if name in ('initial_drive_mode', 'require_start_signal','cone_input_mode','cone_test_mode','cone_exit_enabled','cone_adaptive_enabled','cone_use_simulator_dynamics','cone_virtual_lane_enabled','cone_merge_fast_enabled','cone_lane_handoff_enabled','cone_clear_path_enabled'):
                continue
            value = getattr(self, name)
            if type(value) not in (int, float) or not math.isfinite(value) or value < 0:
                raise ValueError(f'{name} must be finite and nonnegative')
        for name in ('control_rate_hz', 'max_speed_mps', 'sensor_timeout_sec',
                     'result_timeout_sec', 'result_max_sensor_age_sec',
                     'max_acceleration_mps2', 'max_steering_rate_per_sec','cone_lookahead_m',
                     'cone_wheelbase_m','cone_max_wheel_angle_rad','cone_test_stop_distance_m',
                     'cone_tail_speed_mps','cone_merge_speed_mps','cone_handoff_speed_mps',
                     'cone_tail_max_distance_m','cone_merge_max_distance_m','cone_merge_timeout_sec',
                     'cone_merge_steering_gain','cone_road_entry_clearance_m',
                     'cone_lookahead_max_m','cone_lateral_accel_mps2','cone_braking_mps2',
                     'cone_reaction_time_sec','cone_vehicle_half_width_m'):
            if getattr(self, name) == 0:
                raise ValueError(f'{name} must be positive')
        if self.curve_speed_reduction > 1 or self.min_confidence > 1:
            raise ValueError('curve_speed_reduction and min_confidence must be <= 1')
        if (self.cone_adaptive_enabled or self.cone_use_simulator_dynamics) and self.cone_lookahead_max_m < self.cone_lookahead_m:
            raise ValueError('Adaptive maximum lookahead must cover the base lookahead')
        if (not 0 < self.cone_full_speed_confidence <= 1
                or self.cone_adaptive_enabled and self.cone_full_speed_confidence <= self.min_confidence):
            raise ValueError('Full-speed confidence must exceed minimum confidence and be <= 1')
        if type(self.cone_lane_handoff_frames) is not int or self.cone_lane_handoff_frames < 1:
            raise ValueError('cone_lane_handoff_frames must be a positive integer')
        if self.cone_lane_handoff_confidence > 1:
            raise ValueError('cone_lane_handoff_confidence must be <= 1')
        if self.cone_braking_mps2 > 20.0:
            raise ValueError('Planned braking must not exceed official 20 m/s^2')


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

    def decide(self, now, sensor_stamp_ns, sensor_problem='', traffic=None):
        if self.finished:
            return Decision(Mode.FINISHED, reason='arrival_confirmed')
        if sensor_problem or sensor_stamp_ns is None:
            return Decision(Mode.SAFE_STOP, reason=sensor_problem or 'sensor_stamp_missing')
        problem = self._problem('perception', now, sensor_stamp_ns)
        if problem:
            return Decision(Mode.SAFE_STOP, reason=problem)
        perception = self.samples['perception'].value

        if traffic is None:
            if perception.traffic_signal in ('red', 'yellow', 'unknown'):
                self.signal_wait = True
            elif perception.traffic_signal == 'green':
                self.signal_wait = False
        elif traffic.hold:
            self.signal_wait = True
        elif traffic.phase == 'GREEN' or traffic.color != 'green':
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
            lane = self.samples['lane']
            entering = lane is not None and lane.value.valid and lane.value.active
            if not entering and not self._problem('cone', now, sensor_stamp_ns):
                # entering: the lane node is still steering the car through the cone entrance.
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
        if self.route_mode == Mode.CONE and self.config.cone_use_simulator_dynamics:
            speed = SIM_FORWARD_SPEED_MPS
        else:
            speed *= 1.0 - self.config.curve_speed_reduction * abs(steering) / 100.0
        for limit in (driving.speed_limit_mps, perception.speed_limit_mps):
            if limit is not None:
                speed = min(speed, limit)
        if traffic is not None and traffic.speed_limit_mps is not None:
            speed = min(speed, traffic.speed_limit_mps)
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
        if decision.mode == Mode.CONE and self.config.cone_use_simulator_dynamics:
            self.speed = min(speed, SIM_FORWARD_SPEED_MPS)
            self.steering = max(-100.0, min(100.0, steering))
            return self.speed, self.steering
        self.speed = min(speed, self.config.max_speed_mps,
                         self.speed + self.config.max_acceleration_mps2 * dt)
        step = self.config.max_steering_rate_per_sec * dt
        target = max(-100.0, min(100.0, steering))
        self.steering += max(-step, min(step, target - self.steering))
        return self.speed, self.steering
