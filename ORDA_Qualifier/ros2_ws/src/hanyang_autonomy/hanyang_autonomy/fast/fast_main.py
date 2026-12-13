"""Fast main node: the existing HanyangAutonomy main node plus DecisionShaper (fast/shaping.py).

Run as the only command publisher, under the node name hanyang_autonomy:
  python3 -m hanyang_autonomy.fast.fast_main --ros-args -r __node:=hanyang_autonomy --params-file ...
"""
from dataclasses import fields, replace
import json
import time

import rclpy
from rcl_interfaces.msg import ParameterDescriptor
from std_msgs.msg import String

from ..decision import Mode
from ..main_node import HanyangAutonomy
from ..road_detection import road_target
from ..judgment import decode_detections
from .entry_tune import BarrierFilter, zone_exit_after_emergency
from .pedestrians import PedestrianConfig, PedestrianPlanner
from .shaping import (DecisionShaper, FastLimiter, LaneSearch, ResumeLimiter, SearchConfig, ShapingConfig,
                      StuckConfig, StuckGuard)

FAST_STATUS_TOPIC = '/autonomy/fast/status'


class FastAutonomy(HanyangAutonomy):
    def __init__(self):
        super().__init__()
        defaults = ShapingConfig()
        values = {f.name: self.declare_parameter('fast_' + f.name, getattr(defaults, f.name),
                                                 descriptor=ParameterDescriptor(read_only=True)).value
                  for f in fields(ShapingConfig)}
        self.shaping = ShapingConfig(**values)
        self.shaper = DecisionShaper(self.shaping)
        if self.shaping.pass_speed:
            self.limiter = FastLimiter(self.shaping)
        elif self.shaping.resume_from_measured:
            self.limiter = ResumeLimiter(self.limiter, self.shaping, lambda: self.speed_mps)
        stuck_defaults = StuckConfig()
        stuck_values = {f.name: self.declare_parameter('stuck_' + f.name, getattr(stuck_defaults, f.name),
                                                       descriptor=ParameterDescriptor(read_only=True)).value
                        for f in fields(StuckConfig)}
        self.stuck = StuckGuard(self.limiter, StuckConfig(**stuck_values), self.get_logger().info,
                                lambda: self.speed_mps)
        self.limiter = self.stuck
        search_defaults = SearchConfig()
        search_values = {f.name: self.declare_parameter('search_' + f.name, getattr(search_defaults, f.name),
                                                        descriptor=ParameterDescriptor(read_only=True)).value
                         for f in fields(SearchConfig)}
        self.line_x = -1.0     # the centre line is on the left of the -2 m lane until seen otherwise
        self.avoid_reason = ''
        self.search = LaneSearch(self.limiter, SearchConfig(**search_values), lambda: self.speed_mps,
                                 lambda: self.line_x, self.get_logger().info,
                                 pinned=self.pinned)
        self.limiter = self.search
        from .traffic_fast import FastTraffic
        self.traffic = FastTraffic(self.traffic_config,
                                   self.declare_parameter('fast_near_green_hold_sec', 0.1).value,
                                   self.declare_parameter('fast_near_green_height_ratio', 0.2).value,
                                   self.declare_parameter('fast_traffic_lost_release_sec', 0.0).value)
        ped_defaults = PedestrianConfig()
        ped_values = {f.name: self.declare_parameter('ped_' + f.name, getattr(ped_defaults, f.name),
                                                     descriptor=ParameterDescriptor(read_only=True)).value
                      for f in fields(PedestrianConfig)}
        self.ped_enabled = self.declare_parameter('ped_enabled', True).value
        # Corridor lost late in the cone area (TRACK, no exit pair): start the existing road merge
        # (runs 164914, 165210 stopped for good at the corridor end, facing the road).
        self.cone_lost_merge_m = self.declare_parameter('fast_cone_lost_merge_min_m', 20.0).value
        self.cone_lost_merge_sec = self.declare_parameter('fast_cone_lost_merge_sec', 0.15).value
        # Past this corridor distance merge at once, without the wait (stop command, steering 0); 0 = off.
        self.cone_lost_quick_m = self.declare_parameter('fast_cone_lost_quick_m', 0.0).value
        # Corridor-lost road merge: steering against the corridor's last turn is capped at this (gs 1213-1454 def-2/-4:
        # turning left at -26..-56 when the corridor was lost, the merge then held +100 for 0.6-0.9 s -> lane lost,
        # RESPAWN; zf185-1 merged left at -90 and drove on). >= 100 = off.
        self.cone_lost_opposite_max = float(self.declare_parameter('fast_cone_lost_opposite_max', 999.0).value)
        self.last_track_steer, self.lost_turn_sign = 0.0, 0.0
        # Corridor-lost merge: near-perpendicular road -> keep the corridor's turn side (entry_tune.lost_merge_direction).
        self.cone_lost_keep_side = bool(self.declare_parameter('fast_cone_lost_keep_side', False).value)
        self.cone_missing_since = None
        from .crossing import CrossingConfig, CrossingPlanner
        x_defaults = CrossingConfig()
        x_values = {f.name: self.declare_parameter('xw_' + f.name, getattr(x_defaults, f.name),
                                                   descriptor=ParameterDescriptor(read_only=True)).value
                    for f in fields(CrossingConfig)}
        self.pedestrians = CrossingPlanner(PedestrianConfig(**ped_values), CrossingConfig(**x_values))
        # Lap-2 crosswalk before the cone barrier (CW3, inside the cone-entry APPROACH): the crossing cap's
        # standoff / time margin only there (< 0 = use ped_crossing_standoff_m / ped_time_margin_sec).
        # Run 1212-1651 base-3: runner clear in 1.03 s, car 1.45 s away at 22 m/s, yet capped to 14 m/s.
        self.cw3_standoff = float(self.declare_parameter('fast_cw3_standoff_m', -1.0).value)
        self.cw3_margin = float(self.declare_parameter('fast_cw3_time_margin_sec', -1.0).value)
        # Same CW3 standoff / margin also after the cone exit (CW4, the last crosswalk before the finish).
        self.cw4_too = bool(self.declare_parameter('fast_cw4_use_cw3_margins', False).value)
        import dataclasses
        self.ped_config_base = self.pedestrians.config
        b = self.ped_config_base
        self.ped_config_cw3 = dataclasses.replace(
            b, crossing_standoff_m=self.cw3_standoff if self.cw3_standoff >= 0 else b.crossing_standoff_m,
            time_margin_sec=self.cw3_margin if self.cw3_margin >= 0 else b.time_margin_sec)
        # Pedestrian timing knows the cone-entry brake profile and the other speed caps (entry_tune).
        self.ped_ceiling_enabled = bool(self.declare_parameter(
            'fast_ped_speed_ceiling', True, ParameterDescriptor(read_only=True)).value)
        self.entry_state, self.entry_state_at = None, None
        self.avoiding = False
        # Corridor speed from the visible corridor length (entry_tune.sight_speed_cap); decel 0 = off,
        # then the flat fast_cone_track_speed_mps applies alone.
        ro = ParameterDescriptor(read_only=True)
        # Cone exit: unwind the merge capture steering early (entry_tune.merge_lead_scale); 0 = off.
        self.merge_lead_latency = float(self.declare_parameter('fast_merge_lead_latency_sec', 0.15, ro).value)
        # Cone-exit merge target: metres right of the road's centre line (original 1.2 = inner part of lane 2,
        # then the lane hand-off pulled to lane 1 or, with fast_post_cone_lane2, on to lane 2's centre: a
        # two-step line). 2.0 = lane 2's centre directly.
        self.merge_offset = float(self.declare_parameter('fast_merge_target_offset_m', 1.2, ro).value)
        if self.merge_lead_latency > 0 or abs(self.merge_offset - 1.2) > 1e-6:
            self.install_merge_lead()
        self.trace_sec = float(self.declare_parameter('fast_trace_sec', 0.2, ro).value)
        self.trace_at = 0.0
        self.sight_decel = float(self.declare_parameter('fast_cone_sight_decel_mps2', 0.0, ro).value)
        self.sight_end = float(self.declare_parameter('fast_cone_sight_end_mps', 12.0, ro).value)
        self.sight_margin = float(self.declare_parameter('fast_cone_sight_margin_m', 4.0, ro).value)
        self.sight_fallback = float(self.declare_parameter('fast_cone_sight_fallback_mps', 16.0, ro).value)
        # Hold the farthest corridor point seen for this long (entry_tune.SightMemory); 0 = off.
        from .entry_tune import SightMemory
        self.sight_memory = SightMemory(float(self.declare_parameter('fast_cone_sight_hold_sec', 0.0, ro).value))
        self.plan_target, self.plan_target_at = None, None
        if self.ped_ceiling_enabled:
            self.pedestrians.speed_ceiling = self.ped_speed_ceiling
        self.get_logger().info(f'fast crossing method {self.pedestrians.xc.method}')
        self.ped_cap_at = None
        self.fast_status = self.create_publisher(String, FAST_STATUS_TOPIC, 1)
        from std_msgs.msg import Float32
        self.shift_pub = self.create_publisher(Float32, '/autonomy/fast/lane_shift', 1)
        # Camera-tracked people for fast_lane: a LiDAR 'unclassified' hold that matches one of them is
        # left to the pedestrian planner (CW runs: the hold cut 22 -> 9.5 m/s behind runners already clear).
        self.people_pub = self.create_publisher(String, '/autonomy/fast/people', 1)
        self.shift_applied, self.shift_allowed, self.shift_at = 0.0, False, None
        self.ego_x = None
        self.ped_measured_lateral = bool(self.declare_parameter(
            'fast_ped_measured_lateral', False, ParameterDescriptor(read_only=True)).value)
        self.lane_slope = 0.0
        # Shift only on a steady lane: not in/after the cone transition, not while turning hard.
        self.shift_after_cone_m = self.declare_parameter('fast_shift_after_cone_m', 40.0).value
        self.shift_max_steering = self.declare_parameter('fast_shift_max_steering', 40.0).value
        self.create_subscription(String, '/autonomy/fast/lane_shift_applied', self.on_shift_applied, 1)
        self.shape_tick = None
        # Start-up / perception fallback (scoring server DNF 2026-12-10: green start light, car stationary
        # > 30 s; reproduced locally without object_detection: SAFE_STOP perception_missing forever).
        # After fallback_sec with camera/LiDAR/speed present but no perception result, drive on lane and
        # LiDAR alone (a missed light costs +10 s, a DNF costs the run). Real results take over again.
        self.perception_fallback_sec = float(self.declare_parameter(
            'fast_perception_fallback_sec', 10.0, ParameterDescriptor(read_only=True)).value)
        self.sensors_since = None
        self.perception_real_at = None
        self.fallback_active = False
        self.stop_log_at = 0.0
        ro_d = ParameterDescriptor(read_only=True)
        self.start_gate_sec = float(self.declare_parameter(
            'fast_start_gate_sec', 0.0, ParameterDescriptor(read_only=True)).value)
        self.start_ok, self.start_first, self.start_seen = False, None, False
        self.zone_exit_speed = float(self.declare_parameter('fast_zone_exit_speed_mps', 0.0, ro_d).value)
        self.zone_exit_offset = float(self.declare_parameter('fast_zone_exit_offset_m', 0.4, ro_d).value)
        self.zone_exit_steer = float(self.declare_parameter('fast_zone_exit_steer', 35.0, ro_d).value)
        self.zone_exit_hold_m = float(self.declare_parameter('fast_zone_exit_hold_m', 40.0, ro_d).value)
        self.zone_exit_settle_m = float(self.declare_parameter('fast_zone_exit_settle_m', 8.0, ro_d).value)
        self.zone_settled_m = 0.0
        self.zone_on, self.zone_seen, self.zone_exit_m, self.avoid_offset = False, False, None, 0.0
        # Zone left right after a LiDAR emergency brake (second swing round the last car): slower exit hold. 0 = off.
        self.zone_exit_emergency_speed = float(self.declare_parameter('fast_zone_exit_emergency_mps', 0.0, ro_d).value)
        self.zone_emergency_at, self.zone_exit_emergency = None, False
        # Hard left swing while accelerating out of the zone (zone_exit_hold); steering 0 = off.
        self.zone_exit_swing_steer = float(self.declare_parameter('fast_zone_exit_swing_steer', 0.0, ro_d).value)
        self.zone_exit_swing_speed = float(self.declare_parameter('fast_zone_exit_swing_mps', 13.0, ro_d).value)
        self.zone_swing_at, self.zone_exit_swing = None, False
        # Closed barrier in the path: needed this long before it stops the car / wait given up after standing (0 = off).
        persist = float(self.declare_parameter('fast_barrier_persist_sec', 0.0, ro_d).value)
        release = float(self.declare_parameter('fast_barrier_release_sec', 1.0, ro_d).value)
        self.barrier_filter = BarrierFilter(persist, release) if persist > 0 else None
        self.barrier_raw = None
        engine_decide = self.engine.decide

        def decide(now, sensor_stamp_ns, sensor_problem='', traffic=None):
            self.perception_fallback(now, sensor_stamp_ns, sensor_problem)
            self.filter_barrier(now)
            decision = engine_decide(now, sensor_stamp_ns, sensor_problem, traffic=traffic)
            decision = self.start_gate(now, decision)
            self.log_stop(now, decision, traffic)
            dt = 0.0 if self.shape_tick is None else max(0.0, min(0.2, now - self.shape_tick))
            self.shape_tick = now
            shaped = self.shaper.shape(decision, now, self.cone_transition.phase,
                                       self.engine.cone_completed, max(0.0, self.speed_mps) * dt,
                                       ego_speed=self.speed_mps, avoiding=self.avoiding)
            if (self.sight_decel > 0 and shaped.mode == Mode.CONE and self.cone_transition.phase == 'TRACK'
                    and not shaped.reason.startswith('glitch')):
                from .entry_tune import sight_speed_cap
                m = self.cone_controller.measurement
                centers = m.centers if m is not None and m.valid else ()
                far = self.sight_memory.update(centers, max(0.0, self.speed_mps) * dt, now)
                if far is not None:
                    centers = ((far, 0.0),)
                sight = sight_speed_cap(centers, self.sight_end, self.sight_decel, self.sight_margin,
                                        self.shaping.cone_track_speed_mps, self.sight_fallback)
                if sight < shaped.target_speed_mps:
                    shaped = replace(shaped, target_speed_mps=sight)
                    self.shaper.cap_reason = 'cone_sight'
            elif self.sight_memory.far_odo is not None:
                self.sight_memory.reset()
            if shaped.mode in (Mode.LANE, Mode.CONE):
                self.plan_target, self.plan_target_at = shaped.target_speed_mps, time.monotonic()
            shaped = self.zone_exit_hold(shaped, dt)
            cap = self.pedestrian_cap(now)
            if cap is not None and shaped.mode.value in ('LANE', 'CONE') and cap < shaped.target_speed_mps:
                shaped = replace(shaped, target_speed_mps=cap, reason='ped:' + self.pedestrians.reason)
                self.shaper.cap_reason = 'pedestrian'
            if self.shaper.cap_reason or self.pedestrians.shift_request:
                self.fast_status.publish(String(data=json.dumps({
                    'phase': self.shaper.cap_reason or 'shift', 'reason': decision.reason,
                    'speed': shaped.target_speed_mps, 'people': self.pedestrians.people,
                    'shift': self.pedestrians.shift_request, 'applied': self.shift_applied})))
            self.trace(now, shaped)
            return shaped

        self.engine.decide = decide

    def filter_barrier(self, now):
        sample = self.engine.samples['perception']
        if self.barrier_filter is None or sample is None:
            return
        p = sample.value
        if self.barrier_raw is None or self.barrier_raw[0] != p.stamp_ns:     # this sample is rewritten below
            self.barrier_raw = (p.stamp_ns, bool(p.barrier_in_path and p.barrier_state != 'open'))
        in_path = self.barrier_raw[1]
        ignore, end = self.barrier_filter.update(in_path, self.engine.barrier_wait, self.speed_mps, now)
        if end and self.engine.barrier_wait:
            self.engine.barrier_wait = False
            self.get_logger().info('fast: barrier stays closed, following the road past it')
        if in_path and p.barrier_in_path == ignore:
            self.engine.samples['perception'] = replace(sample, value=replace(p, barrier_in_path=not ignore))

    def pinned(self):
        # Fallback (no perception): an unconfirmed obstacle the car is wedged against also backs it up
        # (F5_ND: nose against the yellow parked car on lap 2, held at 0 for 120 s).
        return self.avoid_reason in LaneSearch.PINNED or (
            getattr(self, 'fallback_active', False)
            and self.avoid_reason in ('unclassified_obstacle', 'unclassified_clearance_wait'))

    def on_result(self, source, msg):
        if source == 'perception':
            self.perception_real_at = time.monotonic()
            if self.fallback_active:
                self.fallback_active = False
                self.get_logger().info('fast: perception results back, fallback off')
        super().on_result(source, msg)

    def perception_fallback(self, now, sensor_stamp_ns, sensor_problem):
        if sensor_problem or sensor_stamp_ns is None or self.perception_fallback_sec <= 0:
            return
        if self.sensors_since is None:
            self.sensors_since = now
        ref = self.perception_real_at if self.perception_real_at is not None else self.sensors_since
        if now - ref < self.perception_fallback_sec:
            return
        if not self.fallback_active:
            self.fallback_active = True
            self.get_logger().warning(
                f'fast: no perception result for {now - ref:.1f} s -> lane/LiDAR-only driving '
                f'(traffic lights and people not seen)')
        from ..protocol import PerceptionResult
        self.engine.update('perception', PerceptionResult(sensor_stamp_ns, True, start_allowed=True,
                                                          stop_required=False, traffic_signal='none'),
                           now, sensor_stamp_ns)

    def zone_exit_hold(self, shaped, dt):
        """After the parked-car zone ends (traffic light seen), keep fast_zone_exit_speed_mps until the bypass
        offset is back under fast_zone_exit_offset_m and |steering| under fast_zone_exit_steer, at most
        fast_zone_exit_hold_m. Run 1211 Z165_3: zone 16.5 m/s, accelerated to 20 m/s while still ~1-2 m out on
        the left curve after the zone -> steering -100, lane lost, RESPAWN."""
        if self.zone_exit_speed <= 0:
            return shaped
        swing = (self.zone_exit_swing_steer > 0
                 and getattr(self.limiter, 'steering', 0.0) <= -self.zone_exit_swing_steer)
        if self.zone_on:
            if swing:
                self.zone_swing_at = time.monotonic()
            self.zone_exit_swing = zone_exit_after_emergency(self.zone_swing_at, time.monotonic(), 0.5)
            self.zone_seen, self.zone_exit_m, self.zone_settled_m = True, 0.0, 0.0
            if self.avoid_reason == 'emergency_path':
                self.zone_emergency_at = time.monotonic()
            self.zone_exit_emergency = zone_exit_after_emergency(self.zone_emergency_at, time.monotonic())
            return shaped
        if not self.zone_seen or self.zone_exit_m is None:
            return shaped
        self.zone_exit_m += max(0.0, self.speed_mps) * dt
        unsettled = (abs(self.avoid_offset) > self.zone_exit_offset
                     or abs(getattr(self.limiter, 'steering', 0.0)) > self.zone_exit_steer)
        if unsettled:
            self.zone_settled_m = 0.0
        else:
            self.zone_settled_m += max(0.0, self.speed_mps) * dt
        if self.zone_exit_m > self.zone_exit_hold_m or self.zone_settled_m >= self.zone_exit_settle_m:
            self.get_logger().info(f'fast zone exit hold end after {self.zone_exit_m:.1f} m '
                                   f'(offset {self.avoid_offset:+.2f})')
            self.zone_exit_m = None
            return shaped
        # Only right at the exit: later one-scan brakes in the curve were harmless (gs 1213-1714: 4 of 12 runs, -0.5 s).
        if self.avoid_reason == 'emergency_path' and self.zone_exit_m <= 4.0:
            self.zone_exit_emergency = True
        self.zone_exit_swing = self.zone_exit_swing or swing
        limit, why = self.zone_exit_speed, 'zone_exit'
        if self.zone_exit_swing:
            limit, why = min(limit, self.zone_exit_swing_speed), 'zone_exit_swing'
        if self.zone_exit_emergency and self.zone_exit_emergency_speed > 0:
            limit, why = min(limit, self.zone_exit_emergency_speed), 'zone_exit_emergency'
        if shaped.mode == Mode.LANE and shaped.target_speed_mps > limit:
            shaped = replace(shaped, target_speed_mps=limit)
            self.shaper.cap_reason = self.shaper.cap_reason or why
        return shaped

    def start_gate(self, now, decision):
        """First start only after a green light box, or start_gate_sec of traffic frames without any light.
        Run 1211 Z165_1: the camera came up late and the first perception frame had no light box -> the car left
        on red, SIGNAL +10 at 1.2 s. Normally the car sees the red and waits, so this costs nothing."""
        if self.start_gate_sec <= 0 or self.start_ok:
            return decision
        if abs(self.speed_mps) > 1.0:
            self.start_ok = True
            return decision
        if self.traffic_stamp_ns is not None and self.start_first is None:
            self.start_first = now
        color = getattr(self.traffic.decision, 'color', 'none')
        if color not in ('none', '', None):
            self.start_seen = True
        why = None
        if color == 'green':
            why = 'green light'
        elif self.start_first is not None and not self.start_seen and now - self.start_first >= self.start_gate_sec:
            why = f'no light in {self.start_gate_sec:.1f} s'
        if why is not None:
            self.start_ok = True
            self.get_logger().info(f'fast start gate open: {why}')
            return decision
        if decision.target_speed_mps > 0.0:
            from ..decision import Decision
            return Decision(Mode.WAIT, reason='start_gate')
        return decision

    def log_stop(self, now, decision, traffic):
        """While the car stands still, log why once a second (scoring-server runs have no other trace)."""
        if decision.target_speed_mps > 0.3 or abs(self.speed_mps) > 0.3 or now - self.stop_log_at < 1.0:
            return
        self.stop_log_at = now
        p = self.engine.samples['perception']
        age = 'none' if self.perception_real_at is None else f'{now - self.perception_real_at:.1f}s'
        self.get_logger().info(
            f'fast stop: mode={decision.mode.value} reason={decision.reason} started={self.engine.started} '
            f'perception_age={age} fallback={self.fallback_active} '
            f'traffic={getattr(traffic, "phase", None)} light={getattr(p.value, "traffic_signal", None) if p else None}')

    def update_cone_control(self, now):
        super().update_cone_control(now)
        route = self.cone_transition
        if self.engine.route_mode != Mode.CONE or not route.active or route.phase != 'TRACK':
            self.cone_missing_since = None
            return
        if self.cone_driving is not None and self.cone_driving.valid:
            self.cone_missing_since = None
            self.last_track_steer = float(self.cone_driving.steering_command)
            return
        if self.cone_missing_since is None:
            self.cone_missing_since = now
        quick = self.cone_lost_quick_m > 0 and route.distance >= self.cone_lost_quick_m
        if ((quick or now - self.cone_missing_since >= self.cone_lost_merge_sec)
                and route.distance >= self.cone_lost_merge_m
                and route.road_fresh(now, self.sensor_stamp_ns) and route.road_streak >= 3):
            route.phase, route.merge_at, route.merge_distance = 'MERGE', now, 0.0
            route.road_direction = road_target(route.road, route.heading)[1]
            if self.cone_lost_keep_side or quick:
                from .entry_tune import lost_merge_direction
                kept = lost_merge_direction(route.road_direction, self.last_track_steer)
                if kept != route.road_direction:
                    self.get_logger().info(f'fast: lost merge direction flipped to the corridor turn side '
                                           f'(tangent {route.road_direction[0]:+.2f},{route.road_direction[1]:+.2f})')
                route.road_direction = kept
            route.gate_clear_distance = 3.0
            self.get_logger().info(f'fast: corridor lost after {route.distance:.1f} m, road merge')
            self.shaper.cone_lost_merge = True
            s = self.last_track_steer
            self.lost_turn_sign = (1.0 if s > 0 else -1.0) if abs(s) >= 15.0 else 0.0
            self.fast_status.publish(String(data=json.dumps({'phase': 'cone_lost_merge', 'reason': ''})))
            if quick:
                # The merge result carries the road frame's stamp, usually older than the last cone scan: the engine
                # kept the invalid cone result (stop, steering 0) for 0.15 s more (gs 1213-1844 run 5). Its own age
                # checks still apply to the road result.
                self.engine.samples['cone'] = None
                super().update_cone_control(now)   # merge steering in this tick already

    def on_image(self, msg):
        super().on_image(msg)
        try:
            import numpy as np
            data = np.frombuffer(msg.data, dtype=np.uint8)
            self.stuck.on_image_signature(data[::613].copy(), time.monotonic())
        except (ValueError, TypeError):
            pass

    def on_detections(self, msg):
        super().on_detections(msg)
        if not self.ped_enabled:
            return
        try:
            frame = decode_detections(msg.data)
        except (ValueError, TypeError, OverflowError):
            self.pedestrians.cap, self.ped_cap_at = 0.0, time.monotonic()
            return
        now = time.monotonic()
        fresh = self.shift_at is not None and now - self.shift_at <= 0.3
        post_cone = self.shaper.post_cone_distance
        steady = (self.engine.route_mode == Mode.LANE and not self.cone_transition.active
                  and (post_cone is None or post_cone > self.shift_after_cone_m)
                  and abs(self.limiter.steering) < self.shift_max_steering)
        # Measured lateral (fast_ped_measured_lateral): the car's position from the lane fit instead of the
        # requested shift, which the car follows ~0.6 s late (runs 1211 B0: tracked runners slowed to -3 m/s).
        lateral = self.shift_applied
        if self.ped_measured_lateral and self.ego_x is not None:
            lateral = self.ego_x
        cw3 = (self.entry_state or {}).get('phase') == 'APPROACH'
        if self.cw4_too and self.shaper.post_cone_distance is not None:
            cw3 = True
        self.pedestrians.config = self.ped_config_cw3 if cw3 else self.ped_config_base
        self.pedestrians.update(frame.stamp_ns / 1e9, frame, self.speed_mps,
                                shift=lateral if fresh else 0.0,
                                shift_allowed=fresh and self.shift_allowed and steady,
                                slope=self.lane_slope if fresh else 0.0)
        self.ped_cap_at = now
        why = self.pedestrians.reason
        if why.startswith(('dodge', 'lane1 full', 'ttc')) and why != getattr(self, 'ped_logged', ''):
            self.ped_logged = why
            self.get_logger().info(f'fast ped {why} shift={lateral:+.2f} req={self.pedestrians.shift_request:+.1f} '
                                   f'people={[(round(z, 1), round(x, 1), round(vx, 1)) for z, x, vx, n in self.pedestrians.people[:4]]}')
        from std_msgs.msg import Float32
        self.shift_pub.publish(Float32(data=float(self.pedestrians.shift_request)))
        self.people_pub.publish(String(data=json.dumps(
            [[round(float(z), 2), round(float(x), 2), round(float(vx), 2), int(n)]
             for z, x, vx, n in self.pedestrians.people])))

    def on_shift_applied(self, msg):
        try:
            data = json.loads(msg.data)
            self.shift_applied = float(data['applied'])
            self.shift_allowed = bool(data['allowed'])
            self.pedestrians.shift_bounds = (float(data.get('min', 0.0)), float(data.get('max', 0.0)))
            self.lane_slope = float(data.get('slope', 0.0))
            self.line_x = float(data.get('line_x', self.line_x))
            self.zone_on = bool(data.get('zone', False))
            self.avoid_offset = float(data.get('avoid_offset', 0.0))
            ego = data.get('ego_x')
            self.ego_x = None if ego is None else float(ego)
            self.avoid_reason = str(data.get('avoid_reason', ''))
            self.entry_state = data.get('entry')
            self.avoiding = bool(data.get('avoiding', False))
            self.shift_at = time.monotonic()
        except (ValueError, KeyError, TypeError):
            self.shift_allowed = False

    def install_merge_lead(self):
        import math
        from .. import cone_transition as ct
        from ..road_detection import road_target as rt
        from .entry_tune import merge_lead_scale
        node = self
        if abs(self.merge_offset - 1.2) > 1e-6:
            from .entry_tune import make_merge_steering
            road_target, merge_offset_steering = make_merge_steering(ct, rt, self.merge_offset)
            off = self.merge_offset
            ct.road_target = road_target
            ct.merge_steering = merge_offset_steering
            self.get_logger().info(f'fast cone-exit merge target {off:+.1f} m right of the centre line')
        original = ct.merge_steering
        if self.merge_lead_latency <= 0:
            return

        def merge_steering(road, heading, config):
            steering = original(road, heading, config)
            if steering is None:
                return None
            _, (tx, ty) = rt(road, heading)
            scale = merge_lead_scale(math.atan2(ty, tx), node.speed_mps, getattr(node.limiter, 'steering', steering),
                                     latency_sec=node.merge_lead_latency)
            if scale < 1.0:
                node.get_logger().info(f'fast merge lead: steering {steering:+.0f} x {scale:.2f} '
                                       f'(heading err {math.degrees(math.atan2(ty, tx)):+.0f} deg, v={node.speed_mps:.1f})',
                                       throttle_duration_sec=0.2)
            steering *= scale
            sign = node.lost_turn_sign
            if (getattr(node.shaper, 'cone_lost_merge', False) and sign != 0.0 and steering * sign < 0
                    and abs(steering) > node.cone_lost_opposite_max):
                node.get_logger().info(f'fast lost merge: steering {steering:+.0f} against the corridor turn, '
                                       f'capped at {node.cone_lost_opposite_max:.0f}', throttle_duration_sec=0.2)
                steering = -sign * node.cone_lost_opposite_max
            return steering

        ct.merge_steering = merge_steering

    def trace(self, now, shaped):
        """5 Hz driving trace for the lap-time breakdown (log only)."""
        if self.trace_sec <= 0 or now - self.trace_at < self.trace_sec:
            return
        self.trace_at = now
        self.get_logger().info(
            f'fast trace v={self.speed_mps:.1f} tgt={shaped.target_speed_mps:.1f} '
            f'steer={getattr(self.limiter, "steering", 0.0):+.0f} mode={shaped.mode.value} '
            f'reason={shaped.reason} cap={self.shaper.cap_reason or "-"} cone={self.cone_transition.phase} '
            f'entry={(self.entry_state or {}).get("phase", "-")} avoid={self.avoid_reason or "-"} '
            f'pole={(self.entry_state or {}).get("pole_m")} sh={self.shift_applied:+.1f}')

    def ped_speed_ceiling(self, distance_m):
        """Speed the car will be held to distance_m ahead by other limiters (None = full speed)."""
        from .entry_tune import entry_speed_ceiling
        now = time.monotonic()
        caps = []
        if self.shift_at is not None and now - self.shift_at <= 0.3:
            v = entry_speed_ceiling(self.entry_state, distance_m)
            if v is not None:
                caps.append(v)
        if self.plan_target_at is not None and now - self.plan_target_at <= 0.3 and self.plan_target is not None:
            caps.append(max(0.0, self.plan_target))
        return min(caps) if caps else None

    def pedestrian_cap(self, now):
        if not self.ped_enabled or self.ped_cap_at is None:
            return None
        if now - self.ped_cap_at > self.config.result_timeout_sec:
            return None   # stale detections already stop the car through perception timeouts
        return self.pedestrians.cap
        self.get_logger().info(f'Fast shaping: {self.shaping}')


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = FastAutonomy()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
