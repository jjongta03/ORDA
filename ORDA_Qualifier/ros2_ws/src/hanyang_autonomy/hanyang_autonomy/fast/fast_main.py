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
from .cone_exit import FastConeTransition, install_exit_sample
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
        self.lane_alignment = None
        self.lane_alignment_at = None
        self.search = LaneSearch(self.limiter, SearchConfig(**search_values), lambda: self.speed_mps,
                                 lambda: self.line_x, self.get_logger().info,
                                 pinned=self.pinned, alignment=self.recovery_alignment)
        self.limiter = self.search
        from .traffic_fast import FastTraffic
        self.traffic = FastTraffic(self.traffic_config,
                                   self.declare_parameter('fast_near_green_hold_sec', 0.1).value,
                                   self.declare_parameter('fast_near_green_height_ratio', 0.2).value)
        ped_defaults = PedestrianConfig()
        ped_values = {f.name: self.declare_parameter('ped_' + f.name, getattr(ped_defaults, f.name),
                                                     descriptor=ParameterDescriptor(read_only=True)).value
                      for f in fields(PedestrianConfig)}
        self.ped_enabled = self.declare_parameter('ped_enabled', True).value
        # Corridor lost late in the cone area (TRACK, no exit pair): start the existing road merge
        # (runs 164914, 165210 stopped for good at the corridor end, facing the road).
        self.cone_lost_merge_m = self.declare_parameter('fast_cone_lost_merge_min_m', 20.0).value
        self.cone_lost_merge_sec = self.declare_parameter('fast_cone_lost_merge_sec', 0.15).value
        self.cone_missing_since = None
        self.cone_transition = FastConeTransition(self.config, self.cone_lost_merge_m)
        self.cone_exit_source = 'cone'
        from .crossing import CrossingConfig, CrossingPlanner
        x_defaults = CrossingConfig()
        x_values = {f.name: self.declare_parameter('xw_' + f.name, getattr(x_defaults, f.name),
                                                   descriptor=ParameterDescriptor(read_only=True)).value
                    for f in fields(CrossingConfig)}
        self.pedestrians = CrossingPlanner(PedestrianConfig(**ped_values), CrossingConfig(**x_values))
        self.get_logger().info(f'fast crossing method {self.pedestrians.xc.method}')
        self.ped_cap_at = None
        self.fast_status = self.create_publisher(String, FAST_STATUS_TOPIC, 1)
        from std_msgs.msg import Float32
        self.shift_pub = self.create_publisher(Float32, '/autonomy/fast/lane_shift', 1)
        # Camera-tracked people for fast_lane: a LiDAR 'unclassified' hold that matches one of them is
        # left to the pedestrian planner (CW runs: the hold cut 22 -> 9.5 m/s behind runners already clear).
        self.people_pub = self.create_publisher(String, '/autonomy/fast/people', 1)
        self.shift_applied, self.shift_allowed, self.shift_at = 0.0, False, None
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
        engine_decide = self.engine.decide

        def decide(now, sensor_stamp_ns, sensor_problem='', traffic=None):
            self.perception_fallback(now, sensor_stamp_ns, sensor_problem)
            decision = engine_decide(now, sensor_stamp_ns, sensor_problem, traffic=traffic)
            self.log_stop(now, decision, traffic)
            dt = 0.0 if self.shape_tick is None else max(0.0, min(0.2, now - self.shape_tick))
            self.shape_tick = now
            shaped = self.shaper.shape(decision, now, self.cone_transition.phase,
                                       self.engine.cone_completed, max(0.0, self.speed_mps) * dt,
                                       ego_speed=self.speed_mps)
            cap = self.pedestrian_cap(now)
            if cap is not None and shaped.mode.value in ('LANE', 'CONE') and cap < shaped.target_speed_mps:
                shaped = replace(shaped, target_speed_mps=cap, reason='ped:' + self.pedestrians.reason)
                self.shaper.cap_reason = 'pedestrian'
            if self.shaper.cap_reason or self.pedestrians.shift_request:
                self.fast_status.publish(String(data=json.dumps({
                    'phase': self.shaper.cap_reason or 'shift', 'reason': decision.reason,
                    'speed': shaped.target_speed_mps, 'people': self.pedestrians.people,
                    'shift': self.pedestrians.shift_request, 'applied': self.shift_applied})))
            return shaped

        self.engine.decide = decide

    def pinned(self):
        # Fallback (no perception): an unconfirmed obstacle the car is wedged against also backs it up
        # (F5_ND: nose against the yellow parked car on lap 2, held at 0 for 120 s).
        return self.avoid_reason in LaneSearch.PINNED or (
            getattr(self, 'fallback_active', False)
            and self.avoid_reason in ('unclassified_obstacle', 'unclassified_clearance_wait'))

    def recovery_alignment(self, now):
        e, sample = self.lane_alignment, self.engine.samples['lane']
        if (not e or self.lane_alignment_at is None or sample is None
                or not 0 <= now-self.lane_alignment_at <= self.search.config.reacquire_max_age_sec
                or not sample.value.valid or e.get('stamp_ns') != sample.value.stamp_ns):
            return None
        return e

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
        if not self.cone_transition.active or self.cone_transition.phase == 'TRACK':
            self.cone_exit_source = 'cone'
        super().update_cone_control(now)
        self.commit_road_exit(now)
        route = self.cone_transition
        if self.engine.route_mode != Mode.CONE or not route.active or route.phase != 'TRACK':
            self.cone_missing_since = None
            return
        if self.cone_driving is not None and self.cone_driving.valid:
            self.cone_missing_since = None
            return
        if self.sensor_problem(now):
            return
        if self.cone_missing_since is None:
            self.cone_missing_since = now
        if (now - self.cone_missing_since >= self.cone_lost_merge_sec
                and route.distance >= self.cone_lost_merge_m
                and route.road_fresh(now, self.sensor_stamp_ns) and route.road_streak >= 3):
            route.phase, route.merge_at, route.merge_distance = 'MERGE', now, 0.0
            route.road_direction = road_target(route.road, route.heading)[1]
            route.gate_clear_distance = 3.0
            self.get_logger().info(f'fast: corridor lost after {route.distance:.1f} m, road merge')
            self.fast_status.publish(String(data=json.dumps({'phase': 'cone_lost_merge', 'reason': ''})))
            # Publish the newly computed road control in this same tick. step()
            # already advanced at `now` above, so this does not integrate twice.
            result = route.step(now, self.sensor_stamp_ns, self.speed_mps, self.scan)
            if result is not None:
                self.cone_driving, self.route_result_at = result, now
                self.engine.update('cone', result, now, self.sensor_stamp_ns)
                self.commit_road_exit(now)

    def commit_road_exit(self, now):
        route, result = self.cone_transition, self.cone_driving
        if (route.phase != 'MERGE' or self.cone_exit_source == 'road'
                or self.route_result_at != now or result is None
                or not route.road_fresh(now, self.sensor_stamp_ns)
                or result.stamp_ns != route.road.stamp_ns):
            return
        if install_exit_sample(self.engine, result, now, self.sensor_stamp_ns, route.road_at):
            self.cone_exit_source = 'road'

    def lane_handoff(self, now, route):
        if not super().lane_handoff(now, route):
            return False
        lane = self.engine.samples['lane']
        # The base method has checked consecutive fresh, confident lane frames.
        # Accept its genuine lane stamp even if the last road frame is newer.
        if install_exit_sample(self.engine, self.cone_driving, now,
                               self.sensor_stamp_ns, lane.received_at):
            self.cone_exit_source = 'lane'
        return True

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
        self.pedestrians.update(frame.stamp_ns / 1e9, frame, self.speed_mps,
                                shift=self.shift_applied if fresh else 0.0,
                                shift_allowed=fresh and self.shift_allowed and steady,
                                slope=self.lane_slope if fresh else 0.0)
        self.ped_cap_at = now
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
            self.avoid_reason = str(data.get('avoid_reason', ''))
            self.lane_alignment = data.get('alignment')
            self.lane_alignment_at = time.monotonic()
            self.shift_at = time.monotonic()
        except (ValueError, KeyError, TypeError):
            self.shift_allowed = False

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
