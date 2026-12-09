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
from .pedestrians import PedestrianConfig, PedestrianPlanner
from .shaping import DecisionShaper, FastLimiter, ResumeLimiter, ShapingConfig, StuckConfig, StuckGuard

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
        self.stuck = StuckGuard(self.limiter, StuckConfig(**stuck_values), self.get_logger().info)
        self.limiter = self.stuck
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
        self.pedestrians = PedestrianPlanner(PedestrianConfig(**ped_values))
        self.ped_cap_at = None
        self.fast_status = self.create_publisher(String, FAST_STATUS_TOPIC, 1)
        self.shape_tick = None
        engine_decide = self.engine.decide

        def decide(now, sensor_stamp_ns, sensor_problem='', traffic=None):
            decision = engine_decide(now, sensor_stamp_ns, sensor_problem, traffic=traffic)
            dt = 0.0 if self.shape_tick is None else max(0.0, min(0.2, now - self.shape_tick))
            self.shape_tick = now
            shaped = self.shaper.shape(decision, now, self.cone_transition.phase,
                                       self.engine.cone_completed, max(0.0, self.speed_mps) * dt,
                                       ego_speed=self.speed_mps)
            cap = self.pedestrian_cap(now)
            if cap is not None and shaped.mode.value in ('LANE', 'CONE') and cap < shaped.target_speed_mps:
                shaped = replace(shaped, target_speed_mps=cap, reason='ped:' + self.pedestrians.reason)
                self.shaper.cap_reason = 'pedestrian'
            if self.shaper.cap_reason:
                self.fast_status.publish(String(data=json.dumps({
                    'phase': self.shaper.cap_reason, 'reason': decision.reason,
                    'speed': shaped.target_speed_mps, 'people': self.pedestrians.people})))
            return shaped

        self.engine.decide = decide

    def update_cone_control(self, now):
        super().update_cone_control(now)
        route = self.cone_transition
        if self.engine.route_mode != Mode.CONE or not route.active or route.phase != 'TRACK':
            self.cone_missing_since = None
            return
        if self.cone_driving is not None and self.cone_driving.valid:
            self.cone_missing_since = None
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
        self.pedestrians.update(frame.stamp_ns / 1e9, frame, self.speed_mps)
        self.ped_cap_at = time.monotonic()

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
