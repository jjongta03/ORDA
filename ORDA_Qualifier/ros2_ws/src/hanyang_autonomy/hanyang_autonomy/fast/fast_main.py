"""Fast main node: the existing HanyangAutonomy main node plus DecisionShaper (fast/shaping.py).

Run as the only command publisher, under the node name hanyang_autonomy:
  python3 -m hanyang_autonomy.fast.fast_main --ros-args -r __node:=hanyang_autonomy --params-file ...
"""
from dataclasses import fields
import json

import rclpy
from rcl_interfaces.msg import ParameterDescriptor
from std_msgs.msg import String

from ..main_node import HanyangAutonomy
from .shaping import DecisionShaper, FastLimiter, ShapingConfig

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
        self.fast_status = self.create_publisher(String, FAST_STATUS_TOPIC, 1)
        self.shape_tick = None
        engine_decide = self.engine.decide

        def decide(now, sensor_stamp_ns, sensor_problem='', traffic=None):
            decision = engine_decide(now, sensor_stamp_ns, sensor_problem, traffic=traffic)
            dt = 0.0 if self.shape_tick is None else max(0.0, min(0.2, now - self.shape_tick))
            self.shape_tick = now
            shaped = self.shaper.shape(decision, now, self.cone_transition.phase,
                                       self.engine.cone_completed, max(0.0, self.speed_mps) * dt)
            if self.shaper.cap_reason:
                self.fast_status.publish(String(data=json.dumps({
                    'phase': self.shaper.cap_reason, 'reason': decision.reason,
                    'speed': shaped.target_speed_mps})))
            return shaped

        self.engine.decide = decide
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
