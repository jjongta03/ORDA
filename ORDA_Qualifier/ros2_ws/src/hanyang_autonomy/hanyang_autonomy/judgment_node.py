from dataclasses import fields

import rclpy
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

from .judgment import JudgeConfig, PerceptionJudge, decode_detections, path_blocked
from .protocol import PERCEPTION_TOPIC, encode_result


class PerceptionJudgeNode(Node):
    def __init__(self):
        super().__init__('perception_judge')
        if self.get_parameter('use_sim_time').value:
            raise ValueError('ORDA requires use_sim_time=false')
        defaults = JudgeConfig()
        self.config = JudgeConfig(**{
            f.name: self.declare_parameter(f.name, getattr(defaults, f.name),
                                           ParameterDescriptor(read_only=True)).value
            for f in fields(JudgeConfig)})
        self.judge = PerceptionJudge(self.config)
        self.scan_stamp_ns = None
        self.blocked = False
        self.publisher = self.create_publisher(String, PERCEPTION_TOPIC, 1)
        self.create_subscription(LaserScan, '/orda/scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(String, '/autonomy/perception/detections',
                                 self.on_detections, qos_profile_sensor_data)

    def on_scan(self, msg):
        stamp_ns = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        if self.scan_stamp_ns is not None and stamp_ns <= self.scan_stamp_ns:
            return
        self.scan_stamp_ns = stamp_ns
        self.blocked = path_blocked(self.config, msg.ranges, msg.angle_min, msg.angle_increment,
                                    msg.range_min, msg.range_max)

    def on_detections(self, msg):
        try:
            frame = decode_detections(msg.data)
        except (ValueError, TypeError, OverflowError) as error:
            self.get_logger().warning(f'Invalid detections: {error}', throttle_duration_sec=1.0)
            return
        result = self.judge.update(frame, self.scan_stamp_ns, self.blocked)
        if result is None:
            return
        if result.stop_required or result.finish_confirmed:
            self.get_logger().info(f'stop_required={result.stop_required} laps={self.judge.laps} '
                                   f'finish={result.finish_confirmed}', throttle_duration_sec=1.0)
        self.publisher.publish(String(data=encode_result(result)))


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = PerceptionJudgeNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
