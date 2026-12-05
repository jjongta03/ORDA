"""Publish new-scan observations, never steering, active, or completed decisions."""
from dataclasses import fields

import rclpy
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

from .cone_detection import ConeConfig, ConeStream, OBSERVATION_TOPIC, encode_observation


class ConeObserver(Node):
    def __init__(self):
        super().__init__('cone_observer')
        if self.get_parameter('use_sim_time').value:
            raise ValueError('Use original sensor stamps with use_sim_time=false')
        defaults = ConeConfig()
        values = {f.name: self.declare_parameter(
            f.name, getattr(defaults, f.name),
            descriptor=ParameterDescriptor(read_only=True)).value for f in fields(ConeConfig)}
        self.stream = ConeStream(ConeConfig(**values))
        self.publisher = self.create_publisher(String, OBSERVATION_TOPIC, 1)
        self.create_subscription(LaserScan, '/orda/scan', self.on_scan, qos_profile_sensor_data)
        self.get_logger().info(f'LiDAR observation prototype -> {OBSERVATION_TOPIC}; no driving output')

    def on_scan(self, msg):
        stamp_ns = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        try:
            result = self.stream.process(
                ranges=msg.ranges, angle_min=float(msg.angle_min),
                angle_increment=float(msg.angle_increment), range_min=float(msg.range_min),
                range_max=float(msg.range_max), stamp_ns=stamp_ns,
                source_frame_id=msg.header.frame_id)
            if result is None:
                return
            payload = encode_observation(result, self.stream.detector.config)
        except (ValueError, TypeError, OverflowError) as error:
            self.get_logger().warning(f'Invalid cone scan: {error}')
            return
        self.publisher.publish(String(data=payload))


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = ConeObserver()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
