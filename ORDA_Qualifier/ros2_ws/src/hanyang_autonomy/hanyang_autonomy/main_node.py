from dataclasses import asdict, fields
import json
import math
import time

import rclpy
from rcl_interfaces.msg import ParameterDescriptor, ParameterType
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, LaserScan
from std_msgs.msg import Float32, String
from orda_interfaces.msg import OrdaDriveCommand

from .decision import CommandLimiter, DecisionEngine, MainConfig
from .protocol import (
    CONE_TOPIC, LANE_TOPIC, PERCEPTION_TOPIC, STATUS_TOPIC,
    decode_driving_result, decode_perception_result,
)
from .traffic import TrafficConfig, TrafficController, TrafficDecision, decode_signal_frame


class HanyangAutonomy(Node):
    def __init__(self):
        super().__init__('hanyang_autonomy')
        if self.get_parameter('use_sim_time').value:
            raise ValueError('ORDA requires use_sim_time=false')
        self.set_descriptor('use_sim_time', ParameterDescriptor(
            type=ParameterType.PARAMETER_BOOL, read_only=True,
        ))
        defaults = MainConfig()
        values = {
            field.name: self.declare_parameter(
                field.name, getattr(defaults, field.name),
                descriptor=ParameterDescriptor(read_only=True),
            ).value
            for field in fields(MainConfig)
        }
        self.config = MainConfig(**values)
        self.engine = DecisionEngine(self.config)
        self.limiter = CommandLimiter(self.config)
        traffic_defaults = TrafficConfig()
        traffic_values = {
            field.name: self.declare_parameter(
                field.name, getattr(traffic_defaults, field.name),
                descriptor=ParameterDescriptor(read_only=True),
            ).value
            for field in fields(TrafficConfig) if field.name != 'frame_timeout_sec'
        }
        self.traffic_config = TrafficConfig(frame_timeout_sec=self.config.result_timeout_sec, **traffic_values)
        self.traffic = TrafficController(self.traffic_config)
        self.traffic_stamp_ns = self.traffic_received = None
        self.traffic_valid = False
        self.sensor_stamp = None
        self.sensor_stamp_ns = None
        self.sensor_received = {'camera': None, 'scan': None, 'speed': None}
        self.source_stamps = {'camera': None, 'scan': None}
        self.speed_mps = 0.0
        self.sequence = 0
        self.last_state = None
        self.last_warning = {}
        self.create_subscription(Image, '/orda/camera/front/image_raw', self.on_image, qos_profile_sensor_data)
        self.create_subscription(LaserScan, '/orda/scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Float32, '/orda/vehicle/speed', self.on_speed, qos_profile_sensor_data)

        self.create_subscription(String, LANE_TOPIC,
                                 lambda msg: self.on_result('lane', msg), qos_profile_sensor_data)
        self.create_subscription(String, CONE_TOPIC,
                                 lambda msg: self.on_result('cone', msg), qos_profile_sensor_data)
        self.create_subscription(String, PERCEPTION_TOPIC,
                                 lambda msg: self.on_result('perception', msg), qos_profile_sensor_data)
        self.create_subscription(String, '/autonomy/perception/detections',
                                 self.on_detections, qos_profile_sensor_data)
        self.publisher = self.create_publisher(OrdaDriveCommand, '/orda/vehicle/command', 1)
        self.status_publisher = self.create_publisher(String, STATUS_TOPIC, 1)
        self.create_timer(1.0 / self.config.control_rate_hz, self.tick)
        self.get_logger().info(f'Main ready; initial route={self.engine.route_mode.value}')

    def remember_stamp(self, source, stamp):
        stamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
        previous = self.source_stamps[source]
        if previous is not None and stamp_ns <= previous:
            return
        self.source_stamps[source] = stamp_ns
        self.sensor_received[source] = time.monotonic()
        if self.sensor_stamp_ns is None or stamp_ns > self.sensor_stamp_ns:
            self.sensor_stamp, self.sensor_stamp_ns = stamp, stamp_ns

    def on_image(self, msg):
        self.remember_stamp('camera', msg.header.stamp)

    def on_scan(self, msg):
        self.remember_stamp('scan', msg.header.stamp)

    def on_speed(self, msg):
        if not math.isfinite(msg.data):
            self.sensor_received['speed'] = None
            return
        self.speed_mps = float(msg.data)
        self.sensor_received['speed'] = time.monotonic()

    def on_result(self, source, msg):
        if self.sensor_stamp_ns is None:
            return
        now = time.monotonic()
        decoder = decode_perception_result if source == 'perception' else decode_driving_result
        try:
            self.engine.update(source, decoder(msg.data), now, self.sensor_stamp_ns)
        except (ValueError, TypeError, OverflowError) as error:
            self.engine.invalidate(source)
            if now - self.last_warning.get(source, -math.inf) >= 1.0:
                self.get_logger().warning(f'Invalid {source} result: {error}')
                self.last_warning[source] = now

    def on_detections(self, msg):
        if self.sensor_stamp_ns is None:
            return
        now = time.monotonic()
        try:
            frame = decode_signal_frame(msg.data)
            if (frame.stamp_ns - self.sensor_stamp_ns) / 1e9 > self.config.future_stamp_tolerance_sec:
                raise ValueError('Detection stamp is ahead of the latest sensor')
            if self.traffic_stamp_ns is not None and frame.stamp_ns <= self.traffic_stamp_ns:
                return
            self.traffic_stamp_ns, self.traffic_received = frame.stamp_ns, now
            self.traffic_valid = frame.valid
            self.traffic.update(frame)
        except (ValueError, TypeError, OverflowError) as error:
            self.traffic_valid = False
            self.traffic.interrupt()
            if now - self.last_warning.get('traffic', -math.inf) >= 1.0:
                self.get_logger().warning(f'Invalid traffic boxes: {error}')
                self.last_warning['traffic'] = now

    def traffic_override(self, now):
        if self.traffic_stamp_ns is None or self.traffic.decision.phase == 'CLEAR':
            return None
        age = (self.sensor_stamp_ns - self.traffic_stamp_ns) / 1e9
        if (not self.traffic_valid or now - self.traffic_received > self.config.result_timeout_sec
                or not -self.config.future_stamp_tolerance_sec <= age <= self.config.result_max_sensor_age_sec):
            self.traffic.interrupt()
            return TrafficDecision('HOLD_STALE', hold=True, speed_limit_mps=0.0)
        return self.traffic.decision

    def sensor_problem(self, now):
        for source, received in self.sensor_received.items():
            if received is None:
                return f'{source}_missing'
            if now - received > self.config.sensor_timeout_sec:
                return f'{source}_timeout'
        return ''

    def tick(self):
        now = time.monotonic()
        traffic = self.traffic_override(now)
        decision = self.engine.decide(now, self.sensor_stamp_ns, self.sensor_problem(now), traffic=traffic)
        speed, steering = self.limiter.apply(decision, now)

        if self.sensor_stamp is not None:
            msg = OrdaDriveCommand()
            msg.header.stamp = self.sensor_stamp
            msg.header.frame_id = 'base_link'
            self.sequence += 1
            msg.sequence = self.sequence
            msg.target_speed_mps = float(speed)
            msg.steering_command = float(steering)
            self.publisher.publish(msg)

        status = {
            'schema_version': 1,
            'mode': decision.mode.value,
            'route_mode': self.engine.route_mode.value,
            'reason': decision.reason,
            'started': self.engine.started,
            'cone_completed': self.engine.cone_completed,
            'sensor_stamp_ns': self.sensor_stamp_ns,
            'command_sequence': self.sequence,
            'current_speed_mps': self.speed_mps,
            'target_speed_mps': speed,
            'steering_command': steering,
            'traffic': asdict(traffic) if traffic is not None else None,
            'traffic_target_height_ratio': self.traffic_config.traffic_target_height_ratio,
            'traffic_stop_command_ratio': (self.traffic_config.traffic_target_height_ratio
                                           - self.traffic_config.traffic_brake_lead_ratio),
            'result_ages_sec': {
                source: None if sample is None else now - sample.received_at
                for source, sample in self.engine.samples.items()
            },
        }
        self.status_publisher.publish(String(data=json.dumps(status, allow_nan=False)))
        state = (decision.mode, decision.reason)
        if state != self.last_state:
            self.get_logger().info(f'{decision.mode.value}: {decision.reason}')
            self.last_state = state


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = HanyangAutonomy()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
