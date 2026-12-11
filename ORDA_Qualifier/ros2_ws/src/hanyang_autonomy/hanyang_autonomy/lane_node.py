"""차선주행 노드: 전방 카메라 → 중앙선 추종 조향 → /autonomy/lane/result (DrivingResult JSON).

차량 명령(/orda/vehicle/command)은 발행하지 않는다. 최종 명령은 메인이 결정한다.
알고리즘은 hanyang_autonomy.lane (ROS 비의존) 에 있고, 이 파일은 ROS 입출력만 담당한다.
"""
from dataclasses import fields, replace
from types import SimpleNamespace
import json
import time

import cv2
import numpy as np
import rclpy
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Image, LaserScan
from std_msgs.msg import Float32, String

from .lane import ControllerConfig, LanePipeline
from .lane import bev
from .lane.avoidance import AvoidConfig, AvoidDecision, AvoidancePlanner
from .lane.vehicle_confirm import ConfirmConfig, VehicleConfirmer, vehicle_boxes
from .lane.cone_entry import ConeEntry, EntryConfig
from .cone_detection import OBSERVATION_TOPIC
from .cone_speed import lidar_steering, scan_xy
from .protocol import LANE_TOPIC, STATUS_TOPIC, DrivingResult, encode_result
from .processing_gate import ProcessingGate

DEBUG_TOPIC = '/autonomy/lane/debug_image'
RESTART_JUMP_NS = 1_000_000_000   # 센서 시각이 1초 이상 되돌아가면 시뮬레이터 재시작으로 판단
# 카메라 1장 ≈ 690 KB 라 여러 조각으로 전송된다. best-effort 는 조각 하나만 빠져도 프레임을 버리므로
# WSL 에서 이미지를 거의 못 받는 현상이 있었다. 연결 서버가 reliable 로 발행하므로 reliable + 최신 1장만 유지.
LATEST_ONLY = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         history=HistoryPolicy.KEEP_LAST)


class LaneNode(Node):
    def __init__(self):
        super().__init__('lane_node')
        ro = ParameterDescriptor(read_only=True)
        defaults = ControllerConfig()
        values = {f.name: self.declare_parameter(f.name, getattr(defaults, f.name), ro).value
                  for f in fields(ControllerConfig)}
        self.config = ControllerConfig(**{k: float(v) for k, v in values.items()})
        self.publish_debug = bool(self.declare_parameter('publish_debug', False, ro).value)
        self.debug_period = 1.0 / float(self.declare_parameter('debug_rate_hz', 10.0, ro).value)
        self.processing = ProcessingGate('lane',
            bool(self.declare_parameter('stage_aware_processing', False, ro).value),
            float(self.declare_parameter('cone_track_processing_hz', 8.0, ro).value))

        self.pipeline = LanePipeline(self.config)
        self.avoid_enabled = bool(self.declare_parameter('avoid_enabled', False, ro).value)
        avoid_defaults = AvoidConfig()
        avoid_values = {f.name: self.declare_parameter('avoid_' + f.name, getattr(avoid_defaults, f.name), ro).value
                        for f in fields(AvoidConfig)}
        self.avoid = AvoidancePlanner(AvoidConfig(**avoid_values), self.config.lane_offset_m)
        confirm_defaults = ConfirmConfig()
        self.confirm = VehicleConfirmer(ConfirmConfig(**{
            f.name: self.declare_parameter('confirm_' + f.name, getattr(confirm_defaults, f.name), ro).value
            for f in fields(ConfirmConfig)}), self.avoid.cfg.lidar_behind_camera_m)
        # Speed cap inside the avoidance zone (blue car .. traffic light); 0 = none.
        self.zone_speed = float(self.declare_parameter('zone_speed_mps', 0.0, ro).value)
        self.entry_enabled = bool(self.declare_parameter('entry_enabled', False, ro).value)
        entry_defaults = EntryConfig()
        self.entry = ConeEntry(EntryConfig(**{
            f.name: self.declare_parameter('entry_' + f.name, getattr(entry_defaults, f.name), ro).value
            for f in fields(EntryConfig)}))
        self.last_entry_phase = 'IDLE'
        ec = self.entry.cfg
        # Same arc check as the cone module (cone_speed.lidar_steering), in the LiDAR vehicle frame.
        self.entry_lidar = SimpleNamespace(
            cone_steer_yaw_gain=ec.yaw_gain, cone_steer_half_width_m=ec.lidar_half_width_m,
            cone_steer_clearance_m=ec.lidar_clearance_m, cone_steer_clearance_weight=1.5,
            cone_steer_horizon_sec=0.6, cone_steer_min_horizon_m=4.0, cone_steer_max_horizon_m=10.0,
            cone_steer_step=5.0, cone_max_wheel_angle_rad=ec.max_wheel_angle_rad,
            cone_wheelbase_m=ec.wheelbase_m, cone_clear_max_range_m=30.0)
        self.scan = None
        self.last_scan_ns = None
        self.avoid_decision = AvoidDecision(False, 0.0, None)
        self.last_avoid_state = 'NORMAL'
        self.last_zone = False
        self.speed_mps = 0.0
        self.last_stamp_ns = None
        self.last_debug_ns = None

        # Reliable only for the large camera frames; small scan/speed messages use sensor QoS,
        # which also matches a best-effort publisher.
        self.create_subscription(LaserScan, '/orda/scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Image, '/orda/camera/front/image_raw', self.on_image, LATEST_ONLY)
        self.create_subscription(Float32, '/orda/vehicle/speed', self.on_speed, qos_profile_sensor_data)
        if self.avoid_enabled or self.entry_enabled:
            self.create_subscription(String, '/autonomy/perception/detections', self.on_detections, 1)
        if self.entry_enabled or self.processing.enabled:
            self.create_subscription(String, STATUS_TOPIC, self.on_status, 1)
        if self.entry_enabled:
            # LiDAR cone candidates steer the turn into the cone area.
            self.create_subscription(String, OBSERVATION_TOPIC, self.on_cones, qos_profile_sensor_data)
        self.result_pub = self.create_publisher(String, LANE_TOPIC, 1)
        self.debug_pub = self.create_publisher(Image, DEBUG_TOPIC, 1) if self.publish_debug else None
        self.get_logger().info(f'Lane node ready: {self.config}')

    def on_scan(self, msg):
        self.scan = msg
        if self.entry_enabled and self.entry.phase not in ('IDLE',):
            # Own cone clusters of the raw scan reach the cone entrance beyond the observer's 12 m.
            stamp_ns = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
            self.entry.observe_scan(stamp_ns, msg.ranges, msg.angle_min, msg.angle_increment)

    def log_avoid(self, decision, fit):
        """Avoidance state changes, and why the car is being held, for later diagnosis."""
        state = self.avoid.state
        if self.confirm.zone != self.last_zone:
            ratio = self.confirm.zone_box_ratio
            self.get_logger().info(
                f'avoid zone ON (blue car, box height {"-" if ratio is None else f"{ratio:.3f}"})'
                if self.confirm.zone else 'avoid zone OFF (traffic light)')
            self.last_zone = self.confirm.zone
        if state != self.last_avoid_state:
            ext = self.avoid.extent
            self.get_logger().info(
                f'avoid {state} offset={self.avoid.offset:+.2f} target={self.avoid.target:+.2f} '
                f'remaining={self.avoid.remaining:.1f} extent={"-" if ext is None else f"{ext[0]:+.2f}..{ext[1]:+.2f}"}')
        self.last_avoid_state = state
        if state == 'NORMAL' and decision.speed_limit_mps is not None:
            _, blue, vehicles = self.confirm.detections or (None, [], 0)
            self.get_logger().info(
                f'avoid hold limit={decision.speed_limit_mps:.1f} reason={self.avoid.limit_reason} '
                f'corridor_z={self.avoid.corridor_obstacle[2] if self.avoid.corridor_obstacle else None} '
                f'reach={self.avoid.reach:.1f} '
                f'confirm={self.avoid.confirm} vehicles={vehicles} blue_boxes={len(blue)} '
                f'blue_match={self.confirm.last} track_blue={self.confirm.matches} zone={self.confirm.zone}',
                throttle_duration_sec=0.5)
        if state != 'NORMAL' or decision.speed_limit_mps is not None:
            # Centre line in the car frame (X right) and the nearest obstacle, raw and centre-relative.
            near = self.avoid.nearest
            if near is None:
                obstacle = '-'
            else:
                rx, rz = min(near[3], key=lambda p: p[1]) if near[3] else (float('nan'), near[2])
                obstacle = f'raw=({rx:+.2f},{rz:.1f}) rel={near[0]:+.2f}..{near[1]:+.2f}@{near[2]:.1f}'
            limit = decision.speed_limit_mps
            self.get_logger().info(
                f'avoid diag {state} limit={"-" if limit is None else f"{limit:.1f}"} reason={self.avoid.limit_reason} v={self.speed_mps:.1f} '
                f'offset={self.avoid.offset:+.2f} target={self.avoid.target:+.2f} '
                f'centre@0/5/10={fit.x_at(0.0):+.2f}/{fit.x_at(5.0):+.2f}/{fit.x_at(10.0):+.2f} '
                f'conf={fit.confidence:.2f} ego={"-" if self.avoid.ego is None else f"{self.avoid.ego:+.2f}"} '
                f'emergency={"-" if self.avoid.emergency is None else "%.1fm cap %.1f" % self.avoid.emergency} '
                f'nearest {obstacle}', throttle_duration_sec=0.5)

    def on_detections(self, msg):
        try:
            parsed = vehicle_boxes(msg.data, self.confirm.cfg.min_box_confidence)
            if self.entry_enabled and parsed is not None:
                data = json.loads(msg.data)
                opened = [tuple(float(v) for v in o['xyxy']) for o in data.get('objects', [])
                          if isinstance(o, dict) and o.get('label') == 'barrier_open'
                          and type(o.get('confidence')) in (int, float)
                          and o['confidence'] >= self.entry.cfg.min_confidence]
                self.entry.observe(parsed[0], int(data['image_width']), int(data['image_height']), opened)
        except Exception:                                 # malformed packet must not kill the node
            parsed = None
        if parsed is not None:
            try:
                self.confirm.image_height = int(json.loads(msg.data)['image_height'])
            except Exception:
                self.confirm.image_height = None
            self.confirm.set_detections(*parsed)

    def on_cones(self, msg):
        try:
            data = json.loads(msg.data)
            if not data.get('valid') or data.get('frame_id') != 'base_link':
                return
            stamp = data['stamp']
            points = [(float(c['x_m']), float(c['y_m'])) for c in data.get('candidates', [])
                      if np.isfinite(c['x_m']) and np.isfinite(c['y_m'])]
            self.entry.observe_cones(int(stamp['sec']) * 1_000_000_000 + int(stamp['nanosec']), points)
        except Exception:                                 # malformed packet must not kill the node
            pass

    def on_status(self, msg):
        self.processing.observe(msg.data, time.monotonic())
        try:
            if self.entry_enabled and json.loads(msg.data).get('route_mode') == 'CONE':
                self.entry.route_is_cone()
        except Exception:
            pass

    def on_speed(self, msg):
        if np.isfinite(msg.data):
            self.speed_mps = float(msg.data)

    def on_image(self, msg):
        stamp_ns = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        if self.last_stamp_ns is not None and stamp_ns < self.last_stamp_ns - RESTART_JUMP_NS:
            self.get_logger().warning('sensor time jumped back: simulator restart → reset lane state')
            self.pipeline.reset()
            self.avoid.reset()
            self.confirm.reset()
            self.confirm.detections = None
            self.confirm.zone = False
            self.confirm.light_frames = 0
            self.entry.reset()
            self.scan = None
            self.last_scan_ns = None
            self.avoid_decision = AvoidDecision(False, 0.0, None)
            self.last_stamp_ns = None
            self.processing.reset()
        if self.last_stamp_ns is not None and stamp_ns <= self.last_stamp_ns:
            return                                        # 과거·중복 프레임 무시
        if not self.processing.allow(time.monotonic()):
            return  # No renewed result or sensor stamp for an unprocessed frame.
        dt = 0.033 if self.last_stamp_ns is None else (stamp_ns - self.last_stamp_ns) / 1e9
        self.last_stamp_ns = stamp_ns
        dt = float(np.clip(dt, 1e-3, 0.2))

        try:
            if msg.encoding != 'rgb8' or msg.step < msg.width * 3:
                raise ValueError(f'unexpected image encoding {msg.encoding}')
            rgb = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step // 3, 3)[:, :msg.width]
            bgr = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
            fit = self.pipeline.fit(bgr, self.speed_mps, dt)
            decision = AvoidDecision(False, 0.0, None)
            # While turning into the cone area the cones and the barrier pole are not obstacles to avoid.
            if self.avoid_enabled and self.entry.phase in ('IDLE', 'APPROACH'):
                scan = self.scan
                scan_ns = (scan.header.stamp.sec * 1_000_000_000 + scan.header.stamp.nanosec) if scan else None
                if scan_ns is None or not -100_000_000 <= stamp_ns - scan_ns <= 500_000_000:
                    self.avoid.return_aligned_sec = 0.0
                    decision = AvoidDecision(self.avoid.state != 'NORMAL', self.avoid.offset, 0.0)
                elif not fit.valid or fit.confidence < self.avoid.cfg.min_confidence:
                    self.avoid.return_aligned_sec = 0.0
                    decision = AvoidDecision(self.avoid.state != 'NORMAL', self.avoid.offset, 0.0)
                    self.get_logger().info(
                        f'avoid lane_lost {self.avoid.state} valid={fit.valid} conf={fit.confidence:.2f} '
                        f'offset={self.avoid.offset:+.2f} v={self.speed_mps:.1f}', throttle_duration_sec=0.5)
                elif self.last_scan_ns is None or scan_ns > self.last_scan_ns:
                    scan_dt = 0.1 if self.last_scan_ns is None else (scan_ns - self.last_scan_ns) / 1e9
                    # Confirmation is tied to the planner's own corridor obstacle and latched per episode.
                    episode = self.avoid.state != 'NORMAL'
                    clusters = self.avoid._clusters(scan.ranges, scan.angle_min, scan.angle_increment,
                                                    scan.range_min, scan.range_max)
                    if episode and self.avoid.extent is not None:   # pass band follows the tracked target
                        m = self.confirm.cfg.band_margin_m
                        self.confirm.band = (self.avoid.extent[0] - m, self.avoid.extent[1] + m)
                    self.confirm.last = None                        # log only this scan's check
                    passed = episode and self.confirm.passed(clusters, fit, max(0.0, self.speed_mps) * scan_dt)
                    # Approaching the open barrier (lap 2) the car turns into the cones before the
                    # parked cars: no new bypass there (run 151044 started one on a 0.3 s zone blip and
                    # stalled). Obstacles still brake as unclassified.
                    approaching = self.entry.phase == 'APPROACH'
                    if not approaching and not episode:
                        self.confirm.observe_zone_marker(clusters, fit, scan_ns,
                                                         self.avoid.cfg.road_min_m, self.avoid.cfg.road_max_m)
                    decision = self.avoid.update(
                        scan.ranges, scan.angle_min, scan.angle_increment, fit,
                        self.speed_mps, scan_dt, scan.range_min, scan.range_max,
                        vehicle_confirmed=episode, passed_confirmed=passed,
                        vehicle_check=lambda obstacle: (not approaching) and self.confirm.check(obstacle, scan_ns, self.speed_mps),
                        lookahead_m=float(np.clip(
                            self.config.lookahead_base_m + self.config.lookahead_gain_s * max(0.0, self.speed_mps),
                            self.config.lookahead_min_m, self.config.lookahead_max_m)))
                    if episode and self.avoid.state == 'NORMAL':
                        self.confirm.reset()
                    self.log_avoid(decision, fit)
                    self.last_scan_ns = scan_ns
                    self.avoid_decision = decision
                else:
                    decision = self.avoid_decision
            entry_offset = self.entry.offset_m if self.entry_enabled else 0.0   # drift left before the pole
            ctrl = (self.pipeline.controller.compute(fit, self.speed_mps, decision.offset_m + entry_offset)
                    if fit.valid else None)
            if ctrl is not None and decision.active and self.avoid.cfg.curve_lat_accel_mps2 > 0:
                # Only substitute the lane curve cap during avoidance; obstacle, traffic and
                # emergency limits remain independent and are still applied below/by main.
                ctrl.speed_limit_mps = self.avoid.curve_speed_limit(fit)
            if ctrl is not None and decision.speed_limit_mps is not None:
                ctrl.speed_limit_mps = min(ctrl.speed_limit_mps, decision.speed_limit_mps) if ctrl.speed_limit_mps is not None else decision.speed_limit_mps
        except Exception as error:                        # 노드가 죽지 않게: 실패는 valid=false 로 알림
            self.get_logger().warning(f'lane processing failed: {error}', throttle_duration_sec=1.0)
            fit, ctrl = None, None

        steer, cap = self.entry.step(self.speed_mps, dt, stamp_ns) if self.entry_enabled else (None, None)
        if (steer is not None and self.entry.cfg.lidar_steer and self.scan is not None
                and not self.entry.steer_source.startswith('no cones')):
            scan = self.scan
            scan_ns = scan.header.stamp.sec * 1_000_000_000 + scan.header.stamp.nanosec
            if -100_000_000 <= stamp_ns - scan_ns <= 300_000_000:
                points = scan_xy(scan, (0.3, 0.0, 1.0), 30.0)
                checked, _, clearance, _ = lidar_steering(points, steer, self.entry_lidar, self.speed_mps)
                if checked != steer:
                    self.entry.steer_source += f' +lidar {steer:+.0f}->{checked:+.0f} clr={clearance:.2f}'
                steer = checked
        if steer is not None and hasattr(self.entry, 'on_applied_steering'):
            self.entry.on_applied_steering(steer)
        if steer is not None:
            self.get_logger().info(f'cone entry {self.entry.phase} steer={steer:+.0f} '
                                   f'({self.entry.steer_source}) v={self.speed_mps:.1f}',
                                   throttle_duration_sec=0.3)
        if self.entry_enabled and self.entry.phase != 'IDLE' and self.confirm.zone:
            # A blue car seen past the open barrier must not start the avoidance zone and its
            # speed cap during the cone entry (runs 225217/225529 entered at 8 m/s instead of full).
            self.confirm.zone = False
            self.confirm.light_frames = 0
        if self.zone_speed > 0 and self.confirm.zone:
            cap = self.zone_speed if cap is None else min(cap, self.zone_speed)
        if self.entry.phase != self.last_entry_phase:
            self.get_logger().info(f'cone entry {self.last_entry_phase} -> {self.entry.phase} '
                                   f'v={self.speed_mps:.1f} done={self.entry.done}')
            self.last_entry_phase = self.entry.phase
        if steer is not None:
            # Open-loop turn into the cone area: the lane line is behind or out of view here.
            result = DrivingResult(stamp_ns=stamp_ns, valid=True, steering_command=steer,
                                   confidence=1.0, speed_limit_mps=cap)
        elif ctrl is None:
            result = DrivingResult(stamp_ns=stamp_ns, valid=False, steering_command=0.0, confidence=0.0)
        else:
            limit = ctrl.speed_limit_mps
            if cap is not None:
                limit = cap if limit is None else min(limit, cap)
            result = DrivingResult(stamp_ns=stamp_ns, valid=True,
                                   steering_command=ctrl.steering_command,
                                   confidence=fit.confidence,
                                   speed_limit_mps=limit)
        if self.entry_enabled and self.entry.hold_cone_route and result.valid:
            # active = the cone entry is still driving the car to the entrance gap; main keeps
            # the cone module out until the car is through it.
            result = replace(result, active=True)
        self.result_pub.publish(String(data=encode_result(result)))

        if self.debug_pub is not None and self.debug_pub.get_subscription_count() > 0 and fit is not None and (
                self.last_debug_ns is None or (stamp_ns - self.last_debug_ns) / 1e9 >= self.debug_period):
            self.last_debug_ns = stamp_ns
            self.debug_pub.publish(self.debug_image(msg.header, bgr, fit, ctrl))

    def debug_image(self, header, bgr, fit, ctrl):
        vis = bgr.copy()
        for pts, color in ((fit.accepted, (0, 255, 255)), (fit.rejected, (0, 0, 255))):
            for item in pts:
                u, v = bev.ground_to_image(item[0], item[1])
                for x, y in zip(u, v):
                    cv2.circle(vis, (int(x), int(y)), 3, color, -1)
        if fit.valid:
            z = np.linspace(2.5, 15.0, 40)
            u, v = bev.ground_to_image(fit.x_at(z), z)
            color = (0, 255, 0) if fit.confidence >= 0.5 else (0, 165, 255)
            cv2.polylines(vis, [np.stack([u, v], 1).astype(np.int32)], False, color, 2)
        text = f'conf={fit.confidence:.2f} n={fit.n_dashes}'
        if ctrl is not None:
            u, v = bev.ground_to_image(fit.x_at(ctrl.lookahead_m) + self.config.lane_offset_m + (self.avoid.offset if self.avoid_enabled else 0.0), ctrl.lookahead_m)
            cv2.circle(vis, (int(u), int(v)), 6, (255, 0, 255), 2)
            text += f' L={ctrl.lookahead_m:.1f} e={ctrl.lateral_error_m:+.2f} psi={ctrl.heading_rad:+.2f} cmd={ctrl.steering_command:+.0f}'
        cv2.putText(vis, text, (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
        out = Image(header=header, height=vis.shape[0], width=vis.shape[1], encoding='bgr8',
                    is_bigendian=0, step=vis.shape[1] * 3)
        out.data = vis.tobytes()
        return out


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = LaneNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
