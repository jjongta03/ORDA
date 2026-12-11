"""Object detection node on ONNX + cv2.dnn: no ultralytics, torch, scipy or Pillow (the scoring server has none).

Drop-in for hanyang_autonomy/object_detection.py: same node name, same '/autonomy/perception/detections' JSON
(labels, confidence, xyxy, signal_color, first_car). Detector: fast/onnx_detector.py; colours: fast/color_cv.py.
"""
import json
import time
from pathlib import Path
from threading import Thread

import cv2
import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
from std_msgs.msg import String

from ..latest_frame import LatestFrame
from .color_cv import classify_traffic_light, is_blue_vehicle
from .onnx_detector import CLASSES, OnnxDetector


class OnnxObjectDetection(Node):
    def __init__(self):
        super().__init__('object_detection')
        share = Path(get_package_share_directory('hanyang_autonomy'))
        path = Path(self.declare_parameter('onnx_model_path', 'models/fast_detector.onnx').value)
        if not path.is_absolute():
            path = share / path
        if not path.is_file():
            raise FileNotFoundError(f'Expected the ONNX detector at {path}')
        # Keep the legacy parameter for existing launch files; the ONNX budget
        # is independent so CPU tuning does not alter the optional YOLO node.
        legacy_threads = int(self.declare_parameter('torch_threads', 2).value)
        self.threads = int(self.declare_parameter('onnx_threads', legacy_threads).value)
        if self.threads < 1:
            raise ValueError('onnx_threads must be positive')
        hw = list(self.declare_parameter('onnx_input_hw', [384, 640]).value)
        self.max_frame_age = float(self.declare_parameter('max_frame_age_sec', 0.4).value)
        if not 0 < self.max_frame_age < 0.5:
            raise ValueError('Frame age must be below the existing 0.5-second watchdog')
        self.detector = OnnxDetector(path, int(hw[0]), int(hw[1]), self.threads)
        self.detector(np.zeros((360, 640, 3), np.uint8))          # warm-up before subscribing
        self.timing = []
        self.timing_logged = time.monotonic()
        self.frames = LatestFrame()
        self.expired = 0
        self.details = self.create_publisher(String, '/autonomy/perception/detections', 1)
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(Image, '/orda/camera/front/image_raw', self.process, qos)
        self.worker = Thread(target=self.run_worker, name='onnx_latest_frame', daemon=True)
        self.worker.start()
        self.get_logger().info(f'ONNX detector ready: {path.name}, input {hw}, cv2 {cv2.__version__}, '
                               f'threads {self.threads}')

    def run_worker(self):
        cv2.setNumThreads(self.threads)
        while True:
            frame = self.frames.take()
            if frame is None:
                return
            if self.frames.fresh(frame, time.monotonic(), self.max_frame_age):
                self.infer(frame)

    def destroy_node(self):
        if hasattr(self, 'frames'):
            self.frames.close()
            self.worker.join(timeout=5.)
        return super().destroy_node()

    def process(self, msg):
        stamp = msg.header.stamp
        self.frames.put(msg, stamp.sec * 10**9 + stamp.nanosec, time.monotonic())

    def infer(self, captured):
        msg = captured.message
        stamp = msg.header.stamp
        valid = True
        objects = []
        try:
            if msg.encoding not in ('rgb8', 'bgr8') or msg.step < msg.width * 3:
                raise ValueError(f'Unsupported camera layout {msg.encoding}, step {msg.step}')
            rows = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)
            frame = rows[:, :msg.width * 3].reshape(msg.height, msg.width, 3)
            if msg.encoding == 'rgb8':
                frame = frame[:, :, ::-1]
            frame = np.ascontiguousarray(frame)
            started = time.monotonic()
            rows = self.detector(frame)
            self.timing.append(time.monotonic() - started)
            if time.monotonic() - self.timing_logged >= 5.0:
                self.get_logger().info(f'inference {1000 * sum(self.timing) / len(self.timing):.0f} ms avg, '
                                       f'{1000 * max(self.timing):.0f} ms max over {len(self.timing)} frames; '
                                       f'pending_replaced={self.frames.replaced} expired_results={self.expired}')
                self.timing, self.timing_logged = [], time.monotonic()
            for x1, y1, x2, y2, confidence, idx in rows.tolist():
                label = CLASSES[int(idx)]
                box = [x1, y1, x2, y2]
                color = classify_traffic_light(frame, box) if label == 'traffic_light' else None
                objects.append(dict(label=label, confidence=confidence, xyxy=box, signal_color=color,
                                    first_car=label == 'vehicle' and is_blue_vehicle(frame, box)))
        except Exception as exc:
            self.get_logger().error(f'Object detection failed: {exc}', throttle_duration_sec=2.0)
            objects = []
            valid = False
        if not self.frames.fresh(captured, time.monotonic(), self.max_frame_age):
            self.expired += 1
            return
        self.details.publish(String(data=json.dumps(dict(schema_version=1, valid=valid,
            stamp=dict(sec=stamp.sec, nanosec=stamp.nanosec), frame_id=msg.header.frame_id,
            image_width=msg.width, image_height=msg.height,
            objects=objects), allow_nan=False)))


def main(args=None):
    rclpy.init(args=args)
    try:
        node = OnnxObjectDetection()
        try:
            rclpy.spin(node)
        finally:
            node.destroy_node()
    finally:
        rclpy.try_shutdown()
