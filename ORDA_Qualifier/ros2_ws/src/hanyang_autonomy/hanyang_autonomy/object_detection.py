import json
from pathlib import Path
import time
from threading import Thread

import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
from std_msgs.msg import String
from ultralytics import YOLO

from .light_color import classify_traffic_light
from .vehicle_color import is_blue_vehicle
from .latest_frame import LatestFrame

CLASSES = ('person', 'vehicle', 'traffic_light', 'finish_line', 'barrier_closed', 'barrier_open')


class ObjectDetection(Node):
    def __init__(self):
        super().__init__('object_detection')
        package_share = Path(get_package_share_directory('hanyang_autonomy'))
        path = Path(self.declare_parameter('model_path', 'models/best.pt').value)
        if not path.is_absolute():
            path = package_share / path
        if not path.is_file():
            raise FileNotFoundError(f'Expected ORDA weights at {path}')
        # Reserve CPU time for Unity and the other ROS nodes. The positive thread budget
        # is also reapplied after Ultralytics initializes its prediction backend below.
        self.threads = int(self.declare_parameter('torch_threads', 2).value)
        if self.threads < 1:
            raise ValueError('torch_threads must be positive')
        import torch
        torch.set_num_threads(self.threads)
        self.model = YOLO(str(path))
        self.imgsz = int(self.declare_parameter('imgsz', 640).value)
        self.max_frame_age = float(self.declare_parameter('max_frame_age_sec', 0.4).value)
        if not 0 < self.max_frame_age < 0.5:
            raise ValueError('Frame age must be below the existing 0.5-second watchdog')
        self.timing = []                # recent inference times [s], logged every 5 s
        self.timing_logged = time.monotonic()
        if tuple(self.model.names[i] for i in range(len(self.model.names))) != CLASSES:
            raise ValueError('Expected the six ORDA classes in training order')
        # Ultralytics selects a device on its first predict() and resets CPU threads.
        # Finish that setup before subscribing, then reapply the requested budget.
        self.model.predict(np.zeros((360, 640, 3), np.uint8), imgsz=self.imgsz,
                           device='cpu', conf=0.25, verbose=False)
        torch.set_num_threads(self.threads)
        self.frames = LatestFrame()
        self.expired = 0
        self.details = self.create_publisher(String, '/autonomy/perception/detections', 1)
        # Best-effort drops the ~690 KB frames in WSL; the bridge publishes reliable.
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(Image, '/orda/camera/front/image_raw', self.process, qos)
        self.worker = Thread(target=self.run_worker, name='yolo_latest_frame', daemon=True)
        self.worker.start()

    def run_worker(self):
        import torch
        torch.set_num_threads(self.threads)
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
        import torch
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
            if torch.get_num_threads() != self.threads:
                torch.set_num_threads(self.threads)
            prediction = self.model.predict(frame, imgsz=self.imgsz, device='cpu', conf=0.25, verbose=False)[0]
            self.timing.append(time.monotonic() - started)
            if time.monotonic() - self.timing_logged >= 5.0:
                worst = max(self.timing)
                self.get_logger().info(f'inference {1000 * sum(self.timing) / len(self.timing):.0f} ms avg, '
                                       f'{1000 * worst:.0f} ms max over {len(self.timing)} frames; '
                                       f'threads={torch.get_num_threads()} pending_replaced={self.frames.replaced} '
                                       f'expired_results={self.expired}')
                self.timing, self.timing_logged = [], time.monotonic()
            for x1, y1, x2, y2, confidence, idx in prediction.boxes.data.cpu().tolist():
                label = CLASSES[int(idx)]
                box = [x1, y1, x2, y2]
                color = classify_traffic_light(frame, box) if label == 'traffic_light' else None
                objects.append(dict(label=label, confidence=confidence, xyxy=box,
                                    signal_color=color,
                                    first_car=label == 'vehicle' and is_blue_vehicle(frame, box)))
        except Exception as exc:
            self.get_logger().error(f'Object detection failed: {exc}', throttle_duration_sec=2.0)
            objects = []
            valid = False
        # Never refresh the stamp of a slow result or publish it as current evidence.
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
        node = ObjectDetection()
        try:
            rclpy.spin(node)
        finally:
            node.destroy_node()
    finally:
        rclpy.try_shutdown()
