import json
from pathlib import Path
import time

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
        # Cap PyTorch's CPU threads (0 = library default). With every core taken, inference
        # competed with the simulator and the other nodes and results arrived > 0.5 s late
        # (perception_timeout, 2026-12-05 runs at 100 % Windows CPU).
        threads = int(self.declare_parameter('torch_threads', 0).value)
        if threads > 0:
            import torch
            torch.set_num_threads(threads)
        self.model = YOLO(str(path))
        self.imgsz = int(self.declare_parameter('imgsz', 640).value)
        self.timing = []                # recent inference times [s], logged every 5 s
        self.timing_logged = time.monotonic()
        if tuple(self.model.names[i] for i in range(len(self.model.names))) != CLASSES:
            raise ValueError('Expected the six ORDA classes in training order')
        self.details = self.create_publisher(String, '/autonomy/perception/detections', 1)
        # Best-effort drops the ~690 KB frames in WSL; the bridge publishes reliable.
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(Image, '/orda/camera/front/image_raw', self.process, qos)

    def process(self, msg):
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
            prediction = self.model.predict(frame, imgsz=self.imgsz, conf=0.25, verbose=False)[0]
            self.timing.append(time.monotonic() - started)
            if time.monotonic() - self.timing_logged >= 5.0:
                worst = max(self.timing)
                self.get_logger().info(f'inference {1000 * sum(self.timing) / len(self.timing):.0f} ms avg, '
                                       f'{1000 * worst:.0f} ms max over {len(self.timing)} frames')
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
