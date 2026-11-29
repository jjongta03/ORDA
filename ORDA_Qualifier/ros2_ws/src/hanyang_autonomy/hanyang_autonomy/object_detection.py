import json
from pathlib import Path

import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
from std_msgs.msg import String
from ultralytics import YOLO

from .light_color import classify_traffic_light
from .protocol import PERCEPTION_TOPIC, PerceptionResult, encode_result

CLASSES = ('person', 'vehicle', 'traffic_light', 'finish_line', 'barrier_closed', 'barrier_open')


def consensus(values):
    states = set(values)
    if len(states) == 1:
        return states.pop()
    return 'unknown' if states else 'none'


class ObjectDetection(Node):
    def __init__(self):
        super().__init__('object_detection')
        default = Path(get_package_share_directory('hanyang_autonomy')) / 'models' / 'best.pt'
        path = Path(self.declare_parameter('model_path', str(default)).value)
        if not path.is_file():
            raise FileNotFoundError(f'Expected ORDA weights at {path}')
        self.model = YOLO(str(path))
        if tuple(self.model.names[i] for i in range(len(self.model.names))) != CLASSES:
            raise ValueError('Expected the six ORDA classes in training order')
        self.result = self.create_publisher(String, PERCEPTION_TOPIC, 1)
        self.details = self.create_publisher(String, '/autonomy/perception/detections', 1)
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Image, '/orda/camera/front/image_raw', self.process, qos)

    def process(self, msg):
        stamp = msg.header.stamp
        ns = stamp.sec * 1_000_000_000 + stamp.nanosec
        objects = []
        try:
            if msg.encoding not in ('rgb8', 'bgr8') or msg.step < msg.width * 3:
                raise ValueError(f'Unsupported camera layout {msg.encoding}, step {msg.step}')
            rows = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)
            frame = rows[:, :msg.width * 3].reshape(msg.height, msg.width, 3)
            if msg.encoding == 'rgb8':
                frame = frame[:, :, ::-1]
            frame = np.ascontiguousarray(frame)
            prediction = self.model.predict(frame, imgsz=640, conf=0.25, verbose=False)[0]
            for x1, y1, x2, y2, confidence, idx in prediction.boxes.data.cpu().tolist():
                label = CLASSES[int(idx)]
                box = [x1, y1, x2, y2]
                color = classify_traffic_light(frame, box) if label == 'traffic_light' else None
                objects.append(dict(label=label, confidence=confidence, xyxy=box,
                                    signal_color=color))
            signal = consensus(o['signal_color'] for o in objects if o['label'] == 'traffic_light')
            barrier = consensus(o['label'][8:] for o in objects if o['label'].startswith('barrier_'))
            # Path association is pending. Hold for visible people/vehicles in this first version.
            stop = any(o['label'] in ('person', 'vehicle') for o in objects)
            result = PerceptionResult(ns, True, not stop and signal in ('none', 'green'),
                                      stop, signal, barrier_state=barrier)
        except Exception as exc:
            self.get_logger().error(f'Object detection failed: {exc}', throttle_duration_sec=2.0)
            objects = []
            result = PerceptionResult(ns, False, False, True, 'unknown')
        self.result.publish(String(data=encode_result(result)))
        self.details.publish(String(data=json.dumps(dict(schema_version=1, valid=result.valid,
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
