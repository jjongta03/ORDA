"""Development-only recorder: writes speed, command, status and result topics as JSON lines.

Subscribes only (never publishes), so the single-command-publisher rule is unaffected.
Not part of the driving stack.
"""
import json
import math
import sys
import time

import os

import cv2
import numpy as np
import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import Image
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32, String
from orda_interfaces.msg import OrdaDriveCommand


class Recorder(Node):
    def __init__(self, path):
        super().__init__('fast_recorder')
        self.out = open(path, 'w', buffering=1)
        self.frame_dir = os.path.join(os.path.dirname(path), 'frames')
        os.makedirs(self.frame_dir, exist_ok=True)
        self.last_frame = 0.0
        if os.environ.get('FAST_NO_IMAGE', '') != '1':     # batches: no extra camera subscriber (CPU)
            self.create_subscription(Image, '/orda/camera/front/image_raw', self.on_image,
                                     QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                                history=HistoryPolicy.KEEP_LAST))
        self.create_subscription(LaserScan, '/orda/scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Float32, '/orda/vehicle/speed', self.on_speed, qos_profile_sensor_data)
        self.create_subscription(OrdaDriveCommand, '/orda/vehicle/command', self.on_cmd, 10)
        for topic in ('/autonomy/main/status', '/autonomy/lane/result', '/autonomy/perception/result',
                      '/autonomy/perception/detections', '/autonomy/fast/status',
                      '/autonomy/fast/lane_shift_applied'):
            self.create_subscription(String, topic, lambda m, t=topic: self.on_str(t, m), 10)

    def write(self, topic, data):
        self.out.write(json.dumps({'t': time.time(), 'topic': topic, 'data': data}) + '\n')

    def on_image(self, msg):
        now = time.time()
        if now - self.last_frame < float(os.environ.get('FAST_FRAME_PERIOD', '0.5')):
            return
        self.last_frame = now
        img = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, 3)
        cv2.imwrite(os.path.join(self.frame_dir, f'{now:.2f}.jpg'), cv2.cvtColor(img[::2, ::2], cv2.COLOR_RGB2BGR),
                    [cv2.IMWRITE_JPEG_QUALITY, 70])

    def on_scan(self, msg):
        self.write('scan', {'a0': msg.angle_min, 'da': msg.angle_increment,
                            'r': [round(r, 2) if math.isfinite(r) else 0.0 for r in msg.ranges]})

    def on_speed(self, msg):
        self.write('speed', msg.data)

    def on_cmd(self, msg):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.write('cmd', {'stamp': stamp, 'seq': msg.sequence, 'v': msg.target_speed_mps,
                           'steer': msg.steering_command})

    def on_str(self, topic, msg):
        try:
            data = json.loads(msg.data)
        except ValueError:
            data = msg.data
        self.write(topic, data)


def main():
    rclpy.init()
    node = Recorder(sys.argv[1])
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, Exception):
        pass
    finally:
        node.out.close()


if __name__ == '__main__':
    main()
