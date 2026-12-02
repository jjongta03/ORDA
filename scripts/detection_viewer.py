"""Live ORDA camera and timestamp-matched detection preview. Press Q to quit."""
import json
import time
from collections import OrderedDict

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String


class Viewer(Node):
    def __init__(self):
        super().__init__('orda_detection_viewer')
        self.frames = OrderedDict()
        self.results = OrderedDict()
        self.latest = self.overlay = None
        self.camera_at = self.match_at = self.result_at = 0
        self.status = ''
        self.create_subscription(Image, '/orda/camera/front/image_raw', self.camera, qos_profile_sensor_data)
        self.create_subscription(String, '/autonomy/perception/detections', self.detect, qos_profile_sensor_data)

    def cache(self, store, key, value):
        store[key] = value
        if len(store) > 90:
            store.popitem(last=False)
        if key in self.frames and key in self.results:
            frame = self.frames.pop(key).copy()
            result = self.results.pop(key)
            objects = result['objects']
            for obj in objects:
                x, y, right, bottom = map(round, obj['xyxy'])
                label = f"{obj['label']} {obj['confidence']:.2f}"
                if obj.get('signal_color'):
                    label += ' ' + obj['signal_color']
                cv2.rectangle(frame, (x, y), (right, bottom), (0, 220, 255), 2)
                cv2.putText(frame, label, (x, max(16, y-4)), 0, .5, (0, 220, 255), 1)
            self.overlay = frame
            self.status = f'DETECTOR ACTIVE | objects: {len(objects)}' if result['valid'] else 'DETECTOR ERROR | invalid result'
            self.match_at = time.monotonic()

    def camera(self, msg):
        if msg.encoding not in ('rgb8', 'bgr8'):
            return
        rows = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)
        img = rows[:, :msg.width*3].reshape(msg.height, msg.width, 3)
        self.latest = cv2.cvtColor(img, cv2.COLOR_RGB2BGR) if msg.encoding == 'rgb8' else img.copy()
        self.camera_at = time.monotonic()
        stamp = msg.header.stamp
        self.cache(self.frames, (stamp.sec, stamp.nanosec), self.latest)

    def detect(self, msg):
        result = json.loads(msg.data)
        stamp = result['stamp']
        self.result_at = time.monotonic()
        self.cache(self.results, (stamp['sec'], stamp['nanosec']), result)

    def display(self):
        now = time.monotonic()
        if self.latest is None or now-self.camera_at > 2:
            frame = np.zeros((360, 640, 3), np.uint8)
            status = 'WAITING FOR CAMERA'
        elif self.overlay is not None and now-self.match_at < 2:
            frame, status = self.overlay.copy(), self.status
        else:
            frame = self.latest.copy()
            status = 'WAITING FOR MATCHED FRAME' if now-self.result_at < 2 else 'NO RECENT DETECTIONS TOPIC'
        cv2.rectangle(frame, (0, 0), (frame.shape[1], 25), (0, 0, 0), -1)
        cv2.putText(frame, status, (6, 18), 0, .5, (255, 255, 255), 1)
        cv2.imshow('ORDA detections', frame)


def main():
    rclpy.init()
    node = Viewer()
    try:
        next_display = 0
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=.01)
            if time.monotonic() >= next_display:
                node.display()
                if cv2.waitKey(1) & 255 in (27, ord('q')) or cv2.getWindowProperty('ORDA detections', cv2.WND_PROP_VISIBLE) < 1:
                    break
                next_display = time.monotonic() + .033
    finally:
        node.destroy_node()
        cv2.destroyAllWindows()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()