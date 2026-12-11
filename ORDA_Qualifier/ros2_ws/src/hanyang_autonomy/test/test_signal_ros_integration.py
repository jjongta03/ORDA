from dataclasses import replace
import json
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import time
import unittest

try:
    import rclpy
    from rclpy.node import Node
    from sensor_msgs.msg import Image, LaserScan
    from std_msgs.msg import Float32, String
    from orda_interfaces.msg import OrdaDriveCommand
    from hanyang_autonomy.protocol import (
        LANE_TOPIC, PERCEPTION_TOPIC, STATUS_TOPIC, DrivingResult, PerceptionResult, encode_result,
    )
except ImportError:
    rclpy = None


@unittest.skipIf(rclpy is None, 'Requires a sourced ROS 2 build')
class SignalRosIntegrationTest(unittest.TestCase):
    def test_signal_overlay_preserves_original_decisions(self):
        self.assertNotEqual(os.environ.get('ROS_DOMAIN_ID', '0'), '42')
        rclpy.init()
        node = Node('signal_overlay_probe')
        statuses, commands = [], []
        try:
            with tempfile.TemporaryDirectory(prefix='orda-overlay-test-') as temp:
                with (Path(temp) / 'main.log').open('w+') as log:
                    process = subprocess.Popen(
                        ['ros2', 'run', 'hanyang_autonomy', 'autonomy'],
                        stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
                    try:
                        pubs = {
                            'camera': node.create_publisher(Image, '/orda/camera/front/image_raw', 1),
                            'scan': node.create_publisher(LaserScan, '/orda/scan', 1),
                            'speed': node.create_publisher(Float32, '/orda/vehicle/speed', 1),
                            'lane': node.create_publisher(String, LANE_TOPIC, 1),
                            'perception': node.create_publisher(String, PERCEPTION_TOPIC, 1),
                            'detections': node.create_publisher(String, '/autonomy/perception/detections', 1),
                        }
                        node.create_subscription(String, STATUS_TOPIC,
                                                 lambda msg: statuses.append(json.loads(msg.data)), 10)
                        node.create_subscription(OrdaDriveCommand, '/orda/vehicle/command', commands.append, 10)
                        deadline = time.monotonic() + 10
                        while not statuses or any(pub.get_subscription_count() == 0 for pub in pubs.values()):
                            self.assertIsNone(process.poll())
                            self.assertLess(time.monotonic(), deadline)
                            rclpy.spin_once(node, timeout_sec=0.05)
                        origin = time.monotonic()
                        base = PerceptionResult(0, True, True, False, 'red')

                        def phase(size, color, expected, seconds=0.6, x=0.67,
                                  send_base=True, others=False, malformed=False):
                            deadline = time.monotonic() + seconds
                            while time.monotonic() < deadline:
                                self.assertIsNone(process.poll())
                                ns = 30_000_000_000 + round((time.monotonic() - origin) * 1e9)
                                image, scan = Image(), LaserScan()
                                for msg in (image, scan):
                                    msg.header.stamp.sec = ns // 1_000_000_000
                                    msg.header.stamp.nanosec = ns % 1_000_000_000
                                pubs['camera'].publish(image)
                                pubs['scan'].publish(scan)
                                pubs['speed'].publish(Float32(data=0.3))
                                pubs['lane'].publish(String(data=encode_result(DrivingResult(ns, True, 0, 1))))
                                if send_base:
                                    pubs['perception'].publish(String(data=encode_result(replace(base, stamp_ns=ns))))
                                objects = [dict(label='traffic_light', confidence=0.95,
                                    xyxy=[(x-0.03)*640, (0.4-size/2)*360,
                                          (x+0.03)*640, (0.4+size/2)*360], signal_color=color)]
                                if others:
                                    objects.extend([
                                        dict(label='person', confidence=0.99, xyxy=[300,180,340,300]),
                                        dict(label='vehicle', confidence=0.99, xyxy=[100,180,200,300], first_car=True),
                                    ])
                                data = dict(schema_version=1, valid=True,
                                            stamp=dict(sec=ns//1_000_000_000, nanosec=ns%1_000_000_000),
                                            image_width=640, image_height=360, objects=objects)
                                pubs['detections'].publish(String(data='{' if malformed else json.dumps(data)))
                                until = time.monotonic() + 0.05
                                while time.monotonic() < until:
                                    rclpy.spin_once(node, timeout_sec=0.005)
                            self.assertEqual(statuses[-1]['mode'], expected, statuses[-1])
                            if expected not in ('LANE', 'CONE'):
                                self.assertEqual(commands[-1].target_speed_mps, 0)

                        phase(0.08, 'red', 'LANE')
                        self.assertGreater(commands[-1].target_speed_mps, 0)
                        phase(0.18, 'red', 'LANE')
                        self.assertEqual(statuses[-1]['traffic']['phase'], 'APPROACH')
                        self.assertLessEqual(commands[-1].target_speed_mps, 0.5)
                        phase(0.238994, 'red', 'SIGNAL_WAIT')
                        phase(0.24, 'green', 'SIGNAL_WAIT', seconds=0.15)
                        phase(0.24, 'green', 'SIGNAL_WAIT', x=0.75)
                        phase(0.24, 'green', 'LANE')
                        phase(0.24, 'green', 'LANE', others=True)
                        self.assertGreater(commands[-1].target_speed_mps, 0)
                        phase(0.24, 'green', 'SAFE_STOP', seconds=0.8, send_base=False)
                        self.assertEqual(statuses[-1]['reason'], 'perception_timeout')
                        phase(0.24, 'green', 'LANE')
                        base = replace(base, stop_required=True)
                        phase(0.24, 'green', 'SAFE_STOP')
                        base = replace(base, stop_required=False, barrier_state='closed', barrier_in_path=True)
                        phase(0.24, 'green', 'BARRIER_WAIT')
                        base = replace(base, finish_confirmed=True)
                        phase(0.24, 'red', 'FINISHED')
                        self.assertEqual(node.count_publishers('/orda/vehicle/command'), 1)
                    except BaseException:
                        log.flush()
                        log.seek(0)
                        print(log.read())
                        raise
                    finally:
                        if process.poll() is None:
                            os.killpg(process.pid, signal.SIGINT)
                            try:
                                process.wait(timeout=10)
                            except subprocess.TimeoutExpired:
                                os.killpg(process.pid, signal.SIGKILL)
                                process.wait(timeout=5)
        finally:
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()


if __name__ == '__main__':
    unittest.main()
