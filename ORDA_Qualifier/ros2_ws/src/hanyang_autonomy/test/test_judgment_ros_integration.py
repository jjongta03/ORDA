import json
import math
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
    from hanyang_autonomy.protocol import LANE_TOPIC, PERCEPTION_TOPIC, STATUS_TOPIC, DrivingResult, encode_result
except ImportError:
    rclpy = None

GATE = dict(label='finish_line', confidence=0.9, xyxy=[0, 280, 640, 360])
PERSON = dict(label='person', confidence=0.99, xyxy=[300, 150, 340, 300])
CLOSED = dict(label='barrier_closed', confidence=0.9, xyxy=[150, 160, 500, 200])
OPEN = dict(label='barrier_open', confidence=0.9, xyxy=[280, 60, 290, 200])


@unittest.skipIf(rclpy is None, 'Requires a sourced ROS 2 build')
class JudgmentRosIntegrationTest(unittest.TestCase):
    def test_detections_drive_main_through_judgment_node(self):
        self.assertNotEqual(os.environ.get('ROS_DOMAIN_ID', '0'), '42')
        rclpy.init()
        node = Node('judgment_probe')
        statuses, commands, results, processes = [], [], [], []
        try:
            with tempfile.TemporaryDirectory(prefix='orda-judge-test-') as temp:
                params = Path(temp) / 'params.yaml'
                params.write_text('perception_judge:\n  ros__parameters:\n    gate_rearm_sec: 0.5\n')
                with (Path(temp) / 'nodes.log').open('w+') as log:
                    for executable in ('autonomy', 'perception_judge'):
                        processes.append(subprocess.Popen(
                            ['ros2', 'run', 'hanyang_autonomy', executable, '--ros-args', '--params-file', str(params)],
                            stdout=log, stderr=subprocess.STDOUT, start_new_session=True))
                    try:
                        pubs = {
                            'camera': node.create_publisher(Image, '/orda/camera/front/image_raw', 1),
                            'scan': node.create_publisher(LaserScan, '/orda/scan', 1),
                            'speed': node.create_publisher(Float32, '/orda/vehicle/speed', 1),
                            'lane': node.create_publisher(String, LANE_TOPIC, 1),
                            'detections': node.create_publisher(String, '/autonomy/perception/detections', 1),
                        }
                        node.create_subscription(String, STATUS_TOPIC,
                                                 lambda msg: statuses.append(json.loads(msg.data)), 10)
                        node.create_subscription(String, PERCEPTION_TOPIC,
                                                 lambda msg: results.append(json.loads(msg.data)), 10)
                        node.create_subscription(OrdaDriveCommand, '/orda/vehicle/command', commands.append, 10)
                        deadline = time.monotonic() + 15
                        while (not statuses or pubs['detections'].get_subscription_count() < 2
                               or pubs['scan'].get_subscription_count() < 2):
                            self.assertTrue(all(p.poll() is None for p in processes))
                            self.assertLess(time.monotonic(), deadline)
                            rclpy.spin_once(node, timeout_sec=0.05)
                        origin = time.monotonic()

                        def phase(expected, objects=(), seconds=0.6, obstacle=False, valid=True, detect=True):
                            deadline = time.monotonic() + seconds
                            while time.monotonic() < deadline:
                                self.assertTrue(all(p.poll() is None for p in processes))
                                ns = 40_000_000_000 + round((time.monotonic() - origin) * 1e9)
                                image, scan = Image(), LaserScan()
                                for msg in (image, scan):
                                    msg.header.stamp.sec = ns // 1_000_000_000
                                    msg.header.stamp.nanosec = ns % 1_000_000_000
                                scan.angle_min, scan.angle_max = -math.pi / 2, math.pi / 2
                                scan.angle_increment, scan.range_min, scan.range_max = math.pi / 120, 0.15, 35.0
                                ranges = [math.inf] * 121
                                if obstacle:
                                    ranges[59:62] = [2.0, 2.0, 2.0]
                                scan.ranges = ranges
                                pubs['camera'].publish(image)
                                pubs['scan'].publish(scan)
                                pubs['speed'].publish(Float32(data=0.3))
                                pubs['lane'].publish(String(data=encode_result(DrivingResult(ns, True, 0, 1))))
                                if detect:
                                    pubs['detections'].publish(String(data=json.dumps(dict(
                                        schema_version=1, valid=valid, frame_id='camera',
                                        stamp=dict(sec=ns // 1_000_000_000, nanosec=ns % 1_000_000_000),
                                        image_width=640, image_height=360, objects=list(objects)))))
                                until = time.monotonic() + 0.05
                                while time.monotonic() < until:
                                    rclpy.spin_once(node, timeout_sec=0.005)
                            self.assertEqual(statuses[-1]['mode'], expected, statuses[-1])
                            if expected != 'LANE':
                                self.assertEqual(commands[-1].target_speed_mps, 0)

                        phase('SAFE_STOP', detect=False)
                        self.assertEqual(statuses[-1]['reason'], 'perception_missing')
                        phase('LANE', [PERSON])                          # a visible person alone does not stop
                        self.assertGreater(commands[-1].target_speed_mps, 0)
                        phase('SAFE_STOP', [PERSON], obstacle=True)
                        self.assertEqual(statuses[-1]['reason'], 'perception_stop_required')
                        phase('LANE')
                        phase('SAFE_STOP', valid=False)
                        self.assertEqual(statuses[-1]['reason'], 'perception_invalid')
                        phase('BARRIER_WAIT', [CLOSED])
                        phase('BARRIER_WAIT')                            # losing the barrier does not release
                        phase('LANE', [OPEN])
                        phase('LANE', [GATE], seconds=0.3)               # start gate, not a lap
                        phase('LANE', seconds=0.8)
                        phase('LANE', [GATE], seconds=0.3)               # lap 1
                        phase('LANE', seconds=0.8)
                        phase('FINISHED', [GATE], seconds=0.3)           # lap 2
                        phase('FINISHED', seconds=0.5)
                        self.assertTrue(results[-1]['finish_confirmed'])
                        self.assertEqual(node.count_publishers('/orda/vehicle/command'), 1)
                        self.assertEqual(node.count_publishers(PERCEPTION_TOPIC), 1)
                    except BaseException:
                        log.flush()
                        log.seek(0)
                        print(log.read())
                        raise
                    finally:
                        for process in processes:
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
