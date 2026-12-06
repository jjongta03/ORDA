"""Observe actual output rates, handoff wake-up, and original sensor stamps."""
import json
import os
import signal
import subprocess
import tempfile
import time
import unittest
from pathlib import Path

try:
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import Image
    from std_msgs.msg import String
except ImportError:
    rclpy = None


@unittest.skipIf(rclpy is None, 'Requires ROS build')
class ProcessingProfilesRosTests(unittest.TestCase):
    def test_stage_rates_fallback_debug_budget_and_fresh_stamps(self):
        self.assertNotEqual(os.environ.get('ROS_DOMAIN_ID'), '42')
        rclpy.init()
        node = Node('processing_schedule_probe')
        received = {'lane': [], 'road': [], 'debug': []}
        def receive(key, message):
            if key == 'debug':
                stamp = message.header.stamp.sec * 10**9 + message.header.stamp.nanosec
            else:
                d = json.loads(message.data)
                stamp = d['stamp']['sec'] * 10**9 + d['stamp']['nanosec']
            received[key].append((time.monotonic(), stamp))
        for key, kind, topic in [('lane', String, '/autonomy/lane/result'),
                                 ('road', String, '/autonomy/cone/road_entry_observations'),
                                 ('debug', Image, '/autonomy/lane/debug_image')]:
            node.create_subscription(kind, topic, lambda m, k=key: receive(k, m), 100)
        camera = node.create_publisher(Image, '/orda/camera/front/image_raw',
                                      QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE))
        status_pub = node.create_publisher(String, '/autonomy/main/status', 1)
        origin = time.monotonic()
        sent = set()
        children = []
        with tempfile.TemporaryDirectory() as directory:
            with (Path(directory) / 'nodes.log').open('w+') as log:
                for exe in ('lane', 'road_observer'):
                    args = ['ros2', 'run', 'hanyang_autonomy', exe, '--ros-args',
                            '-p', 'stage_aware_processing:=true']
                    if exe == 'lane':
                        args += ['-p', 'publish_debug:=true', '-p', 'debug_rate_hz:=2.0']
                    children.append(subprocess.Popen(args, stdout=log, stderr=subprocess.STDOUT,
                                                     start_new_session=True))
                def pump(seconds, route='LANE', phase='TRACK', send_status=True, send_image=True):
                    before = {k: len(v) for k, v in received.items()}
                    deadline = time.monotonic() + seconds
                    while time.monotonic() < deadline:
                        self.assertTrue(all(p.poll() is None for p in children))
                        stamp = 20 * 10**9 + round((time.monotonic() - origin) * 1e9)
                        if send_status:
                            status_pub.publish(String(data=json.dumps(dict(schema_version=1,
                                sensor_stamp_ns=stamp, route_mode=route, mode=route, cone_phase=phase))))
                        if send_image:
                            image = Image(height=360, width=640, encoding='rgb8', step=1920,
                                          data=bytes(360*1920))
                            image.header.stamp.sec, image.header.stamp.nanosec = divmod(stamp, 10**9)
                            sent.add(stamp)
                            camera.publish(image)
                        until = time.monotonic() + .033
                        while time.monotonic() < until:
                            rclpy.spin_once(node, timeout_sec=.003)
                    return {k: len(received[k])-before[k] for k in received}
                try:
                    deadline = time.monotonic()+15
                    while not received['lane'] or not received['road']:
                        self.assertLess(time.monotonic(), deadline)
                        pump(.1)
                    lane = pump(1.2)
                    self.assertGreater(lane['lane'], 12)
                    self.assertLessEqual(lane['road'], 3)
                    self.assertGreater(lane['debug'], 0)
                    self.assertLessEqual(lane['debug'], 3)
                    track = pump(1.2, 'CONE')
                    self.assertLessEqual(track['lane'], 11)
                    self.assertGreaterEqual(track['road'], 8)
                    tail = pump(.8, 'CONE', 'TAIL')
                    self.assertGreater(tail['lane'], 10)
                    fallback = pump(1., send_status=False)
                    self.assertGreater(fallback['lane'], 10)
                    self.assertGreaterEqual(fallback['road'], 7)
                    pump(.6, send_image=False)
                    previous = {k: len(v) for k, v in received.items()}
                    pump(.3, send_image=False)
                    self.assertEqual(previous, {k: len(v) for k, v in received.items()})
                    for values in received.values():
                        self.assertTrue(all(stamp in sent for _, stamp in values))
                    self.assertEqual(node.count_publishers('/orda/vehicle/command'), 0)
                finally:
                    for child in children:
                        if child.poll() is None:
                            os.killpg(child.pid, signal.SIGINT)
                            try:
                                child.wait(timeout=5)
                            except subprocess.TimeoutExpired:
                                os.killpg(child.pid, signal.SIGKILL)
                                child.wait()
                    node.destroy_node()
                    rclpy.shutdown()
