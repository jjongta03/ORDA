"""Installed ROS test: real LaserScan -> observer -> JSON; isolated test domain."""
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
    from sensor_msgs.msg import LaserScan
    from std_msgs.msg import String
except ImportError:
    rclpy = None

from hanyang_autonomy.cone_detection import OBSERVATION_TOPIC
from hanyang_autonomy.cone_preview import demo_scan


@unittest.skipIf(rclpy is None, 'Requires a sourced ROS 2 build')
class ConeRosTests(unittest.TestCase):
    def test_installed_observer_observations_and_freshness(self):
        self.assertNotEqual(os.environ.get('ROS_DOMAIN_ID', '0'), '42')
        rclpy.init()
        node = Node('cone_observation_probe')
        received = []
        pub = node.create_publisher(LaserScan, '/orda/scan', 1)
        node.create_subscription(String, OBSERVATION_TOPIC,
                                 lambda msg: received.append(json.loads(msg.data)), 10)
        with tempfile.TemporaryDirectory(prefix='orda-cone-test-') as temp:
            with (Path(temp) / 'observer.log').open('w+') as log:
                process = subprocess.Popen(['ros2', 'run', 'hanyang_autonomy', 'cone_observer'],
                                           stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
                try:
                    def spin_for(seconds):
                        deadline = time.monotonic() + seconds
                        while time.monotonic() < deadline:
                            self.assertIsNone(process.poll(), 'Observer exited')
                            rclpy.spin_once(node, timeout_sec=0.01)

                    deadline = time.monotonic() + 12
                    while pub.get_subscription_count() == 0 or node.count_publishers(OBSERVATION_TOPIC) == 0:
                        self.assertLess(time.monotonic(), deadline, 'DDS discovery timeout')
                        spin_for(0.05)

                    def send_scan(stamp, scene='straight', malformed=False):
                        scan = demo_scan(scene)
                        msg = LaserScan()
                        msg.header.stamp.sec = stamp
                        msg.header.frame_id = 'probe_laser'
                        msg.angle_min = scan['angle_min']
                        msg.angle_increment = 0.0 if malformed else scan['angle_increment']
                        msg.range_min, msg.range_max = 0.15, 35.0
                        msg.ranges = scan['ranges']
                        pub.publish(msg)
                        spin_for(0.2)

                    # Allow the subscriber side to finish discovery; retry exact stamp if needed.
                    for _ in range(10):
                        send_scan(10)
                        if received:
                            break
                    self.assertTrue(received)
                    self.assertTrue(received[-1]['corridor_valid'])
                    self.assertEqual(received[-1]['stamp'], {'sec': 10, 'nanosec': 0})
                    self.assertEqual(received[-1]['source_frame_id'], 'probe_laser')
                    self.assertEqual(node.count_publishers('/orda/vehicle/command'), 0)
                    self.assertEqual(node.count_publishers('/autonomy/cone/result'), 0)

                    count = len(received)
                    send_scan(10)
                    send_scan(9)
                    self.assertEqual(len(received), count, 'Duplicate/stale frames must not renew results')
                    send_scan(11, scene='empty')
                    self.assertTrue(received[-1]['valid'])
                    self.assertFalse(received[-1]['corridor_valid'])
                    self.assertEqual(received[-1]['gates'], [])
                    send_scan(12, malformed=True)
                    self.assertFalse(received[-1]['valid'])
                    self.assertEqual(received[-1]['stamp']['sec'], 12)
                finally:
                    if process.poll() is None:
                        os.killpg(process.pid, signal.SIGINT)
                        try:
                            process.wait(timeout=5)
                        except subprocess.TimeoutExpired:
                            os.killpg(process.pid, signal.SIGKILL)
                            process.wait()
                    node.destroy_node()
                    rclpy.shutdown()


if __name__ == '__main__':
    unittest.main()
