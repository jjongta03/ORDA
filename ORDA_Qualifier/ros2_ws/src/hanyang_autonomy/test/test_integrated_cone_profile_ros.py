"""Installed full-course config: lane entrance -> virtual lane, native target and guards."""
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
except ImportError:
    rclpy = None

from hanyang_autonomy.cone_preview import demo_scan
from hanyang_autonomy.protocol import DrivingResult, PerceptionResult, encode_result


@unittest.skipIf(rclpy is None, 'Requires sourced ROS build')
class IntegratedConeProfileRosTests(unittest.TestCase):
    def test_default_launch_keeps_lane_entry_then_uses_virtual_lane_at_full_target(self):
        self.assertNotEqual(os.environ.get('ROS_DOMAIN_ID', '0'), '42')
        rclpy.init()
        node = Node('integrated_cone_profile_probe')
        statuses, commands = [], []
        node.create_subscription(String, '/autonomy/main/status',
                                 lambda m: statuses.append(json.loads(m.data)), 100)
        node.create_subscription(OrdaDriveCommand, '/orda/vehicle/command', commands.append, 100)
        pubs = {key: node.create_publisher(kind, topic, 1) for key, kind, topic in (
            ('image', Image, '/orda/camera/front/image_raw'),
            ('scan', LaserScan, '/orda/scan'),
            ('speed', Float32, '/orda/vehicle/speed'),
            ('lane', String, '/autonomy/lane/result'),
            ('perception', String, '/autonomy/perception/result'))}
        origin = time.monotonic()
        with tempfile.TemporaryDirectory(prefix='orda-full-cone-profile-') as folder:
            with (Path(folder) / 'ros.log').open('w+') as log:
                child = subprocess.Popen([
                    'ros2', 'launch', 'hanyang_autonomy', 'participant.launch.py',
                    'enable_lane:=false', 'enable_object_detection:=false',
                    'enable_perception_judge:=false'], stdout=log, stderr=subprocess.STDOUT,
                    start_new_session=True)

                def pump(seconds, entering=False, obstacle=False, cap=None, stop=False, send=True):
                    deadline = time.monotonic() + seconds
                    while time.monotonic() < deadline:
                        self.assertIsNone(child.poll(), 'Installed launch exited')
                        if send:
                            stamp = 20 * 10**9 + round((time.monotonic() - origin) * 1e9)
                            image, scan = Image(), LaserScan()
                            for message in (image, scan):
                                message.header.stamp.sec = stamp // 10**9
                                message.header.stamp.nanosec = stamp % 10**9
                            raw = demo_scan('straight')
                            scan.angle_min, scan.angle_increment = raw['angle_min'], raw['angle_increment']
                            scan.range_min, scan.range_max = .15, 35.
                            scan.ranges = raw['ranges']
                            if obstacle:
                                scan.ranges[60] = .5
                            lane = DrivingResult(stamp, True, 12., .9,
                                                 speed_limit_mps=12. if entering else None,
                                                 active=entering)
                            perception = PerceptionResult(stamp, True, True, stop, 'none',
                                                          speed_limit_mps=cap)
                            for key, message in (
                                ('image', image), ('scan', scan), ('speed', Float32(data=0.)),
                                ('lane', String(data=encode_result(lane))),
                                ('perception', String(data=encode_result(perception)))):
                                pubs[key].publish(message)
                        until = time.monotonic() + .05
                        while time.monotonic() < until:
                            rclpy.spin_once(node, timeout_sec=.005)

                try:
                    deadline = time.monotonic() + 20
                    while not statuses or statuses[-1]['mode'] != 'LANE':
                        if time.monotonic() >= deadline:
                            log.flush(); log.seek(0)
                            self.fail('Default profile not ready: ' + log.read()[-5000:])
                        pump(.1, entering=True)
                    pump(.6, entering=True)
                    self.assertEqual(statuses[-1]['route_mode'], 'LANE')
                    self.assertLessEqual(commands[-1].target_speed_mps, 12.)
                    pump(.8)
                    self.assertEqual(statuses[-1]['mode'], 'CONE')
                    self.assertTrue(statuses[-1]['cone_virtual_lane']['valid'])
                    self.assertTrue(statuses[-1]['cone_use_simulator_dynamics'])
                    self.assertAlmostEqual(commands[-1].target_speed_mps, 80 / 3.6, places=4)
                    self.assertEqual(node.count_publishers('/orda/vehicle/command'), 1)
                    pump(.4, obstacle=True)
                    self.assertEqual(commands[-1].target_speed_mps, 0.)
                    pump(.5)
                    self.assertAlmostEqual(commands[-1].target_speed_mps, 80 / 3.6, places=4)
                    pump(.4, cap=3.)
                    self.assertAlmostEqual(commands[-1].target_speed_mps, 3., places=4)
                    pump(.4, stop=True)
                    self.assertEqual(commands[-1].target_speed_mps, 0.)
                    pump(.7, send=False)
                    self.assertEqual(statuses[-1]['mode'], 'SAFE_STOP')
                    self.assertEqual(commands[-1].target_speed_mps, 0.)
                finally:
                    if child.poll() is None:
                        os.killpg(child.pid, signal.SIGINT)
                        try:
                            child.wait(timeout=5)
                        except subprocess.TimeoutExpired:
                            os.killpg(child.pid, signal.SIGKILL)
                            child.wait()
                    node.destroy_node()
                    rclpy.shutdown()


if __name__ == '__main__':
    unittest.main()
