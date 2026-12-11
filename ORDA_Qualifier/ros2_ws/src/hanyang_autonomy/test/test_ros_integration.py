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
    from rclpy.parameter import Parameter
    from sensor_msgs.msg import Image, LaserScan
    from std_msgs.msg import Float32, String
    from rcl_interfaces.srv import GetParameters, SetParameters
    from orda_interfaces.msg import OrdaDriveCommand
    from hanyang_autonomy.protocol import (
        CONE_TOPIC, LANE_TOPIC, PERCEPTION_TOPIC, STATUS_TOPIC,
        DrivingResult, PerceptionResult, encode_result,
    )
except ImportError:
    rclpy = None


@unittest.skipIf(rclpy is None, 'Requires a sourced ROS 2 build')
class RosIntegrationTest(unittest.TestCase):
    def test_installed_main_and_team_handoffs(self):
        self.assertNotEqual(os.environ.get('ROS_DOMAIN_ID', '0'), '42',
                            'Use a test domain, never the simulator domain 42')
        rclpy.init()
        node = Node('main_integration_probe')
        statuses, commands, sent_stamps = [], [], set()
        try:
            with tempfile.TemporaryDirectory(prefix='orda-main-test-') as temp:
                params = Path(temp) / 'params.yaml'
                params.write_text('hanyang_autonomy:\n  ros__parameters:\n    lane_speed_mps: 0.7\n')
                with (Path(temp) / 'launch.log').open('w+') as log:
                    process = subprocess.Popen(
                        ['ros2', 'run', 'hanyang_autonomy', 'autonomy',
                         '--ros-args', '--params-file', str(params)], stdout=log, stderr=subprocess.STDOUT,
                        start_new_session=True)
                    try:
                        pubs = {
                            'image': node.create_publisher(Image, '/orda/camera/front/image_raw', 1),
                            'scan': node.create_publisher(LaserScan, '/orda/scan', 1),
                            'speed': node.create_publisher(Float32, '/orda/vehicle/speed', 1),
                            'lane': node.create_publisher(String, LANE_TOPIC, 1),
                            'cone': node.create_publisher(String, CONE_TOPIC, 1),
                            'perception': node.create_publisher(String, PERCEPTION_TOPIC, 1),
                        }
                        node.create_subscription(String, STATUS_TOPIC,
                                                 lambda msg: statuses.append(json.loads(msg.data)), 10)
                        node.create_subscription(OrdaDriveCommand, '/orda/vehicle/command',
                                                 commands.append, 10)
                        perception = PerceptionResult(0, True, False, False, 'none')
                        cone = DrivingResult(0, True, -25, 0.9)
                        origin = time.monotonic()

                        def phase(expected, seconds=0.7, lane=True, malformed=False):
                            before = len(statuses)
                            deadline = time.monotonic() + seconds
                            while time.monotonic() < deadline:
                                self.assertIsNone(process.poll(), 'Main launch exited')
                                stamp_ns = 20_000_000_000 + round((time.monotonic() - origin) * 1e9)
                                image, scan = Image(), LaserScan()
                                for msg in (image, scan):
                                    msg.header.stamp.sec = stamp_ns // 1_000_000_000
                                    msg.header.stamp.nanosec = stamp_ns % 1_000_000_000
                                sent_stamps.add(stamp_ns)
                                pubs['image'].publish(image)
                                pubs['scan'].publish(scan)
                                pubs['speed'].publish(Float32(data=0.2))
                                if lane:
                                    payload = ('{"valid": "broken"}' if malformed else
                                               encode_result(DrivingResult(stamp_ns, True, 25, 0.9)))
                                    pubs['lane'].publish(String(data=payload))
                                pubs['cone'].publish(String(data=encode_result(replace(cone, stamp_ns=stamp_ns))))
                                pubs['perception'].publish(String(data=encode_result(
                                    replace(perception, stamp_ns=stamp_ns))))
                                until = time.monotonic() + 0.05
                                while time.monotonic() < until:
                                    rclpy.spin_once(node, timeout_sec=0.005)
                            self.assertGreater(len(statuses), before)
                            self.assertEqual(statuses[-1]['mode'], expected, statuses[-1])
                            if expected not in ('LANE', 'CONE'):
                                self.assertEqual(commands[-1].target_speed_mps, 0.0)
                                self.assertEqual(commands[-1].steering_command, 0.0)

                        discovery_deadline = time.monotonic() + 10
                        while not statuses or any(pub.get_subscription_count() == 0 for pub in pubs.values()):
                            self.assertIsNone(process.poll(), 'Main launch exited')
                            self.assertLess(time.monotonic(), discovery_deadline, 'ROS discovery timed out')
                            rclpy.spin_once(node, timeout_sec=0.05)
                        phase('WAIT')
                        client = node.create_client(GetParameters, '/hanyang_autonomy/get_parameters')
                        self.assertTrue(client.wait_for_service(timeout_sec=2))
                        future = client.call_async(GetParameters.Request(names=['lane_speed_mps']))
                        rclpy.spin_until_future_complete(node, future, timeout_sec=2)
                        self.assertTrue(future.done())
                        self.assertAlmostEqual(future.result().values[0].double_value, 0.7)
                        self.assertEqual(node.count_publishers('/orda/vehicle/command'), 1)
                        setter = node.create_client(SetParameters, '/hanyang_autonomy/set_parameters')
                        self.assertTrue(setter.wait_for_service(timeout_sec=2))
                        future = setter.call_async(SetParameters.Request(parameters=[
                            Parameter('lane_speed_mps', value=0.9).to_parameter_msg(),
                            Parameter('use_sim_time', value=True).to_parameter_msg(),
                        ]))
                        rclpy.spin_until_future_complete(node, future, timeout_sec=2)
                        self.assertTrue(future.done())
                        self.assertEqual(len(future.result().results), 2)
                        self.assertTrue(all(not result.successful for result in future.result().results))

                        perception = replace(perception, start_allowed=True)
                        phase('LANE')
                        self.assertGreater(commands[-1].target_speed_mps, 0)
                        self.assertGreater(commands[-1].steering_command, 0)
                        phase('SAFE_STOP', malformed=True)
                        phase('LANE')
                        perception = replace(perception, traffic_signal='red')
                        phase('SIGNAL_WAIT')
                        perception = replace(perception, traffic_signal='unknown')
                        phase('SIGNAL_WAIT')
                        perception = replace(perception, traffic_signal='green', stop_required=True)
                        phase('SAFE_STOP')
                        perception = replace(perception, stop_required=False,
                                             barrier_state='closed', barrier_in_path=True)
                        phase('BARRIER_WAIT')
                        perception = replace(perception, barrier_state='open')
                        cone = replace(cone, active=True)
                        phase('CONE')
                        self.assertLess(commands[-1].steering_command, 0)
                        cone = replace(cone, active=False)
                        phase('SAFE_STOP')
                        self.assertEqual(statuses[-1]['reason'], 'cone_inactive')
                        cone = replace(cone, active=True)
                        phase('CONE')
                        cone = replace(cone, valid=False)
                        phase('SAFE_STOP')
                        cone = replace(cone, valid=True, completed=True, active=False)
                        phase('LANE')
                        phase('SAFE_STOP', seconds=0.8, lane=False)
                        self.assertEqual(statuses[-1]['reason'], 'lane_timeout')
                        phase('LANE')
                        perception = replace(perception, finish_confirmed=True)
                        phase('FINISHED')
                        perception = replace(perception, finish_confirmed=False)
                        phase('FINISHED')

                        self.assertGreater(len(commands), 20)
                        self.assertTrue(all(b.sequence > a.sequence for a, b in zip(commands, commands[1:])))
                        for command in commands:
                            stamp_ns = command.header.stamp.sec * 1_000_000_000 + command.header.stamp.nanosec
                            self.assertIn(stamp_ns, sent_stamps)
                            self.assertEqual(command.header.frame_id, 'base_link')
                            self.assertTrue(0 <= command.target_speed_mps <= 0.7)
                            self.assertTrue(-100 <= command.steering_command <= 100)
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
