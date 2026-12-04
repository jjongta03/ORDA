"""Optional complete recording -> DDS -> installed observer regression."""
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
    from std_msgs.msg import String
except ImportError:
    rclpy=None

from hanyang_autonomy.cone_detection import ConeConfig, OBSERVATION_TOPIC
from hanyang_autonomy.cone_evaluate import read_bag,evaluate


@unittest.skipIf(rclpy is None or not os.environ.get('ORDA_CONE_TEST_BAG'),
                 'Requires sourced ROS and ORDA_CONE_TEST_BAG')
class RecordedRosReplayTests(unittest.TestCase):
    def test_complete_bag_matches_offline_arrival_order_results(self):
        self.assertNotEqual(os.environ.get('ROS_DOMAIN_ID','0'),'42')
        bag=Path(os.environ['ORDA_CONE_TEST_BAG'])
        _,expected=evaluate(read_bag(bag),ConeConfig())
        expected_by_stamp={(r['observation']['stamp']['sec'],r['observation']['stamp']['nanosec']):
                           r['observation'] for r in expected}
        rclpy.init()
        probe=Node('cone_recorded_replay_probe')
        actual=[]
        probe.create_subscription(String,OBSERVATION_TOPIC,
                                  lambda msg:actual.append(json.loads(msg.data)),1000)
        children=[]
        with tempfile.TemporaryDirectory(prefix='orda-cone-replay-') as temp:
            with (Path(temp)/'ros.log').open('w+') as log:
                try:
                    observer=subprocess.Popen(['ros2','run','hanyang_autonomy','cone_observer'],
                                              stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
                    children.append(observer)
                    deadline=time.monotonic()+12
                    while (not probe.count_publishers(OBSERVATION_TOPIC)
                           or not probe.get_subscriptions_info_by_topic('/orda/scan')):
                        self.assertIsNone(observer.poll())
                        self.assertLess(time.monotonic(),deadline,'Observer discovery timeout')
                        rclpy.spin_once(probe,timeout_sec=.05)
                    player=subprocess.Popen(['ros2','bag','play',str(bag),'--topics','/orda/scan',
                                             '--delay','1.0','--disable-keyboard-controls'],
                                            stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
                    children.append(player)
                    deadline=time.monotonic()+85
                    while player.poll() is None:
                        self.assertIsNone(observer.poll())
                        self.assertLess(time.monotonic(),deadline,'Bag replay timeout')
                        rclpy.spin_once(probe,timeout_sec=.02)
                    self.assertEqual(player.returncode,0)
                    drain=time.monotonic()+.5
                    while time.monotonic()<drain:
                        rclpy.spin_once(probe,timeout_sec=.01)
                    self.assertEqual(len(actual),len(expected))
                    for observation in actual:
                        stamp=(observation['stamp']['sec'],observation['stamp']['nanosec'])
                        self.assertIn(stamp,expected_by_stamp)
                        target=expected_by_stamp[stamp]
                        self.assertEqual(observation['corridor_valid'],target['corridor_valid'])
                        self.assertEqual(observation['gates'],list(target['gates']))
                    self.assertEqual(probe.count_publishers('/orda/vehicle/command'),0)
                    report_path=os.environ.get('ORDA_CONE_REPLAY_REPORT')
                    if report_path:
                        Path(report_path).write_text(json.dumps({
                            'bag':str(bag),'expected_outputs':len(expected),'received_outputs':len(actual),
                            'matching_geometry':True,
                            'corridor_frames':sum(r['corridor_valid'] for r in actual),
                            'vehicle_command_publishers':0},indent=2),encoding='utf-8')
                finally:
                    for child in reversed(children):
                        if child.poll() is None:
                            os.killpg(child.pid,signal.SIGINT)
                            try:
                                child.wait(timeout=5)
                            except subprocess.TimeoutExpired:
                                os.killpg(child.pid,signal.SIGKILL)
                                child.wait()
                    probe.destroy_node()
                    rclpy.shutdown()


if __name__=='__main__':
    unittest.main()
