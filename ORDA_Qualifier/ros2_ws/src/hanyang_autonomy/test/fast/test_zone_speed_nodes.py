import json
from pathlib import Path
import unittest
from unittest.mock import Mock

try:
    import rclpy
    from sensor_msgs.msg import Image, LaserScan
    from hanyang_autonomy.fast.fast_lane import FastLaneNode
except ImportError:
    rclpy=None

from hanyang_autonomy.lane.avoidance import AvoidDecision
from hanyang_autonomy.lane.lane_fit import FitResult


@unittest.skipIf(rclpy is None,'Requires sourced ROS build')
class ZoneSpeedNodeTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        p=Path(__file__).resolve().parents[2]/'config/fast.yaml'
        rclpy.init(args=['--ros-args','--params-file',str(p)])
    @classmethod
    def tearDownClass(cls):rclpy.try_shutdown()
    def setUp(self):
        n=self.node=FastLaneNode();self.addCleanup(n.destroy_node)
        n.entry_enabled=False
        n.confirm.zone=True;n.speed_mps=15.
        n.confirm.passed=Mock(return_value=True)
        n.avoid.state='PASSING';n.avoid.offset=n.avoid.target=.7;n.avoid.remaining=100.
        n.pipeline.fit=Mock(return_value=FitResult(True,a=1.3,confidence=1.))
        n.processing.allow=Mock(return_value=True)
        n.result_pub=Mock()
    def frame(self,t):
        n=self.node;stamp=round(t*1e9)
        scan=LaserScan();scan.header.stamp.sec=stamp//10**9;scan.header.stamp.nanosec=stamp%10**9
        scan.angle_min=-1.5707963;scan.angle_increment=.026179939
        scan.range_min=.15;scan.range_max=35.;scan.ranges=[float('inf')]*121
        n.scan=scan
        image=Image();image.header.stamp=scan.header.stamp
        image.width=640;image.height=360;image.step=1920;image.encoding='rgb8';image.data=bytes(640*360*3)
        n.on_image(image)
        return json.loads(n.result_pub.publish.call_args.args[0].data)
    def test_real_published_result_cruises_only_after_confirmation(self):
        self.assertEqual(self.frame(1.)['speed_limit_mps'],15.)
        self.assertEqual(self.frame(1.1)['speed_limit_mps'],15.)
        self.assertEqual(self.frame(1.2)['speed_limit_mps'],18.)
        self.node.avoid.state='RETURN'
        self.assertEqual(self.frame(1.3)['speed_limit_mps'],15.)
    def test_obstacle_stop_is_never_raised_by_cruise(self):
        self.frame(1.);self.frame(1.1);self.frame(1.2)
        self.node.avoid.update=Mock(return_value=AvoidDecision(True,.7,0.))
        self.assertEqual(self.frame(1.3)['speed_limit_mps'],0.)
