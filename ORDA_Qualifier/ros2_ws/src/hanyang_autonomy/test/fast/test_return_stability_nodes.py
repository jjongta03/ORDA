"""Validate the real lane/main wiring, not just the pure confirmation predicate."""
import math
import time
import unittest
from pathlib import Path
from unittest.mock import Mock

try:
    import rclpy
    from hanyang_autonomy.fast.fast_lane import FastLaneNode
    from hanyang_autonomy.fast.fast_main import FastAutonomy
except ImportError:
    rclpy = None

from hanyang_autonomy.lane.lane_fit import FitResult
from hanyang_autonomy.protocol import DrivingResult


@unittest.skipIf(rclpy is None, 'Requires sourced ROS build')
class ReturnNodesTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        params=Path(__file__).resolve().parents[2]/'config/fast.yaml'
        rclpy.init(args=['--ros-args','--params-file',str(params)])

    @classmethod
    def tearDownClass(cls): rclpy.try_shutdown()

    def setUp(self):
        self.lane=FastLaneNode()
        self.main=FastAutonomy()
        self.addCleanup(self.lane.destroy_node)
        self.addCleanup(self.main.destroy_node)

    def test_marker_off_does_not_release_existing_zone_cap_before_alignment(self):
        n=self.lane
        n.avoid.state='RETURN'
        n.avoid.offset=0.0
        n.confirm.zone=True
        fit=FitResult(True,a=1.0,confidence=1.0)
        def step():
            return n.avoid.update([float('inf')]*121,-math.pi/2,math.pi/120,fit,15.0,0.1,
                                 vehicle_confirmed=True,passed_confirmed=True)
        self.assertEqual(step().speed_limit_mps,15.0)
        n.confirm.zone=False
        self.assertEqual(step().speed_limit_mps,15.0)
        self.assertEqual(n.avoid.state,'RETURN')
        fit.a=2.0
        # Existing correction is allowed to settle inside the existing bounds.
        for _ in range(10): d=step()
        self.assertEqual(n.avoid.state,'NORMAL')
        self.assertIsNone(d.speed_limit_mps)
        self.assertFalse(n.return_zone)

    def test_published_alignment_must_match_fresh_lane_result(self):
        n,m=self.lane,self.main
        n.last_stamp_ns=10_000_000_000
        n.pipeline.controller.compute(FitResult(True,a=2.0,b=0.02,confidence=1.0),15.0)
        n.shift_pub=Mock()
        n.publish_shift()
        message=n.shift_pub.publish.call_args.args[0]
        now=time.monotonic()
        m.engine.update('lane',DrivingResult(n.last_stamp_ns,True,0.0,1.0),now,n.last_stamp_ns)
        m.on_shift_applied(message)
        self.assertAlmostEqual(m.recovery_alignment(time.monotonic())['lateral_m'],0.0)
        self.assertIsNone(m.recovery_alignment(time.monotonic()+0.21))
        m.engine.update('lane',DrivingResult(n.last_stamp_ns+1,True,0.0,1.0),now,n.last_stamp_ns+1)
        self.assertIsNone(m.recovery_alignment(time.monotonic()))
