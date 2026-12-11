"""The entry path shares existing road margins and restores normal lane checks."""
from pathlib import Path
from unittest.mock import patch
import unittest

try:
    import rclpy
    from hanyang_autonomy.fast.fast_lane import FastLaneNode
    from hanyang_autonomy.lane_node import LaneNode
except ImportError:
    rclpy = None

from hanyang_autonomy.fast.entry_path import OutsideEntry


@unittest.skipIf(rclpy is None, 'Requires sourced ROS build')
class EntryPathNodeTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        params = Path(__file__).resolve().parents[2]/'config/fast.yaml'
        rclpy.init(args=['--ros-args','--params-file',str(params)])

    @classmethod
    def tearDownClass(cls):
        rclpy.try_shutdown()

    def setUp(self):
        self.node = FastLaneNode()
        self.addCleanup(self.node.destroy_node)

    def test_only_entry_geometry_is_replaced_and_road_margin_is_preserved(self):
        n = self.node
        self.assertIsInstance(n.entry, OutsideEntry)
        self.assertEqual(n.entry.cfg.speed_mps, n.get_parameter('entry_speed_mps').value)
        self.assertEqual(n.entry.cfg.turn_speed_mps, n.get_parameter('entry_turn_speed_mps').value)
        self.assertEqual(n.entry.cfg.approach_decel_mps2,
                         n.get_parameter('entry_approach_decel_mps2').value)
        c = n.avoid.cfg
        half = c.vehicle_half_width_m+c.margin_m+.2
        self.assertLessEqual(n.base_offset+n.entry.outside_m+half, c.road_max_m)
        self.assertGreaterEqual(n.base_offset+n.entry.outside_m-half, c.road_min_m)

    def test_obstacle_checks_follow_entry_offset_and_restore_after_entry(self):
        n = self.node
        n.entry.phase, n.entry.offset_m = 'APPROACH', 2.
        with patch.object(LaneNode, 'on_image'):
            n.on_image(None)
        self.assertAlmostEqual(n.avoid.base_offset_m, n.base_offset+2.)
        n.entry.route_is_cone()
        with patch.object(LaneNode, 'on_image'):
            n.on_image(None)
        self.assertAlmostEqual(n.avoid.base_offset_m, n.base_offset)
