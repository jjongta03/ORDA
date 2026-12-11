"""Exercise the real fast-main handoff with independent camera/scan clocks."""
import time
import unittest
from dataclasses import replace
from pathlib import Path
from unittest.mock import Mock

try:
    import rclpy
    from hanyang_autonomy.fast.fast_main import FastAutonomy
except ImportError:
    rclpy = None

from hanyang_autonomy.decision import Mode
from hanyang_autonomy.protocol import DrivingResult, PerceptionResult
from test_cone_exit import clear_scan, exit_route


@unittest.skipIf(rclpy is None, 'Requires sourced ROS build')
class FastExitMainTest(unittest.TestCase):
    node_class = FastAutonomy if rclpy is not None else None
    @classmethod
    def setUpClass(cls):
        params = Path(__file__).resolve().parents[2] / 'config' / 'fast.yaml'
        rclpy.init(args=['--ros-args', '--params-file', str(params)])

    @classmethod
    def tearDownClass(cls):
        rclpy.try_shutdown()

    def setUp(self):
        self.node = self.node_class()
        self.addCleanup(self.node.destroy_node)
        self.now = time.monotonic()
        node, now = self.node, self.now
        node.engine.route_mode, node.engine.started = Mode.CONE, True
        node.sensor_stamp_ns, node.speed_mps, node.scan = 20_000_000_000, 16., clear_scan()
        for source in node.sensor_received:
            node.sensor_received[source] = now
        route = node.cone_transition
        route.__dict__.update(exit_route().__dict__)
        route.config = node.config
        route.last_tick, route.pair_seen_at, route.road_at = now, now, now - .05
        node.cone_controller.driving_result = Mock(return_value=DrivingResult(20_000_000_000, False, 0., 0.))
        node.engine.update('cone', DrivingResult(20_000_000_000, False, 0., 0.), now, node.sensor_stamp_ns)
        node.engine.update('perception', PerceptionResult(20_000_000_000, True, True, False, 'none'), now, node.sensor_stamp_ns)

    def test_observed_exit_has_no_zero_decision_on_scan_to_road_handoff(self):
        node, now = self.node, self.now
        node.update_cone_control(now)
        self.assertEqual(node.cone_transition.phase, 'MERGE')
        decision = node.engine.decide(now, node.sensor_stamp_ns)
        self.assertEqual(decision.mode, Mode.CONE)
        self.assertEqual(decision.target_speed_mps, 12.)  # existing exit cap
        self.assertEqual(node.engine.samples['cone'].value.stamp_ns, 19_950_000_000)
        self.assertEqual(node.engine.samples['cone'].received_at, now - .05)
        self.assertEqual(node.limiter.apply(decision, now)[0], 12.)
        for reason in ('camera_timeout', 'scan_timeout', 'speed_timeout'):
            self.assertEqual(node.engine.decide(now, node.sensor_stamp_ns, reason).mode, Mode.SAFE_STOP)

    def test_lost_corridor_fallback_applies_road_result_in_the_same_tick(self):
        node, now = self.node, self.now
        route = node.cone_transition
        route.current_pair, route.pair, route.road_streak = False, None, 3
        route.last_tick = now - .05
        node.cone_missing_since = now - .2
        node.update_cone_control(now)
        self.assertEqual(route.phase, 'MERGE')
        self.assertAlmostEqual(route.distance, 30.8, places=5)
        self.assertEqual(route.merge_distance, 0.)
        decision = node.engine.decide(now, node.sensor_stamp_ns)
        self.assertEqual(decision.mode, Mode.CONE)
        self.assertEqual(decision.target_speed_mps, 12.)

    def test_lane_handoff_accepts_older_fresh_lane_and_keeps_post_cone_cap(self):
        node, now = self.node, self.now
        node.update_cone_control(now)
        node.engine.update('cone', DrivingResult(20_000_000_000, True, -60., .9, active=True), now, node.sensor_stamp_ns)
        lane = DrivingResult(19_970_000_000, True, -5., .9)
        node.engine.update('lane', lane, now - .03, node.sensor_stamp_ns)
        node.lane_handoff_streak = node.config.cone_lane_handoff_frames - 1
        self.assertTrue(node.lane_handoff(now, node.cone_transition))
        self.assertEqual(node.engine.samples['cone'].value.stamp_ns, lane.stamp_ns)
        self.assertEqual(node.engine.samples['cone'].received_at, now - .03)
        decision = node.engine.decide(now, node.sensor_stamp_ns)
        self.assertEqual(decision.mode, Mode.LANE)
        self.assertEqual(decision.target_speed_mps, 14.)  # existing post-cone cap

    def test_handoff_still_requires_distinct_fresh_lane_frames(self):
        node, now = self.node, self.now
        node.update_cone_control(now)
        node.engine.update('lane', DrivingResult(19_970_000_000, True, -5., .9), now, node.sensor_stamp_ns)
        for _ in range(5):
            self.assertFalse(node.lane_handoff(now, node.cone_transition))
        self.assertEqual(node.lane_handoff_streak, 1)
        self.assertFalse(node.lane_handoff(now + .6, node.cone_transition))
        self.assertFalse(node.cone_transition.completed)

    def test_obstacle_stop_survives_road_source_switch(self):
        node, now = self.node, self.now
        node.scan.ranges[60] = .7
        node.update_cone_control(now)
        decision = node.engine.decide(now, node.sensor_stamp_ns)
        self.assertEqual(decision.target_speed_mps, 0.)
        self.assertEqual(node.limiter.apply(decision, now)[0], 0.)

    def test_unconfirmed_exit_still_stops_instead_of_holding_old_steering(self):
        node, now = self.node, self.now
        node.cone_transition.current_pair = False
        node.cone_transition.road_streak = 2
        node.update_cone_control(now)
        self.assertEqual(node.cone_transition.phase, 'TRACK')
        self.assertEqual(node.engine.decide(now, node.sensor_stamp_ns).mode, Mode.SAFE_STOP)

    def test_perception_stop_and_signal_wait_still_win_over_exit(self):
        node, now = self.node, self.now
        node.update_cone_control(now)
        perception = node.engine.samples['perception'].value
        for result, expected in ((replace(perception, stop_required=True), Mode.SAFE_STOP),
                                 (replace(perception, traffic_signal='red'), Mode.SIGNAL_WAIT)):
            node.engine.update('perception', result, now, node.sensor_stamp_ns)
            decision = node.engine.decide(now, node.sensor_stamp_ns)
            self.assertEqual(decision.mode, expected)
            self.assertEqual(decision.target_speed_mps, 0.)
