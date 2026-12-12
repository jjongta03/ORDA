"""fast_main.cone_stall_lane: leave a cone-route SAFE_STOP deadlock for the lane once the lane is valid."""
import unittest
from types import SimpleNamespace

try:
    from hanyang_autonomy.fast.fast_main import FastAutonomy as Node
    from hanyang_autonomy.decision import Decision, Mode
except Exception:  # rclpy missing outside ROS
    Node = None


def stub(lane_problem='', sec=2.0):
    engine = SimpleNamespace(route_mode=Mode.CONE, cone_completed=False,
                             _problem=lambda source, now, stamp: lane_problem)
    logger = SimpleNamespace(warning=lambda *a, **k: None)
    return SimpleNamespace(engine=engine, cone_stall_lane_sec=sec, cone_stall_since=None,
                           get_logger=lambda: logger)


@unittest.skipIf(Node is None, 'needs rclpy')
class ConeStall(unittest.TestCase):
    def test_switches_after_hold_with_valid_lane(self):
        s = stub()
        d = Decision(Mode.SAFE_STOP, reason='cone_timeout')
        self.assertFalse(Node.cone_stall_lane(s, 10.0, 0, d))
        self.assertFalse(Node.cone_stall_lane(s, 11.9, 0, d))
        self.assertTrue(Node.cone_stall_lane(s, 12.1, 0, d))
        self.assertEqual(s.engine.route_mode, Mode.LANE)
        self.assertTrue(s.engine.cone_completed)

    def test_waits_while_lane_invalid(self):
        s = stub(lane_problem='lane_invalid')
        d = Decision(Mode.SAFE_STOP, reason='cone_invalid')
        Node.cone_stall_lane(s, 10.0, 0, d)
        self.assertFalse(Node.cone_stall_lane(s, 15.0, 0, d))
        self.assertEqual(s.engine.route_mode, Mode.CONE)

    def test_resets_when_cones_drive_again_and_off_by_default(self):
        s = stub()
        Node.cone_stall_lane(s, 10.0, 0, Decision(Mode.SAFE_STOP, reason='cone_timeout'))
        Node.cone_stall_lane(s, 11.0, 0, Decision(Mode.CONE, 15.0, -20.0, 'cone_selected'))
        self.assertIsNone(s.cone_stall_since)
        off = stub(sec=0.0)
        self.assertFalse(Node.cone_stall_lane(off, 99.0, 0, Decision(Mode.SAFE_STOP, reason='cone_timeout')))


if __name__ == '__main__':
    unittest.main()
