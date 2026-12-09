import unittest

from hanyang_autonomy.decision import Decision, Mode
from hanyang_autonomy.fast.shaping import DecisionShaper, FastLimiter, ShapingConfig


class ShapingTest(unittest.TestCase):
    def setUp(self):
        self.shaper = DecisionShaper(ShapingConfig())

    def shape(self, d, t, phase='TRACK', done=False, step=1.0):
        return self.shaper.shape(d, t, phase, done, step)

    def test_lane_glitch_holds_last_command_briefly(self):
        self.shape(Decision(Mode.LANE, 22.2, -10.0, 'lane_selected'), 0.0)
        held = self.shape(Decision(Mode.SAFE_STOP, reason='lane_invalid'), 0.1)
        self.assertEqual(held.mode, Mode.LANE)
        self.assertAlmostEqual(held.target_speed_mps, 22.2)
        late = self.shape(Decision(Mode.SAFE_STOP, reason='lane_invalid'), 0.5)
        self.assertEqual(late.mode, Mode.SAFE_STOP)

    def test_safety_stops_are_never_held(self):
        self.shape(Decision(Mode.LANE, 22.2, 0.0, 'lane_selected'), 0.0)
        for reason in ('perception_stop_required', 'camera_timeout', 'perception_timeout'):
            self.assertEqual(self.shape(Decision(Mode.SAFE_STOP, reason=reason), 0.05).mode, Mode.SAFE_STOP)
        self.assertEqual(self.shape(Decision(Mode.SIGNAL_WAIT, reason='waiting_for_green'), 0.06).mode,
                         Mode.SIGNAL_WAIT)

    def test_cone_exit_and_post_cone_caps(self):
        d = self.shape(Decision(Mode.CONE, 22.2, -50.0, 'cone_selected'), 0.0, phase='MERGE')
        self.assertAlmostEqual(d.target_speed_mps, 12.0)
        d = self.shape(Decision(Mode.LANE, 22.2, -50.0, 'lane_selected'), 0.1, phase='HANDOFF', done=True, step=5)
        self.assertAlmostEqual(d.target_speed_mps, 14.0)
        for i in range(3):
            d = self.shape(Decision(Mode.LANE, 22.2, 0.0, 'lane_selected'), 0.2 + i, phase='HANDOFF', done=True, step=5)
        self.assertAlmostEqual(d.target_speed_mps, 22.2)

    def test_limiter_passes_speed_and_slews_steering(self):
        lim = FastLimiter(ShapingConfig())
        lim.apply(Decision(Mode.LANE, 22.2, 0.0), 0.0)
        speed, steer = lim.apply(Decision(Mode.LANE, 22.2, 100.0), 0.05)
        self.assertAlmostEqual(speed, 22.2)
        self.assertAlmostEqual(steer, 10.0)
        self.assertEqual(lim.apply(Decision(Mode.SAFE_STOP), 0.1), (0.0, 0.0))


if __name__ == '__main__':
    unittest.main()
