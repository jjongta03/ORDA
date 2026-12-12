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

    def test_cone_glitch_holds_last_cone_command_briefly(self):
        self.shape(Decision(Mode.CONE, 22.2, -30.0, 'cone_selected'), 0.0)
        held = self.shape(Decision(Mode.SAFE_STOP, reason='cone_invalid'), 0.1)
        self.assertEqual(held.mode, Mode.CONE)
        self.assertAlmostEqual(held.steering_command, -30.0)
        self.assertAlmostEqual(held.target_speed_mps, 16.0)     # still under the corridor cap
        late = self.shape(Decision(Mode.SAFE_STOP, reason='cone_invalid'), 0.45)
        self.assertEqual(late.mode, Mode.SAFE_STOP)

    def test_cone_glitch_never_replays_lane_or_safety_stops(self):
        self.shape(Decision(Mode.LANE, 22.2, -10.0, 'lane_selected'), 0.0)
        self.assertEqual(self.shape(Decision(Mode.SAFE_STOP, reason='cone_invalid'), 0.05).mode, Mode.SAFE_STOP)
        self.shape(Decision(Mode.CONE, 16.0, 0.0, 'cone_selected'), 1.0)
        for reason in ('perception_stop_required', 'camera_timeout', 'lidar_timeout'):
            self.assertEqual(self.shape(Decision(Mode.SAFE_STOP, reason=reason), 1.05).mode, Mode.SAFE_STOP)

    def test_cone_glitch_hold_can_be_switched_off(self):
        shaper = DecisionShaper(ShapingConfig(cone_glitch_hold_sec=0.0))
        shaper.shape(Decision(Mode.CONE, 16.0, 0.0, 'cone_selected'), 0.0, 'TRACK', False, 1.0)
        d = shaper.shape(Decision(Mode.SAFE_STOP, reason='cone_invalid'), 0.05, 'TRACK', False, 1.0)
        self.assertEqual(d.mode, Mode.SAFE_STOP)

    def test_handoff_hold_replays_cone_command_with_reduced_steering(self):
        sh = DecisionShaper(ShapingConfig(handoff_glitch_scale=0.3, handoff_glitch_sec=0.5))
        sh.shape(Decision(Mode.CONE, 12.0, 100.0, 'cone_selected'), 0.0, 'MERGE', False, 1.0)
        d = sh.shape(Decision(Mode.SAFE_STOP, reason='lane_invalid'), 0.1, 'HANDOFF', False, 1.0)
        self.assertEqual(d.mode, Mode.CONE)
        self.assertAlmostEqual(d.steering_command, 30.0)
        d = sh.shape(Decision(Mode.SAFE_STOP, reason='lane_invalid'), 0.45, 'HANDOFF', False, 1.0)
        self.assertEqual(d.mode, Mode.CONE)                 # past 0.3 s, within 0.5 s
        d = sh.shape(Decision(Mode.SAFE_STOP, reason='lane_invalid'), 0.6, 'HANDOFF', False, 1.0)
        self.assertEqual(d.mode, Mode.SAFE_STOP)
        d = sh.shape(Decision(Mode.SAFE_STOP, reason='perception_stop_required'), 0.05, 'HANDOFF', False, 1.0)
        self.assertEqual(d.mode, Mode.SAFE_STOP)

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


class ResumeLimiterTest(unittest.TestCase):
    def test_resumes_from_measured_speed_after_brief_stop(self):
        from hanyang_autonomy.decision import CommandLimiter, Decision, Mode
        from hanyang_autonomy.fast.shaping import ResumeLimiter, ShapingConfig

        class Cfg:
            max_speed_mps = 22.2
            max_acceleration_mps2 = 5.0
            max_steering_rate_per_sec = 180.0
            cone_use_simulator_dynamics = False
        measured = [15.0]
        lim = ResumeLimiter(CommandLimiter(Cfg()), ShapingConfig(), lambda: measured[0])
        for i in range(12):
            lim.apply(Decision(Mode.LANE, 15.0, -80.0, 'x'), i * 0.05)
        self.assertEqual(lim.apply(Decision(Mode.LANE, 0.0, -80.0, 'x'), 0.60), (0.0, 0.0))
        measured[0] = 13.0
        speed, steering = lim.apply(Decision(Mode.LANE, 15.0, -80.0, 'x'), 0.65)
        self.assertGreaterEqual(speed, 13.0)
        self.assertLessEqual(speed, 13.3)
        self.assertLess(steering, -70.0)


class SteerCapTest(unittest.TestCase):
    def test_one_sided_big_steering_is_not_capped(self):
        from hanyang_autonomy.decision import Decision, Mode
        from hanyang_autonomy.fast.shaping import DecisionShaper, ShapingConfig
        sh = DecisionShaper(ShapingConfig())
        for i, st in enumerate((-30, -67, -64, -20, 10)):
            out = sh.shape(Decision(Mode.LANE, 22.2, st, 'x'), i * 0.2, 'IDLE', False, 0.0)
            self.assertEqual(out.target_speed_mps, 22.2)

    def test_weave_caps_speed_for_a_hold_time(self):
        from hanyang_autonomy.decision import Decision, Mode
        from hanyang_autonomy.fast.shaping import DecisionShaper, ShapingConfig
        sh = DecisionShaper(ShapingConfig())
        sh.shape(Decision(Mode.LANE, 22.2, -80.0, 'x'), 0.0, 'IDLE', False, 0.0)
        self.assertEqual(sh.shape(Decision(Mode.LANE, 22.2, 60.0, 'x'), 0.8, 'IDLE', False, 0.0).target_speed_mps, 16.0)
        self.assertEqual(sh.shape(Decision(Mode.LANE, 22.2, 0.0, 'x'), 1.7, 'IDLE', False, 0.0).target_speed_mps, 16.0)
        self.assertEqual(sh.shape(Decision(Mode.LANE, 22.2, 0.0, 'x'), 2.0, 'IDLE', False, 0.0).target_speed_mps, 22.2)


class StuckGuardTest(unittest.TestCase):
    def test_still_image_at_speed_triggers_stop_then_reverse(self):
        import numpy as np
        from hanyang_autonomy.decision import Decision, Mode
        from hanyang_autonomy.fast.shaping import StuckConfig, StuckGuard

        class Base:
            speed = steering = 0.0

            def apply(self, decision, now):
                return decision.target_speed_mps, decision.steering_command
        g = StuckGuard(Base(), StuckConfig())
        d = Decision(Mode.LANE, 22.0, 0.0, 'x')
        img = np.zeros(100, dtype=np.uint8)
        outs = []
        for i in range(80):
            t = i * 0.05
            if i < 60:
                g.on_image_signature(img, t)
            else:
                g.on_image_signature(np.full(100, i, dtype=np.uint8), t)
            outs.append(g.apply(d, t))
        self.assertEqual(outs[10], (22.0, 0.0))
        self.assertIn((0.0, 0.0), outs[21:30])
        self.assertIn((-4.0, 0.0), outs[30:50])
        self.assertIn((10.0, 20.0), outs[62:75])

    def test_moving_image_never_triggers(self):
        import numpy as np
        from hanyang_autonomy.decision import Decision, Mode
        from hanyang_autonomy.fast.shaping import StuckConfig, StuckGuard

        class Base:
            speed = steering = 0.0

            def apply(self, decision, now):
                return decision.target_speed_mps, decision.steering_command
        g = StuckGuard(Base(), StuckConfig())
        d = Decision(Mode.LANE, 22.0, 0.0, 'x')
        for i in range(80):
            g.on_image_signature(np.full(100, i % 50, dtype=np.uint8), i * 0.05)
            self.assertEqual(g.apply(d, i * 0.05), (22.0, 0.0))


class StuckSlowTest(unittest.TestCase):
    def test_pushing_against_curb_triggers_reverse(self):
        from hanyang_autonomy.fast.shaping import StuckConfig, StuckGuard
        from hanyang_autonomy.decision import Decision, Mode

        class Base:
            steering = 0.0
            speed = 22.0

            def apply(self, decision, now):
                return 22.0, 0.0
        g = StuckGuard(Base(), StuckConfig(), measured_speed=lambda: 1.0)
        d = Decision(Mode.LANE, target_speed_mps=22.0, reason='lane_selected')
        out = [g.apply(d, i * 0.05) for i in range(60)]
        self.assertIn((-4.0, 0.0), out)

    def test_slow_trigger_with_logger_does_not_crash(self):
        # 1213_033108: the slow check fired with still_since None and the log line raised TypeError.
        from hanyang_autonomy.fast.shaping import StuckConfig, StuckGuard
        from hanyang_autonomy.decision import Decision, Mode

        class Base:
            steering = 0.0
            speed = 22.0

            def apply(self, decision, now):
                return 22.0, 0.0
        logs = []
        g = StuckGuard(Base(), StuckConfig(), log=logs.append, measured_speed=lambda: 1.0)
        d = Decision(Mode.LANE, target_speed_mps=22.0, reason='lane_selected')
        out = [g.apply(d, i * 0.05) for i in range(60)]
        self.assertIn((-4.0, 0.0), out)
        self.assertTrue(any('stuck detected' in m for m in logs))

    def test_accelerating_normally_is_not_stuck(self):
        from hanyang_autonomy.fast.shaping import StuckConfig, StuckGuard
        from hanyang_autonomy.decision import Decision, Mode
        v = [0.0]

        class Base:
            steering = 0.0
            speed = 0.0

            def apply(self, decision, now):
                return min(22.0, v[0] + 0.5), 0.0
        g = StuckGuard(Base(), StuckConfig(), measured_speed=lambda: v[0])
        d = Decision(Mode.LANE, target_speed_mps=22.0, reason='lane_selected')
        for i in range(100):
            sp, _ = g.apply(d, i * 0.05)
            self.assertGreaterEqual(sp, 0.0)
            v[0] = min(22.0, v[0] + 0.25)
