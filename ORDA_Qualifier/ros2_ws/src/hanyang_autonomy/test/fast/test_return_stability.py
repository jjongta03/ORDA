"""Regress measured return and fresh, consecutive recovery confirmation."""
import math
import unittest

from hanyang_autonomy.decision import CommandLimiter, Decision, MainConfig, Mode
from hanyang_autonomy.lane.avoidance import AvoidConfig, AvoidancePlanner
from hanyang_autonomy.lane.lane_fit import FitResult
from hanyang_autonomy.fast.shaping import LaneSearch, SearchConfig


class ReturnTest(unittest.TestCase):
    def setUp(self):
        self.p = AvoidancePlanner(AvoidConfig(return_confirm_sec=0.25,
            correction_rate=0.0, road_min_m=-3.6, road_max_m=3.6), -2.0)
        self.p.state = 'RETURN'
        self.p.offset = 0.0

    def step(self, a=2.0, b=0.0, dt=0.1):
        return self.p.update([float('inf')]*121, -math.pi/2, math.pi/120,
            FitResult(True, a=a, b=b, confidence=1.0), 15.0, dt,
            vehicle_confirmed=True, passed_confirmed=True)

    def test_zero_plan_is_not_physical_return(self):
        for _ in range(10):
            self.assertTrue(self.step(a=1.0).active)
        self.assertEqual(self.p.state, 'RETURN')

    def test_heading_and_lateral_must_both_remain_aligned(self):
        self.step(); self.step()
        self.step(b=0.4)
        self.assertEqual(self.p.return_aligned_sec, 0.0)
        self.step(); self.step()
        self.assertTrue(self.p.state == 'RETURN')
        self.assertFalse(self.step().active)

    def test_large_observation_gap_does_not_confirm(self):
        self.step(); self.step()
        self.step(dt=0.4)
        self.assertEqual(self.p.return_aligned_sec, 0.0)

    def test_correction_must_not_drop_discontinuously(self):
        self.p.correction = 0.7
        for _ in range(4): self.step()
        self.assertEqual(self.p.state, 'RETURN')


class Base:
    steering = 12.0
    speed = 22.2
    def apply(self, d, now): return d.target_speed_mps, d.steering_command


class ReacquireTest(unittest.TestCase):
    def setUp(self):
        self.e = dict(stamp_ns=1, valid=True, confidence=1.0, lateral_m=0.1, heading_rad=0.02)
        self.v = 0.0
        self.s = LaneSearch(Base(), SearchConfig(), lambda: self.v, lambda: -1.0,
                            alignment=lambda now: self.e)
        self.lane = Decision(Mode.LANE, target_speed_mps=22.2, steering_command=12.0,
                             reason='lane_selected')
        self.lost = Decision(Mode.SAFE_STOP, reason='lane_invalid')
        self.s.apply(self.lost, 0.0); self.s.apply(self.lost, 1.1)
        self.v = 3.0

    def test_single_frame_and_repeated_timer_ticks_cannot_resume(self):
        self.assertEqual(self.s.apply(self.lane, 1.2), (3.0, 12.0))
        for t in (1.3, 1.4, 1.6):
            self.assertEqual(self.s.apply(self.lane, t)[0], 3.0)
        self.assertEqual(self.s.phase, 'verify')

    def test_continuous_distinct_aligned_frames_resume(self):
        for i, t in enumerate((1.2, 1.3, 1.4, 1.55)):
            self.e['stamp_ns'] = i+1
            speed, _ = self.s.apply(self.lane, t)
        self.assertEqual(speed, 3.0)  # release uses the original limiter on the next tick
        self.assertIsNone(self.s.phase)
        self.assertEqual(self.s.apply(self.lane, 1.6)[0],22.2)

    def test_misalignment_and_loss_restart_confirmation(self):
        self.s.apply(self.lane, 1.2)
        self.e.update(stamp_ns=2, heading_rad=0.5)
        self.assertEqual(self.s.apply(self.lane, 1.3)[0], 3.0)
        self.assertEqual(self.s.reacquire_count, 0)
        self.s.apply(self.lost, 1.4)
        self.assertEqual(self.s.phase, 'creep')

    def test_missing_or_stale_alignment_does_not_release(self):
        self.e = None
        self.assertEqual(self.s.apply(self.lane, 1.2)[0], 3.0)

    def test_safety_stop_takes_priority_while_verifying(self):
        self.s.apply(self.lane, 1.2)
        for mode, reason in ((Mode.SAFE_STOP, 'perception_timeout'),
                             (Mode.SIGNAL_WAIT, 'waiting_for_green')):
            self.assertEqual(self.s.apply(Decision(mode, reason=reason), 1.3)[0], 0.0)
            self.assertEqual(self.s.phase, 'verify')
        self.assertEqual(self.s.apply(self.lane, 1.4)[0], 3.0)

    def test_inner_recovery_sequence_is_not_overridden(self):
        self.s.base.phase = 'reverse'
        self.s.base.apply = lambda d, now: (-3.0, 0.0)
        self.assertEqual(self.s.apply(self.lane, 1.2), (-3.0, 0.0))
        self.assertEqual(self.s.phase, 'verify')

    def test_no_motion_or_persistent_misalignment_retries_instead_of_releasing(self):
        self.v=0.0
        self.s.apply(self.lane,1.2)
        for i,t in enumerate((1.3,1.4,1.55)):
            self.e['stamp_ns']=i+2
            self.assertEqual(self.s.apply(self.lane,t)[0],3.0)
        self.assertEqual(self.s.phase,'verify')
        self.assertEqual(self.s.apply(self.lane,3.8),(-3.0,0.0))
        self.assertEqual(self.s.phase,'align_back')
        self.assertEqual(self.s.apply(self.lane,4.0),(-3.0,0.0))
        # A sensor stop must interrupt even a timed verification retry.
        self.assertEqual(self.s.apply(Decision(Mode.SAFE_STOP,reason='camera_timeout'),4.1)[0],0.0)

    def test_confirmation_release_keeps_existing_acceleration_ramp(self):
        limiter=CommandLimiter(MainConfig(max_speed_mps=22.2,max_acceleration_mps2=5.0))
        limiter.speed,limiter.last_tick=3.0,1.1
        self.s.base=limiter
        for i,t in enumerate((1.2,1.3,1.4,1.55)):
            self.e['stamp_ns']=i+1
            self.assertEqual(self.s.apply(self.lane,t)[0],3.0)
        self.assertIsNone(self.s.phase)
        self.assertAlmostEqual(self.s.apply(self.lane,1.6)[0],3.25)


if __name__ == '__main__': unittest.main()
