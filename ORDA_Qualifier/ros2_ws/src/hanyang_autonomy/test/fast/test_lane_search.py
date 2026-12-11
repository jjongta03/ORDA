import unittest

from hanyang_autonomy.decision import Decision, Mode
from hanyang_autonomy.fast.shaping import LaneSearch, SearchConfig


class Base:
    steering = 0.0
    speed = 0.0

    def apply(self, decision, now):
        return 0.0, 0.0


class LaneSearchTest(unittest.TestCase):
    def make(self, line_x=-1.5, v=0.0):
        self.v = v
        return LaneSearch(Base(), SearchConfig(), lambda: self.v, lambda: line_x)

    def test_creeps_towards_line_then_backs_up(self):
        s = self.make(line_x=-1.5)
        lost = Decision(Mode.SAFE_STOP, reason='lane_invalid')
        self.assertEqual(s.apply(lost, 0.0), (0.0, 0.0))
        self.assertEqual(s.apply(lost, 0.9), (0.0, 0.0))
        self.assertEqual(s.apply(lost, 1.1), (3.0, -70.0))
        self.assertEqual(s.apply(lost, 3.7), (-3.0, 0.0))
        self.assertEqual(s.apply(lost, 5.3), (3.0, -70.0))

    def test_right_side_line(self):
        s = self.make(line_x=+0.8)
        lost = Decision(Mode.SAFE_STOP, reason='lane_low_confidence')
        s.apply(lost, 0.0)
        self.assertEqual(s.apply(lost, 1.2), (3.0, 70.0))

    def test_other_reasons_and_recovery_win(self):
        s = self.make()
        for reason in ('perception_timeout', 'lane_timeout', 'lane_missing'):
            d = Decision(Mode.SAFE_STOP, reason=reason)
            s.apply(d, 0.0)
            self.assertEqual(s.apply(d, 5.0), (0.0, 0.0))
        lost = Decision(Mode.SAFE_STOP, reason='lane_invalid')
        s.apply(lost, 10.0)
        self.assertEqual(s.apply(lost, 11.5)[0], 3.0)
        self.assertEqual(s.apply(Decision(Mode.SAFE_STOP, reason='perception_timeout'), 11.6), (0.0, 0.0))

    def test_not_while_moving(self):
        s = self.make(v=4.0)
        lost = Decision(Mode.SAFE_STOP, reason='lane_invalid')
        s.apply(lost, 0.0)
        self.assertEqual(s.apply(lost, 2.0), (0.0, 0.0))

    def test_blocked_backs_up_once_then_resumes(self):
        s = self.make()
        blocked = Decision(Mode.LANE, target_speed_mps=0.0, reason='lane_selected')
        self.assertEqual(s.apply(blocked, 0.0), (0.0, 0.0))
        self.assertEqual(s.apply(blocked, 1.9), (0.0, 0.0))
        self.assertEqual(s.apply(blocked, 2.0), (-3.0, 0.0))
        self.assertEqual(s.apply(blocked, 3.0), (-3.0, 0.0))
        self.assertEqual(s.apply(blocked, 3.6), (0.0, 0.0))

    def test_unblock_only_when_pinned(self):
        s = LaneSearch(Base(), SearchConfig(), lambda: 0.0, lambda: -1.0, pinned=lambda: False)
        blocked = Decision(Mode.LANE, target_speed_mps=0.0, reason='lane_selected')
        s.apply(blocked, 0.0)
        self.assertEqual(s.apply(blocked, 3.0), (0.0, 0.0))

    def test_pedestrian_and_signal_waits_untouched(self):
        s = self.make()
        for d in (Decision(Mode.LANE, target_speed_mps=0.0, reason='ped:in_path z=2 x=0'),
                  Decision(Mode.SIGNAL_WAIT, reason='waiting_for_green')):
            s.apply(d, 0.0)
            self.assertEqual(s.apply(d, 5.0), (0.0, 0.0))


if __name__ == '__main__':
    unittest.main()
