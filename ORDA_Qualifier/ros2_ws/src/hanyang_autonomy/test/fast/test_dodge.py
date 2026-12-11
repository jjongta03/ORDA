"""crossing.CrossingPlanner method 'dodge' (pure logic, synthetic tracked people)."""
import unittest

from hanyang_autonomy.fast.crossing import CrossingConfig, CrossingPlanner
from hanyang_autonomy.fast.pedestrians import PedestrianConfig


def planner(people, **kw):
    p = CrossingPlanner(PedestrianConfig(ttc_brake_sec=0.4, ttc_front_only=True),
                        CrossingConfig(method='dodge', **kw))
    p.shift_bounds = (-0.4, 3.6)
    p.people_for = lambda t, v, shift, target: [(z, x - shift, vx, n) for z, x, vx, n in people]
    return p


class DodgeTest(unittest.TestCase):
    def test_nobody_full_speed_lane1(self):
        p = planner([])
        p.choose(0.0, 22.2, 0.0, True)
        self.assertIsNone(p.cap)
        self.assertEqual(p.shift_request, 0.0)

    def test_runner_far_right_shift_behind_without_braking(self):
        # runner 40 m ahead, 7 m right, running left at 6 m/s: pass behind (right), full speed
        p = planner([(40.0, 7.0, -6.0, 6)], dodge_lead_m=2.0)
        p.choose(0.0, 22.2, 0.0, True)
        self.assertIsNone(p.cap)
        self.assertTrue(p.reason.startswith('dodge wait'), p.reason)   # latest point not reached yet
        p = planner([(30.0, 5.5, -6.0, 6)], dodge_lead_m=12.0)
        p.choose(0.0, 22.2, 0.0, True)
        self.assertIsNone(p.cap)
        self.assertGreater(p.shift_request, 0.5)

    def test_runner_already_left_stays_in_lane1(self):
        p = planner([(30.0, -4.0, -6.0, 6)])
        p.choose(0.0, 22.2, 0.0, True)
        self.assertIsNone(p.cap)
        self.assertEqual(p.shift_request, 0.0)

    def test_no_shift_allowed_brakes_but_not_to_zero(self):
        # shift not allowed: a runner reaching lane 1 when the car arrives -> speed cut, not a stop
        p = planner([(35.0, 6.0, -6.0, 6)])
        p.choose(0.0, 22.2, 0.0, False)
        self.assertEqual(p.shift_request, 0.0)
        self.assertIsNotNone(p.cap)

    def test_hold_while_person_in_lane1_ahead(self):
        p = planner([(15.0, 0.2, -6.0, 6)])
        p.shift_request = 2.0
        p.choose(0.0, 22.2, 1.5, True)
        self.assertGreater(p.shift_request, 0.0)


if __name__ == '__main__':
    unittest.main()
