import unittest

from hanyang_autonomy.fast.crossing import CrossingConfig, CrossingPlanner
from hanyang_autonomy.fast.pedestrians import PedestrianConfig


class GroupGuardTest(unittest.TestCase):
    # Camera tracks from XS47, before the late TTC stop.
    group = [(15.4, 0.9, -5.2, 7), (14.4, -1.2, -4.9, 7),
             (15.6, -3.4, -5.3, 7), (16.3, 3.3, -4.5, 6)]

    def check_cap(self, people, cap=None, margin=0.12):
        planner = CrossingPlanner(PedestrianConfig(corridor_half_width_m=1.4),
                                  CrossingConfig(group_margin_sec=margin))
        planner.people = people
        planner.shift_request = 3.6
        planner.cap = cap
        planner.guard_group(22.2)
        self.assertEqual(planner.shift_request, 3.6)
        return planner.cap

    def test_brake_for_tail_from_either_side(self):
        self.assertLess(self.check_cap(self.group), 13)
        mirror = [(z, -x, -vx, n) for z, x, vx, n in self.group]
        self.assertEqual(self.check_cap(mirror), self.check_cap(self.group))

    def test_missing_leader(self):
        self.assertLess(self.check_cap(self.group[1:]), 13)

    def test_preserve_stop_and_off_setting(self):
        self.assertEqual(self.check_cap(self.group, cap=0.0), 0.0)
        self.assertIsNone(self.check_cap(self.group, margin=0.0))

    def test_no_group_or_clear_path(self):
        self.assertIsNone(self.check_cap(self.group[:2] + [(35, 2.2, -5, 7)]))
        self.assertIsNone(self.check_cap([(z, x-6, vx, n) for z, x, vx, n in self.group]))
        self.assertIsNone(self.check_cap([(z, x, vx, 1) for z, x, vx, n in self.group]))
