import unittest

from hanyang_autonomy.fast.crossing import CrossingConfig, CrossingPlanner
from hanyang_autonomy.fast.pedestrians import PedestrianConfig


def planner(mode, conflicts):
    p = CrossingPlanner(PedestrianConfig(), CrossingConfig(method='hybrid', release_full=mode))
    p.people_for = lambda t, v, shift, target: []
    p.conflicts = lambda people, v: conflicts
    p.cap, p.reason = 13.6, 'crossing z=31.1 x=+2.2 vx=-2.9'
    return p


class ReleaseWindowTest(unittest.TestCase):
    def test_off_keeps_cap(self):
        p = planner('off', [])
        self.assertFalse(p.release_window(0.0, 20.0, 3.6, 0.0))
        self.assertEqual(p.cap, 13.6)

    def test_lane2_releases_when_clear(self):
        p = planner('lane2', [])
        self.assertTrue(p.release_window(0.0, 20.0, 3.6, 0.0))
        self.assertIsNone(p.cap)
        self.assertTrue(p.reason.startswith('window full'))

    def test_lane2_not_in_lane1(self):
        p = planner('lane2', [])
        self.assertFalse(p.release_window(0.0, 20.0, 0.0, 0.0))
        self.assertEqual(p.cap, 13.6)

    def test_conflict_keeps_cap(self):
        p = planner('any', [(20.0, 1.0, 0.9, False)])
        self.assertFalse(p.release_window(0.0, 20.0, 0.0, 0.0))
        self.assertEqual(p.cap, 13.6)

    def test_only_crossing_caps(self):
        p = planner('any', [])
        p.reason = 'ttc z=5'
        self.assertFalse(p.release_window(0.0, 20.0, 0.0, 0.0))


if __name__ == '__main__':
    unittest.main()
