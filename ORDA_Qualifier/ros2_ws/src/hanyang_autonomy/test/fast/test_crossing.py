import unittest
from dataclasses import replace

from hanyang_autonomy.fast.crossing import CrossingConfig, CrossingPlanner
from hanyang_autonomy.fast.pedestrians import PedestrianConfig
from test_pedestrians import frame, person_box


def run(method, start_z=36.0, start_x=6.6, vx=-6.0, bounds=(-0.4, 3.6), steps=6, v=22.0):
    p = CrossingPlanner(PedestrianConfig(), replace(CrossingConfig(), method=method))
    p.shift_bounds = bounds
    travelled, dt = 0.0, 0.05
    for i in range(steps):
        t = i * dt
        p.update(t, frame(t, person_box(start_z - travelled, start_x + vx * t)), v, shift=0.0, shift_allowed=True)
        travelled += v * dt
    return p


class CrossingTest(unittest.TestCase):
    def test_win_takes_lane2_at_full_speed_for_cw1_runner(self):
        p = run('win')
        self.assertIsNone(p.cap)
        self.assertGreater(p.shift_request, 2.0)

    def test_win_brakes_in_lane1_without_room(self):
        p = run('win', bounds=(-0.4, 0.0))
        self.assertEqual(p.shift_request, 0.0)
        self.assertIsNotNone(p.cap)
        self.assertLess(p.cap, 22.0)

    def test_late_runner_far_right_passes_in_lane1(self):
        # CW2: runner appears 12 m ahead at x=+8.4: lane 1 at full speed passes before them
        p = run('win', start_z=13.0, start_x=8.4, vx=-5.5, steps=5)
        self.assertIsNone(p.cap)
        self.assertEqual(p.shift_request, 0.0)

    def test_m2_goes_to_lane2(self):
        p = run('m2')
        self.assertGreater(p.shift_request, 2.0)

    def test_m1_approach_cap(self):
        p = run('m1', start_z=44.0, start_x=7.0, vx=0.0, steps=3)
        self.assertEqual(p.cap, CrossingConfig().m1_approach_mps)

    def test_hybrid_no_cap_while_shifting_to_safe_lane2(self):
        p = run('hybrid')
        self.assertGreater(p.shift_request, 2.0)
        self.assertIsNone(p.cap)

    def test_hybrid_keeps_legacy_cap_without_room(self):
        legacy, hybrid = run('legacy', bounds=(-0.4, 0.0)), run('hybrid', bounds=(-0.4, 0.0))
        self.assertEqual(legacy.cap, hybrid.cap)

    def test_legacy_unchanged(self):
        p = run('legacy')
        self.assertIsNotNone(p.reason)


if __name__ == '__main__':
    unittest.main()
