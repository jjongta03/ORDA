import unittest

from hanyang_autonomy.judgment import DetectionFrame
from hanyang_autonomy.fast.crossing import CrossingConfig, CrossingPlanner
from hanyang_autonomy.fast.pedestrians import PedestrianConfig


def empty(t):
    return DetectionFrame(int(t * 1e9), True, 640, 360, ())


class ShiftReturnTest(unittest.TestCase):
    def drive(self, return_when_clear, metres=40.0, v=20.0, dt=0.05):
        p = CrossingPlanner(PedestrianConfig(return_when_clear=return_when_clear, shift_hold_m=8.0),
                            CrossingConfig(method='hybrid'))
        p.shift_bounds = (0.0, 3.6)
        p.shift_request = 3.6                     # shifted to lane 2 for runners that have gone
        p.shift_reason_odo = 0.0
        t, released_at = 0.0, None
        while p.odometer < metres:
            p.update(t, empty(t), v, shift=3.6, shift_allowed=True)
            if p.shift_request == 0.0 and released_at is None:
                released_at = p.odometer
            t += dt
        return p, released_at

    def test_legacy_keeps_shift_by_inertia(self):
        p, released = self.drive(False)
        self.assertEqual(p.shift_request, 3.6)
        self.assertIsNone(released)

    def test_returns_after_hold_when_nobody_needs_it(self):
        p, released = self.drive(True)
        self.assertEqual(p.shift_request, 0.0)
        self.assertGreaterEqual(released, 8.0)
        self.assertLess(released, 10.0)


if __name__ == '__main__':
    unittest.main()
