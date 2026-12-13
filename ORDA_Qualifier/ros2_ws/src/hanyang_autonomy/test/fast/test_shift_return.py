import unittest

from hanyang_autonomy.judgment import DetectionFrame
from hanyang_autonomy.fast.crossing import CrossingConfig, CrossingPlanner
from hanyang_autonomy.fast.pedestrians import PedestrianConfig, Track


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


class ShiftKeepTest(unittest.TestCase):
    def planner(self, keep):
        p = CrossingPlanner(PedestrianConfig(return_when_clear=True, shift_hold_m=8.0, shift_keep_ahead_m=keep),
                            CrossingConfig(method='hybrid'))
        p.shift_bounds = (0.0, 3.6)
        p.shift_request = 3.6
        p.shift_reason_odo = -20.0                # the return hold is over
        return p

    def track(self, p, x, vx, z=20.0, v=20.0):
        for i in range(6):                        # lane-relative x, at z ahead in the last observation
            t = i * 0.05
            zi, xi = z + v * (0.25 - t), x + vx * (t - 0.25)
            o = (t, v * t, (xi - 2.0) / zi, zi, 2.0, 0.0)
            if i == 0:
                p.tracks = [Track(*o)]
            else:
                p.tracks[0].obs.append(o)
        p.odometer, p.last_t = v * 0.25, 0.25
        p.choose(0.25, v, 2.0, True)
        return p.shift_request

    def test_runner_in_lane1_keeps_the_shift(self):
        self.assertLess(self.track(self.planner(0.0), -1.0, -5.5), 2.0)     # turned back into the runner before
        self.assertEqual(self.track(self.planner(30.0), -1.0, -5.5), 3.6)

    def test_return_once_the_runner_is_past_lane1(self):
        self.assertEqual(self.track(self.planner(30.0), -4.0, -5.5), 0.0)


if __name__ == '__main__':
    unittest.main()
