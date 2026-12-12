"""Unit tests for fast/zone_line.py (no ROS). Run: PYTHONPATH=. python3 test/fast/test_zone_line.py"""
import unittest

from hanyang_autonomy.fast.zone_line import ZoneLine, ZoneLineConfig


class Fit:
    """Straight centre line, car at lane-frame X = ego (camera frame: line at x = -ego)."""
    def __init__(self, ego):
        self.a = -ego

    def x_at(self, z):
        return self.a


def car_points(rear_s, x0, x1, length=4.5):
    """Outline of a parked car in lane frame (s, X)."""
    pts = []
    for i in range(int((x1 - x0) / 0.2) + 1):
        pts.append((rear_s, x0 + 0.2 * i))
    for j in range(int(length / 0.5) + 1):
        pts.append((rear_s + 0.5 * j, x0))
        pts.append((rear_s + 0.5 * j, x1))
    return pts


def drive(cars, v=22.2, steps=60, dt=0.1, cfg=None, start_X=-2.0, lag_m=0.0, zone_on=False):
    zl = ZoneLine(cfg or ZoneLineConfig())
    odo, ego = 0.0, start_X
    caps, clear = [], 9.0
    look = min(12.0, 4.0 + 0.25 * v)
    for _ in range(steps):
        groups = cars if cars and isinstance(cars[0], list) else [cars]
        clusters = [[(X - ego, s - odo) for s, X in g if -6.0 < s - odo < 35.0] for g in groups]  # camera (x, z)
        aim, cap = zl.update([cl for cl in clusters if cl], Fit(ego), v, dt, -2.0, look, zone_on)
        caps.append(cap)
        odo += v * dt
        # The car follows the plan at its own station (optionally lagging lag_m behind it).
        ego = min(zl.plan, key=lambda p: abs(p[0] - (v * dt - lag_m)))[1]
        for s, X in [p for g in groups for p in g]:
            if -4.0 <= s - odo <= 1.5:
                clear = min(clear, abs(X - ego) - 0.9)
    return zl, caps, clear


class ZoneLineTest(unittest.TestCase):
    def test_free_road_stays_in_lane(self):
        zl, caps, clear = drive([])
        self.assertTrue(all(c is None for c in caps))
        self.assertAlmostEqual(zl.plan[0][1], -2.0, places=2)

    def test_yellow_then_red_threads_the_gap_at_full_speed(self):
        cars = [car_points(40.0, -2.8, -1.0), car_points(70.0, 2.0, 3.5)]
        zl, caps, clear = drive(cars, cfg=ZoneLineConfig(trust_m=40.0))
        self.assertTrue(all(c is None for c in caps), caps)
        self.assertGreater(clear, 0.25)

    def test_home_line_threads_blue_yellow_red_with_short_trust(self):
        # blue (lane 2) 20 m ahead at zone start, yellow (lane 1) at 39 m, red (lane 2) at 69 m
        cars = [car_points(20.0, 1.5, 3.2), car_points(39.0, -2.8, -1.0), car_points(69.0, 1.8, 3.5)]
        cfg = ZoneLineConfig(home_X=0.3)
        zl, caps, clear = drive(cars, cfg=cfg, steps=50, zone_on=True)
        self.assertTrue(all(c is None for c in caps), caps)
        self.assertGreater(clear, 0.25)

    def test_home_moves_after_a_lane1_car(self):
        cars = [car_points(20.0, -2.8, -0.6)]
        cfg = ZoneLineConfig(home_X=1.0, home_after_left_X=0.2)
        zl, caps, clear = drive(cars, cfg=cfg, steps=30, zone_on=True)
        self.assertTrue(zl.passed_left)
        self.assertAlmostEqual(zl.plan[-1][1], 0.2, places=2)

    def test_home_sequence_blue_yellow_red(self):
        cars = [car_points(20.0, 1.5, 3.2), car_points(45.0, -2.8, -0.6), car_points(75.0, 1.8, 3.5)]
        cfg = ZoneLineConfig(home_X=0.8, home_after_left_X=0.2, home_before_right_X=-1.0, home_per_m=0.12)
        zl, caps, clear = drive(cars, cfg=cfg, steps=45, zone_on=True, start_X=0.8)
        self.assertTrue(zl.passed_right and zl.passed_left)
        self.assertGreater(clear, 0.2)

    def test_home_off_when_zone_off(self):
        zl, caps, clear = drive([], cfg=ZoneLineConfig(home_X=0.3), zone_on=False)
        self.assertAlmostEqual(zl.plan[-1][1], -2.0, places=2)

    def test_closed_gap_brakes(self):
        cars = [car_points(30.0, -2.8, -0.2), car_points(30.0, 0.2, 3.5)]
        zl, caps, clear = drive(cars, steps=12)
        self.assertTrue(any(c is not None and c < 22.0 for c in caps))

    def test_parked_car_in_other_lane_is_ignored(self):
        cars = car_points(40.0, 1.5, 3.2)        # blue car in lane 2, car drives lane 1
        zl, caps, clear = drive(cars)
        self.assertTrue(all(c is None for c in caps))
        self.assertLess(max(abs(p[1] + 2.0) for p in zl.plan), 0.05)

    def test_roadside_returns_ignored(self):
        cars = [[(30.0 + i, -4.5) for i in range(20)], [(30.0 + i, 4.3) for i in range(20)]]
        zl, caps, clear = drive(cars)
        self.assertTrue(all(c is None for c in caps))
        self.assertEqual(zl.obstacles(), [])

    def test_car_edge_across_the_line_stays_left(self):
        # lane-1 car whose right side reads +0.2 (fit error): its cluster mean is left, so it bounds from the left only
        cars = [car_points(30.0, -2.6, 0.2)]
        zl, caps, clear = drive(cars, cfg=ZoneLineConfig(trust_m=40.0), steps=8)
        self.assertTrue(all(o[2] < 0 for o in zl.obstacles()))
        self.assertTrue(all(c is None for c in caps), caps)

    def test_slope_limit(self):
        cars = car_points(40.0, -2.8, -1.0)
        cfg = ZoneLineConfig()
        zl = ZoneLine(cfg)
        visible = [(X + 2.0, s) for s, X in cars]
        cfg.trust_m = 45.0
        for _ in range(3):
            zl.update([visible], Fit(-2.0), 0.0, 0.1, -2.0, 8.0)
        xs = [x for _, x in zl.plan]
        steps = [abs(b - a) for a, b in zip(xs, xs[1:])]
        self.assertLessEqual(max(steps), cfg.slope_per_m * cfg.step_m + 1e-6)
        self.assertGreater(max(xs), 0.2)       # moved right of the yellow car


if __name__ == '__main__':
    unittest.main()
