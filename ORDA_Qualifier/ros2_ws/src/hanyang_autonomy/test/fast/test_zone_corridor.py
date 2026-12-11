import unittest

from hanyang_autonomy.fast.zone_corridor import CorridorConfig, ZoneCorridor


class StraightFit:
    """Centre line straight ahead at lateral position `line` (car frame, right +)."""
    def __init__(self, line=2.0):
        self.line = line

    def x_at(self, z):
        return self.line


def car(x0, x1, z0, z1):
    return [(x, z) for x in (x0, (x0 + x1) / 2, x1) for z in (z0, z1)]


class ZoneCorridorTest(unittest.TestCase):
    def run_until(self, zc, clusters, fit, n=60):
        for _ in range(n):
            aim, cap = zc.update(clusters, fit, 18.0, 0.1, -2.0)
        return aim, cap

    def test_free_road_keeps_base_lane(self):
        zc = ZoneCorridor()
        aim, cap = self.run_until(zc, [], StraightFit(2.0))
        self.assertAlmostEqual(aim, 0.0, places=2)
        self.assertEqual(cap, zc.cfg.speed_mps)

    def test_car_in_other_lane_no_move(self):
        zc = ZoneCorridor()
        fit = StraightFit(2.0)                     # car at X = -2 (base lane)
        blue = car(2.0 + 1.6, 2.0 + 3.2, 12, 16)   # lane frame +1.6..+3.2
        aim, cap = self.run_until(zc, [blue], fit, 5)
        self.assertAlmostEqual(zc.target, 0.0, places=2)

    def test_gap_between_lane1_and_lane2_cars(self):
        zc = ZoneCorridor()
        fit = StraightFit(2.0)
        yellow = car(2.0 - 3.3, 2.0 - 1.2, 15, 19)
        blue = car(2.0 + 1.6, 2.0 + 3.2, 3, 7)
        zc.update([yellow, blue], fit, 18.0, 0.1, -2.0)
        # corridor -1.2 .. 1.6: base lane closed, target inside the gap (offset ~ +2.2 from -2)
        self.assertGreater(zc.target, 2.0)
        self.assertLess(zc.target, 2.4)

    def test_closed_gap_brakes(self):
        zc = ZoneCorridor()
        fit = StraightFit(2.0)
        left = car(2.0 - 3.3, 2.0 - 0.3, 15, 19)
        right = car(2.0 + 0.5, 2.0 + 3.2, 15, 19)
        _, cap = zc.update([left, right], fit, 18.0, 0.1, -2.0)
        self.assertLess(cap, 15.0)
        self.assertTrue(zc.reason.startswith('closed'))

    def test_obstacle_on_path_brakes(self):
        zc = ZoneCorridor()
        fit = StraightFit(2.0)
        block = car(-0.3, 0.3, 8, 9)                # straight ahead in the base lane, lane X ~ -2
        _, cap = zc.update([block], fit, 18.0, 0.1, -2.0)
        self.assertLess(cap, zc.cfg.speed_mps)


if __name__ == '__main__':
    unittest.main()
