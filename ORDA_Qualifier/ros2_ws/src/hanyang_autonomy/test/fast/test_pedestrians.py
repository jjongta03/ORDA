import unittest

from hanyang_autonomy.judgment import Box, DetectionFrame, CAMERA_F_PX, CAMERA_HEIGHT_M
from hanyang_autonomy.fast.pedestrians import PedestrianPlanner, PedestrianConfig


def person_box(z, x):
    """Box of a 1.7 m person standing at z ahead, x right (camera model of judgment.py)."""
    y2 = 180.0 + CAMERA_F_PX * CAMERA_HEIGHT_M / z
    h = CAMERA_F_PX * 1.7 / z
    cx = 320.0 + x * CAMERA_F_PX / z
    w = h * 0.3
    return Box('person', 0.9, (cx - w / 2, y2 - h, cx + w / 2, y2))


def frame(t, *boxes):
    return DetectionFrame(int(t * 1e9), True, 640, 360, tuple(boxes))


class PedestrianTest(unittest.TestCase):
    def run_scene(self, people, v=22.0, steps=8, dt=0.1, start_z=None):
        """people: list of (z0, x0, vx) at t=0 (z relative to the car's start position)."""
        p = PedestrianPlanner()
        travelled = 0.0
        cap = None
        for i in range(steps):
            t = i * dt
            boxes = [person_box(z0 - travelled, x0 + vx * t) for z0, x0, vx in people]
            cap = p.update(t, frame(t, *boxes), v)
            travelled += v * dt
        return p, cap

    def test_standing_beside_road_is_ignored(self):
        p, cap = self.run_scene([(40.0, 6.0, 0.0)])
        self.assertIsNone(cap)

    def test_standing_in_path_brakes_to_stop_short(self):
        p, cap = self.run_scene([(30.0, 0.3, 0.0)], steps=6)
        self.assertIsNotNone(cap)
        self.assertLess(cap, 22.0)
        z = 30.0 - 22.0 * 0.5
        self.assertAlmostEqual(cap, (2 * 15.0 * (z - 1.0 - 3.0)) ** 0.5, delta=1.5)

    def test_crossing_towards_path_slows_until_clear(self):
        p, cap = self.run_scene([(32.0, 7.0, -6.0)], steps=6)
        self.assertIsNotNone(cap)
        self.assertLess(cap, 20.0)
        self.assertGreater(cap, 4.0)

    def test_accelerating_plan_does_not_arrive_before_clear(self):
        # Following the cap and accelerating at the plan rate, the bumper reaches standoff only after
        # the person has left the corridor.
        from hanyang_autonomy.fast.pedestrians import PedestrianConfig
        c = PedestrianConfig()
        p = PedestrianPlanner(c)
        z0, x0, vx = 32.0, 7.0, -6.0
        t, travelled, v, dt = 0.0, 0.0, 22.0, 0.05
        while t < 3.0:
            x = x0 + vx * t
            box = person_box(z0 - travelled, x)
            cap = p.update(t, frame(t, box), v)
            target = 22.0 if cap is None else min(22.0, cap)
            v = max(target, v - 20.0 * dt) if target < v else min(target, v + 5.0 * dt)
            travelled += v * dt
            t += dt
            if z0 - travelled - c.front_offset_m <= c.crossing_standoff_m - 0.5:
                self.assertLess(x, -c.corridor_half_width_m + 0.3)
                break

    def test_crossing_and_gone_left_is_ignored(self):
        p, cap = self.run_scene([(20.0, -2.5, -6.0)], steps=6)
        self.assertIsNone(cap)


if __name__ == '__main__':
    unittest.main()


class PassBeforeTest(unittest.TestCase):
    def test_late_appearing_person_is_passed_at_speed(self):
        # run 171833: a person appears 13 m ahead, 8 m to the right, running left at 6 m/s.
        p = PedestrianPlanner()
        travelled, cap = 0.0, None
        for i in range(4):
            t = i * 0.05
            box = person_box(14.0 - travelled, 8.4 - 6.0 * t)
            cap = p.update(t, frame(t, box), 22.0)
            travelled += 22.0 * 0.05
        self.assertIsNone(cap)
        self.assertTrue(p.passing)

    def test_slow_car_waits_instead(self):
        p = PedestrianPlanner()
        travelled, cap = 0.0, None
        for i in range(5):
            t = i * 0.05
            box = person_box(14.0 - travelled, 8.4 - 6.0 * t)
            cap = p.update(t, frame(t, box), 6.0)
            travelled += 6.0 * 0.05
        self.assertIsNotNone(cap)


class ShiftTest(unittest.TestCase):
    def run_crossing(self, bounds):
        p = PedestrianPlanner()
        p.shift_bounds = bounds
        travelled, applied, dt = 0.0, 0.0, 0.05
        for i in range(6):
            t = i * dt
            box = person_box(36.0 - travelled, 6.6 - 6.0 * t - applied)
            p.update(t, frame(t, box), 22.0, shift=applied, shift_allowed=True)
            travelled += 22.0 * dt
        return p

    def test_shifts_behind_a_person_crossing_right_to_left(self):
        p = self.run_crossing((-0.4, 3.6))
        self.assertGreater(p.shift_request, 0.0)

    def run_ordered(self, bounds):
        from dataclasses import replace
        from hanyang_autonomy.fast.pedestrians import PedestrianConfig
        p = PedestrianPlanner(replace(PedestrianConfig(), ordered_choice=True, ttc_brake_sec=1.2))
        p.shift_bounds = bounds
        travelled, applied, dt = 0.0, 0.0, 0.05
        for i in range(6):
            t = i * dt
            box = person_box(36.0 - travelled, 6.6 - 6.0 * t - applied)
            p.update(t, frame(t, box), 22.0, shift=applied, shift_allowed=True)
            travelled += 22.0 * dt
        return p

    def test_shift_is_taken_at_full_speed(self):
        p = self.run_ordered((-0.4, 3.6))
        self.assertIsNone(p.cap)               # lane change only, no braking with it

    def test_no_room_to_shift_brakes_in_lane(self):
        p = self.run_ordered((-0.4, 0.0))
        self.assertEqual(p.shift_request, 0.0)
        self.assertIsNotNone(p.cap)
        self.assertLess(p.cap, 21.5)

    def test_no_shift_outside_the_road(self):
        p = self.run_crossing((-0.4, 0.0))
        self.assertEqual(p.shift_request, 0.0)
