import unittest

from hanyang_autonomy.decision import Mode  # noqa: F401  (package import check)
from hanyang_autonomy.fast.entry_tune import ReturnSmoother, entry_speed_ceiling, scaled_pursuit, sight_speed_cap, curve_overshoot_correction, merge_lead_scale, preview_offset, mask_boxes, lost_merge_direction, zone_exit_after_emergency, BarrierFilter, people_leaving_path, release_stays, base_passes, leaving_left
from hanyang_autonomy.fast.pedestrians import PedestrianConfig, PedestrianPlanner
from hanyang_autonomy.lane.cone_entry import ConeEntry


class PursuitTest(unittest.TestCase):
    def test_gain_one_matches_the_original_entry_pursuit(self):
        e = ConeEntry()
        for x, y in ((10.0, 3.0), (6.0, 5.0), (4.0, -1.0)):
            self.assertAlmostEqual(scaled_pursuit(x, y, 1.0, e.cfg.wheelbase_m, e.cfg.max_wheel_angle_rad),
                                   e.pursuit(x, y), places=6)

    def test_gain_two_turns_harder_towards_the_same_side(self):
        weak = scaled_pursuit(12.0, 3.0, 1.0, 2.5, 0.55)
        strong = scaled_pursuit(12.0, 3.0, 2.0, 2.5, 0.55)
        self.assertLess(strong, weak)          # left = negative
        self.assertLess(weak, 0.0)
        self.assertGreaterEqual(scaled_pursuit(2.0, 5.0, 2.0, 2.5, 0.55), -100.0)


class PeopleLeavingTest(unittest.TestCase):
    def check(self, people, age=0.05, speed=19.4, z=5.5):
        return people_leaving_path(people, age, speed, z, 4.0, 1.6)

    def test_runner_past_the_middle_and_moving_out_releases(self):
        self.assertTrue(self.check([(7.0, -0.3, -5.5, 8)]))

    def test_others_keep_the_hold(self):
        self.assertFalse(self.check([]))
        self.assertFalse(self.check([(7.0, 1.0, -5.5, 8)]))                          # still coming
        self.assertFalse(self.check([(7.0, -0.3, -2.5, 8)]))                         # too slow to clear
        self.assertFalse(self.check([(7.0, -0.6, 0.0, 8)]))                          # standing
        self.assertFalse(self.check([(7.0, -0.3, -5.5, 2)]))                         # hardly tracked
        self.assertFalse(self.check([(7.0, -0.3, -5.5, 8), (7.5, 1.5, -5.5, 8)]))    # a second runner
        self.assertFalse(self.check([(20.0, -0.3, -5.5, 8)]))                        # not this obstacle

    def test_release_is_kept_only_when_the_car_cannot_stop(self):
        self.assertTrue(release_stays(2.7, 13.1))
        self.assertTrue(release_stays(5.5, 19.0))
        self.assertFalse(release_stays(5.5, 8.0))
        self.assertFalse(release_stays(2.7, 0.0))


class BasePassesTest(unittest.TestCase):
    def test_third_car_right_of_the_centre_line(self):
        self.assertTrue(base_passes((1.33, 3.36), -1, 0.78, -2.0, 1.55))
        self.assertTrue(base_passes((1.47, 1.53), -1, 1.4, -2.0, 1.55))

    def test_cars_in_or_near_the_base_lane_keep_the_bypass(self):
        self.assertFalse(base_passes((-3.3, -1.2), 1, 2.8, -2.0, 1.55))     # yellow car, passed on the right
        self.assertFalse(base_passes((-0.4, 1.6), -1, 0.1, -2.0, 1.55))     # too close to the base lane
        self.assertFalse(base_passes((1.33, 3.36), -1, 0.0, -2.0, 1.55))    # already going back


class ReturnSmootherTest(unittest.TestCase):
    def test_outward_moves_pass_and_returns_are_rate_limited(self):
        s = ReturnSmoother(per_m=0.12, min_rate_mps=0.5)
        self.assertAlmostEqual(s.apply(1.5, 15.0, 0.1), 1.5)          # bypass swing: unchanged
        self.assertAlmostEqual(s.apply(0.0, 15.0, 0.1), 1.5 - 0.18)    # 0.12 m/m x 1.5 m
        for _ in range(20):
            s.apply(0.0, 15.0, 0.1)
        self.assertAlmostEqual(s.offset, 0.0)

    def test_inside_the_zone_nothing_is_smoothed(self):
        s = ReturnSmoother()
        s.apply(3.2, 15.0, 0.1, episode_over=False)
        self.assertAlmostEqual(s.apply(2.0, 15.0, 0.1, episode_over=False), 2.0)   # next car: straight through
        self.assertAlmostEqual(s.apply(0.77, 15.0, 0.1, episode_over=False), 0.77)
        self.assertLess(s.apply(0.0, 15.0, 0.1, episode_over=True), 0.77)           # zone over: gentle
        self.assertGreater(s.offset, 0.5)

    def test_swing_to_the_other_side_is_not_delayed(self):
        s = ReturnSmoother()
        s.apply(-0.9, 15.0, 0.1)
        self.assertAlmostEqual(s.apply(1.9, 15.0, 0.1), 1.9)

    def test_off(self):
        s = ReturnSmoother(per_m=0.0)
        s.apply(1.0, 15.0, 0.1)
        self.assertAlmostEqual(s.apply(0.0, 15.0, 0.1), 0.0)


class EntryCeilingTest(unittest.TestCase):
    def test_profile(self):
        self.assertIsNone(entry_speed_ceiling(None, 10.0))
        self.assertIsNone(entry_speed_ceiling({'phase': 'IDLE'}, 10.0))
        self.assertAlmostEqual(entry_speed_ceiling({'phase': 'PASS', 'v': 10.0}, 30.0), 10.0)
        e = {'phase': 'APPROACH', 'pole_m': 40.0, 'v': 10.0, 'a': 15.0, 'pass': 7.0}
        self.assertAlmostEqual(entry_speed_ceiling(e, 33.0), 10.0)
        self.assertGreater(entry_speed_ceiling(e, 0.0), 22.2)
        self.assertAlmostEqual(entry_speed_ceiling({'phase': 'APPROACH', 'pole_m': None, 'v': 10.0}, 5.0), 10.0)


class CurveMatchTest(unittest.TestCase):
    def test_removes_only_the_excess_at_speed(self):
        need = 100 * 2.5 / (0.5 * 0.55)
        fast = curve_overshoot_correction(-0.0625, 9.55, 20.0, 30.0, need)
        self.assertGreater(fast, 0.0)          # left bend: less left steering
        self.assertLessEqual(fast, 25.0)
        self.assertEqual(curve_overshoot_correction(-0.0625, 6.5, 20.0, 30.0, need), 0.0)   # slow: no change
        self.assertEqual(curve_overshoot_correction(-0.0625, 9.55, 20.0, 30.0, need, gain=0.0), 0.0)


class MergeLeadTest(unittest.TestCase):
    def test_full_lock_unwinds_before_alignment(self):
        import math
        self.assertEqual(merge_lead_scale(math.radians(80), 12.0, 100.0), 1.0)     # far from aligned
        mid = merge_lead_scale(math.radians(40), 12.0, 100.0)
        self.assertLess(mid, 1.0)
        self.assertGreaterEqual(mid, 0.2)
        self.assertEqual(merge_lead_scale(math.radians(40), 12.0, 10.0), 1.0)      # little lock: no lead
        self.assertEqual(merge_lead_scale(math.radians(40), 0.0, 100.0), 1.0)      # standing
        self.assertEqual(merge_lead_scale(math.radians(20), 12.0, 100.0), 1.0)     # pursuit branch untouched


class StopCurveTest(unittest.TestCase):
    def test_crossing_cap_keeps_the_stop_envelope(self):
        t = PedestrianCeilingTest()
        base = t.runner(PedestrianPlanner(PedestrianConfig()), 22.2, z0=30.0, x0=4.0, vx=-5.0)
        curve = t.runner(PedestrianPlanner(PedestrianConfig(crossing_stop_curve=True)), 22.2, z0=30.0, x0=4.0, vx=-5.0)
        self.assertIsNotNone(curve.cap)
        self.assertGreaterEqual(curve.cap, base.cap if base.cap is not None else 0.0)
        z = curve.people[0][0] - 1.0 - 3.0      # reach - stop gap
        self.assertLessEqual(curve.cap * 0.2 + curve.cap ** 2 / 30.0, z + 0.05)   # can still stop


class PreviewTest(unittest.TestCase):
    def test_preview_runs_ahead_of_the_plan_but_never_past_the_target(self):
        self.assertAlmostEqual(preview_offset(0.0, 3.4, 0.5, 8.0), 3.4)       # 4 m of plan ahead > 3.4 left
        self.assertAlmostEqual(preview_offset(0.0, 3.4, 0.1, 8.0), 0.8)
        self.assertAlmostEqual(preview_offset(2.0, 0.0, 0.1, 8.0), 1.2)       # return
        self.assertAlmostEqual(preview_offset(1.0, 3.0, 0.5, 8.0, gain=0.0), 1.0)


class MaskBoxesTest(unittest.TestCase):
    def test_vehicle_box_is_removed_from_the_yellow_mask_line_kept(self):
        import numpy as np
        from hanyang_autonomy.lane.lane_mask import yellow_lane_mask
        img = np.zeros((360, 640, 3), np.uint8)
        yellow = (0, 180, 230)                     # BGR -> HSV H 23, inside the line range 15-24
        img[250:340, 300:306] = yellow             # centre-line dash
        img[216:224, 420:430] = yellow             # small piece of the far yellow car (passes the size filter)
        before = yellow_lane_mask(img)
        self.assertGreater(before[216:224, 420:430].sum(), 0)
        masked = mask_boxes(img, [(400 * 2, 200 * 2, 460 * 2, 226 * 2, 0.9)], (1280, 720))
        after = yellow_lane_mask(masked)
        self.assertEqual(after[216:224, 420:430].sum(), 0)
        self.assertGreater(after[250:340, 300:306].sum(), 0)
        self.assertIs(mask_boxes(img, [(1, 1, 5, 5, 0.1)], (640, 360)), img)   # low confidence: untouched


class MergeOffsetTest(unittest.TestCase):
    def test_offset_1_2_matches_the_original_and_2_0_aims_further_right(self):
        import math, types
        from hanyang_autonomy import cone_transition as ct
        from hanyang_autonomy.road_detection import road_target as rt
        from hanyang_autonomy.fast.entry_tune import make_merge_steering
        cfg = types.SimpleNamespace(cone_merge_steering_gain=2.0, cone_wheelbase_m=2.5, cone_max_wheel_angle_rad=0.55)
        _, same = make_merge_steering(ct, rt, 1.2)
        rt2, _ = make_merge_steering(ct, rt, 2.0)
        for c, tg in (((6.0, -3.0), (0.3, -0.95)), ((8.0, 1.0), (0.95, -0.3)), ((5.0, -1.0), (0.9, 0.44)),
                      ((10.0, 0.5), (1.0, 0.05))):
            road = types.SimpleNamespace(center=c, tangent=tg)
            self.assertEqual(same(road, (1., 0.), cfg), ct.merge_steering(road, (1., 0.), cfg))
            (x1, y1), _ = rt(road, (1., 0.))
            (x2, y2), _ = rt2(road, (1., 0.))
            self.assertAlmostEqual(math.hypot(x2 - x1, y2 - y1), 0.8, delta=0.01)   # tangents ~unit


class SightCapTest(unittest.TestCase):
    def test_far_view_fast_near_end_slow_none_fallback(self):
        far = ((3.0, 0.0), (10.0, 0.5), (25.0, 1.0))
        near = ((2.0, 0.0), (5.0, 0.3))
        self.assertAlmostEqual(sight_speed_cap(far, 12.0, 8.0, 4.0, 19.0, 16.0), 19.0)
        self.assertAlmostEqual(sight_speed_cap(near, 12.0, 8.0, 4.0, 19.0, 16.0), (144 + 16) ** 0.5)
        self.assertAlmostEqual(sight_speed_cap(((3.0, 0.0),), 12.0, 8.0, 4.0, 19.0, 16.0), 12.0)
        self.assertAlmostEqual(sight_speed_cap((), 12.0, 8.0, 4.0, 19.0, 16.0), 16.0)


class PedestrianCeilingTest(unittest.TestCase):
    def runner(self, planner, speed, z0=20.0, x0=8.0, vx=-5.0):
        # A runner coming from the right, crossing line z0 ahead, x0 to the right.
        from types import SimpleNamespace
        c = planner.config
        f = 300.0
        t = 0.0
        for i in range(8):
            t = i * 0.05
            z = z0 - speed * t
            x = x0 + vx * t
            y2 = 180.0 + f * 1.4 / z
            h = f * c.person_height_m / z
            xc = 320.0 + x / z * f
            box = SimpleNamespace(label='person', confidence=0.9, xyxy=(xc - 5, y2 - h, xc + 5, y2))
            frame = SimpleNamespace(valid=True, objects=[box], image_width=640, image_height=360)
            planner.update(t, frame, speed)
        return planner

    def test_slower_car_ahead_cancels_pass_before(self):
        free = self.runner(PedestrianPlanner(PedestrianConfig()), 22.2)
        held = PedestrianPlanner(PedestrianConfig())
        held.speed_ceiling = lambda d: 10.0
        held = self.runner(held, 22.2)
        self.assertIsNone(free.cap)            # at 22.2 m/s it passes before the runner
        self.assertTrue(free.passing)
        self.assertIsNotNone(held.cap)         # held to 10 m/s ahead: no pass-before, brake for the runner
        self.assertFalse(held.passing)


class BarrierFilterTest(unittest.TestCase):
    def test_short_sighting_is_ignored_and_a_lasting_one_counts(self):
        f = BarrierFilter(0.5, 1.0)
        self.assertEqual(f.update(True, False, 20.0, 1.0), (True, False))
        self.assertEqual(f.update(True, False, 20.0, 1.4), (True, False))
        self.assertEqual(f.update(True, False, 20.0, 1.6), (False, False))

    def test_wait_ends_after_standing_and_stays_ended(self):
        f = BarrierFilter(0.5, 1.0)
        f.update(True, True, 0.0, 5.0)
        self.assertEqual(f.update(True, True, 0.0, 5.9), (False, False))
        self.assertEqual(f.update(True, True, 0.0, 6.0), (True, True))
        self.assertEqual(f.update(True, False, 8.0, 7.0), (True, False))


class ZoneExitEmergencyTest(unittest.TestCase):
    def test_only_a_recent_emergency_counts(self):
        self.assertFalse(zone_exit_after_emergency(None, 10.0))
        self.assertTrue(zone_exit_after_emergency(9.5, 10.0))
        self.assertFalse(zone_exit_after_emergency(8.5, 10.0))


class LostMergeDirectionTest(unittest.TestCase):
    def test_road_just_past_perpendicular_keeps_the_left_turn(self):
        self.assertEqual(lost_merge_direction((0.05, -1.0), -50.0), (-0.05, 1.0))

    def test_right_turn_is_symmetric(self):
        self.assertEqual(lost_merge_direction((0.05, 1.0), 50.0), (-0.05, -1.0))

    def test_unchanged_when_side_matches_or_unclear(self):
        self.assertEqual(lost_merge_direction((0.1, 0.99), -50.0), (0.1, 0.99))
        self.assertEqual(lost_merge_direction((0.1, -0.99), -5.0), (0.1, -0.99))     # no clear corridor turn
        self.assertEqual(lost_merge_direction((0.8, -0.6), -50.0), (0.8, -0.6))      # road clearly to the right


class LastRunnerTest(unittest.TestCase):
    def leaves(self, x, vx, before, speed=11.9, n=12):
        return people_leaving_path([(6.3, -1.8, -5.7, 13), (6.4, x, vx, n)], 0.02, speed, 5.5, 4.0, 1.6, before_m=before)

    def test_last_runner_just_before_the_middle(self):
        self.assertFalse(self.leaves(0.2, -5.5, 0.0))
        self.assertTrue(self.leaves(0.2, -5.5, 0.6))

    def test_not_when_too_far_slow_new_or_fast_car(self):
        self.assertFalse(self.leaves(0.9, -5.5, 0.6))
        self.assertFalse(self.leaves(0.2, -3.0, 0.6))
        self.assertFalse(self.leaves(0.2, -5.5, 0.6, n=4))
        self.assertFalse(self.leaves(0.2, -5.5, 0.6, speed=20.0))


class LeavingLeftTest(unittest.TestCase):
    def test_crossing_the_lane_at_an_angle(self):
        self.assertTrue(leaving_left(0.43, 0.46, 8.0, -3.2))      # tt13-9, 0.7 s before it left the road
        self.assertFalse(leaving_left(1.42, 0.30, 8.0, -3.2))     # normal return to lane 1
        self.assertFalse(leaving_left(-2.0, 0.0, 8.0, -3.2))      # driving in lane 1

    def test_hysteresis(self):
        self.assertFalse(leaving_left(-2.0, 0.12, 8.0, -3.2))
        self.assertTrue(leaving_left(-2.0, 0.12, 8.0, -3.2, active=True))


if __name__ == '__main__':
    unittest.main()
