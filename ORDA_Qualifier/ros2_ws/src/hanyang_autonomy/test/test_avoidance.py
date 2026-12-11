import math
import unittest
from hanyang_autonomy.lane.avoidance import AvoidConfig, AvoidancePlanner


class Fit:
    valid = True
    confidence = 1.0
    def x_at(self, z):
        return 0.0


def scan(indices):
    ranges = [float('inf')] * 121
    for i, distance in indices.items():
        ranges[i] = distance
    return ranges


class AvoidanceTests(unittest.TestCase):
    def setUp(self):
        self.planner = AvoidancePlanner(AvoidConfig(confirm_scans=2))
        self.fit = Fit()

    def update(self, data, dt=0.1, speed=1.0, vehicle=True, passed=False):
        return self.planner.update(data, -math.pi / 2, math.pi / 120, self.fit, speed, dt,
                                   vehicle_confirmed=vehicle, passed_confirmed=passed)

    def test_avoidance_curve_limit_uses_maximum_preview_curvature(self):
        self.planner.cfg.curve_lat_accel_mps2 = 4.0
        self.fit.curvature_at = lambda z: 0.04 if z >= 10.0 else 0.01
        self.assertAlmostEqual(self.planner.curve_speed_limit(self.fit), 10.0)
        self.fit.curvature_at = lambda z: 0.0
        self.assertIsNone(self.planner.curve_speed_limit(self.fit))

    def test_unclassified_obstacle_stops_without_avoiding(self):
        data = scan({59: 7.0, 60: 7.0, 61: 7.0})
        for _ in range(4):
            decision = self.update(data, vehicle=False)
            self.assertFalse(decision.active)
            self.assertEqual(decision.speed_limit_mps, 0.0)
            self.assertEqual(decision.offset_m, 0.0)
            self.assertEqual(self.planner.limit_reason, 'unclassified_obstacle')
        self.assertEqual(self.update(scan({}), vehicle=False).speed_limit_mps, 0.0)
        self.assertIsNone(self.update(scan({}), vehicle=False).speed_limit_mps)

    def test_confirmed_target_starts_after_two_consecutive_scans(self):
        self.planner = AvoidancePlanner(AvoidConfig(confirm_scans=3, confirmed_scans=2))
        target = scan({59: 9.0, 60: 9.0, 61: 9.0})
        self.assertFalse(self.update(target, vehicle=True).active)
        self.assertTrue(self.update(target, vehicle=True).active)

    def test_unconfirmed_detection_resets_target_confirmation(self):
        self.planner = AvoidancePlanner(AvoidConfig(confirm_scans=3, confirmed_scans=2))
        target = scan({59: 9.0, 60: 9.0, 61: 9.0})
        self.assertFalse(self.update(target, vehicle=True).active)
        self.assertFalse(self.update(target, vehicle=False).active)
        self.assertFalse(self.update(target, vehicle=True).active)
        self.assertTrue(self.update(target, vehicle=True).active)

    def test_off_path_near_point_does_not_set_corridor_braking_distance(self):
        self.planner._clusters = lambda *args: [[(2.0, 1.0), (0.3, 10.0)]]
        decision = self.update(scan({}), speed=10.0, vehicle=False)
        self.assertAlmostEqual(decision.speed_limit_mps, self.planner.brake_limit(10.0))
        self.assertGreater(decision.speed_limit_mps, 0.0)

    def test_near_point_in_predicted_corridor_still_stops(self):
        self.planner._clusters = lambda *args: [[(0.1, 1.0), (0.3, 10.0)]]
        decision = self.update(scan({}), speed=10.0, vehicle=False)
        self.assertEqual(decision.speed_limit_mps, 0.0)

    def test_no_return_without_independent_pass_confirmation(self):
        self.planner.cfg.confirmed_scans = 1
        self.update(scan({59: 7.0, 60: 7.0, 61: 7.0}))
        for _ in range(100):
            result = self.update(scan({}), speed=10.0)
        self.assertEqual(self.planner.state, 'PASSING')
        self.assertEqual(result.speed_limit_mps, 0.0)
        self.assertGreater(abs(result.offset_m), 0)
        self.update(scan({}), passed=True)
        self.assertEqual(self.planner.state, 'RETURN')

    def test_return_is_blocked_by_close_points(self):
        self.fit.x_at = lambda z: -self.planner.offset            # the car follows its plan
        self.planner.cfg.confirmed_scans = 1
        self.update(scan({59: 7.0, 60: 7.0, 61: 7.0}))
        for _ in range(100):
            self.update(scan({}), speed=10.0)
        result = self.update(scan({39: 2.0, 40: 2.0}), passed=True)   # ~1 m right: in the base lane
        self.assertEqual(self.planner.state, 'PASSING')           # no return into the base lane
        self.assertGreater(self.planner.remaining, 0)              # keeps passing the new object
        self.assertTrue(result.active)

    def test_any_obstacle_is_bypassed_when_enabled(self):
        self.planner.cfg.all_obstacles = True
        for _ in range(2):
            self.update(scan({59: 9.0, 60: 9.0, 61: 9.0}), vehicle=False)
        self.assertEqual(self.planner.state, 'AVOID_OUT')

    def test_edge_obstacle_near_is_bypassed_not_frozen(self):
        self.planner.cfg.all_obstacles = True
        edge = scan({72: 2.2, 73: 2.2})                           # ~0.6-0.7 m left, 2 m ahead: corridor edge
        for _ in range(3):
            decision = self.update(edge, speed=0.0, vehicle=False)
        self.assertEqual(self.planner.state, 'AVOID_OUT')
        self.assertGreater(self.planner.target, 0)                 # moves right, away from it
        moving = self.update(edge, speed=0.5, vehicle=False)
        self.assertGreater(moving.speed_limit_mps, 0)              # outside the body: not a hard stop

    def test_switches_side_when_the_first_side_closes(self):
        self.planner.cfg.all_obstacles = True
        self.planner.cfg.confirmed_scans = 1
        self.update(scan({59: 9.0, 60: 9.0, 61: 9.0}), vehicle=False)
        self.assertLess(self.planner.target, 0)                    # left first
        both = scan({59: 8.0, 60: 8.0, 61: 8.0, 66: 7.0, 67: 7.0, 68: 7.0})   # left lane now occupied
        self.update(both, vehicle=False)
        self.assertGreater(self.planner.target, 0)                 # bypass on the right instead

    def test_confirm_and_ramp(self):
        data = scan({59: 7.0, 60: 7.0, 61: 7.0})
        self.assertFalse(self.update(data).active)
        decision = self.update(data)
        self.assertTrue(decision.active)
        self.assertGreater(abs(decision.offset_m), 0)
        self.assertLessEqual(abs(self.planner.offset), 0.035001)          # planned ramp
        # The fake centre line does not move, so the car seems to lag its plan: the aim is pushed further.
        self.assertGreaterEqual(abs(decision.offset_m), abs(self.planner.offset))
        self.assertEqual(decision.speed_limit_mps, 1.0)

    def test_side_object_does_not_trigger(self):
        data = scan({20: 7.0, 21: 7.0, 22: 7.0})
        for _ in range(4):
            self.assertFalse(self.update(data).active)

    def test_no_road_space_stops(self):
        self.planner = AvoidancePlanner(AvoidConfig(confirmed_scans=1, road_min_m=-0.9, road_max_m=0.9))
        result = self.update(scan({59: 7.0, 60: 7.0, 61: 7.0}))
        self.assertEqual(result.speed_limit_mps, 0.0)

    def test_invalid_fit_freezes_offset_and_stops(self):
        self.planner.cfg.confirmed_scans = 1
        self.update(scan({59: 7.0, 60: 7.0, 61: 7.0}))
        prior = self.planner.offset
        self.fit.valid = False
        decision = self.update(scan({}))
        self.assertEqual(decision.offset_m, prior)
        self.assertEqual(decision.speed_limit_mps, 0.0)

    def test_no_immediate_return_after_loss(self):
        self.planner.cfg.confirmed_scans = 1
        self.update(scan({59: 7.0, 60: 7.0, 61: 7.0}))
        for _ in range(25):
            self.update(scan({}), speed=0.0)
        self.assertNotEqual(self.planner.state, 'RETURN')

    def test_return_waits_on_current_line_when_original_line_blocked(self):
        self.planner.state, self.planner.offset = 'RETURN', 2.0
        self.fit.x_at = lambda z: -2.0
        self.planner._clusters = lambda *args: [[(-2.0, 5.0), (-2.1, 5.0)]]
        result = self.update(scan({}), passed=True)
        self.assertEqual(self.planner.limit_reason, 'return_wait_clear')
        self.assertEqual(self.planner.offset, 2.0)
        self.assertEqual(result.speed_limit_mps, self.planner.cfg.creep_mps)
        self.planner._clusters = lambda *args: []
        self.update(scan({}), passed=True)
        self.assertLess(self.planner.offset, 2.0)

    def test_return_without_pass_confirmation_still_stops(self):
        self.planner.state, self.planner.offset = 'RETURN', 2.0
        result = self.update(scan({}), passed=False)
        self.assertEqual(result.speed_limit_mps, 0.0)

    def test_obstacle_inside_detection_min_keeps_stop(self):
        data = scan({59: 3.0, 60: 3.0, 61: 3.0})                 # camera z ~1.95 m, below detection_min_m
        for _ in range(6):
            self.assertEqual(self.update(data, vehicle=False).speed_limit_mps, 0.0)

    def test_avoid_out_stops_for_object_right_ahead(self):
        self.planner.cfg.confirmed_scans = 1
        self.update(scan({59: 7.0, 60: 7.0, 61: 7.0}))
        self.assertEqual(self.planner.state, 'AVOID_OUT')
        decision = self.update(scan({59: 3.0, 60: 3.0, 61: 3.0}))
        self.assertEqual(decision.speed_limit_mps, 0.0)
        self.assertEqual(self.planner.limit_reason, 'obstacle_immediately_ahead')

    def test_high_speed_sees_far_and_brakes_to_standoff(self):
        far = scan({59: 20.0, 60: 20.0, 61: 20.0})               # camera z ~19 m
        self.assertIsNone(self.update(far, speed=1.0, vehicle=False).speed_limit_mps)   # beyond slow reach
        self.planner.reset()
        limit = self.update(far, speed=22.0, vehicle=False).speed_limit_mps
        self.assertIsNotNone(limit)
        self.assertLess(limit, 22.0)
        self.assertAlmostEqual(limit, self.planner.brake_limit(18.95), places=1)
        self.assertEqual(self.planner.brake_limit(self.planner.cfg.standoff_m), 0.0)

    def test_brief_loss_keeps_brake_limit_instead_of_hard_stop(self):
        limit = self.update(scan({59: 20.0, 60: 20.0, 61: 20.0}), speed=22.0, vehicle=False).speed_limit_mps
        for _ in range(self.planner.cfg.confirm_scans - 1):     # held, not a hard stop, while clearing
            self.assertEqual(self.update(scan({}), speed=22.0, vehicle=False).speed_limit_mps, limit)
        self.assertIsNone(self.update(scan({}), speed=22.0, vehicle=False).speed_limit_mps)

    def test_far_confirmed_target_only_brakes(self):
        self.planner.cfg.confirmed_scans = 1
        decision = self.update(scan({59: 20.0, 60: 20.0, 61: 20.0}), speed=22.0)   # z ~19 m > 12 m
        self.assertEqual(self.planner.state, 'NORMAL')
        self.assertAlmostEqual(decision.speed_limit_mps, self.planner.brake_limit(18.95), places=1)

    def test_closer_wider_view_widens_bypass_but_never_narrows(self):
        self.planner.cfg.confirmed_scans = 1
        self.update(scan({59: 10.0, 60: 10.0, 61: 10.0}))
        self.assertEqual(self.planner.state, 'AVOID_OUT')
        first, remaining = self.planner.target, self.planner.remaining
        self.assertLess(first, 0)                                              # passes on the left
        self.update(scan({59: 8.0, 60: 8.0, 61: 8.0, 62: 8.0}))               # left edge now visible
        wider = self.planner.target
        self.assertLess(wider, first - 0.1)
        self.update(scan({60: 7.5, 61: 7.5}))                                 # narrower view
        self.assertEqual(self.planner.target, wider)
        self.assertGreater(self.planner.remaining, remaining - 1.0)
        self.assertEqual(self.planner.extent[0] < 0, True)

    def passing_with(self, centre_x, data):
        """Planner mid-bypass (aim +0.24, target far away) seen from a car whose centre line is at centre_x."""
        self.planner = AvoidancePlanner(AvoidConfig(speed_limit_mps=22.2))
        self.planner.state, self.planner.target, self.planner.offset = 'PASSING', 0.24, 0.24
        self.planner.extent, self.planner.side, self.planner.remaining = (5.0, 6.0), 1, 10.0
        self.fit.x_at = lambda z: centre_x
        return self.update(data, speed=14.0)

    def test_emergency_brake_uses_where_the_car_really_is(self):
        ahead = scan({59: 6.0, 60: 6.0, 61: 6.0})                 # straight ahead of the car, ~5 m
        cut = self.passing_with(0.77, ahead)                      # car 0.77 m left of the centre line
        self.assertIsNotNone(self.planner.emergency)
        self.assertLess(cut.speed_limit_mps, 12.0)                # braking for it
        side = self.passing_with(-0.24, scan({66: 6.0, 67: 6.0}))  # on its path, object ~1 m to the left
        self.assertIsNone(self.planner.emergency)
        self.assertEqual(side.speed_limit_mps, 22.2)

    def test_persistent_drift_from_plan_is_corrected_in_the_aim(self):
        self.passing_with(0.6, scan({}))                          # car 0.6 m left of centre, plan +0.24
        pushes = [self.update(scan({}), speed=14.0).offset_m - self.planner.offset for _ in range(20)]
        self.assertTrue(all(b >= a for a, b in zip(pushes, pushes[1:])))   # builds up, no oscillation
        self.assertAlmostEqual(pushes[-1], 1.0, places=2)                    # capped at correction_max_m

    def test_drift_correction_cannot_push_aim_outside_road(self):
        config = AvoidConfig(road_min_m=-3.6, road_max_m=3.6,
                             vehicle_half_width_m=0.9, margin_m=0.6)
        self.planner = AvoidancePlanner(config)
        self.planner.state, self.planner.target, self.planner.offset = 'PASSING', 1.99, 1.99
        self.planner.extent, self.planner.side, self.planner.remaining = (-4.0, -3.0), 1, 10.0
        self.fit.x_at = lambda z: 0.0
        for _ in range(10):
            result = self.update(scan({}), speed=0.0)
            self.assertLessEqual(result.offset_m, 2.1 + 1e-9)

    def test_hard_stop_right_in_front_of_the_real_position(self):
        self.planner = AvoidancePlanner(AvoidConfig(speed_limit_mps=22.2))
        self.planner.state, self.planner.target, self.planner.offset = 'PASSING', 1.0, 1.0
        self.planner.extent, self.planner.side, self.planner.remaining = (5.0, 6.0), 1, 10.0
        self.fit.x_at = lambda z: 0.0                             # car still on the centre line
        result = self.update(scan({59: 2.5, 60: 2.5, 61: 2.5}), speed=3.0)   # 1.45 m ahead
        self.assertEqual(result.speed_limit_mps, 0.0)

    def test_lidar_left_is_negative_x(self):
        left = self.planner._clusters(scan({100: 5.0, 101: 5.0}), -math.pi / 2, math.pi / 120, 0.15, 35.0)
        right = self.planner._clusters(scan({20: 5.0, 21: 5.0}), -math.pi / 2, math.pi / 120, 0.15, 35.0)
        self.assertTrue(all(x < 0 for x, _ in left[0]))
        self.assertTrue(all(x > 0 for x, _ in right[0]))

    def test_curve_uses_fitted_path(self):
        self.fit.x_at = lambda z: 3.0 * (z / 6.0) ** 2           # car on the line, which curves right
        for _ in range(4):
            self.assertFalse(self.update(scan({59: 7.0, 60: 7.0, 61: 7.0})).active)


if __name__ == '__main__':
    unittest.main()
