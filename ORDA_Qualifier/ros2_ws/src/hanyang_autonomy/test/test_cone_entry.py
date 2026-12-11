import unittest

from hanyang_autonomy.lane.cone_entry import ConeEntry, EntryConfig

W, H = 640, 360


def pole(x_center, height=200.0):
    return (x_center - 3, 120.0, x_center + 3, 120.0 + height)


FAR = 70.0                                # box height when the pole is still ~20+ m away


class ConeEntryTest(unittest.TestCase):
    def setUp(self):
        self.e = ConeEntry(EntryConfig())
        self.t = 0

    def see(self, *boxes):
        self.t += 100_000_000
        self.e.observe(self.t, W, H, list(boxes))

    def drive(self, metres, speed=4.0):
        out = []
        for _ in range(round(metres / (speed * 0.1))):
            out.append(self.e.step(speed, 0.1))
        return out

    def test_closed_or_right_side_barrier_does_nothing(self):
        for _ in range(5):
            self.see()                                    # barrier_closed is never passed in
            self.see(pole(500))                           # open box on the right half
        self.assertEqual(self.e.phase, 'IDLE')
        self.assertEqual(self.e.step(20.0, 0.1), (None, None))

    def test_far_pole_at_the_left_edge_only_slows(self):
        for x in (5, 108, 190):                           # seen far away around a curve (2026-12-04)
            self.see(pole(x, FAR))
        self.assertEqual(self.e.phase, 'APPROACH')
        for _ in range(10):
            self.see()                                    # lost while still far
        self.assertEqual(self.e.phase, 'APPROACH')
        steer, cap = self.e.step(20.0, 0.1)
        self.assertIsNone(steer)
        self.assertTrue(4.0 < cap < 20.0)                 # box bottom y=190: pole ~42 m ahead

    def test_full_speed_far_then_brakes_to_pass_speed_near_the_pole(self):
        self.e.observe(1, W, H, [(280, 0, 286, 182.0)]); self.e.observe(2, W, H, [(280, 0, 286, 182.0)])
        self.assertEqual(self.e.phase, 'APPROACH')
        self.assertGreater(self.e.step(0.0, 0.1)[1], 22.2)          # ~210 m: no slow-down yet
        self.e = ConeEntry(EntryConfig())
        self.see(pole(280, FAR)); self.see(pole(270, FAR))           # ~42 m
        caps = [cap for _, cap in self.drive(36.0, speed=4.0)]
        self.assertTrue(all(a >= b for a, b in zip(caps, caps[1:])))  # brakes as it closes in
        self.assertAlmostEqual(caps[-1], 8.0, places=3)              # PASS speed by ~7 m

    def test_no_distance_estimate_keeps_pass_speed(self):
        self.see(pole(280, 55.0)); self.see(pole(270, 55.0))         # bottom above the horizon
        self.assertEqual(self.e.step(20.0, 0.1), (None, 8.0))

    def test_open_barrier_on_the_left_slows_then_turns_left_and_searches(self):
        self.see(pole(280, FAR)); self.see(pole(270, FAR))
        self.assertEqual(self.e.phase, 'APPROACH')
        self.assertLess(self.e.step(20.0, 0.1)[1], 20.0)            # lane steering, speed capped
        self.see(pole(120, 220))                                    # tall at the left edge: beside
        self.assertEqual(self.e.phase, 'PASS')
        steering = [s for s, _ in self.drive(3.2)]
        self.assertTrue(all(s is None for s in steering))           # lane steering past the mouth
        self.assertEqual(self.e.phase, 'TURN_IN')
        steering = [s for s, _ in self.drive(20.4)]
        self.assertTrue(all(s == -100.0 for s in steering))         # full left lock
        self.assertEqual(self.e.phase, 'SEARCH')                    # no counter-steer by default
        self.assertEqual(self.e.step(4.0, 0.1), (0.0, 8.0))
        self.e.route_is_cone()                                      # cone module took over
        self.assertEqual(self.e.phase, 'IDLE')
        self.assertTrue(self.e.done)
        for _ in range(3):
            self.see(pole(200))
        self.assertEqual(self.e.phase, 'IDLE')                      # never again

    def test_lost_from_view_after_it_was_near_counts_as_passed(self):
        self.see(pole(280, FAR)); self.see(pole(270, FAR)); self.see(pole(200, 160))
        for _ in range(8):
            self.see()
        self.assertEqual(self.e.phase, 'PASS')

    def test_drifts_left_from_20m_before_the_pole_and_back_after_entry(self):
        self.see(pole(280, FAR)); self.see(pole(270, FAR))             # ~42 m
        self.drive(20.0)
        self.assertEqual(self.e.offset_m, 0.0)                         # pole still ~22 m ahead
        self.drive(14.0)
        self.assertLess(self.e.offset_m, -2.0)                         # rate-limited drift left
        self.assertGreaterEqual(self.e.offset_m, -2.5)
        self.e.route_is_cone()
        self.assertEqual(self.e.offset_m, 0.0)

    def test_faster_car_turns_earlier(self):
        self.see(pole(280, FAR)); self.see(pole(270, FAR))
        self.e.observe(self.t + 1, W, H, [(130, 0, 156, 222.0)])     # pole ~10 m ahead: turn_at ~10.5
        for _ in range(4):
            self.e.step(20.0, 0.1)                                    # 8 m at 20 m/s: 4 m earlier
        self.assertEqual(self.e.phase, 'TURN_IN')

    def test_turn_starts_just_after_the_pole_wherever_pass_fired(self):
        self.see(pole(280, FAR)); self.see(pole(270, FAR))
        self.e.observe(self.t + 1, W, H, [(130, 0, 156, 222.0)])     # PASS with the pole ~10 m ahead
        self.assertEqual(self.e.phase, 'PASS')
        self.assertAlmostEqual(self.e.turn_at, 299.6 * 1.4 / 42 + 0.5, places=1)
        self.drive(10.0)
        self.assertEqual(self.e.phase, 'PASS')
        self.drive(0.8)
        self.assertEqual(self.e.phase, 'TURN_IN')

    def test_gives_up_when_the_pole_never_comes_near(self):
        self.see(pole(280, FAR)); self.see(pole(270, FAR))
        self.drive(121.0)
        self.assertEqual(self.e.phase, 'IDLE')
        self.assertTrue(self.e.done)

    def test_no_corridor_after_search_stops(self):
        self.see(pole(280, FAR)); self.see(pole(270, FAR)); self.see(pole(50, 220))
        self.drive(4.4 + 20.4 + 10.4)
        self.assertEqual(self.e.phase, 'FAILED')
        self.assertEqual(self.e.step(4.0, 0.1), (0.0, 0.0))

    def turning(self):
        self.see(pole(280, FAR)); self.see(pole(270, FAR)); self.see(pole(50, 220))
        self.drive(3.2)
        self.assertEqual(self.e.phase, 'TURN_IN')
        return self.t                                                 # sensor clock now

    def test_turn_steers_between_the_cone_rows(self):
        now = self.turning()
        self.e.gap_passed = True                                      # through the entrance already
        self.e.observe_cones(now, [(3.0, 3.6), (6.0, 3.6), (6.0, -2.2), (9.0, -2.0)])  # run 033830
        steer, cap = self.e.step(8.0, 0.1, now)
        self.assertEqual(cap, 8.0)
        self.assertTrue(-40.0 < steer < 0.0)                          # gentle left to the middle
        self.assertEqual(self.e.steer_source, 'cones both sides')

    def test_turn_keeps_half_a_corridor_from_the_one_row_in_view(self):
        now = self.turning()
        self.e.observe_cones(now, [(4.0, 4.8), (6.0, 5.0), (8.0, 5.8)])            # funnel row only
        left_only, _ = self.e.step(8.0, 0.1, now)
        self.assertLess(left_only, -30.0)
        self.assertEqual(self.e.steer_source, 'left cone row')
        self.e.observe_cones(now, [(6.0, -1.5)])                                    # too close on the right
        right_only, _ = self.e.step(8.0, 0.1, now)
        self.assertLess(right_only, 0.0)                                            # away from it: left
        self.assertEqual(self.e.steer_source, 'right cone row')

    def test_entrance_gap_starts_the_turn_and_holds_the_cone_module_until_through(self):
        self.see(pole(280, FAR)); self.see(pole(270, FAR))
        self.e.observe(self.t + 1, W, H, [(130, 0, 156, 222.0)])     # PASS, pole ~10 m ahead
        self.assertEqual(self.e.phase, 'PASS')
        left_row = [(0.6, 5.0), (2.7, 5.0), (4.9, 5.6), (7.0, 6.7)]
        now = self.t + 2
        self.e.observe_cones(now, left_row)                           # funnel row only: lane steering
        self.assertEqual(self.e.step(8.0, 0.1, now)[0], None)
        now += 100_000_000
        self.e.observe_cones(now, left_row + [(9.0, 1.0), (10.7, 1.6)])  # right entrance cone appears
        steer, _ = self.e.step(8.0, 0.1, now)
        self.assertEqual(self.e.phase, 'TURN_IN')                     # turn timed by the sensor
        self.assertLess(steer, -20.0)
        self.assertEqual(self.e.steer_source, 'entrance gap')
        self.assertTrue(self.e.hold_cone_route)
        for x in (6.7, 4.2, 1.9):                                     # tracked while it closes in
            now += 300_000_000
            self.e.observe_cones(now, [(x - 0.3, 4.6), (x, -0.3 - (6.7 - x) * 0.2)])
            self.e.step(8.0, 0.1, now)
        self.assertTrue(self.e.hold_cone_route)
        now += 300_000_000
        self.e.observe_cones(now, [(0.4, 4.4), (0.6, -1.4), (3.0, -1.5)])
        self.e.step(8.0, 0.1, now)
        self.assertTrue(self.e.gap_passed)                            # right entrance cone beside
        self.assertFalse(self.e.hold_cone_route)

    def test_raw_scan_finds_the_far_entrance_cone(self):
        import math
        from hanyang_autonomy.lane.cone_entry import cone_clusters
        inc = math.radians(1.5)
        ranges = [math.inf] * 121
        def put(x, y):
            r = math.hypot(x - 0.3, y)
            ranges[round((math.atan2(y, x - 0.3) + math.pi / 2) / inc)] = r
        for x, y in [(4.8, 4.5), (6.6, 5.1), (8.3, 5.6), (10.4, 6.4), (15.9, 2.7)]:  # run 133343
            put(x, y)
        cones = cone_clusters(ranges, -math.pi / 2, inc)
        self.assertTrue(any(abs(x - 15.9) < 0.6 and abs(y - 2.7) < 0.6 for x, y in cones))
        _, r, l = self.e.entrance_gap(cones)
        self.assertAlmostEqual(r[0], 15.9, delta=0.6)                  # right cone ~16 m ahead
        self.assertAlmostEqual(l[0], 10.4, delta=0.6)                  # far end of the funnel row

    def test_no_gap_never_holds_the_cone_module(self):
        now = self.turning()
        self.e.observe_cones(now, [(4.0, 4.8), (6.0, 5.0)])
        self.e.step(8.0, 0.1, now)
        self.assertFalse(self.e.hold_cone_route)

    def test_stale_or_missing_cones_fall_back_to_full_lock_in_the_turn(self):
        now = self.turning()
        self.e.observe_cones(now - 500_000_000, [(6.0, 3.6), (6.0, -2.2)])          # 0.5 s old
        self.assertEqual(self.e.step(8.0, 0.1, now)[0], -100.0)
        self.e.observe_cones(now, [(15.0, 3.0)])                                    # beyond the window
        self.assertEqual(self.e.step(8.0, 0.1, now)[0], -100.0)


if __name__ == '__main__':
    unittest.main()
