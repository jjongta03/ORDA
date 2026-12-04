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

    def test_optional_counter_steer_phase(self):
        self.e = ConeEntry(EntryConfig(straighten_steering=50.0, straighten_m=4.0))
        self.see(pole(280, FAR)); self.see(pole(270, FAR)); self.see(pole(50, 220))
        self.drive(4.4 + 20.4)
        self.assertEqual(self.e.phase, 'STRAIGHTEN')
        self.assertEqual(self.e.step(4.0, 0.1), (50.0, 8.0))
        self.drive(4.0)
        self.assertEqual(self.e.phase, 'SEARCH')


if __name__ == '__main__':
    unittest.main()
