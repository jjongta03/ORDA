import unittest

from hanyang_autonomy.lane.cone_entry import ConeEntry, EntryConfig

W = 640


def pole(x_center):
    return (x_center - 3, 0.0, x_center + 3, 200.0)


class ConeEntryTest(unittest.TestCase):
    def setUp(self):
        self.e = ConeEntry(EntryConfig())
        self.t = 0

    def see(self, *boxes):
        self.t += 100_000_000
        self.e.observe(self.t, W, list(boxes))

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

    def test_open_barrier_on_the_left_slows_then_turns_left_and_searches(self):
        self.see(pole(280)); self.see(pole(270))
        self.assertEqual(self.e.phase, 'APPROACH')
        self.assertEqual(self.e.step(20.0, 0.1), (None, 4.0))       # lane steering, speed capped
        self.see(pole(60))                                          # at the left edge: beside the car
        self.assertEqual(self.e.phase, 'PASS')
        self.drive(3.2)
        steering = [s for s, _ in self.drive(7.6)]
        self.assertTrue(all(s < 0 for s in steering))               # left
        steering = [s for s, _ in self.drive(7.6)]
        self.assertTrue(all(s > 0 for s in steering))               # straighten
        self.assertEqual(self.e.phase, 'SEARCH')
        self.e.route_is_cone()                                      # cone module took over
        self.assertEqual(self.e.phase, 'IDLE')
        self.assertTrue(self.e.done)
        for _ in range(3):
            self.see(pole(200))
        self.assertEqual(self.e.phase, 'IDLE')                      # never again

    def test_lost_from_view_counts_as_passed(self):
        self.see(pole(280)); self.see(pole(270))
        for _ in range(8):
            self.see()
        self.assertEqual(self.e.phase, 'PASS')

    def test_no_corridor_after_search_stops(self):
        self.see(pole(280)); self.see(pole(270)); self.see(pole(50))
        self.drive(3.2 + 7.6 + 7.6 + 15.2)
        self.assertEqual(self.e.phase, 'FAILED')
        self.assertEqual(self.e.step(4.0, 0.1), (0.0, 0.0))


if __name__ == '__main__':
    unittest.main()
