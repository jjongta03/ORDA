import unittest

from hanyang_autonomy.fast.traffic_fast import FastTraffic
from hanyang_autonomy.traffic import SignalBox, SignalFrame, TrafficConfig


class FastTrafficTest(unittest.TestCase):
    def setUp(self):
        self.c = FastTraffic(TrafficConfig(), near_hold_sec=0.1, near_height_ratio=0.2)
        self.ns = 10_000_000_000

    def frame(self, size, color, step=0.033):
        self.ns += round(step * 1e9)
        box = SignalBox(0.95, (0.64 * 640, (0.4 - size / 2) * 360, 0.70 * 640, (0.4 + size / 2) * 360), color)
        return self.c.update(SignalFrame(self.ns, True, 640, 360, (box,)))

    def test_near_green_released_after_short_hold(self):
        for size in (0.13, 0.18, 0.24, 0.24):
            d = self.frame(size, 'red')
        self.assertTrue(d.hold)
        times = []
        for _ in range(12):
            d = self.frame(0.24, 'green')
            times.append(d.phase)
        self.assertEqual(times.index('GREEN'), 4)      # 0.13 s at 30 Hz, not 0.3 s

    def test_far_green_keeps_full_hold(self):
        d = self.frame(0.09, 'green')
        phases = [self.frame(0.09, 'green').phase for _ in range(12)]
        self.assertGreaterEqual(phases.index('GREEN'), 8)     # 0.3 s

    def test_near_flicker_resets(self):
        for size in (0.13, 0.18, 0.24, 0.24):
            self.frame(size, 'red')
        self.frame(0.24, 'green'); self.frame(0.24, 'green')
        self.assertTrue(self.frame(0.24, 'red').hold)
        self.assertTrue(self.frame(0.24, 'green').hold)


class LostReleaseTest(unittest.TestCase):
    def test_hold_lost_is_released_only_after_the_timeout(self):
        t = [0.0]
        c = FastTraffic(TrafficConfig(), lost_release_sec=10.0, clock=lambda: t[0])
        ns = [10_000_000_000]

        def frame(boxes):
            ns[0] += 33_000_000
            t[0] += 0.033
            return c.update(SignalFrame(ns[0], True, 640, 360, boxes))
        for size in (0.13, 0.18, 0.24, 0.24):
            box = SignalBox(0.95, (0.64 * 640, (0.4 - size / 2) * 360, 0.70 * 640, (0.4 + size / 2) * 360), 'red')
            d = frame((box,))
        self.assertTrue(d.hold)
        for _ in range(200):                      # ~6.6 s without the light: still held
            d = frame(())
        self.assertEqual(d.phase, 'HOLD_LOST')
        for _ in range(120):                      # past 10 s: released
            d = frame(())
        self.assertFalse(d.hold)
        self.assertTrue(c.released)


if __name__ == '__main__':
    unittest.main()
