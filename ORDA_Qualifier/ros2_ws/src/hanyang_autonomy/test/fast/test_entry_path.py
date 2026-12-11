import math
import unittest

from hanyang_autonomy.fast.entry_path import OutsideEntry, gate_curve, path_target
from hanyang_autonomy.lane.cone_entry import ConeEntry, EntryConfig


class EntryPathTest(unittest.TestCase):
    def test_closed_gate_does_not_shift_or_steer(self):
        entry = OutsideEntry(EntryConfig(speed_mps=10., turn_speed_mps=10.))
        for _ in range(20):
            self.assertEqual(entry.step(22.2, .05, 1), (None, None))
        self.assertEqual(entry.offset_m, 0.)

    def test_outside_approach_preserves_every_speed_envelope_value(self):
        cfg = EntryConfig(speed_mps=10., turn_speed_mps=10., approach_decel_mps2=15.)
        a, b = ConeEntry(cfg), OutsideEntry(cfg)
        for pole in (100., 60., 55., 45., 35., 25., 15., 7., 0.):
            for e in (a, b):
                e.phase, e.pole_m = 'APPROACH', pole
            self.assertEqual(a.step(10., .05, 1)[1], b.step(10., .05, 1)[1])
        self.assertGreater(b.offset_m, 0.)

    def test_outside_shift_is_bounded_and_resets_on_handoff(self):
        e = OutsideEntry(EntryConfig(), outside_m=2.)
        e.phase, e.pole_m = 'APPROACH', 30.
        offsets = []
        for _ in range(40):
            e.step(10., .05, 1)
            offsets.append(e.offset_m)
        self.assertAlmostEqual(offsets[-1], 2.)
        self.assertLessEqual(max(b-a for a,b in zip([0.]+offsets, offsets)), .10000001)
        e.route_is_cone()
        self.assertEqual(e.offset_m, 0.)
        self.assertFalse(e.hold_cone_route)
        e.reset()
        self.assertFalse(e.path)

    def test_curve_endpoint_and_normal_heading(self):
        left, right = (10., 6.), (16., 2.)
        path = gate_curve(left, right)
        self.assertEqual(path[0], (0., 0.))
        self.assertEqual(path[-1], (13., 4.))
        self.assertLess(abs(path[1][1]), .01)
        dx, dy = path[-1][0]-path[-2][0], path[-1][1]-path[-2][1]
        self.assertAlmostEqual(dy/dx, 1.5, delta=.15)
        self.assertTrue(all(math.isfinite(v) for p in path for v in p))
        self.assertEqual(path_target(path, 100.), path[-1])

    def test_stale_cones_keep_existing_fallback_and_speed(self):
        e = OutsideEntry(EntryConfig(turn_speed_mps=10.))
        e.phase = 'TURN_IN'
        e.observe_cones(1, [(10., 6.), (16., 2.)])
        self.assertEqual(e.step(10., .05, 1_000_000_001), (-100., 10.))
        self.assertFalse(e.path)

    def test_tracking_keeps_existing_gate_clearance_handoff(self):
        e = OutsideEntry(EntryConfig(turn_speed_mps=10.))
        e.phase = 'TURN_IN'
        e.observe_cones(1, [(1., 4.5), (2., -1.)])
        e.track = dict(L=(1., 4.5), R=(2., -1.), stamp=1, misses=0)
        steer, speed = e.step(10., .05, 1)
        self.assertEqual(speed, 10.)
        self.assertTrue(-100.<=steer<=100.)
        self.assertTrue(e.hold_cone_route)
        e.observe_cones(2, [(.4, 4.4), (.6, -1.4), (3., -1.5)])
        e.track = dict(L=(.4, 4.4), R=(.6, -1.4), stamp=2, misses=0)
        e.step(10., .05, 2)
        self.assertTrue(e.gap_passed)
        self.assertFalse(e.hold_cone_route)
