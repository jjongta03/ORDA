import math
import unittest
from dataclasses import replace
from types import SimpleNamespace

from hanyang_autonomy.cone_control import ConeMeasurement
from hanyang_autonomy.decision import DecisionEngine, MainConfig
from hanyang_autonomy.fast.cone_exit import FastConeTransition, install_exit_sample
from hanyang_autonomy.protocol import DrivingResult
from hanyang_autonomy.road_detection import RoadObservation


def clear_scan():
    return SimpleNamespace(ranges=[float('inf')] * 121, angle_min=-math.pi / 2,
                           angle_increment=math.pi / 120, range_min=.15, range_max=35.)


def exit_route():
    config = MainConfig(cone_input_mode='observations', cone_use_simulator_dynamics=True,
                        cone_virtual_lane_enabled=True, cone_exit_turn_lead_m=2.8)
    route = FastConeTransition(config)
    pair = ((2., 3.), (2., -3.))
    route.observe(ConeMeasurement(20_000_000_000, True, .9, ((2., 0.), (4., 0.)), True,
                                 ((0, 2., 3., .9), (1, 2., -3., .9)), (pair,)), 10., 0., 0.)
    route.activate(10.)
    route.distance = 30.
    route.road = RoadObservation(19_950_000_000, True, .9, (6., 0.), (0., 1.))
    route.road_at, route.road_streak = 9.95, 5
    return route


class ConeExitTest(unittest.TestCase):
    def test_valid_virtual_lane_can_enter_measured_merge_without_invalid_tick(self):
        route = exit_route()
        result = route.step(10., 20_000_000_000, 16., clear_scan())
        self.assertEqual(route.phase, 'MERGE')
        self.assertTrue(result.valid)
        self.assertFalse(result.completed)
        self.assertEqual(result.stamp_ns, route.road.stamp_ns)
        self.assertEqual(result.speed_limit_mps, 80 / 3.6)

    def test_road_alone_cannot_cut_across_a_still_distant_final_pair(self):
        route = exit_route()
        route.pair = ((6., 3.), (6., -3.))
        self.assertIsNone(route.step(10., 20_000_000_000, 16., clear_scan()))
        self.assertEqual(route.phase, 'TRACK')

    def test_unobserved_or_stale_evidence_cannot_prepare_exit(self):
        for missing in ('pair', 'scan', 'old_scan', 'old_road', 'road_streak', 'distance'):
            with self.subTest(missing=missing):
                route = exit_route()
                if missing == 'pair': route.current_pair = False
                if missing == 'scan': route.measurement = replace(route.measurement, scan_valid=False)
                if missing == 'old_scan': route.measurement = replace(route.measurement, stamp_ns=19_000_000_000)
                if missing == 'old_road': route.road_at = 9.
                if missing == 'road_streak': route.road_streak = 4
                if missing == 'distance': route.distance = 5.
                self.assertIsNone(route.step(10., 20_000_000_000, 16., clear_scan()))
                self.assertEqual(route.phase, 'TRACK')

    def test_raw_obstacle_stop_is_kept_during_proactive_merge(self):
        route, scan = exit_route(), clear_scan()
        scan.ranges[60] = .7
        result = route.step(10., 20_000_000_000, 16., scan)
        self.assertEqual(route.phase, 'MERGE')
        self.assertEqual(result.speed_limit_mps, 0.)

    def test_exit_does_not_complete_before_measured_asphalt_advance(self):
        route = exit_route()
        route.road = replace(route.road, near_road_fraction=1.)
        result = route.step(10., 20_000_000_000, 16., clear_scan())
        self.assertFalse(result.completed)
        self.assertEqual(route.entry_distance, 0.)
        self.assertEqual(route.merge_distance, 0.)


class ExitTimestampTest(unittest.TestCase):
    def setUp(self):
        self.engine = DecisionEngine(MainConfig())
        self.engine.update('cone', DrivingResult(20_000_000_000, False, 0., 0.), 10., 20_000_000_000)
        self.road = DrivingResult(19_950_000_000, True, -70., .9, speed_limit_mps=12.)

    def test_first_road_frame_can_precede_the_last_scan_without_retimestamping(self):
        self.assertTrue(install_exit_sample(self.engine, self.road, 10., 20_000_000_000, 9.95))
        sample = self.engine.samples['cone']
        self.assertEqual(sample.value.stamp_ns, 19_950_000_000)
        self.assertEqual(sample.received_at, 9.95)
        self.assertEqual(self.engine._problem('cone', 10., 20_000_000_000), '')

    def test_duplicate_road_frame_does_not_renew_receipt_or_watchdog(self):
        for now in (10., 10.1, 10.2):
            self.assertTrue(install_exit_sample(self.engine, self.road, now, 20_000_000_000, 9.95))
        self.assertEqual(self.engine.samples['cone'].received_at, 9.95)
        self.assertFalse(install_exit_sample(self.engine, self.road, 10.5, 20_000_000_000, 9.95))
        self.assertEqual(self.engine._problem('cone', 10.5, 20_000_000_000), 'cone_timeout')

    def test_invalid_low_confidence_stale_or_future_result_cannot_replace_sample(self):
        cases = [(replace(self.road, valid=False), 9.95, 20_000_000_000),
                 (replace(self.road, confidence=.1), 9.95, 20_000_000_000),
                 (self.road, 9., 20_000_000_000),
                 (self.road, 9.95, 21_000_000_000),
                 (self.road, 10.1, 20_000_000_000),
                 (replace(self.road, stamp_ns=21_000_000_000), 9.95, 20_000_000_000)]
        before = self.engine.samples['cone']
        for result, received, sensor in cases:
            self.assertFalse(install_exit_sample(self.engine, result, 10., sensor, received))
            self.assertIs(self.engine.samples['cone'], before)

    def test_normal_result_ordering_is_still_enforced(self):
        install_exit_sample(self.engine, self.road, 10., 20_000_000_000, 9.95)
        self.engine.update('cone', replace(self.road, stamp_ns=19_900_000_000), 10.1, 20_000_000_000)
        self.assertEqual(self.engine.samples['cone'].value.stamp_ns, self.road.stamp_ns)
