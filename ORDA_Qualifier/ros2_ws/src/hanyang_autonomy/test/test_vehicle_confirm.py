import json
import math
import unittest

from hanyang_autonomy.lane import bev
from hanyang_autonomy.lane.avoidance import AvoidConfig, AvoidancePlanner
from hanyang_autonomy.lane.vehicle_confirm import ConfirmConfig, VehicleConfirmer, vehicle_boxes


class Fit:
    valid = True
    confidence = 1.0

    def x_at(self, z):
        return 0.0


def box_around(x, z, half_px=30):
    u, v = bev.ground_to_image(x, z)
    return (float(u) - half_px, float(v) - 50, float(u) + half_px, float(v) + 5)


def obstacle(z, x=0.0):
    return (x - 0.3, x + 0.3, z, ((x - 0.3, z), (x, z), (x + 0.3, z)))


class VehicleConfirmTest(unittest.TestCase):
    def setUp(self):
        self.c = VehicleConfirmer(ConfirmConfig())

    def track(self, z0, closing, speed, boxes=True, scans=5, det_offset=0.0):
        result = False
        for i in range(scans):
            t = 10.0 + 0.1 * i
            z = z0 - closing * 0.1 * i
            if boxes:
                self.c.set_detections(round((t + det_offset) * 1e9), [box_around(0.0, z)])
            result = self.c.check(obstacle(z), round(t * 1e9), speed)
        return result

    def test_parse_keeps_only_confident_blue_vehicles(self):
        payload = json.dumps({'schema_version': 1, 'valid': True, 'stamp': {'sec': 2, 'nanosec': 5},
                              'objects': [{'label': 'vehicle', 'confidence': 0.9, 'xyxy': [1, 2, 3, 4], 'first_car': True},
                                          {'label': 'vehicle', 'confidence': 0.9, 'xyxy': [5, 6, 7, 8], 'first_car': False},
                                          {'label': 'vehicle', 'confidence': 0.9, 'xyxy': [5, 6, 7, 8]},
                                          {'label': 'vehicle', 'confidence': 0.2, 'xyxy': [1, 2, 3, 4], 'first_car': True},
                                          {'label': 'person', 'confidence': 0.9, 'xyxy': [1, 2, 3, 4], 'first_car': True},
                                          {'label': 'traffic_light', 'confidence': 0.8, 'xyxy': [1, 2, 3, 4]},
                                          {'label': 'traffic_light', 'confidence': 0.3, 'xyxy': [1, 2, 3, 4]}]})
        self.assertEqual(vehicle_boxes(payload, 0.5), (2_000_000_005, [(1.0, 2.0, 3.0, 4.0)], 3, 1))
        self.assertIsNone(vehicle_boxes(payload.replace('"valid": true', '"valid": false'), 0.5))

    def test_blue_match_starts_zone(self):
        self.assertFalse(self.c.zone)
        self.assertTrue(self.track(8.0, closing=0.0, speed=2.0, scans=1))   # one match is enough (team rule)
        self.assertTrue(self.c.zone)

    def test_zone_waits_for_a_big_enough_blue_box(self):
        self.c = VehicleConfirmer(ConfirmConfig(min_blue_box_height_ratio=0.2))
        self.c.image_height = 360
        z = 20.0
        u, v = bev.ground_to_image(0.0, z)
        small = (float(u) - 30, float(v) - 50, float(u) + 30, float(v) + 5)     # 55 px: 0.15
        self.c.set_detections(10_000_000_000, [small])
        self.assertFalse(self.c.check(obstacle(z), 10_000_000_000, 2.0))
        self.assertFalse(self.c.zone)
        big = (float(u) - 30, float(v) - 80, float(u) + 30, float(v) + 5)       # 85 px: 0.24
        self.c.set_detections(10_100_000_000, [big])
        self.assertTrue(self.c.check(obstacle(z - 0.2), 10_100_000_000, 2.0))
        self.assertTrue(self.c.zone)
        self.assertAlmostEqual(self.c.zone_box_ratio, 85 / 360)

    def test_zone_targets_every_obstacle_until_a_traffic_light(self):
        self.track(20.0, closing=2.0, speed=2.0, scans=1)
        other = obstacle(12.0, x=0.8)                                       # a non-blue parked car
        self.c.set_detections(11_000_000_000, [])
        self.assertTrue(self.c.check(other, 11_000_000_000, 2.0))
        self.c.set_detections(11_100_000_000, [], 0, 1)
        self.assertTrue(self.c.zone)                                          # one light frame is not enough
        self.c.set_detections(11_200_000_000, [], 0, 1)
        self.assertFalse(self.c.zone)
        self.assertFalse(self.c.check(obstacle(11.0, x=0.8), 11_300_000_000, 2.0))

    def test_unclassified_obstacle_is_not_confirmed(self):
        self.assertFalse(self.track(8.0, closing=2.0, speed=2.0, boxes=False))
        self.c.reset()
        self.c.set_detections(10_000_000_000, [(0.0, 0.0, 60.0, 60.0)])  # vehicle elsewhere in image
        self.assertFalse(any(self.c.check(obstacle(8.0 - 0.2 * i), round((10 + 0.1 * i) * 1e9), 2.0)
                             for i in range(5)))

    def test_stale_detection_is_not_used(self):
        self.assertFalse(self.track(8.0, closing=2.0, speed=2.0, det_offset=-0.5))

    def test_far_blue_match_keeps_target_up_close(self):
        self.assertTrue(self.track(20.0, closing=2.0, speed=2.0, scans=1))     # seen blue far away
        for i in range(1, 30):                                                 # camera stops classifying it
            t = 10.0 + 0.1 * i
            self.c.set_detections(round(t * 1e9), [])
            self.assertTrue(self.c.check(obstacle(20.0 - 0.2 * i), round(t * 1e9), 2.0))

    def test_blue_box_on_another_object_does_not_count(self):
        self.c.set_detections(10_000_000_000, [box_around(4.0, 20.0)])        # blue car in the next lane
        self.assertFalse(self.c.check(obstacle(20.0, x=0.0), 10_000_000_000, 2.0))
        self.assertFalse(self.c.zone)

    def test_pass_after_target_missing_for_clear_scans(self):
        self.c.band = (-0.6, 0.6)
        fit = Fit()
        self.assertFalse(self.c.passed([[(0.2, -1.0)]], fit, 2.0))       # still beside the car
        self.assertFalse(self.c.passed([], fit, 2.0))
        self.assertFalse(self.c.passed([], fit, 2.0))
        self.assertTrue(self.c.passed([], fit, 2.0))                     # 3 scans and 4 m without it
        self.assertFalse(self.c.passed([[(0.0, 1.0)]], fit, 2.0))        # seen again just ahead

    def test_pass_waits_until_the_rear_has_cleared(self):
        self.c.band = (-0.6, 0.6)
        fit = Fit()
        self.c.passed([[(0.2, -1.0)]], fit, 0.5)
        self.assertFalse(any(self.c.passed([], fit, 0.5) for _ in range(6)))   # 2.5 m < pass_tail_m
        self.assertTrue(any(self.c.passed([], fit, 0.5) for _ in range(3)))


class PlannerFlowTest(unittest.TestCase):
    """Planner + confirmer wired as in lane_node."""

    def test_confirmed_vehicle_is_avoided_and_lane_resumed(self):
        planner = AvoidancePlanner(AvoidConfig())
        confirm = VehicleConfirmer(ConfirmConfig(), planner.cfg.lidar_behind_camera_m)
        fit, speed, t = Fit(), 1.0, 10.0
        fit.x_at = lambda z: -planner.offset          # centre line seen from the shifted car
        lidar_z = 8.0
        limits = []

        def step(ranges):
            nonlocal t
            t += 0.1
            ns = round(t * 1e9)
            episode = planner.state != 'NORMAL'
            clusters = planner._clusters(ranges, -math.pi / 2, math.pi / 120, 0.15, 35.0)
            passed = episode and confirm.passed(clusters, fit, speed * 0.1)
            decision = planner.update(ranges, -math.pi / 2, math.pi / 120, fit, speed, 0.1,
                                      vehicle_confirmed=episode, passed_confirmed=passed,
                                      vehicle_check=lambda o: confirm.check(o, ns, speed))
            if episode and planner.state == 'NORMAL':
                confirm.reset()
            limits.append(decision.speed_limit_mps)
            return decision

        def ahead(r):
            ranges = [math.inf] * 121
            ranges[59:62] = [r, r, r]
            return ranges

        for _ in range(8):                                        # stationary car closing at ego speed
            confirm.set_detections(round((t + 0.1) * 1e9), [box_around(0.0, lidar_z - 1.05, 60)])
            step(ahead(lidar_z))
            lidar_z -= speed * 0.1
            if planner.state != 'NORMAL':
                break
        self.assertEqual(planner.state, 'AVOID_OUT')
        confirmed_at = len(limits)
        before = limits[:confirmed_at - 1]                       # braking towards standoff until avoidance
        self.assertTrue(all(limit is not None and limit < 5.0 for limit in before))
        self.assertEqual(before, sorted(before, reverse=True))
        for _ in range(60):                                       # move out and alongside
            step([math.inf] * 121)
            if planner.state == 'PASSING':
                break
        self.assertEqual(planner.state, 'PASSING')
        self.assertEqual(limits[-1], 1.0)                         # keeps moving beside the target
        beside = [math.inf] * 121
        beside[1:3] = [1.3, 1.3]                                  # target's side, ~87 degrees right
        step(beside)
        self.assertEqual(limits[-1], 1.0)
        for _ in range(200):
            step([math.inf] * 121)
            if planner.state == 'NORMAL':
                break
        self.assertEqual(planner.state, 'NORMAL')
        self.assertIsNone(limits[-1])
        self.assertNotIn(0.0, limits[confirmed_at - 1:])          # never stalled during the pass

    def test_far_points_do_not_block_pass(self):
        confirm = VehicleConfirmer()
        confirm.band = (-0.6, 0.6)
        far = [(0.0, 20.0), (0.1, 20.0)]                          # unrelated object far ahead in the band
        self.assertFalse(confirm.passed([[(0.2, -1.0), (0.3, -1.0)], far], Fit(), 2.0))
        results = [confirm.passed([far], Fit(), 2.0) for _ in range(3)]
        self.assertTrue(results[-1])

    def test_bool_confidence_is_rejected(self):
        payload = json.dumps({'schema_version': 1, 'valid': True, 'stamp': {'sec': 1, 'nanosec': 0},
                              'objects': [{'label': 'vehicle', 'confidence': True, 'xyxy': [1, 2, 3, 4]}]})
        self.assertEqual(vehicle_boxes(payload, 0.5)[1], [])

    def test_unconfirmed_obstacle_still_stops(self):
        planner = AvoidancePlanner(AvoidConfig())
        confirm = VehicleConfirmer()
        ranges = [math.inf] * 121
        ranges[59:62] = [7.0, 7.0, 7.0]
        for i in range(10):
            ns = round((10 + 0.1 * i) * 1e9)
            decision = planner.update(ranges, -math.pi / 2, math.pi / 120, Fit(), 0.0, 0.1,
                                      vehicle_check=lambda o: confirm.check(o, ns, 0.0))
            self.assertEqual(decision.speed_limit_mps, 0.0)
        self.assertEqual(planner.state, 'NORMAL')


if __name__ == '__main__':
    unittest.main()
