from dataclasses import replace
import json
import math
import unittest

from hanyang_autonomy.cone_detection import (
    ConeCandidate, ConeConfig, ConeDetector, ConeStream, _corridor,
    encode_observation, scan_points,
)


def circle_scan(centers, radius=0.18, wall=False):
    """Ray/circle intersection independent of the detector's grouping algorithm."""
    ranges = []
    for index in range(121):
        angle = -math.pi / 2 + index * math.pi / 120
        dx, dy = math.cos(angle), math.sin(angle)
        distances = []
        for cx, cy in centers:
            along = cx * dx + cy * dy
            across_squared = cx*cx + cy*cy - along*along
            if along > 0 and across_squared <= radius*radius:
                distances.append(along - math.sqrt(max(0, radius*radius - across_squared)))
        if wall and dx > 0.01:
            distances.append(11.0 / dx)
        ranges.append(min(distances) if distances and min(distances) < 35 else math.inf)
    return dict(ranges=ranges, angle_min=-math.pi/2, angle_increment=math.pi/120,
                range_min=0.15, range_max=35.0, stamp_ns=12_345_678_901,
                source_frame_id='laser')


class ConeDetectionTests(unittest.TestCase):
    def setUp(self):
        self.detector = ConeDetector()
        self.straight = [(x, side*1.5) for x in (2, 4, 6, 8) for side in (-1, 1)]

    def test_straight_corridor_has_centered_monotonic_gates(self):
        result = self.detector.detect(**circle_scan(self.straight))
        self.assertTrue(result.valid)
        self.assertTrue(result.corridor_valid)
        self.assertGreaterEqual(len(result.gates), 3)
        self.assertTrue(all(abs(g.y_m) < 0.12 for g in result.gates))
        self.assertEqual(sorted(g.x_m for g in result.gates), [g.x_m for g in result.gates])
        self.assertTrue(all(2.5 < g.width_m < 3.3 for g in result.gates))

    def test_curve_centers_follow_bend(self):
        centers = [(x, 0.045*(x-2)**2 + side*1.5)
                   for x in (2, 4, 6, 8) for side in (-1, 1)]
        result = self.detector.detect(**circle_scan(centers))
        self.assertTrue(result.corridor_valid)
        self.assertGreater(result.gates[-1].y_m, result.gates[0].y_m + 0.5)

    def test_boundaries_do_not_require_opposite_vehicle_y_signs(self):
        centers = [(x, 1.8+side*1.5) for x in (2, 4, 6) for side in (-1, 1)]
        result = self.detector.detect(**circle_scan(centers))
        self.assertTrue(result.corridor_valid)
        self.assertTrue(any(p.side == 'right' and p.y_m > 0 for p in result.candidates))

    def test_one_side_is_not_completed_corridor(self):
        result = self.detector.detect(**circle_scan([(x, 1.5) for x in (2, 4, 6, 8)]))
        self.assertTrue(result.valid)
        self.assertFalse(result.corridor_valid)
        self.assertEqual(result.confidence, 0)
        self.assertTrue(all(p.side == 'unknown' for p in result.candidates))

    def test_single_gate_is_not_enough_for_corridor(self):
        result = self.detector.detect(**circle_scan([(2, -1.5), (2, 1.5)]))
        self.assertEqual(len(result.gates), 1)
        self.assertFalse(result.corridor_valid)

    def test_no_returns_is_valid_observation_without_corridor(self):
        result = self.detector.detect(**circle_scan([]))
        self.assertTrue(result.valid)
        self.assertFalse(result.corridor_valid)
        self.assertEqual(result.reason, 'no_candidates')

    def test_large_contiguous_wall_is_not_a_cone(self):
        result = self.detector.detect(**circle_scan([], wall=True))
        self.assertFalse(result.corridor_valid)
        self.assertEqual(len(result.candidates), 0)

    def test_corridor_with_background_wall(self):
        result = self.detector.detect(**circle_scan(self.straight, wall=True))
        self.assertTrue(result.corridor_valid)
        self.assertTrue(all(abs(g.y_m) < 0.15 for g in result.gates))

    def test_invalid_and_out_of_range_measurements_are_filtered(self):
        config = ConeConfig()
        points = scan_points([math.inf, math.nan, -1, 0, 0.1, 40, 3],
                             -0.3, 0.1, 0.15, 35, config)
        self.assertEqual(len(points), 1)
        self.assertEqual(points[0][0], 6)

    def test_angle_direction_and_mount_offset(self):
        config = ConeConfig(lidar_forward_offset_m=0.3, lidar_left_offset_m=0.2)
        points = scan_points([2, math.inf], math.pi/6, 0.1, 0.15, 35, config)
        self.assertAlmostEqual(points[0][1], math.sqrt(3)+0.3)
        self.assertAlmostEqual(points[0][2], 1.2)
        flipped = scan_points([2, math.inf], math.pi/6, 0.1, 0.15, 35,
                              replace(config, scan_angle_sign=-1.0))
        self.assertAlmostEqual(flipped[0][2], -0.8)

    def test_negative_angle_increment_has_same_geometry(self):
        scan = circle_scan(self.straight)
        original = self.detector.detect(**scan)
        scan.update(ranges=list(reversed(scan['ranges'])), angle_min=math.pi/2,
                    angle_increment=-math.pi/120)
        reversed_result = self.detector.detect(**scan)
        self.assertEqual(len(original.gates), len(reversed_result.gates))
        for a, b in zip(original.gates, reversed_result.gates):
            self.assertAlmostEqual(a.x_m, b.x_m)
            self.assertAlmostEqual(a.y_m, b.y_m)

    def test_single_beam_candidate_survives_with_low_quality(self):
        scan = circle_scan([])
        scan['ranges'][60] = 3.0
        result = self.detector.detect(**scan)
        self.assertEqual(len(result.candidates), 1)
        self.assertEqual(result.candidates[0].point_count, 1)
        self.assertEqual(result.candidates[0].quality, 0.55)
        self.assertFalse(result.corridor_valid)

    def test_nonfinite_metadata_is_invalid(self):
        for field, value in [('angle_increment', 0), ('angle_min', math.nan),
                             ('range_max', math.inf), ('range_min', -1)]:
            with self.subTest(field=field):
                scan = circle_scan(self.straight)
                scan[field] = value
                result = self.detector.detect(**scan)
                self.assertFalse(result.valid)
                self.assertFalse(result.corridor_valid)

    def test_truncated_scan_is_invalid(self):
        scan = circle_scan([])
        scan['ranges'] = [3.0]
        self.assertFalse(self.detector.detect(**scan).valid)

    def test_payload_preserves_sensor_time_and_does_not_contain_driving_decisions(self):
        scan = circle_scan(self.straight)
        result = self.detector.detect(**scan)
        payload = json.loads(encode_observation(result, self.detector.config))
        self.assertEqual(payload['stamp'], {'sec': 12, 'nanosec': 345_678_901})
        self.assertEqual(payload['source_frame_id'], 'laser')
        self.assertEqual(payload['axes'], 'x_forward_y_left')
        self.assertEqual(payload['schema'], 'orda.cone_observations')
        for name in ('steering_command', 'active', 'completed', 'target_speed_mps'):
            self.assertNotIn(name, payload)

    def test_no_last_good_corridor_is_reused_on_detection_loss(self):
        self.assertTrue(self.detector.detect(**circle_scan(self.straight)).corridor_valid)
        empty = self.detector.detect(**circle_scan([]))
        self.assertEqual(empty.gates, ())
        self.assertFalse(empty.corridor_valid)

    def test_invalid_timestamp_is_rejected(self):
        for stamp in (-1, 1.5, True, 2**31*10**9):
            scan = circle_scan([])
            scan['stamp_ns'] = stamp
            with self.subTest(stamp=stamp), self.assertRaises(ValueError):
                self.detector.detect(**scan)

    def test_gate_ids_are_unique_and_side_labels_consistent(self):
        result = self.detector.detect(**circle_scan(self.straight))
        ids = [i for gate in result.gates for i in (gate.left_id, gate.right_id)]
        self.assertEqual(len(ids), len(set(ids)))
        lookup = {p.id: p for p in result.candidates}
        for gate in result.gates:
            self.assertEqual(lookup[gate.left_id].side, 'left')
            self.assertEqual(lookup[gate.right_id].side, 'right')

    def test_configuration_rejects_invalid_geometry(self):
        for changes in ({'min_points': 1.5}, {'scan_angle_sign': 0},
                        {'expected_width_m': 9}, {'cluster_gap_m': math.nan},
                        {'max_candidates': 100}, {'min_width_m': 0}):
            with self.subTest(changes=changes), self.assertRaises(ValueError):
                ConeConfig(**changes)

    def test_wide_staggered_corridor_from_real_run_scale(self):
        centers = [(x, 3.0) for x in (2, 5, 8)] + [(x, -3.0) for x in (3, 6, 9)]
        result = self.detector.detect(**circle_scan(centers, radius=.30))
        self.assertTrue(result.corridor_valid)
        self.assertGreaterEqual(len(result.gates), 2)
        self.assertTrue(all(5 < g.width_m < 7.5 for g in result.gates))

    def test_near_isolated_pair_does_not_hide_continuous_corridor(self):
        positions = [(.6, 3.9), (.6, -3.9), (2,3), (2,-3), (4,3), (4,-3), (6,3), (6,-3)]
        candidates = tuple(ConeCandidate(i,x,y,3,.4,.75) for i,(x,y) in enumerate(positions))
        gates = _corridor(candidates, ConeConfig())
        self.assertEqual(len(gates), 3)
        self.assertTrue(all(abs(g.width_m-6.0)<.01 for g in gates))

    def test_stream_rejects_duplicate_and_reversed_sensor_times(self):
        stream = ConeStream()
        scan = circle_scan(self.straight)
        self.assertIsNotNone(stream.process(**scan))
        self.assertIsNone(stream.process(**scan))
        self.assertIsNone(stream.process(**dict(scan, stamp_ns=scan['stamp_ns']-1)))
        self.assertIsNotNone(stream.process(**dict(scan, stamp_ns=scan['stamp_ns']+1)))

    def test_stream_does_not_reuse_geometry_for_new_invalid_or_empty_scan(self):
        stream = ConeStream()
        scan = circle_scan(self.straight)
        self.assertTrue(stream.process(**scan).corridor_valid)
        invalid = stream.process(**dict(scan, stamp_ns=scan['stamp_ns']+1, angle_increment=0))
        self.assertFalse(invalid.valid)
        empty = circle_scan([])
        empty['stamp_ns'] = scan['stamp_ns']+2
        result = stream.process(**empty)
        self.assertTrue(result.valid)
        self.assertFalse(result.corridor_valid)
        self.assertEqual(result.gates, ())


if __name__ == '__main__':
    unittest.main()
