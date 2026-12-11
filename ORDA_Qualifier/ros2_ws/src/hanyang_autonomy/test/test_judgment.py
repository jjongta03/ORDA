import json
import math
import unittest

from hanyang_autonomy.judgment import (
    Box, DetectionFrame, JudgeConfig, PerceptionJudge, decode_detections, path_blocked,
)
from hanyang_autonomy.protocol import decode_perception_result, encode_result

W, H = 640, 360
GATE = Box('finish_line', 0.9, (0, 280, 640, 360))          # dataset: width ~1.0, center y ~0.87


def frame(stamp_s, *boxes, valid=True):
    return DetectionFrame(round(stamp_s * 1e9), valid, W, H, tuple(boxes))


class JudgmentTest(unittest.TestCase):
    def setUp(self):
        self.judge = PerceptionJudge(JudgeConfig())

    def update(self, stamp_s, *boxes, valid=True, scan_offset=0.0, blocked=False):
        stamp_ns = round(stamp_s * 1e9)
        return self.judge.update(frame(stamp_s, *boxes, valid=valid),
                                 stamp_ns + round(scan_offset * 1e9), blocked)

    def test_decode_keeps_only_judged_labels(self):
        payload = json.dumps({
            'schema_version': 1, 'valid': True, 'stamp': {'sec': 3, 'nanosec': 5},
            'frame_id': 'camera', 'image_width': W, 'image_height': H,
            'objects': [
                {'label': 'person', 'confidence': 0.99, 'xyxy': [300, 100, 340, 300]},
                {'label': 'vehicle', 'confidence': 0.99, 'xyxy': [200, 150, 440, 300], 'first_car': True},
                {'label': 'finish_line', 'confidence': 0.8, 'xyxy': [0, 300, 640, 360]},
            ]})
        decoded = decode_detections(payload)
        self.assertEqual(decoded.stamp_ns, 3_000_000_005)
        self.assertEqual([b.label for b in decoded.objects], ['person', 'finish_line'])
        for broken in ('[]', '{"schema_version": 2}', payload.replace('"valid": true', '"valid": 1')):
            with self.assertRaises(ValueError):
                decode_detections(broken)

    def test_valid_frame_allows_start_and_leaves_signals_to_traffic(self):
        result = self.update(1.0, Box('person', 0.99, (0, 100, 60, 320)))    # on the roadside
        self.assertTrue(result.valid)
        self.assertTrue(result.start_allowed)
        self.assertFalse(result.stop_required)
        self.assertEqual(result.traffic_signal, 'none')
        self.assertIsNone(result.speed_limit_mps)
        self.assertEqual(decode_perception_result(encode_result(result)), result)

    def test_person_in_path_caps_speed_and_stops_only_when_close(self):
        def judge(box, t):
            return self.update(t, Box('person', 0.9, box))
        crossing = judge((175, 40, 268, 330), 1.0)       # run 220905: crosswalk ~2.8 m ahead, ~1 m left
        self.assertFalse(crossing.stop_required)
        self.assertIsNone(crossing.speed_limit_mps)
        overlap = self.update(1.05, Box('person', 0.9, (175, 40, 320, 330)),
                              Box('person', 0.9, (285, 40, 321, 330)))
        self.assertTrue(overlap.stop_required)
        side = judge((0, 40, 55, 325), 1.1)              # same frame: ~2.8 m left, beside the lane
        self.assertFalse(side.stop_required)
        self.assertIsNone(side.speed_limit_mps)
        far = judge((300, 150, 330, 200), 1.2)           # feet ~21 m ahead in the lane
        self.assertFalse(far.stop_required)
        self.assertAlmostEqual(far.speed_limit_mps, 14.1, delta=0.3)   # can still stop 3 m short
        nearer = judge((300, 150, 330, 230), 1.3)        # ~8.4 m ahead
        self.assertLess(nearer.speed_limit_mps, far.speed_limit_mps)
        self.assertIsNone(judge((300, 40, 330, 175), 1.4).speed_limit_mps)   # feet above horizon
        wall = judge((0, 0, 165, 360), 1.5)              # run 225217: building wall boxed as a person
        self.assertFalse(wall.stop_required)
        self.assertIsNone(wall.speed_limit_mps)
        tiny = judge((300, 220, 306, 232), 1.6)          # 12 px tall at ~8 m: not a person's size
        self.assertIsNone(tiny.speed_limit_mps)
        # ~20 m ahead, 3.5 m to the side (about to cross): outside 2.2 m but inside the grown band
        crossing_far = judge((362, 180, 388, 201), 1.7)
        self.assertIsNotNone(crossing_far.speed_limit_mps)
        self.assertLess(crossing_far.speed_limit_mps, 15.0)

    def test_missing_detection_or_scan_is_invalid(self):
        self.assertFalse(self.update(1.0, valid=False).valid)
        self.assertFalse(self.update(2.0, scan_offset=-0.6).valid)
        result = self.judge.update(frame(3.0), None)
        self.assertFalse(result.valid or result.start_allowed)

    def test_old_or_repeated_frame_is_ignored(self):
        self.assertIsNotNone(self.update(2.0))
        self.assertIsNone(self.update(2.0))
        self.assertIsNone(self.update(1.0))

    def test_lidar_blocks_only_the_forward_corridor(self):
        config = JudgeConfig()

        def blocked(points):
            ranges = [math.inf] * 121
            for angle_deg, distance in points:
                ranges[round((angle_deg + 90) / 1.5)] = distance
            return path_blocked(config, ranges, -math.pi / 2, math.radians(1.5), 0.15, 35.0)

        self.assertTrue(blocked([(0, 2.0), (1.5, 2.0)]))
        self.assertFalse(blocked([(0, 2.0)]))                       # one point is noise
        self.assertFalse(blocked([(0, 3.5), (1.5, 3.5)]))           # beyond stop distance
        self.assertFalse(blocked([(45, 2.0), (46.5, 2.0)]))         # beside the corridor
        self.assertFalse(blocked([(0, 0.1), (1.5, 0.1)]))           # below range_min
        result = self.update(1.0, blocked=True)
        self.assertTrue(result.valid)
        self.assertTrue(result.stop_required)

    def test_finish_after_second_return_to_start_gate(self):
        t = 0.0

        def run(seconds, *boxes):
            nonlocal t
            result = None
            for _ in range(round(seconds * 10)):
                t += 0.1
                result = self.update(t, *boxes)
            return result

        self.assertFalse(run(1.0, GATE).finish_confirmed)          # starting on the gate is not a lap
        run(10.0)
        self.assertFalse(run(5.0, GATE).finish_confirmed)          # lap 1 (waits at the light)
        self.assertEqual(self.judge.laps, 1)
        run(2.0)
        run(1.0, GATE)                                              # short gap is the same visit
        self.assertEqual(self.judge.laps, 1)
        run(10.0)
        self.assertFalse(run(0.1, GATE).finish_confirmed)          # needs two frames
        self.assertTrue(run(0.1, GATE).finish_confirmed)
        self.assertEqual(self.judge.laps, 2)
        self.assertTrue(run(10.0).finish_confirmed)                # latched

    def test_start_before_the_gate_does_not_count_the_start_pass(self):
        t = 0.0

        def run(seconds, *boxes):
            nonlocal t
            for _ in range(round(seconds * 10)):
                t += 0.1
                self.update(t, *boxes)

        run(8.0)                      # waiting behind the gate longer than gate_rearm_sec
        run(1.0, GATE)                # driving through the start gate
        self.assertEqual(self.judge.laps, 0)
        run(10.0)
        run(1.0, GATE)
        self.assertEqual(self.judge.laps, 1)
        self.assertFalse(self.judge.finished)

    def test_far_or_narrow_finish_line_is_not_the_gate(self):
        far = Box('finish_line', 0.9, (180, 190, 460, 200))
        t = 0.0
        for boxes in ([], [far]):
            for _ in range(200):
                t += 0.1
                self.update(t, *boxes)
        self.assertEqual(self.judge.laps, 0)

    def test_barrier_in_path_only_when_closed_box_spans_center(self):
        side = Box('barrier_closed', 0.9, (0, 160, 240, 240))     # dataset lap 1: left of the road
        ahead = Box('barrier_closed', 0.9, (150, 160, 500, 200))
        opened = Box('barrier_open', 0.9, (280, 60, 290, 200))
        result = self.update(1.0, side)
        self.assertEqual((result.barrier_state, result.barrier_in_path), ('closed', False))
        roadside = Box('barrier_closed', 0.64, (107, 179, 352, 238))  # run 133141: along the left edge
        result = self.update(1.5, roadside)
        self.assertEqual((result.barrier_state, result.barrier_in_path), ('closed', False))
        result = self.update(2.0, ahead, opened)
        self.assertEqual((result.barrier_state, result.barrier_in_path), ('closed', True))
        result = self.update(3.0, opened)
        self.assertEqual((result.barrier_state, result.barrier_in_path), ('open', False))
        result = self.update(4.0, Box('barrier_closed', 0.3, (150, 160, 500, 200)))
        self.assertEqual(result.barrier_state, 'none')             # low confidence ignored

    def test_config_validation(self):
        for bad in ({'finish_lap_count': 0}, {'finish_lap_count': 1.5},
                    {'stop_distance_m': math.nan}, {'gate_min_width_ratio': 1.2}):
            with self.assertRaises(ValueError):
                JudgeConfig(**bad)


if __name__ == '__main__':
    unittest.main()
