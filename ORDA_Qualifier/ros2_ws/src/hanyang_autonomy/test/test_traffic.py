from dataclasses import replace
import json
import unittest

from hanyang_autonomy.decision import DecisionEngine, MainConfig, Mode
from hanyang_autonomy.protocol import (
    DetectedObject, DetectionFrame, DrivingResult, decode_detection_frame,
)
from hanyang_autonomy.traffic import TrafficController, interpret_detections


class TrafficTests(unittest.TestCase):
    def setUp(self):
        self.config = MainConfig()
        self.controller = TrafficController(self.config)
        self.stamp_ns = 10_000_000_000

    def frame(self, size=0.08, color='red', x=0.67, objects=None, step=0.1, valid=True):
        self.stamp_ns += round(step * 1e9)
        if objects is None:
            objects = (DetectedObject('traffic_light', 0.95,
                       ((x-0.03)*640, (0.4-size/2)*360, (x+0.03)*640, (0.4+size/2)*360), color),)
        frame = DetectionFrame(self.stamp_ns, valid, 640, 360, tuple(objects))
        return frame, self.controller.update(frame)

    def test_far_red_does_not_stop_or_slow(self):
        _, decision = self.frame(0.08)
        self.assertEqual(decision.phase, 'TRACKING')
        self.assertFalse(decision.hold)
        self.assertIsNone(decision.speed_limit_mps)

    def test_approach_then_stop_at_selected_image_ratio(self):
        _, first = self.frame(0.13)
        _, second = self.frame(0.18)
        _, stopped = self.frame(0.24)
        self.assertGreater(first.speed_limit_mps, second.speed_limit_mps)
        self.assertGreater(second.speed_limit_mps, 0)
        self.assertTrue(stopped.hold)
        self.assertEqual(stopped.speed_limit_mps, 0)

    def test_exact_selected_annotation_reaches_stop(self):
        self.frame(0.112309)
        self.frame(0.169811)
        self.assertTrue(self.frame(0.238994)[1].hold)

    def test_selected_recording_geometry_tracks_through_approach(self):
        records = (
            (17528, 0.581834, 0.442498, 0.031593, 0.112309),
            (18030, 0.617815, 0.419137, 0.043001, 0.169811),
            (18520, 0.655989, 0.395777, 0.059675, 0.221923),
            (19064, 0.668495, 0.384546, 0.064502, 0.238994),
        )
        phases = []
        for millis, cx, cy, width, height in records:
            box = ((cx-width/2)*640, (cy-height/2)*360,
                   (cx+width/2)*640, (cy+height/2)*360)
            frame = DetectionFrame(millis*1_000_000, True, 640, 360,
                                   (DetectedObject('traffic_light', 1.0, box, 'red'),))
            phases.append(self.controller.update(frame).phase)
        self.assertEqual(phases, ['TRACKING', 'APPROACH', 'APPROACH', 'HOLD'])

    def test_yellow_and_unknown_stop_near_target(self):
        for color in ('yellow', 'unknown'):
            with self.subTest(color=color):
                self.controller = TrafficController(self.config)
                self.assertTrue(self.frame(0.25, color)[1].hold)

    def test_green_must_persist_and_red_resets_confirmation(self):
        self.frame(0.24)
        self.assertTrue(self.frame(0.24, 'green')[1].hold)
        self.assertTrue(self.frame(0.24, 'green', step=0.2)[1].hold)
        self.frame(0.24, 'red')
        self.assertTrue(self.frame(0.24, 'green')[1].hold)
        released = self.frame(0.24, 'green', step=0.31)[1]
        self.assertFalse(released.hold)
        self.assertEqual(released.phase, 'GREEN')

    def test_duplicate_green_does_not_advance_confirmation(self):
        self.frame(0.24)
        frame, decision = self.frame(0.24, 'green')
        for _ in range(20):
            decision = self.controller.update(frame)
        self.assertTrue(decision.hold)

    def test_lost_target_holds_and_another_green_cannot_release(self):
        self.frame(0.18)
        self.assertTrue(self.frame(objects=[])[1].hold)
        self.assertTrue(self.frame(0.25, 'green', x=0.2, step=0.4)[1].hold)
        self.assertTrue(self.frame(0.25, 'green', step=0.1)[1].hold)
        self.assertFalse(self.frame(0.25, 'green', step=0.31)[1].hold)

    def test_stale_or_invalid_green_cannot_count_as_continuous(self):
        self.frame(0.24)
        self.frame(0.24, 'green')
        self.assertTrue(self.frame(0.24, 'green', step=0.7)[1].hold)
        self.frame(0.24, 'green', valid=False)
        self.assertTrue(self.frame(0.24, 'green', step=0.2)[1].hold)

    def test_far_disappearance_does_not_latch_stop(self):
        self.frame(0.07)
        self.assertFalse(self.frame(objects=[])[1].hold)

    def test_adjacent_green_cannot_release_stopped_target(self):
        self.frame(0.24)
        self.assertTrue(self.frame(0.24, 'green', x=0.75, step=0.4)[1].hold)
        self.assertTrue(self.frame(0.24, 'green', x=0.75, step=0.4)[1].hold)

    def test_brake_lead_advances_command_without_changing_goal(self):
        config = replace(self.config, traffic_brake_lead_ratio=0.02)
        self.controller = TrafficController(config)
        self.assertTrue(self.frame(0.225)[1].hold)
        self.assertEqual(config.traffic_target_height_ratio, 0.238994)

    def test_raw_detections_drive_existing_main_engine(self):
        engine = DecisionEngine(self.config)
        for size, expected in ((0.08, Mode.LANE), (0.16, Mode.LANE), (0.24, Mode.SIGNAL_WAIT)):
            frame, decision = self.frame(size)
            now = frame.stamp_ns / 1e9
            engine.update('lane', DrivingResult(frame.stamp_ns, True, 0, 1), now, frame.stamp_ns)
            engine.update('perception', interpret_detections(frame, decision), now, frame.stamp_ns)
            result = engine.decide(now, frame.stamp_ns)
            self.assertEqual(result.mode, expected)
            if size == 0.16:
                self.assertLessEqual(result.target_speed_mps, self.config.traffic_approach_speed_mps)

    def test_hazard_stop_overrides_confirmed_green(self):
        frame, traffic = self.frame(0.24, 'green')
        frame, traffic = self.frame(0.24, 'green', step=0.31)
        frame = replace(frame, objects=frame.objects + (DetectedObject('person', 0.9, (300,180,340,300)),))
        result = interpret_detections(frame, traffic)
        self.assertTrue(result.stop_required)
        self.assertFalse(result.start_allowed)

    def test_invalid_thresholds_rejected(self):
        for changes in ({'traffic_target_height_ratio': 0.1}, {'traffic_brake_lead_ratio': 0.2},
                        {'traffic_green_hold_sec': 0}, {'traffic_roi_right': 0.1},
                        {'perception_source': 'auto'}):
            with self.subTest(changes=changes), self.assertRaises(ValueError):
                MainConfig(**changes)


class DetectionProtocolTests(unittest.TestCase):
    def payload(self):
        return dict(schema_version=1, valid=True, stamp=dict(sec=10, nanosec=0),
                    image_width=640, image_height=360, objects=[dict(
                        label='traffic_light', confidence=0.9,
                        xyxy=[400,100,440,186], signal_color='red')])

    def test_current_object_node_contract(self):
        result = decode_detection_frame(json.dumps(self.payload()))
        self.assertEqual(result.stamp_ns, 10_000_000_000)
        self.assertEqual(result.objects[0].xyxy, (400,100,440,186))

    def test_invalid_geometry_rejected(self):
        for box in ([440,100,400,186], [400,100,440,400], [True,100,440,186], [400,100,440]):
            payload = self.payload()
            payload['objects'][0]['xyxy'] = box
            with self.subTest(box=box), self.assertRaises(ValueError):
                decode_detection_frame(json.dumps(payload))


if __name__ == '__main__':
    unittest.main()
