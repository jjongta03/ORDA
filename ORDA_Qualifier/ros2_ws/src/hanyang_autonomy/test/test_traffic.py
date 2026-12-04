from dataclasses import replace
import json
import unittest

from hanyang_autonomy.decision import DecisionEngine, MainConfig, Mode
from hanyang_autonomy.protocol import DrivingResult, PerceptionResult
from hanyang_autonomy.traffic import (
    SignalBox, SignalFrame, TrafficConfig, TrafficController, TrafficDecision, decode_signal_frame,
)


class TrafficTests(unittest.TestCase):
    def setUp(self):
        self.config = TrafficConfig()
        self.controller = TrafficController(self.config)
        self.stamp_ns = 10_000_000_000

    def frame(self, size=0.08, color='red', x=0.67, objects=None, step=0.1, valid=True):
        self.stamp_ns += round(step * 1e9)
        if objects is None:
            objects = (SignalBox(0.95,
                       ((x-0.03)*640, (0.4-size/2)*360, (x+0.03)*640, (0.4+size/2)*360), color),)
        frame = SignalFrame(self.stamp_ns, valid, 640, 360, tuple(objects))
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
            frame = SignalFrame(millis*1_000_000, True, 640, 360,
                                   (SignalBox(1.0, box, 'red'),))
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

    def test_stale_boxes_hold_only_an_approached_light(self):
        self.frame(0.08)
        self.assertIsNone(self.controller.stale_decision())          # far tracking only
        self.frame(0.16)
        self.assertTrue(self.controller.stale_decision().hold)       # approaching
        self.frame(0.24)
        for _ in range(4):
            self.frame(0.24, 'green')
        self.assertEqual(self.controller.decision.phase, 'GREEN')
        self.assertIsNone(self.controller.stale_decision())          # released light

    def test_stale_frame_after_green_does_not_latch_signal_wait(self):
        engine = DecisionEngine(MainConfig())
        self.frame(0.24)
        for _ in range(4):
            self.frame(0.24, 'green')
        for traffic in (self.controller.decision, self.controller.stale_decision(), None):
            stamp = self.stamp_ns
            engine.update('lane', DrivingResult(stamp, True, 0, 1), stamp / 1e9, stamp)
            engine.update('perception', PerceptionResult(stamp, True, True, False, 'none'), stamp / 1e9, stamp)
            self.assertEqual(engine.decide(stamp / 1e9, stamp, traffic=traffic).mode, Mode.LANE)
            self.stamp_ns += 100_000_000

    def test_brake_lead_advances_command_without_changing_goal(self):
        config = replace(self.config, traffic_brake_lead_ratio=0.02)
        self.controller = TrafficController(config)
        self.assertTrue(self.frame(0.225)[1].hold)
        self.assertEqual(config.traffic_target_height_ratio, 0.238994)

    def test_raw_detections_drive_existing_main_engine(self):
        engine = DecisionEngine(MainConfig())
        for size, expected in ((0.08, Mode.LANE), (0.16, Mode.LANE), (0.24, Mode.SIGNAL_WAIT)):
            frame, decision = self.frame(size)
            now = frame.stamp_ns / 1e9
            engine.update('lane', DrivingResult(frame.stamp_ns, True, 0, 1), now, frame.stamp_ns)
            engine.update('perception', PerceptionResult(frame.stamp_ns, True, True, False, 'red'), now, frame.stamp_ns)
            result = engine.decide(now, frame.stamp_ns, traffic=decision)
            self.assertEqual(result.mode, expected)
            if size == 0.16:
                self.assertLessEqual(result.target_speed_mps, self.config.traffic_approach_speed_mps)

    def test_external_stop_is_preserved_with_green_overlay(self):
        engine = DecisionEngine(MainConfig())
        stamp = self.stamp_ns
        engine.update('lane', DrivingResult(stamp, True, 0, 1), 100, stamp)
        base = PerceptionResult(stamp, True, True, True, 'none')
        engine.update('perception', base, 100, stamp)
        result = engine.decide(100, stamp, traffic=TrafficDecision('GREEN', 'green', 0.24))
        self.assertEqual(result.mode, Mode.SAFE_STOP)
        self.assertEqual(engine.samples['perception'].value, base)

    def test_missing_base_perception_is_not_fabricated(self):
        engine = DecisionEngine(MainConfig())
        stamp = self.stamp_ns
        engine.update('lane', DrivingResult(stamp, True, 0, 1), 100, stamp)
        result = engine.decide(100, stamp, traffic=TrafficDecision('GREEN', 'green', 0.24))
        self.assertEqual(result.reason, 'perception_missing')

    def test_barrier_finish_and_speed_limit_are_preserved(self):
        engine = DecisionEngine(MainConfig())
        stamp = self.stamp_ns
        engine.update('lane', DrivingResult(stamp, True, 0, 1), 100, stamp)
        base = PerceptionResult(stamp, True, True, False, 'none', speed_limit_mps=0.1)
        engine.update('perception', base, 100, stamp)
        traffic = TrafficDecision('APPROACH', 'red', 0.18, 0.4)
        self.assertEqual(engine.decide(100, stamp, traffic=traffic).target_speed_mps, 0.1)
        engine.update('perception', replace(base, barrier_state='closed', barrier_in_path=True), 100, stamp)
        self.assertEqual(engine.decide(100, stamp, traffic=traffic).mode, Mode.BARRIER_WAIT)
        engine.update('perception', replace(base, finish_confirmed=True), 100, stamp)
        self.assertEqual(engine.decide(100, stamp, traffic=traffic).mode, Mode.FINISHED)
        self.assertTrue(engine.samples['perception'].value.finish_confirmed)

    def test_original_start_permission_is_required(self):
        engine = DecisionEngine(MainConfig())
        stamp = self.stamp_ns
        engine.update('perception', PerceptionResult(stamp, True, False, False, 'none'), 100, stamp)
        result = engine.decide(100, stamp, traffic=TrafficDecision('GREEN', 'green', 0.24))
        self.assertEqual(result.mode, Mode.WAIT)

    def test_invalid_thresholds_rejected(self):
        for changes in ({'traffic_target_height_ratio': 0.1}, {'traffic_brake_lead_ratio': 0.2},
                        {'traffic_green_hold_sec': 0}, {'traffic_roi_right': 0.1}):
            with self.subTest(changes=changes), self.assertRaises(ValueError):
                TrafficConfig(**changes)


class DetectionProtocolTests(unittest.TestCase):
    def payload(self):
        return dict(schema_version=1, valid=True, stamp=dict(sec=10, nanosec=0),
                    image_width=640, image_height=360, objects=[dict(
                        label='traffic_light', confidence=0.9,
                        xyxy=[400,100,440,186], signal_color='red')])

    def test_current_object_node_contract(self):
        result = decode_signal_frame(json.dumps(self.payload()))
        self.assertEqual(result.stamp_ns, 10_000_000_000)
        self.assertEqual(result.objects[0].xyxy, (400,100,440,186))

    def test_invalid_geometry_rejected(self):
        for box in ([440,100,400,186], [400,100,440,400], [True,100,440,186], [400,100,440]):
            payload = self.payload()
            payload['objects'][0]['xyxy'] = box
            with self.subTest(box=box), self.assertRaises(ValueError):
                decode_signal_frame(json.dumps(payload))


if __name__ == '__main__':
    unittest.main()
