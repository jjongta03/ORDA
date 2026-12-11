from dataclasses import replace
import json
import sys
import unittest

from hanyang_autonomy.decision import CommandLimiter, Decision, DecisionEngine, MainConfig, Mode
from hanyang_autonomy.protocol import (
    DrivingResult, PerceptionResult, decode_driving_result,
    decode_perception_result, encode_result,
)

STAMP = 10_000_000_000


class ArbitrationTests(unittest.TestCase):
    def setUp(self):
        self.engine = DecisionEngine(MainConfig())
        self.now = 100.0
        self.stamp = STAMP
        self.lane = DrivingResult(STAMP, True, 20.0, 0.9)
        self.cone = DrivingResult(STAMP, True, -30.0, 0.9, active=True)
        self.perception = PerceptionResult(STAMP, True, True, False, 'none')

    def feed(self, source, value, **changes):
        value = replace(value, stamp_ns=self.stamp, **changes)
        self.engine.update(source, value, self.now, self.stamp)

    def advance(self, seconds=0.1):
        self.now += seconds
        self.stamp += round(seconds * 1e9)

    def decision(self):
        return self.engine.decide(self.now, self.stamp)

    def ready(self):
        self.feed('lane', self.lane)
        self.feed('perception', self.perception)

    def test_no_inputs_and_missing_sensor_stop(self):
        self.assertEqual(self.decision().mode, Mode.SAFE_STOP)
        self.ready()
        decision = self.engine.decide(self.now, self.stamp, 'scan_timeout')
        self.assertEqual(decision.target_speed_mps, 0)
        self.assertEqual(decision.reason, 'scan_timeout')

    def test_start_wait_then_lane(self):
        self.feed('perception', self.perception, start_allowed=False)
        self.assertEqual(self.decision().mode, Mode.WAIT)
        self.advance()
        self.ready()
        self.assertEqual(self.decision().mode, Mode.LANE)
        self.advance()
        self.feed('perception', self.perception, start_allowed=False)
        self.assertEqual(self.decision().mode, Mode.LANE)

    def test_cone_takes_control_and_explicit_completion_returns_to_lane(self):
        self.ready()
        self.feed('cone', self.cone)
        self.assertEqual(self.decision().mode, Mode.CONE)
        self.assertEqual(self.decision().steering_command, -30)
        self.advance()
        self.feed('cone', self.cone, valid=False)
        self.assertEqual(self.decision().mode, Mode.SAFE_STOP)
        self.advance()
        self.feed('cone', self.cone, completed=True, active=False)
        self.assertEqual(self.decision().mode, Mode.LANE)
        self.advance()
        self.feed('cone', self.cone)
        self.assertEqual(self.decision().mode, Mode.LANE)

    def test_completion_without_lane_result_stops(self):
        self.feed('perception', self.perception)
        self.feed('cone', self.cone)
        self.decision()
        self.advance()
        self.feed('cone', self.cone, completed=True)
        self.assertEqual(self.decision().reason, 'lane_missing')

    def test_cone_withdrawal_stops_without_completing_section(self):
        self.ready()
        self.feed('cone', self.cone)
        self.assertEqual(self.decision().mode, Mode.CONE)
        self.advance()
        self.feed('cone', self.cone, active=False)
        self.assertEqual(self.decision().mode, Mode.SAFE_STOP)
        self.assertFalse(self.engine.cone_completed)
        self.assertEqual(self.engine.route_mode, Mode.CONE)

    def test_red_is_not_released_by_unknown_and_green_does_not_override_hazard(self):
        self.ready()
        self.feed('perception', self.perception, traffic_signal='red', stop_required=True)
        self.assertEqual(self.decision().mode, Mode.SAFE_STOP)
        self.advance()
        self.feed('perception', self.perception, traffic_signal='unknown')
        self.assertEqual(self.decision().mode, Mode.SIGNAL_WAIT)
        self.advance()
        self.feed('perception', self.perception, traffic_signal='green', stop_required=True)
        self.assertEqual(self.decision().mode, Mode.SAFE_STOP)
        self.advance()
        self.feed('perception', self.perception, traffic_signal='green')
        self.assertEqual(self.decision().mode, Mode.LANE)

    def test_barrier_open_needs_a_valid_cone_result_to_switch(self):
        self.ready()
        self.feed('perception', self.perception, barrier_state='closed', barrier_in_path=True)
        self.assertEqual(self.decision().mode, Mode.BARRIER_WAIT)
        self.advance()
        self.feed('perception', self.perception, barrier_state='none')
        self.assertEqual(self.decision().mode, Mode.BARRIER_WAIT)
        self.advance()
        self.feed('perception', self.perception, barrier_state='open')
        self.assertEqual(self.decision().mode, Mode.LANE)
        self.feed('cone', self.cone)
        self.assertEqual(self.decision().mode, Mode.CONE)

    def test_first_unknown_signal_requires_stop(self):
        self.ready()
        self.feed('perception', self.perception, traffic_signal='unknown')
        self.assertEqual(self.decision().mode, Mode.SIGNAL_WAIT)

    def test_finish_is_terminal_even_if_inputs_disappear(self):
        self.ready()
        self.decision()
        self.advance()
        self.feed('perception', self.perception, finish_confirmed=True)
        self.assertEqual(self.decision().mode, Mode.FINISHED)
        self.engine.invalidate('perception')
        self.advance(10)
        self.assertEqual(self.engine.decide(self.now, None, 'camera_missing').mode, Mode.FINISHED)

    def test_inactive_inputs_do_not_block_lane_but_perception_always_required(self):
        self.ready()
        self.assertEqual(self.decision().mode, Mode.LANE)
        self.engine.invalidate('perception')
        self.assertEqual(self.decision().mode, Mode.SAFE_STOP)

    def test_duplicates_and_out_of_order_cannot_extend_lifetime(self):
        self.ready()
        self.advance(0.4)
        self.engine.update('lane', self.lane, self.now, self.stamp)
        self.engine.update('lane', replace(self.lane, stamp_ns=STAMP-1), self.now, self.stamp)
        self.advance(0.2)
        self.feed('perception', self.perception)
        self.assertEqual(self.decision().reason, 'lane_timeout')

    def test_old_frame_and_future_unix_time_rejected(self):
        self.ready()
        self.advance(1)
        self.engine.update('lane', replace(self.lane, stamp_ns=STAMP+1), self.now, self.stamp)
        self.feed('perception', self.perception)
        self.assertEqual(self.decision().reason, 'lane_sensor_stamp_stale_or_future')
        with self.assertRaises(ValueError):
            self.engine.update('lane', replace(self.lane, stamp_ns=1_800_000_000_000_000_000),
                               self.now, self.stamp)
        self.feed('lane', self.lane)
        self.assertEqual(self.decision().mode, Mode.LANE)

    def test_invalid_message_cannot_refresh_duplicate_frame_lifetime(self):
        self.ready()
        self.now += 0.4
        self.stamp += 100_000_000
        self.engine.invalidate('lane')
        self.engine.update('lane', self.lane, self.now, self.stamp)
        self.now += 0.2
        self.stamp += 100_000_000
        self.feed('perception', self.perception)
        self.assertEqual(self.decision().mode, Mode.SAFE_STOP)
        self.assertEqual(self.decision().reason, 'lane_timeout')

    def test_invalid_message_cannot_allow_out_of_order_result(self):
        self.ready()
        self.engine.invalidate('lane')
        self.engine.update('lane', replace(self.lane, stamp_ns=STAMP-1), self.now, self.stamp)
        self.assertEqual(self.decision().mode, Mode.SAFE_STOP)

    def test_confidence_and_both_speed_caps(self):
        self.ready()
        self.feed('lane', self.lane, confidence=0.1)
        self.assertEqual(self.decision().mode, Mode.SAFE_STOP)
        self.feed('lane', self.lane, speed_limit_mps=0.3)
        self.feed('perception', self.perception, speed_limit_mps=0.2)
        self.assertEqual(self.decision().target_speed_mps, 0.2)

    def test_explicit_cone_start_and_bad_configuration(self):
        engine = DecisionEngine(MainConfig(initial_drive_mode='cone', require_start_signal=False))
        engine.update('perception', self.perception, self.now, self.stamp)
        self.assertEqual(engine.decide(self.now, self.stamp).reason, 'cone_missing')
        for changes in ({'initial_drive_mode': 'shortcut'}, {'max_speed_mps': float('nan')},
                        {'control_rate_hz': 0}, {'min_confidence': 1.1}):
            with self.subTest(changes=changes), self.assertRaises(ValueError):
                MainConfig(**changes)


class ProtocolTests(unittest.TestCase):
    def test_deep_json_is_rejected_as_a_validation_error(self):
        previous_limit = sys.getrecursionlimit()
        try:
            sys.setrecursionlimit(200)
            with self.assertRaises(ValueError):
                decode_driving_result('[' * 500 + ']' * 500)
        finally:
            sys.setrecursionlimit(previous_limit)

    def test_round_trip_for_team_results(self):
        driving = DrivingResult(STAMP, True, -100, 1, completed=True)
        perception = PerceptionResult(STAMP, True, True, False, 'green', barrier_state='open')
        self.assertEqual(decode_driving_result(encode_result(driving)), driving)
        self.assertEqual(decode_perception_result(encode_result(perception)), perception)

    def test_malformed_results_are_not_silently_used(self):
        good = json.loads(encode_result(DrivingResult(STAMP, True, 0, 1)))
        bad_values = [('valid', 'false'), ('steering_command', float('nan')),
                      ('steering_command', 101), ('confidence', -1),
                      ('speed_limit_mps', -1), ('schema_version', True),
                      ('stamp', {'sec': 10, 'nanosec': 1_000_000_000})]
        for field, value in bad_values:
            with self.subTest(field=field, value=value), self.assertRaises(ValueError):
                decode_driving_result(json.dumps({**good, field: value}))
        for payload in ('[]', 'null', '{', 'x' * 4097):
            with self.subTest(payload=payload[:20]), self.assertRaises(ValueError):
                decode_driving_result(payload)


class LimiterTests(unittest.TestCase):
    def test_acceleration_limited_but_hazard_stop_and_speed_cap_immediate(self):
        limiter = CommandLimiter(MainConfig())
        go = Decision(Mode.LANE, 1, 100)
        limiter.apply(go, 0)
        speed, steer = limiter.apply(go, 0.05)
        self.assertAlmostEqual(speed, 0.025)
        self.assertAlmostEqual(steer, 9)
        speed, _ = limiter.apply(Decision(Mode.LANE, 0.01, 0), 0.1)
        self.assertEqual(speed, 0.01)
        self.assertEqual(limiter.apply(Decision(Mode.SAFE_STOP), 0.15), (0, 0))
        speed, _ = limiter.apply(go, 100)
        self.assertLessEqual(speed, 0.05)

if __name__ == '__main__':
    unittest.main()
