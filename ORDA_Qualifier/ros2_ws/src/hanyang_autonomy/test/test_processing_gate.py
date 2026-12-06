import json
import unittest
from hanyang_autonomy.processing_gate import ProcessingGate


def status(stamp=10**9, mode='CONE', route='CONE', phase='TRACK'):
    return json.dumps(dict(schema_version=1, sensor_stamp_ns=stamp, mode=mode,
                           route_mode=route, cone_phase=phase))


class ProcessingGateTests(unittest.TestCase):
    def test_lane_track_throttles_but_exit_and_abnormal_states_resume_immediately(self):
        for mode, phase in [('CONE', 'TAIL'), ('CONE', 'MERGE'), ('LANE', 'HANDOFF'),
                            ('SAFE_STOP', 'TRACK'), ('SIGNAL_WAIT', 'TRACK')]:
            gate = ProcessingGate('lane', True)
            gate.observe(status(), 1.)
            self.assertTrue(gate.allow(1.))
            self.assertFalse(gate.allow(1.01))
            gate.observe(status(10**9+1, mode=mode, phase=phase), 1.02)
            self.assertTrue(gate.allow(1.02), (mode, phase))

    def test_road_standby_reactivates_on_cone_entry_without_waiting_one_second(self):
        gate = ProcessingGate('road', True)
        gate.observe(status(mode='LANE', route='LANE'), 1.)
        self.assertTrue(gate.allow(1.))
        self.assertFalse(gate.allow(1.1))
        gate.observe(status(10**9+1), 1.11)
        self.assertTrue(gate.allow(1.11))

    def test_missing_corrupt_and_stale_status_restore_full_processing(self):
        for payload in ('{}', '[]', '{bad', status().replace('"TRACK"', '"INVALID"')):
            gate = ProcessingGate('lane', True)
            self.assertTrue(gate.allow(1.))
            gate.observe(status(), 1.01)
            self.assertFalse(gate.allow(1.01))
            gate.observe(payload, 1.02)
            self.assertTrue(gate.allow(1.02))
        gate = ProcessingGate('lane', True)
        gate.observe(status(), 1.)
        gate.allow(1.)
        self.assertTrue(gate.allow(1.251))

    def test_duplicate_cannot_extend_standby_permission(self):
        gate = ProcessingGate('lane', True)
        gate.observe(status(), 1.)
        self.assertFalse(gate.observe(status(), 1.2))
        self.assertEqual(gate.profile(1.251), 'active')

    def test_throttled_frames_are_not_reported_as_processed(self):
        gate = ProcessingGate('lane', True)
        for i in range(30):
            t=1.+i/30
            gate.observe(status(10**9+i), t)
            gate.allow(t)
        self.assertEqual(gate.processed, 8)
        self.assertEqual(gate.skipped, 22)
        gate.reset()
        self.assertTrue(gate.allow(2.))

    def test_disabled_schedule_preserves_legacy_processing_rates(self):
        gate = ProcessingGate('lane', False)
        gate.observe(status(), 1.)
        self.assertTrue(gate.allow(1.))
        self.assertTrue(gate.allow(1.001))
        with self.assertRaises(ValueError):
            ProcessingGate('road', True, standby_hz=0.)
