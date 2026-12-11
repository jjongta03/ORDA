import math
import unittest
import time
from unittest.mock import patch
import numpy as np

from hanyang_autonomy.fast.entry_time import rollout_times,optimize_entry_time
from hanyang_autonomy.fast.entry_path import gate_curve


class EntryTimeTest(unittest.TestCase):
    def test_near_gate_keeps_following_without_a_new_time_search(self):
        from hanyang_autonomy.fast.entry_path import OutsideEntry
        from hanyang_autonomy.lane.cone_entry import EntryConfig
        entry=OutsideEntry(EntryConfig(speed_mps=14.,turn_speed_mps=14.))
        left,right=(5.,3.),(5.,-3.)
        entry.phase='TURN_IN'
        entry.observe_cones(1,[left,right])
        entry.track=dict(L=left,R=right,stamp=1,misses=0)
        with patch('hanyang_autonomy.fast.entry_path.optimize_entry_time') as search:
            command=entry.gap_steering(14.,1)
        search.assert_not_called()
        self.assertTrue(math.isfinite(command))
        self.assertEqual(entry.cfg.turn_speed_mps,14.)

    def test_selected_shape_can_be_reused_between_identical_scan_stamps(self):
        from hanyang_autonomy.fast.entry_path import OutsideEntry
        from hanyang_autonomy.lane.cone_entry import EntryConfig
        entry=OutsideEntry(EntryConfig(speed_mps=14.,turn_speed_mps=14.))
        left,right=(12.,9.5),(17.8,6.7)
        entry.phase='TURN_IN'
        entry.observe_cones(1,[left,right])
        entry.track=dict(L=left,R=right,stamp=1,misses=0)
        entry.time_scan=1
        entry.time_parameters=(1.,1.,0.)
        for _ in range(2):
            command=entry.gap_steering(14.,1)
            self.assertTrue(math.isfinite(command))
            self.assertTrue(-100.<=command<=100.)
            self.assertTrue(entry.path)

    def test_final_command_feedback_is_used_instead_of_guarded_request(self):
        from hanyang_autonomy.fast.entry_path import OutsideEntry
        from hanyang_autonomy.lane.cone_entry import EntryConfig
        entry=OutsideEntry(EntryConfig())
        entry.observe_command(-25.)
        entry.on_applied_steering(-100.)
        self.assertEqual(entry.last_steer,-25.)

    def test_stale_command_feedback_does_not_renew_itself(self):
        from hanyang_autonomy.fast.entry_path import OutsideEntry
        from hanyang_autonomy.lane.cone_entry import EntryConfig
        entry=OutsideEntry(EntryConfig())
        entry.observe_command(-25.)
        entry.command_at=time.monotonic()-.3
        original=entry.command_at
        entry.on_applied_steering(-100.)
        self.assertEqual(entry.last_steer,-100.)
        self.assertEqual(entry.command_at,original)

    def kwargs(self):
        return dict(speed=14.,initial_steering=0.,wheelbase=2.5,max_angle=.55,
            yaw_gain=.5,steering_rate=180.,lookahead=7.5,half_width=1.,margin=.8)

    def test_straight_time_matches_distance_over_fixed_speed(self):
        path=np.column_stack([np.linspace(0.,15.,25),np.zeros(25)])
        result=rollout_times([path],(15.,3.),(15.,-3.),[],**self.kwargs())
        self.assertAlmostEqual(result[0],14./14.,delta=.051)

    def test_batched_delays_match_independent_rollouts(self):
        path=np.column_stack([np.linspace(0.,15.,25),np.zeros(25)])
        a=rollout_times([path],(15.,3.),(15.,-3.),[],delay_steps=1,**self.kwargs())
        b=rollout_times([path],(15.,3.),(15.,-3.),[],delay_steps=2,**self.kwargs())
        both=rollout_times([path,path],(15.,3.),(15.,-3.),[],delay_steps=[1,2],**self.kwargs())
        np.testing.assert_allclose(both,np.r_[a,b])

    def test_obstacle_in_swept_body_rejects_fast_path(self):
        path=np.column_stack([np.linspace(0.,15.,25),np.zeros(25)])
        result=rollout_times([path],(15.,3.),(15.,-3.),[(5.,0.)],**self.kwargs())
        self.assertTrue(math.isinf(result[0]))

    def test_search_compares_time_and_does_not_add_speed_limits(self):
        left,right=(12.,9.5),(17.8,6.7)
        result=optimize_entry_time(left,right,gate_curve(left,right),[left,right],
            start_curvature=0.,**self.kwargs())
        self.assertEqual(result.diagnostics['objective'],'predicted_gate_entry_seconds')
        self.assertEqual(result.diagnostics['speed_mps'],14.)
        if result.points and result.diagnostics['baseline_feasible']:
            self.assertLess(result.diagnostics['predicted_seconds'],result.diagnostics['baseline_seconds'])
        self.assertNotIn('speed_limit_mps',result.diagnostics)
