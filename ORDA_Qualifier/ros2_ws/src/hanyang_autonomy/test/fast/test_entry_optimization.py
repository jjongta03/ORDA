import math
import unittest

import numpy as np

from hanyang_autonomy.fast.entry_optimization import (
    arc_seed,clearance_to_returns,curvature,optimize_entry,racing_radius,smooth_arc_endpoints)
from hanyang_autonomy.fast.entry_path import gate_curve


class EntryOptimizationTest(unittest.TestCase):
    def test_gate_connection_releases_curvature_before_handoff(self):
        left,right=(12.,9.5),(17.8,6.7)
        arc,_=arc_seed(left,right,1.8)
        smooth=smooth_arc_endpoints(arc,left,right,0.)
        self.assertGreater(abs(curvature(arc)[-1]),.05)
        self.assertLess(abs(curvature(smooth)[-1]),.03)
        self.assertLess(abs(curvature(smooth)[0]),.03)

    def test_gate_prediction_uses_lidar_guarded_steering(self):
        from hanyang_autonomy.fast.entry_path import OutsideEntry
        from hanyang_autonomy.lane.cone_entry import EntryConfig
        entry=OutsideEntry(EntryConfig())
        entry.last_steer=-100.
        entry.on_applied_steering(-35.)
        self.assertEqual(entry.last_steer,-35.)
        self.assertGreater(entry.applied_curvature,0.)
        self.assertLess(entry.applied_curvature,.5*math.tan(.55)/2.5)

    def test_90_degree_formula_and_invalid_models(self):
        self.assertAlmostEqual(racing_radius(5.,9.,math.pi/2),5.+4.*(2.+math.sqrt(2.)))
        self.assertAlmostEqual(racing_radius(5.,9.,math.pi),9.)
        for args in ((5.,4.,1.),(-1.,4.,1.),(0.,4.,0.),(0.,4.,math.inf)):
            with self.assertRaises(ValueError):racing_radius(*args)

    def test_arc_seed_reaches_gate_with_explicit_virtual_corner_assumption(self):
        left,right=(12.,9.5),(17.8,6.7)
        path,info=arc_seed(left,right,1.8)
        self.assertIsNotNone(path)
        np.testing.assert_allclose(path[0],(0.,0.))
        np.testing.assert_allclose(path[-1],(14.9,8.1))
        self.assertEqual(info['inner_radius'],0.)
        self.assertEqual(info['model'],'sharp_virtual_corner')
        self.assertLessEqual(info['radius'],info['formula_radius'])

    def test_local_optimization_improves_curvature_and_retains_endpoint_headings(self):
        left,right=(12.,9.5),(17.8,6.7)
        result=optimize_entry(left,right,gate_curve(left,right),[left,right],
            half_width=1.,margin=.8,max_curvature=.123,iterations=15,budget_ms=100.)
        self.assertTrue(result.points)
        self.assertEqual(result.diagnostics['seed'],'arc_formula')
        self.assertLess(result.diagnostics['objective_after'],result.diagnostics['objective_before'])
        arc,_=arc_seed(left,right,1.8)
        initial=smooth_arc_endpoints(arc,left,right,0.)
        path=np.asarray(result.points)
        np.testing.assert_allclose(path[[0,1,2,-3,-2,-1]],initial[[0,1,2,-3,-2,-1]])
        self.assertLessEqual(np.max(abs(curvature(path))),.123001)
        self.assertGreaterEqual(clearance_to_returns(path,np.asarray([left,right])),1.8-1e-6)

    def test_collision_in_seed_is_rejected_instead_of_marked_optimized(self):
        left,right=(12.,9.5),(17.8,6.7)
        result=optimize_entry(left,right,gate_curve(left,right),[(0.,0.)],
            half_width=1.,margin=.8,max_curvature=.123)
        self.assertFalse(result.points)
        self.assertEqual(result.diagnostics['status'],'infeasible_seed')

    def test_narrow_or_reverse_gate_does_not_invent_an_arc(self):
        for left,right in (((5.,2.),(5.,-1.)),((3.,-3.),(8.,-5.))):
            path,info=arc_seed(left,right,1.8)
            self.assertIsNone(path)
