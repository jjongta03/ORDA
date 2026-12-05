from dataclasses import replace
import math
import unittest
import json
from pathlib import Path
from types import SimpleNamespace
from hanyang_autonomy.cone_virtual_lane import VirtualLaneTracker, VirtualLane
from hanyang_autonomy.cone_control import ConeMeasurement,MainConeController
from hanyang_autonomy.decision import MainConfig


def scene(a=0.,b=0.,c=0.,stamp=10**9,valid=True,stagger=False):
    candidates=[];boundaries=[];centers=[]
    for i,x in enumerate((2.,5.,8.,11.)):
        y=a+b*x+c*x*x;s=b+2*c*x;norm=math.hypot(1,s)
        pair=((x-3*s/norm,y+3/norm),(x+3*s/norm,y-3/norm))
        boundaries.append(pair);centers.append((x,y))
        for side,p in enumerate(pair):
            if stagger and side:
                z=x+.7; yy=a+b*z+c*z*z; ss=b+2*c*z; nn=math.hypot(1,ss)
                p=(z+3*ss/nn,yy-3/nn)
            candidates.append((2*i+side,*p,.9))
    return ConeMeasurement(stamp,valid,.9,tuple(centers),True,
        tuple(candidates),tuple(boundaries),tuple(6. for _ in centers))


class VirtualLaneTests(unittest.TestCase):
    def setUp(self):
        self.cfg=MainConfig(cone_input_mode='observations',cone_virtual_lane_enabled=True,
                            cone_use_simulator_dynamics=True,cone_lookahead_gain_sec=.25,cone_lookahead_max_m=12.)

    def test_staggered_boundaries_recover_curve_without_forcing_vehicle_origin(self):
        tracker=VirtualLaneTracker();fit=tracker.update(scene(.7,.06,.015,stagger=True),0.,0.,self.cfg)
        self.assertTrue(fit.valid)
        for x in (2.,5.,8.):self.assertAlmostEqual(fit.y(x),.7+.06*x+.015*x*x,delta=.2)
        self.assertGreater(fit.y(0),.4)

    def test_heading_and_offset_sign_match_lane_controller_coordinates(self):
        left=VirtualLane(True,(.5,.1,0.),12.,.9)
        right=VirtualLane(True,(-.5,-.1,0.),12.,.9)
        self.assertLess(left.steering(15.,self.cfg)[0],0.)
        self.assertGreater(right.steering(15.,self.cfg)[0],0.)
        # Explicitly retain heading feedback even where lateral error is zero.
        fit=VirtualLane(True,(-.4,.1,0.),12.,.9)
        self.assertAlmostEqual(fit.steering(0.,self.cfg)[0],-30*math.atan(.1))

    def test_fresh_boundaries_bridge_missing_discrete_gate_chain(self):
        t=VirtualLaneTracker();t.update(scene(),0.,0.,self.cfg)
        m=replace(scene(stamp=1100000000,valid=False),centers=(),boundaries=(),gate_widths=())
        self.assertTrue(t.update(m,0.,0.,self.cfg).valid)

    def test_empty_one_sided_or_single_pair_never_drives_on_prediction_alone(self):
        for mode in ('empty','one_side','pair'):
            t=VirtualLaneTracker();t.update(scene(),0.,0.,self.cfg)
            m=scene(stamp=1100000000,valid=False)
            candidates=() if mode=='empty' else m.candidates[::2] if mode=='one_side' else m.candidates[:2]
            m=replace(m,candidates=candidates,centers=(),boundaries=(),gate_widths=())
            self.assertFalse(t.update(m,15.,0.,self.cfg).valid,mode)

    def test_outlier_cannot_pull_curve_to_another_corridor(self):
        t=VirtualLaneTracker();m=scene(.3,.02,.01)
        m=replace(m,candidates=m.candidates+((99,6.,20.,.9),(100,7.,-18.,.9)))
        fit=t.update(m,0.,0.,self.cfg)
        self.assertTrue(fit.valid)
        self.assertAlmostEqual(fit.y(5.),.65,delta=.15)

    def test_duplicate_and_sensor_gap_do_not_renew_old_curve(self):
        t=VirtualLaneTracker();m=scene();first=t.update(m,0.,0.,self.cfg)
        self.assertIs(t.update(m,20.,100.,self.cfg),first)
        bad=replace(m,stamp_ns=2*10**9,valid=False,centers=(),candidates=())
        self.assertFalse(t.update(bad,0.,0.,self.cfg).valid)
        self.assertIsNone(t.state)

    def test_full_speed_has_no_curvature_or_acceleration_cap_and_obstacle_still_stops(self):
        from hanyang_autonomy.cone_detection import ConeConfig,ConeDetector,encode_observation
        from hanyang_autonomy.cone_preview import demo_scan
        cfg=replace(self.cfg,max_speed_mps=.01,max_acceleration_mps2=.001)
        controller=MainConeController(cfg)
        obs=ConeDetector().detect(**demo_scan('straight'))
        controller.update(encode_observation(obs,ConeConfig()),1.,obs.stamp_ns)
        scan=SimpleNamespace(ranges=[math.inf]*121,angle_min=-math.pi/2,angle_increment=math.pi/120,range_min=.15,range_max=35.)
        result=controller.driving_result(1.,obs.stamp_ns,20.,scan)
        self.assertTrue(result.valid)
        self.assertEqual(result.speed_limit_mps,80/3.6)
        scan.ranges[60]=.5
        self.assertEqual(controller.driving_result(1.,obs.stamp_ns,20.,scan).speed_limit_mps,0.)
        self.assertFalse(controller.driving_result(1.6,obs.stamp_ns,20.,scan).valid)

    def test_legacy_message_mode_cannot_enable_virtual_lane(self):
        with self.assertRaises(ValueError):MainConfig(cone_virtual_lane_enabled=True)

    def test_failed_bag_first_dropout_keeps_fresh_two_sided_curve(self):
        from hanyang_autonomy.cone_control import decode_cone_observation
        fixture=json.loads((Path(__file__).parent/'data/cones_high_speed_dropout.json').read_text())
        tracker=VirtualLaneTracker();bridged=0
        for frame in fixture['frames']:
            m=decode_cone_observation(frame['payload'])
            fit=tracker.update(m,frame['speed'],frame['steering'],self.cfg)
            self.assertTrue(fit.valid,frame['t'])
            if not m.valid:
                self.assertGreaterEqual(fit.left_count,1)
                self.assertGreaterEqual(fit.right_count,1)
                bridged+=1
        self.assertEqual(bridged,2)


if __name__=='__main__':unittest.main()
