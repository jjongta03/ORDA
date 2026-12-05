from dataclasses import replace
import math
from types import SimpleNamespace
import unittest

from hanyang_autonomy.protocol import DrivingResult,PerceptionResult,SIM_FORWARD_SPEED_MPS
from hanyang_autonomy.decision import MainConfig,CommandLimiter,Decision,DecisionEngine,Mode
from hanyang_autonomy.cone_control import MainConeController,ConeMeasurement
from hanyang_autonomy.cone_detection import ConeConfig,ConeDetector,encode_observation
from hanyang_autonomy.cone_preview import demo_scan
from hanyang_autonomy.cone_transition import ConeTransition
from hanyang_autonomy.road_detection import RoadObservation


def clear_scan():
    return SimpleNamespace(ranges=[math.inf]*121,angle_min=-math.pi/2,
                           angle_increment=math.pi/120,range_min=.15,range_max=35.)


class SimulatorDynamicsTests(unittest.TestCase):
    def setUp(self):
        # Deliberately tiny legacy settings prove they cannot silently bind.
        self.config=MainConfig(cone_use_simulator_dynamics=True,cone_input_mode='observations',
            max_speed_mps=.1,cone_speed_mps=.1,max_acceleration_mps2=.01,
            max_steering_rate_per_sec=.01,curve_speed_reduction=1.)

    def test_cone_command_is_not_acceleration_or_steering_rate_limited(self):
        limiter=CommandLimiter(self.config)
        self.assertEqual(limiter.apply(Decision(Mode.CONE,SIM_FORWARD_SPEED_MPS,100.),0.),
                         (SIM_FORWARD_SPEED_MPS,100.))
        self.assertEqual(limiter.apply(Decision(Mode.CONE,SIM_FORWARD_SPEED_MPS,-100.),.01),
                         (SIM_FORWARD_SPEED_MPS,-100.))
        self.assertEqual(limiter.apply(Decision(Mode.CONE,100.,200.),.02),
                         (SIM_FORWARD_SPEED_MPS,100.))
        self.assertEqual(limiter.apply(Decision(Mode.SAFE_STOP),.03),(0.,0.))

    def test_existing_lane_controller_limits_are_unchanged(self):
        limiter=CommandLimiter(self.config)
        limiter.apply(Decision(Mode.LANE,1.,100.),0.)
        speed,steer=limiter.apply(Decision(Mode.LANE,1.,100.),.05)
        self.assertAlmostEqual(speed,.0005)
        self.assertAlmostEqual(steer,.0005)

    def test_main_uses_official_target_but_keeps_external_stop_limit(self):
        c=replace(self.config,initial_drive_mode='cone',require_start_signal=False)
        engine=DecisionEngine(c);stamp=10**9
        engine.update('perception',PerceptionResult(stamp,True,True,False,'none'),1.,stamp)
        engine.update('cone',DrivingResult(stamp,True,90.,.9,active=True),1.,stamp)
        self.assertEqual(engine.decide(1.,stamp).target_speed_mps,SIM_FORWARD_SPEED_MPS)
        engine.update('perception',PerceptionResult(stamp+1,True,True,False,'none',speed_limit_mps=0.),1.,stamp+1)
        self.assertEqual(engine.decide(1.,stamp+1).target_speed_mps,0.)

    def test_curved_short_path_does_not_create_a_speed_cap(self):
        controller=MainConeController(self.config)
        controller.measurement=ConeMeasurement(10**9,True,.55,((.6,-.57),(3.,-.6),(6.,-.4)),True)
        controller.received_at=1.
        result=controller.driving_result(1.,10**9,20.,clear_scan())
        self.assertTrue(result.valid)
        self.assertEqual(result.speed_limit_mps,SIM_FORWARD_SPEED_MPS)
        self.assertEqual(controller.speed_plan.reason,'simulator_dynamics')

    def test_path_obstacle_or_missing_scan_stops_without_a_braking_model(self):
        controller=MainConeController(self.config)
        observation=ConeDetector().detect(**demo_scan('straight'))
        controller.update(encode_observation(observation,ConeConfig()),1.,observation.stamp_ns)
        scan=clear_scan();scan.ranges[60]=4.
        self.assertEqual(controller.driving_result(1.,observation.stamp_ns,20.,scan).speed_limit_mps,SIM_FORWARD_SPEED_MPS)
        scan.ranges[60]=.5
        self.assertEqual(controller.driving_result(1.,observation.stamp_ns,20.,scan).speed_limit_mps,0.)
        self.assertEqual(controller.driving_result(1.,observation.stamp_ns,20.,None).speed_limit_mps,0.)
        self.assertFalse(controller.driving_result(1.6,observation.stamp_ns,20.,clear_scan()).valid)

    def test_tail_and_merge_ignore_legacy_cruise_and_handoff_speed_settings(self):
        route=ConeTransition(self.config)
        route.measurement=ConeMeasurement(10**9,False,0.,(),True)
        route.pair=((1.,3.),(1.,-3.))
        route.phase='TAIL'
        self.assertEqual(route.exit_speed_limit(100.,20.,1.,10**9,clear_scan()),SIM_FORWARD_SPEED_MPS)
        route.phase='MERGE'
        route.road=RoadObservation(10**9,True,.9,(8.,0.),(0.,1.),1.,False)
        route.entry_distance=0.;route.merge_distance=3.49
        self.assertEqual(route.exit_speed_limit(100.,20.,1.,10**9,clear_scan()),SIM_FORWARD_SPEED_MPS)
        self.assertEqual(route.exit_speed_limit(0.,20.,1.,10**9,None),0.)

    def test_simulator_and_adaptive_speed_modes_are_explicitly_exclusive(self):
        with self.assertRaises(ValueError):replace(self.config,cone_adaptive_enabled=True)
        with self.assertRaises(ValueError):MainConfig(cone_use_simulator_dynamics='true')


if __name__=='__main__':unittest.main()
