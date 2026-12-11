from dataclasses import replace
import math
from types import SimpleNamespace
import unittest

from hanyang_autonomy.cone_control import ConeMeasurement, MainConeController
from hanyang_autonomy.cone_detection import ConeConfig, ConeDetector, encode_observation
from hanyang_autonomy.cone_preview import demo_scan
from hanyang_autonomy.cone_speed import (
    braking_speed, corridor_obstacle_distance, plan_speed, pursuit_curvature, pursuit_target,
)
from hanyang_autonomy.decision import MainConfig


def measurement(centers, confidence=1.0, width=6.0):
    return ConeMeasurement(10**9, True, confidence, tuple(centers), True,
                           gate_widths=(width,)*len(centers))


class AdaptiveConeTests(unittest.TestCase):
    def setUp(self):
        self.config = MainConfig(cone_adaptive_enabled=True, cone_input_mode='observations',
                                 cone_speed_mps=80/3.6, max_speed_mps=80/3.6)
        self.straight = measurement(((2,0),(6,0),(10,0),(16,0),(24,0),(32,0)))

    def test_full_vehicle_speed_requires_long_clear_path_and_braking_budget(self):
        config = replace(self.config, cone_braking_mps2=10., cone_reaction_time_sec=.15)
        plan = plan_speed(self.straight, config, 20.)
        self.assertAlmostEqual(plan.speed_limit_mps, 80/3.6)
        self.assertGreater(plan_speed(self.straight,self.config,20.).speed_limit_mps, 10.)

    def test_chord_curvature_ignores_centimetre_gate_noise_but_keeps_real_bends(self):
        # Straight corridor, gates 1.5 m apart with +-8 cm centre noise (run 150654 shape).
        noisy = measurement([(2+1.5*i, 0.08*(-1)**i) for i in range(9)])
        config = replace(self.config, cone_lateral_accel_mps2=5.)
        adjacent = plan_speed(noisy, config, 5.)
        chord = plan_speed(noisy, replace(config, cone_curvature_min_chord_m=3.), 5.)
        self.assertEqual(adjacent.reason, 'upcoming_curvature')
        self.assertLess(adjacent.speed_limit_mps, 6.)
        self.assertGreater(chord.speed_limit_mps, 1.5*adjacent.speed_limit_mps)
        # A real 6 m radius bend still limits the speed.
        bend = measurement([(6*math.sin(a/6), 6-6*math.cos(a/6)) for a in (2,3.5,5,6.5,8,9.5)])
        tight = plan_speed(bend, replace(config, cone_curvature_min_chord_m=3.), 5.)
        self.assertLess(tight.speed_limit_mps, math.sqrt(5.*6)+0.5)

    def test_lidar_steering_turns_away_from_a_cone_on_the_driven_line(self):
        from hanyang_autonomy.cone_speed import lidar_steering
        config = replace(self.config, cone_clear_path_enabled=True, cone_steer_half_width_m=0.95)
        rows = [(x, y) for x in range(2, 14, 2) for y in (3.5, -3.5)]
        # Centred in a straight corridor: keep the pursuit command.
        command, _, clearance, free = lidar_steering(rows, 0.0, config, 8.0)
        self.assertEqual(command, 0.0)
        self.assertGreater(clearance, 1.0)
        self.assertGreaterEqual(free, 25.0)
        # A cone 0.5 m left of the line 4 m ahead (run 153021): steer right even though the
        # gate pursuit asks for a left turn.
        command, _, clearance, _ = lidar_steering(rows + [(4.0, 0.5)], -30.0, config, 5.0)
        self.assertGreater(command, 0.0)
        self.assertGreaterEqual(clearance, 0.0)

    def test_stage_cap_still_limits_large_requested_cruise(self):
        plan = plan_speed(self.straight, replace(self.config,max_speed_mps=2.), 1.)
        self.assertEqual(plan.speed_limit_mps, 2.)

    def test_short_horizon_keeps_braking_inside_measured_distance(self):
        short = measurement(((2,0),(5,0)))
        plan = plan_speed(short,self.config,6.)
        v = plan.speed_limit_mps
        stopping = v*self.config.cone_reaction_time_sec + max(0.,v*v-.35**2)/(2*self.config.cone_braking_mps2)
        self.assertLessEqual(stopping, 5.-self.config.cone_horizon_margin_m+1e-9)
        self.assertLess(v, plan_speed(self.straight,self.config,6.).speed_limit_mps)
        # Raising exit cruise must never remove the unknown-horizon braking bound.
        fast_exit=replace(self.config,cone_tail_speed_mps=80/3.6,cone_merge_speed_mps=80/3.6)
        self.assertAlmostEqual(plan_speed(short,fast_exit,6.).speed_limit_mps,v)

    def test_preview_brakes_before_current_lookahead_reaches_bend(self):
        bend = measurement(((2,0),(6,0),(9,3),(10,8),(11,12)))
        self.assertEqual(pursuit_curvature(pursuit_target(bend.centers,4.)),0.)
        plan = plan_speed(bend,self.config,0.)
        self.assertLess(plan.speed_limit_mps, plan_speed(self.straight,self.config,0.).speed_limit_mps)
        self.assertEqual(plan.reason, 'upcoming_curvature')

    def test_lateral_acceleration_bound_and_left_right_symmetry(self):
        curve = measurement(((2,.5),(4,2),(6,4)))
        mirrored = measurement(tuple((x,-y) for x,y in curve.centers))
        plan = plan_speed(curve,self.config,2.)
        other = plan_speed(mirrored,self.config,2.)
        k = abs(pursuit_curvature(pursuit_target(curve.centers,plan.lookahead_m)))
        self.assertLessEqual(plan.speed_limit_mps**2*k, self.config.cone_lateral_accel_mps2+1e-9)
        self.assertAlmostEqual(plan.speed_limit_mps, other.speed_limit_mps)

    def test_lookahead_scales_with_speed_and_stays_on_measured_polyline(self):
        slow = plan_speed(self.straight,self.config,0.)
        fast = plan_speed(self.straight,self.config,10.)
        self.assertGreater(fast.lookahead_m,slow.lookahead_m)
        self.assertEqual(pursuit_target(((2,0),(2,3)),4.),(2.,2.))
        self.assertEqual(pursuit_target(((2,0),(2,3)),20.),(2,3))

    def test_obstacle_braking_and_age_reduce_speed(self):
        clear = plan_speed(self.straight,self.config,8.)
        obstacle = plan_speed(self.straight,self.config,8.,obstacle_m=6.)
        stale = plan_speed(self.straight,self.config,8.,age_sec=.4,obstacle_m=6.)
        self.assertLess(obstacle.speed_limit_mps,clear.speed_limit_mps)
        self.assertLess(stale.speed_limit_mps,obstacle.speed_limit_mps)
        self.assertEqual(obstacle.reason,'path_obstacle')
        self.assertEqual(plan_speed(self.straight,self.config,8.,obstacle_m=1.).speed_limit_mps,0.)

    def test_width_and_confidence_do_not_allow_blind_acceleration(self):
        narrow = replace(self.straight,gate_widths=(1.8,)*6)
        self.assertEqual(plan_speed(narrow,self.config,0.).speed_limit_mps,0.)
        low = replace(self.straight,confidence=self.config.min_confidence)
        self.assertLess(plan_speed(low,self.config,0.).speed_limit_mps,
                        plan_speed(self.straight,self.config,0.).speed_limit_mps)

    def test_raw_scan_checks_curved_corridor_not_only_straight_ahead_sector(self):
        point = (4.,2.)
        scan = SimpleNamespace(ranges=[math.hypot(*point)],angle_min=math.atan2(point[1],point[0]),
                               angle_increment=.01,range_min=.15,range_max=35.)
        centers = ((2.,0.),(5.,3.),(8.,6.))
        distance = corridor_obstacle_distance(scan,centers,.5,(0.,0.,1.))
        self.assertTrue(math.isfinite(distance))
        self.assertGreater(distance,3.)
        scan.ranges=[7.]
        scan.angle_min=math.pi/2
        self.assertTrue(math.isinf(corridor_obstacle_distance(scan,centers,.5,(0.,0.,1.))))
        self.assertEqual(corridor_obstacle_distance(None,centers,.5,(0.,0.,1.)),0.)

    def test_adaptive_controller_requires_raw_scan_and_preserves_stamp(self):
        data=demo_scan('straight')
        observation=ConeDetector().detect(**data)
        control=MainConeController(replace(self.config,max_speed_mps=2.))
        control.update(encode_observation(observation,ConeConfig()),10.,observation.stamp_ns)
        self.assertEqual(control.driving_result(10.,observation.stamp_ns,1.).speed_limit_mps,0.)
        scan=SimpleNamespace(**{k:v for k,v in data.items() if k!='stamp_ns'})
        result=control.driving_result(10.,observation.stamp_ns,1.,scan)
        self.assertEqual(result.stamp_ns,observation.stamp_ns)
        self.assertGreater(result.speed_limit_mps,0.)
        self.assertLessEqual(result.speed_limit_mps,2.)
        self.assertFalse(control.driving_result(10.6,observation.stamp_ns,1.,scan).valid)

    def test_configuration_rejects_impossible_or_ambiguous_limits(self):
        for changes in ({'cone_adaptive_enabled':1},{'cone_braking_mps2':20.1},
                        {'cone_lateral_accel_mps2':0.},{'cone_lookahead_max_m':3.},
                        {'cone_full_speed_confidence':.4}):
            with self.subTest(changes=changes),self.assertRaises(ValueError):
                replace(self.config,**changes)
        self.assertEqual(braking_speed(-1.,0.,6.,.2),0.)


if __name__ == '__main__':
    unittest.main()
