import json,math,unittest
from types import SimpleNamespace
from dataclasses import replace
from hanyang_autonomy.cone_control import ConeMeasurement
from hanyang_autonomy.cone_transition import ConeTransition,merge_steering
from hanyang_autonomy.road_detection import RoadObservation,road_payload
from hanyang_autonomy.decision import MainConfig

PAIR=((1.,3.),(1.3,-3.))
def measurement(stamp,full=False,pair=PAIR,scan_valid=True):
    candidates=tuple((i,*point,.9) for i,point in enumerate(pair)) if pair else ()
    return ConeMeasurement(stamp,full,.8 if full else 0.,((1.,0.),(4.,0.)) if full else (),scan_valid,candidates,(pair,) if full else ())

class ConeTransitionTests(unittest.TestCase):
    def setUp(self):self.route=ConeTransition(MainConfig(cone_input_mode='observations'))
    def test_new_activation_clears_previous_handoff_without_reusing_completion(self):
        self.route.observe(measurement(10**9,True),1.,0.,0.)
        self.route.phase='HANDOFF';self.route.completed=True
        self.route.entry_distance=4.;self.route.merge_distance=8.
        self.route.disarm();self.route.activate(2.)
        self.assertEqual(self.route.phase,'TRACK')
        self.assertFalse(self.route.completed)
        self.assertEqual(self.route.merge_distance,0.)
        self.assertIsNone(self.route.entry_distance)
        self.assertIsNone(self.route.step(2.,10**9,0.))
    def adaptive_merge(self):
        route=ConeTransition(MainConfig(cone_input_mode='observations',cone_adaptive_enabled=True,
                                       cone_tail_speed_mps=1.,cone_merge_speed_mps=1.))
        route.observe(measurement(10**9,True),1.,0.,0.)
        route.activate(1.)
        route.phase='MERGE';route.merge_at=1.
        route.road=RoadObservation(10**9,True,.9,(8.,0.),(0.,1.),0.,False)
        return route,SimpleNamespace(ranges=[float('inf')]*121,angle_min=-math.pi/2,
                                     angle_increment=math.pi/120,range_min=.15,range_max=35.)
    def test_adaptive_exit_can_exceed_old_cap_with_fresh_clear_measurements(self):
        route,scan=self.adaptive_merge()
        self.assertEqual(route.exit_speed_limit(0.,1.,1.,10**9,scan),1.)
        self.assertEqual(route.exit_speed_limit(0.,1.,1.,10**9,None),0.)
    def test_adaptive_exit_slows_near_handoff_and_stops_for_raw_obstacle(self):
        route,scan=self.adaptive_merge()
        route.entry_distance=0.;route.merge_distance=3.49
        limit=route.exit_speed_limit(0.,1.,1.,10**9,scan)
        self.assertGreaterEqual(limit,.35)
        self.assertLess(limit,1.)
        scan.ranges[60]=1.
        self.assertEqual(route.exit_speed_limit(0.,1.,1.,10**9,scan),0.)
    def test_adaptive_exit_curvature_and_visibility_bound_fast_request(self):
        route,scan=self.adaptive_merge()
        route.config=replace(route.config,cone_merge_speed_mps=8.)
        limit=route.exit_speed_limit(100.,1.,1.,10**9,scan)
        k=math.tan(.55)/2.5
        self.assertLessEqual(limit**2*k,3.+1e-9)
        route.road=replace(route.road,center=(1.,0.))
        self.assertEqual(route.exit_speed_limit(0.,1.,1.,10**9,scan),0.)
    def road(self,now,aligned=False):
        stamp=round(now*1e9)
        value=RoadObservation(stamp,True,.9,(0.,-1.2) if aligned else (8.,0.),(1.,0.) if aligned else (0.,1.),1. if aligned else 0.,aligned)
        self.route.observe_road(road_payload(value),now,stamp)
    def test_one_gate_cannot_start_or_complete_a_section(self):
        self.route.observe(measurement(10**9),1.,0.,0.)
        self.route.activate(1.)
        for i in range(6):
            now=1.+i*.1;self.road(now)
        self.assertIsNone(self.route.step(1.5,1500000000,0.))
        self.assertFalse(self.route.completed)
    def test_fresh_matched_tail_is_drivable_but_missing_cones_are_not(self):
        self.route.observe(measurement(10**9,True),1.,0.,0.)
        self.route.activate(1.)
        self.route.observe(measurement(1100000000),1.1,0.,0.)
        result=self.route.step(1.1,1100000000,0.)
        self.assertTrue(result.valid);self.assertFalse(result.completed)
        self.assertEqual(result.speed_limit_mps,.35)
        self.route.observe(measurement(1200000000,pair=()),1.2,0.,0.)
        self.assertIsNone(self.route.step(1.2,1200000000,0.))
        self.assertFalse(self.route.completed)
    def test_tail_requires_matching_observed_boundaries(self):
        self.route.observe(measurement(10**9,True),1.,0.,0.);self.route.activate(1.)
        wrong=((4.,3.),(4.,-3.))
        self.route.observe(measurement(1100000000,pair=wrong),1.1,0.,0.)
        self.assertIsNone(self.route.step(1.1,1100000000,0.))
    def test_exit_requires_asphalt_advance_but_not_lane_alignment(self):
        self.route.observe(measurement(10**9,True),1.,0.,0.);self.route.activate(1.)
        self.route.distance=7.
        for i in range(6):
            now=1.1+i*.1;stamp=round(now*1e9)
            self.road(now)
            self.route.observe(measurement(stamp),now,0.,0.)
            result=self.route.step(now,stamp,0.)
        self.assertEqual(self.route.phase,'MERGE')
        self.assertTrue(result.valid);self.assertFalse(result.completed)
        self.assertIsNone(self.route.step(2.3,2300000000,0.))
        for i in range(6):
            now=2.4+i*.1;stamp=round(now*1e9)
            road=RoadObservation(stamp,True,.9,(2.6,-1.5),(.5,math.sqrt(.75)),1.,False)
            self.route.observe_road(road_payload(road),now,stamp)
            self.route.observe(measurement(stamp,pair=()),now,0.,0.)
            result=self.route.step(now,stamp,0.)
        self.assertFalse(result.completed)
        self.assertIsNotNone(self.route.entry_distance)
        self.route.merge_distance=self.route.entry_distance+3.6
        self.assertGreaterEqual(self.route.merge_distance,self.route.gate_clear_distance)
        now=3.;stamp=3*10**9
        road=RoadObservation(stamp,True,.9,(2.6,-1.5),(.5,math.sqrt(.75)),1.,False)
        self.route.observe_road(road_payload(road),now,stamp)
        self.route.observe(measurement(stamp,pair=()),now,0.,0.)
        result=self.route.step(now,stamp,0.)
        self.assertTrue(result.completed);self.assertEqual(self.route.phase,'HANDOFF')
        self.assertFalse(road.aligned)
    def test_invalid_scan_cannot_trigger_merge(self):
        self.route.observe(measurement(10**9,True),1.,0.,0.);self.route.activate(1.)
        self.route.distance=7.
        for i in range(6):
            now=1.1+i*.1;stamp=round(now*1e9);self.road(now)
            self.route.observe(measurement(stamp,scan_valid=False),now,0.,0.)
            self.assertIsNone(self.route.step(now,stamp,0.))
        self.assertNotEqual(self.route.phase,'MERGE')
    def test_disappearing_cones_and_visible_distant_road_are_not_completion(self):
        self.route.observe(measurement(10**9,True,pair=((5.,3.),(5.,-3.))),1.,0.,0.)
        self.route.activate(1.);self.route.distance=8.
        for i in range(6):
            now=1.1+i*.1;stamp=round(now*1e9);self.road(now)
            self.route.observe(measurement(stamp,pair=()),now,0.,0.)
            self.assertIsNone(self.route.step(now,stamp,0.))
        self.assertFalse(self.route.completed);self.assertNotEqual(self.route.phase,'MERGE')
    def test_merge_has_a_distance_and_time_budget(self):
        self.route.activate(1.);self.route.phase='MERGE';self.route.merge_at=1.
        self.route.measurement=measurement(100*10**9)
        self.assertIsNone(self.route.step(100.,100*10**9,0.))
        self.assertTrue(self.route.failed)

    def test_road_capture_turns_before_crossing_the_lane(self):
        road=RoadObservation(1,True,.9,(6.,0.),(0.,1.),1.,False)
        steering=merge_steering(road,(.8,.6),self.route.config)
        self.assertLess(steering,-50.)
        right=RoadObservation(1,True,.9,(6.,0.),(0.,-1.),1.,False)
        self.assertGreater(merge_steering(right,(.8,-.6),self.route.config),50.)

    def test_camera_direction_cannot_reverse_due_to_accumulated_motion_model(self):
        route=self.route;route.activate(1.);route.phase='MERGE';route.merge_at=1.
        route.road_direction=(.5,math.sqrt(.75))
        # A drifting motion estimate points backward. The latest camera still
        # sees the same road direction and must remain the orientation source.
        route.heading=(-1.,0.)
        for i in range(6):
            now=1.1+i*.1;stamp=round(now*1e9)
            value=RoadObservation(stamp,True,.9,(2.6,-1.5),(.5,math.sqrt(.75)),1.,False)
            route.observe_road(road_payload(value),now,stamp)
            route.observe(measurement(stamp,pair=()),now,0.,0.)
            result=route.step(now,stamp,0.)
        self.assertTrue(result.valid)
        self.assertLess(result.steering_command,0.)
        self.assertEqual(route.reason,'cone_exit_merge')
