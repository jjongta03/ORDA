from dataclasses import replace
import json
import math
from pathlib import Path
import unittest

from hanyang_autonomy.cone_control import MainConeController,decode_cone_observation,pursuit_command
from hanyang_autonomy.cone_detection import ConeConfig,ConeDetector,encode_observation
from hanyang_autonomy.cone_preview import demo_scan
from hanyang_autonomy.decision import MainConfig


class ConeControlTests(unittest.TestCase):
    def setUp(self):
        self.scan=demo_scan('straight')
        self.result=ConeDetector().detect(**self.scan)
        self.payload=encode_observation(self.result,ConeConfig())
        self.config=MainConfig(cone_input_mode='observations')

    def test_pursuit_sign_and_clamping(self):
        self.assertLess(pursuit_command(((2,1),(5,1)),4,2.5,.55),0)
        self.assertGreater(pursuit_command(((2,-1),(5,-1)),4,2.5,.55),0)
        self.assertEqual(pursuit_command(((2,0),(5,0)),4,2.5,.55),0)
        self.assertLessEqual(abs(pursuit_command(((.2,8),(.3,9)),4,2.5,.55)),100)

    def test_sensor_stamp_freshness_and_no_duplicate_renewal(self):
        controller=MainConeController(self.config)
        stamp=self.result.stamp_ns
        self.assertTrue(controller.update(self.payload,10.,stamp))
        self.assertFalse(controller.update(self.payload,10.4,stamp))
        self.assertTrue(controller.driving_result(10.4,stamp).valid)
        self.assertFalse(controller.driving_result(10.6,stamp).valid)
        self.assertEqual(controller.problem(10.6,stamp),'cone_observation_timeout')

    def test_lost_corridor_never_completes_or_drives(self):
        controller=MainConeController(self.config)
        empty=ConeDetector().detect(**demo_scan('empty'))
        controller.update(encode_observation(empty,ConeConfig()),10.,empty.stamp_ns)
        result=controller.driving_result(10.,empty.stamp_ns)
        self.assertFalse(result.valid)
        self.assertFalse(result.active)
        self.assertFalse(result.completed)
        self.assertEqual(result.steering_command,0)

    def test_decoder_rejects_wrong_frame_nonfinite_geometry_and_reused_cones(self):
        good=json.loads(self.payload)
        variants=[{**good,'frame_id':'map'},{**good,'axes':'x_right_y_forward'},
                  {**good,'confidence':math.nan},{**good,'valid':'true'}]
        bad=json.loads(self.payload)
        bad['gates'][0]['x_m']=math.inf
        variants.append(bad)
        bad=json.loads(self.payload)
        bad['gates'][1]['left_id']=bad['gates'][0]['left_id']
        variants.append(bad)
        bad=json.loads(self.payload);bad['candidates']=[None];variants.append(bad)
        for payload in variants:
            with self.subTest(payload=payload),self.assertRaises(ValueError):
                decode_cone_observation(json.dumps(payload))

    def test_future_stamp_and_invalidated_data_stop(self):
        controller=MainConeController(self.config)
        with self.assertRaises(ValueError):
            controller.update(self.payload,10.,0)
        controller.update(self.payload,10.,self.result.stamp_ns)
        controller.invalidate()
        self.assertFalse(controller.driving_result(10.,self.result.stamp_ns).valid)

    def test_recorded_corridor_produces_bounded_main_command(self):
        fixture=json.loads((Path(__file__).parent/'data/cones_20261130.json').read_text())
        for frame in fixture['frames']:
            if not frame['expect_corridor']:
                continue
            scan=dict(frame['scan'])
            scan['ranges']=[math.inf if r is None else r for r in scan['ranges']]
            observation=ConeDetector().detect(**scan)
            controller=MainConeController(self.config)
            controller.update(encode_observation(observation,ConeConfig()),10.,observation.stamp_ns)
            output=controller.driving_result(10.,observation.stamp_ns)
            self.assertTrue(output.valid)
            self.assertTrue(math.isfinite(output.steering_command))
            self.assertLessEqual(abs(output.steering_command),100)

    def test_test_profile_requires_observations(self):
        with self.assertRaises(ValueError):
            MainConfig(cone_test_mode=True)
        self.assertTrue(replace(self.config,cone_test_mode=True).cone_test_mode)


if __name__=='__main__':
    unittest.main()
