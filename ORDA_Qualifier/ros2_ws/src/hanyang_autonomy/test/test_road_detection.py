import json,math,unittest
from pathlib import Path
import cv2
import numpy as np
from hanyang_autonomy.road_detection import detect_road,decode_road,road_payload,RoadObservation,road_target,RoadDetector

class RoadDetectionTests(unittest.TestCase):
    def image(self,yellow=True):
        image=np.full((360,640,3),35,np.uint8)
        if yellow:
            # Project a straight center marking 1.2m left of the vehicle.
            f=180/math.tan(math.radians(62)/2)
            for x in np.arange(3.,22.,.03):
                u=round(320-f*1.2/(x-1.35));v=round(180+f*1.18/(x-1.35))
                if 2<u<638 and 192<v<358:image[v-1:v+2,u-1:u+2]=(255,200,0)
        return image
    def test_realistic_projection_recovers_lane_and_fresh_stamp(self):
        value=detect_road(self.image(),12345)
        self.assertTrue(value.valid);self.assertTrue(value.aligned)
        self.assertEqual(value.stamp_ns,12345)
        self.assertAlmostEqual(value.center[1],1.2,delta=.2)
        self.assertGreater(value.tangent[0],.98)
        target,_=road_target(value)
        self.assertAlmostEqual(target[1],0.,delta=.2)
        self.assertEqual(decode_road(road_payload(value)),value)
    def test_dark_road_without_markings_does_not_invent_lane(self):
        self.assertFalse(detect_road(self.image(False),1).valid)
    def test_visible_cross_road_is_not_lane_alignment(self):
        value=RoadObservation(1,True,.8,(10.,0.),(0.,1.),0.,False)
        self.assertFalse(decode_road(road_payload(value)).aligned)
    def test_malformed_road_observation_rejected(self):
        with self.assertRaises(ValueError):decode_road(road_payload(RoadObservation(1,tangent=(0.,0.))))
        for payload in ('[]','['*1500+']'*1500):
            with self.assertRaises(ValueError):decode_road(payload)
        data=json.loads(road_payload(RoadObservation(1)))
        data['schema_version']=True
        with self.assertRaises(ValueError):decode_road(json.dumps(data))

    def test_clipped_dash_uses_independently_observed_road_edge(self):
        path=Path(__file__).parent/'data/merge_clipped_dash.png'
        rgb=cv2.cvtColor(cv2.imread(str(path)),cv2.COLOR_BGR2RGB)
        value=detect_road(rgb,123)
        self.assertTrue(value.valid)
        self.assertEqual(value.reason,'road_edge_with_marking')
        self.assertFalse(value.aligned)
        self.assertGreater(value.tangent[1],.8)

    def test_edge_only_requires_measured_width_and_current_asphalt_support(self):
        folder=Path(__file__).parent/'data'
        def load(name):return cv2.cvtColor(cv2.imread(str(folder/name)),cv2.COLOR_BGR2RGB)
        detector=RoadDetector();rgb=load('merge_edge_only.png')
        self.assertFalse(detector.detect(rgb,1).valid)
        for i in range(3):
            self.assertTrue(detector.detect(load(f'merge_width_{i}.png'),i+2).valid)
        value=detector.detect(rgb,10)
        self.assertTrue(value.valid)
        self.assertEqual(value.reason,'calibrated_road_edge')
        self.assertFalse(value.aligned)
        self.assertGreater(value.near_road_fraction,.9)

    def test_learned_width_alone_cannot_create_a_lane_on_blank_image(self):
        detector=RoadDetector();detector.width_samples=[3.,3.,3.]
        self.assertFalse(detector.detect(self.image(False),1).valid)
