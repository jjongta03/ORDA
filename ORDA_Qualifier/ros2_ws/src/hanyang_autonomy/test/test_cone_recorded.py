"""Small sensor fixtures from the user's run. These are regression scenes, not a benchmark."""
import json
import math
from pathlib import Path
import unittest

from hanyang_autonomy.cone_detection import ConeDetector


class RecordedConeRegressionTests(unittest.TestCase):
    def test_nearby_last_stop_gate_remains_a_supported_corridor(self):
        frames=json.loads((Path(__file__).parent/'data/cones_exit_stop.json').read_text())
        for scan in frames:
            result=ConeDetector().detect(**scan)
            self.assertTrue(result.corridor_valid)
            self.assertGreaterEqual(len(result.gates),2)
            self.assertLess(result.gates[0].x_m,.8)

    def test_live_bend_preserves_successive_cross_sections(self):
        # Real scans at automatic stops, before the pairing/heading fix.
        data=json.loads((Path(__file__).parent/'data/cones_live_bend.json').read_text())
        for frame in data['frames']:
            with self.subTest(scene=frame['name']):
                scan=dict(frame['scan'])
                scan['ranges']=[math.inf if v is None else v for v in scan['ranges']]
                result=ConeDetector().detect(**scan)
                self.assertTrue(result.corridor_valid)
                self.assertGreaterEqual(len(result.gates),2)
                self.assertTrue(all(5<g.width_m<7.5 for g in result.gates))

    def test_reviewed_bilateral_scenes_have_corridor_candidates(self):
        data=json.loads((Path(__file__).parent/'data/cones_20261130.json').read_text())
        for frame in data['frames']:
            if not frame['expect_corridor']:
                continue
            with self.subTest(elapsed=frame['elapsed']):
                scan=dict(frame['scan'])
                scan['ranges']=[math.inf if v is None else v for v in scan['ranges']]
                result=ConeDetector().detect(**scan)
                self.assertTrue(result.valid)
                self.assertTrue(result.corridor_valid)
                self.assertTrue(all(5.0<g.width_m<8.0 for g in result.gates))

    def test_roadside_and_after_exit_are_not_corridors(self):
        data=json.loads((Path(__file__).parent/'data/cones_20261130.json').read_text())
        for frame in data['frames']:
            if frame['expect_corridor']:
                continue
            with self.subTest(elapsed=frame['elapsed']):
                scan=dict(frame['scan'])
                scan['ranges']=[math.inf if v is None else v for v in scan['ranges']]
                result=ConeDetector().detect(**scan)
                self.assertTrue(result.valid)
                self.assertFalse(result.corridor_valid)


if __name__=='__main__':
    unittest.main()
