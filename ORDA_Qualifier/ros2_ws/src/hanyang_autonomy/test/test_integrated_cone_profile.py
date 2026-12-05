"""The full-course profile must execute the verified cone controller, including stops."""
from dataclasses import fields
import json
import math
from pathlib import Path
from types import SimpleNamespace
import unittest

import yaml

from hanyang_autonomy.cone_control import MainConeController
from hanyang_autonomy.decision import MainConfig, Mode
from hanyang_autonomy.protocol import DrivingResult, SIM_FORWARD_SPEED_MPS

try:
    from hanyang_autonomy.main_node import HanyangAutonomy
except ImportError:
    HanyangAutonomy = None


ROOT = Path(__file__).resolve().parents[1]


def load_profile(name):
    values = yaml.safe_load((ROOT / 'config' / name).read_text())['hanyang_autonomy']['ros__parameters']
    keys = {f.name for f in fields(MainConfig)}
    return MainConfig(**{k: v for k, v in values.items() if k in keys})


class IntegratedConeProfileTests(unittest.TestCase):
    def test_full_profile_matches_success_profile_on_recorded_high_speed_dropout(self):
        """Use recorded geometry and speed, including the two broken gate-chain frames."""
        controllers = [MainConeController(load_profile(name))
                       for name in ('participant.yaml', 'cone_simulator_test.yaml')]
        fixture = json.loads((ROOT / 'test/data/cones_high_speed_dropout.json').read_text())
        scan = SimpleNamespace(ranges=[math.inf] * 121, angle_min=-math.pi / 2,
                               angle_increment=math.pi / 120, range_min=.15, range_max=35.)
        for frame in fixture['frames']:
            payload = json.loads(frame['payload'])
            stamp = payload['stamp']['sec'] * 10**9 + payload['stamp']['nanosec']
            now = frame['t']
            results = []
            for controller in controllers:
                controller.update(frame['payload'], now, stamp, frame['speed'], frame['steering'])
                self.assertIsNotNone(controller.virtual_lane)
                results.append(controller.driving_result(now, stamp, frame['speed'], scan))
            actual, reference = results
            self.assertTrue(actual.valid, now)
            self.assertEqual(actual, reference, now)
            self.assertEqual(actual.speed_limit_mps, SIM_FORWARD_SPEED_MPS)
        scan.ranges[60] = .5
        for controller in controllers:
            result = controller.driving_result(now, stamp, frame['speed'], scan)
            self.assertEqual(result.speed_limit_mps, 0.)

    @unittest.skipIf(HanyangAutonomy is None, 'Requires sourced ROS build')
    def test_full_main_exit_does_not_replace_native_target_or_obstacle_stop(self):
        """Exercise the actual main wrapper, with its legacy fast-exit feature enabled."""
        config = load_profile('participant.yaml')
        self.assertTrue(config.cone_merge_fast_enabled)
        for phase in ('TAIL', 'MERGE'):
            for target in (0., SIM_FORWARD_SPEED_MPS):
                with self.subTest(phase=phase, target=target):
                    result = DrivingResult(10**9, True, -30., .9,
                                           speed_limit_mps=target, active=True)
                    sent = []
                    route = SimpleNamespace(active=True, phase=phase, failed=False,
                                            distance=30., road_fresh=lambda *_: True,
                                            step=lambda *_: result)
                    main = SimpleNamespace(
                        config=config, cone_transition=route, cone_driving=None,
                        engine=SimpleNamespace(route_mode=Mode.CONE,
                            update=lambda *args: sent.append(args)),
                        sensor_stamp_ns=10**9, speed_mps=20., scan=None,
                        sensor_problem=lambda *_: '', lane_handoff=lambda *_: False,
                        cone_controller=SimpleNamespace(driving_result=lambda *_: None))
                    HanyangAutonomy.update_cone_control(main, 1.)
                    self.assertEqual(sent[-1][1], result)
                    self.assertEqual(main.cone_driving.speed_limit_mps, target)


if __name__ == '__main__':
    unittest.main()
