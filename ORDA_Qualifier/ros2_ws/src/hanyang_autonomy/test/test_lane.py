"""차선주행 알고리즘 단위 테스트 (ROS 불필요).

합성 영상: 카메라 모델(bev.py)로 지면 위 노란 점선 X(Z) = a + bZ + cZ^2 을 원본 이미지에 투영해 그린다.
실행: PYTHONPATH=. python3 -m unittest test.test_lane -v   (패키지 루트에서)
"""
import unittest

import cv2
import numpy as np

from hanyang_autonomy.lane import ControllerConfig, LanePipeline, bev, yellow_lane_mask

YELLOW_BGR = tuple(int(v) for v in cv2.cvtColor(np.uint8([[[18, 210, 250]]]), cv2.COLOR_HSV2BGR)[0, 0])
ASPHALT_BGR = (50, 48, 46)


def render(a=0.0, b=0.0, c=0.0, phase=0.0, dash=3.0, gap=5.0, width=0.15, car=False):
    img = np.zeros((360, 640, 3), np.uint8)
    img[:] = (200, 160, 120)                 # 하늘
    img[180:] = ASPHALT_BGR
    period = dash + gap
    z0 = 2.0 - (phase % period)
    while z0 < 40.0:
        zs = np.linspace(max(z0, 1.5), z0 + dash, 12)
        if zs[-1] > 1.5:
            xs = a + b * zs + c * zs * zs
            left = bev.ground_to_image(xs - width / 2, zs)
            right = bev.ground_to_image(xs + width / 2, zs)
            poly = np.concatenate([np.stack(left, 1), np.stack(right, 1)[::-1]]).astype(np.int32)
            cv2.fillPoly(img, [poly], YELLOW_BGR)
        z0 += period
    if car:                                   # 멀리 있는 노란 차량(큰 덩어리)
        cv2.rectangle(img, (40, 192), (140, 212), YELLOW_BGR, -1)
    return img


def run(pipeline, frames, speed=10.0, dt=1 / 30, **kw):
    out = None
    for i in range(frames):
        out = pipeline.process(render(phase=speed * dt * i, **kw), speed, dt)
    return out


class LaneTest(unittest.TestCase):
    def test_straight_on_line_gives_zero_steering(self):
        fit, ctrl = run(LanePipeline(), 20)
        self.assertTrue(fit.valid)
        self.assertGreaterEqual(fit.confidence, 0.5)
        self.assertAlmostEqual(fit.a, 0.0, delta=0.1)
        self.assertAlmostEqual(ctrl.steering_command, 0.0, delta=3.0)

    def test_line_on_right_steers_right(self):
        fit, ctrl = run(LanePipeline(), 20, a=1.0)
        self.assertAlmostEqual(fit.a, 1.0, delta=0.15)
        self.assertGreater(ctrl.steering_command, 5.0)

    def test_line_on_left_steers_left(self):
        _, ctrl = run(LanePipeline(), 20, a=-1.0)
        self.assertLess(ctrl.steering_command, -5.0)

    def test_left_curve_detected(self):
        fit, ctrl = run(LanePipeline(), 30, c=-0.025)       # R ≈ 20 m 왼쪽 커브
        self.assertLess(fit.c, -0.015)
        self.assertLess(ctrl.curvature, 0.0)
        self.assertLess(ctrl.steering_command, 0.0)

    def test_offset_moves_target(self):
        cfg = ControllerConfig(lane_offset_m=1.0)            # 중앙선보다 1 m 오른쪽을 목표로
        _, ctrl = run(LanePipeline(cfg), 20, a=-1.0)          # 중앙선이 1 m 왼쪽 → 목표 정확히 정면
        self.assertAlmostEqual(ctrl.steering_command, 0.0, delta=4.0)

    def test_first_lane_driving_initializes_and_holds(self):
        cfg = ControllerConfig(lane_offset_m=-2.0)            # 1차선: 중앙선 2 m 왼쪽을 목표로
        fit, ctrl = run(LanePipeline(cfg), 20, a=2.2)         # 차가 이미 1차선에 있음 (중앙선이 2.2 m 오른쪽)
        self.assertTrue(fit.valid)
        self.assertAlmostEqual(fit.a, 2.2, delta=0.2)
        self.assertAlmostEqual(ctrl.steering_command, 4.0, delta=5.0)   # 목표보다 0.2 m 왼쪽 → 살짝 오른쪽

    def test_no_line_is_invalid(self):
        img = render(a=100.0)                                  # 화면 밖
        fit, ctrl = LanePipeline().process(img, 10.0, 1 / 30)
        self.assertFalse(fit.valid)
        self.assertIsNone(ctrl)

    def test_lost_line_becomes_invalid(self):
        p = LanePipeline()
        run(p, 20)
        for _ in range(40):                                    # 1.3 s 동안 차선 없음
            fit, ctrl = p.process(render(a=100.0), 10.0, 1 / 30)
        self.assertFalse(fit.valid)

    def test_far_yellow_car_removed_by_size_filter(self):
        keep, rejected = yellow_lane_mask(render(car=True), return_rejected=True)
        self.assertGreater(int((rejected[192:213, 40:141] > 0).sum()), 1000)
        self.assertEqual(int((keep[192:213, 40:141] > 0).sum()), 0)

    def test_steering_is_clipped(self):
        _, ctrl = run(LanePipeline(ControllerConfig(k_e=500.0)), 20, a=2.0)
        self.assertLessEqual(ctrl.steering_command, 100.0)


if __name__ == '__main__':
    unittest.main()
