"""차선주행 파트: 색검출 → BEV → 경로 피팅(칼만) → 전방 주시점 PD. ROS 의존성 없음."""
from .bev import warp
from .controller import ControllerConfig, LaneController
from .lane_fit import LaneFitter
from .lane_mask import yellow_lane_mask


class LanePipeline:
    """이미지 한 장 → (FitResult, ControlOutput 또는 None)."""

    def __init__(self, controller_config=None):
        self.fitter = LaneFitter()
        self.controller = LaneController(controller_config or ControllerConfig())

    def reset(self):
        self.fitter.reset()

    def fit(self, bgr, speed_mps, dt):
        return self.fitter.step(warp(yellow_lane_mask(bgr)), speed_mps, dt)

    def process(self, bgr, speed_mps, dt):
        fit = self.fit(bgr, speed_mps, dt)
        ctrl = self.controller.compute(fit, speed_mps) if fit.valid else None
        return fit, ctrl


__all__ = ['ControllerConfig', 'LaneController', 'LaneFitter', 'LanePipeline', 'warp', 'yellow_lane_mask']
