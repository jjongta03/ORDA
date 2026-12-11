"""차선 추종 제어: 전방 주시점 PD (+ 선택적 곡률 피드포워드).

    cmd = K_E * e_L + K_PSI * psi + K_FF * kappa
    e_L  : 주시거리 L 지점에서 목표 경로의 횡오차 [m] (오른쪽 +)
    psi  : L 지점에서 경로 방향각 [rad] (오른쪽 +)
    kappa: Z_ff = v * FF_PREVIEW_SEC 지점 경로 곡률 [1/m] (오른쪽 +)
조향 명령은 -100(왼쪽) ~ +100(오른쪽). steering_command ↔ 실제 곡률 매핑은 아직 미측정이므로
게인은 시뮬레이터에서 튜닝한다. 처음에는 K_FF = 0 (PD 만).
"""
from dataclasses import dataclass

import numpy as np


@dataclass
class ControllerConfig:
    lane_offset_m: float = 0.0      # 중앙선 기준 주행 라인 오프셋 (0 = 중앙선 위, + = 오른쪽)
    lookahead_base_m: float = 4.0   # L = base + gain * v
    lookahead_gain_s: float = 0.25
    lookahead_min_m: float = 4.0
    lookahead_max_m: float = 12.0   # 피팅 범위(15 m) 안쪽으로
    k_e: float = 20.0               # [cmd / m]   초기값, 튜닝 필요
    k_psi: float = 30.0             # [cmd / rad] 초기값, 튜닝 필요
    k_ff: float = 0.0               # [cmd / (1/m)] 커브가 바깥으로 밀리면 올려 본다
    ff_preview_sec: float = 0.4     # 피드포워드 곡률을 보는 시간 앞 (조향 지연 보상)
    max_lat_accel: float = 0.0      # >0 이면 v <= sqrt(a / |kappa|) 로 속도 상한 제안. 0 이면 제안 안 함
    curve_preview_m: float = 12.0   # 속도 상한 계산 시 곡률을 보는 거리


@dataclass
class ControlOutput:
    steering_command: float
    speed_limit_mps: float | None
    lookahead_m: float
    lateral_error_m: float
    heading_rad: float
    curvature: float


class LaneController:
    def __init__(self, config: ControllerConfig):
        self.cfg = config

    def compute(self, fit, speed_mps, extra_offset_m=0.0):
        """fit: lane_fit.FitResult (valid 여야 함)."""
        c = self.cfg
        v = max(speed_mps, 0.0)
        L = float(np.clip(c.lookahead_base_m + c.lookahead_gain_s * v,
                          c.lookahead_min_m, c.lookahead_max_m))
        e = fit.x_at(L) + c.lane_offset_m + extra_offset_m
        psi = fit.heading_at(L)
        z_ff = float(np.clip(v * c.ff_preview_sec, 2.5, c.lookahead_max_m))
        kappa = fit.curvature_at(z_ff)
        cmd = c.k_e * e + c.k_psi * psi + c.k_ff * kappa
        cmd = float(np.clip(cmd, -100.0, 100.0))

        limit = None
        if c.max_lat_accel > 0:
            k_max = max(abs(fit.curvature_at(z)) for z in np.linspace(2.5, c.curve_preview_m, 6))
            if k_max > 1e-3:
                limit = float(np.sqrt(c.max_lat_accel / k_max))
        return ControlOutput(cmd, limit, L, float(e), psi, kappa)
