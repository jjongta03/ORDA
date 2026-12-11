"""중앙선 경로 피팅: BEV 선분 점 → 칼만 필터로 X(Z) = a + b Z + c Z^2 추정.

좌표: X 오른쪽(+), Z 전방(+), 단위 m (bev.py 와 동일). 카메라 바로 아래 지면이 원점.
사용:
    fitter = LaneFitter()
    out = fitter.step(yellow_mask_bev, speed_mps, dt)   # 매 카메라 프레임
    out.a, out.b, out.c, out.confidence, out.valid ...
"""
from dataclasses import dataclass, field

import cv2
import numpy as np

from . import bev

# ---- 조절값 -------------------------------------------------------------
Z_FIT_MIN, Z_FIT_MAX = 2.5, 15.0   # 측정에 쓰는 전방 거리 범위 [m]
MIN_COMP_PX = 4                    # BEV 에서 선분으로 볼 최소 픽셀 수
PTS_PER_DASH = 5                   # 선분 하나당 뽑는 점 수 (선분마다 같은 비중)
MEAS_STD = 0.08                    # 점 하나의 측정 표준편차 [m]
GATE_BASE = 0.8                    # 예측 곡선 대비 허용 횡거리 [m]
# 2026-12-04 시뮬레이터: 회피 구간 급커브에서 옆으로 비킨 채 곡률 한계(0.06)를 넘어 피팅이 버려지고,
# 기울어진 선분이 초기화 조건(±2.5 m, 35°)을 못 맞춰 다시 잡지 못했다. 노란 선분만 쓰므로 범위를 넓힌다.
INIT_X_RANGE = 4.0                 # 초기화 시 차량 정면 ±이 범위의 선분만 사용 [m]
INIT_Z_MAX = 10.0                  # 초기화 시 이 거리 안의 선분만 사용 [m]
INIT_MAX_ANGLE = np.radians(60)    # 초기화 시 진행방향과 이 각도 이내로 놓인 선분만 사용
B_LIMIT, C_LIMIT = 1.0, 0.10       # 물리적으로 말이 되는 범위 (|방향| ≲ 45°, 회전반경 ≳ 5 m)
Q_STD = np.array([0.05, 0.6, 0.02])  # 초당 공정잡음 표준편차 (a [m], b [-], c [1/m])
P0_STD = np.array([1.0, 0.3, 0.02])  # 초기 불확실성
LOST_TIMEOUT = 1.0                 # 측정 없이 이 시간이 지나면 재초기화 [s]
CONF_Z = 6.0                       # 신뢰도 평가 지점 [m]
CONF_SIGMA_FULL = 0.10             # 이 표준편차 이하면 신뢰도 1
CONF_SIGMA_ZERO = 0.60             # 이 표준편차 이상이면 신뢰도 0
WARMUP_UPDATES = 3                 # (재)초기화 후 이 횟수만큼 측정이 쌓이기 전에는 신뢰도를 낮춤


@dataclass
class FitResult:
    valid: bool
    a: float = 0.0
    b: float = 0.0
    c: float = 0.0
    confidence: float = 0.0
    sigma_x: float = float('inf')      # CONF_Z 에서의 X 표준편차 [m]
    n_dashes: int = 0                  # 이번 프레임에 사용된 선분 수
    innovation: float = float('nan')   # 측정 vs 예측 횡오차 중앙값 [m]
    accepted: list = field(default_factory=list)   # [(X, Z) 배열] 디버그용
    rejected: list = field(default_factory=list)

    def x_at(self, z):
        return self.a + self.b * z + self.c * z * z

    def heading_at(self, z):
        return float(np.arctan(self.b + 2 * self.c * z))

    def curvature_at(self, z):
        d1 = self.b + 2 * self.c * z
        return float(2 * self.c / (1 + d1 * d1) ** 1.5)


def extract_dashes(mask_bev):
    """BEV 마스크 → 선분별 (중심축 X[], Z[], 진행방향 대비 각도) (미터, rad)."""
    n, labels, stats, _ = cv2.connectedComponentsWithStats(mask_bev)
    dashes = []
    for k in range(1, n):
        if stats[k, cv2.CC_STAT_AREA] < MIN_COMP_PX:
            continue
        ys, xs = np.nonzero(labels == k)
        X, Z = bev.bev_px_to_m(xs, ys)
        keep = (Z >= Z_FIT_MIN) & (Z <= Z_FIT_MAX)
        if keep.sum() < MIN_COMP_PX:
            continue
        X, Z = X[keep], Z[keep]
        # 주축 방향으로 정렬 후 구간별 중앙값 → 선분 중심축 위의 점
        pts = np.stack([X, Z], 1)
        mean = pts.mean(0)
        _, _, vt = np.linalg.svd(pts - mean, full_matrices=False)
        proj = (pts - mean) @ vt[0]
        edges = np.linspace(proj.min(), proj.max() + 1e-6, PTS_PER_DASH + 1)
        cx, cz = [], []
        for lo, hi in zip(edges[:-1], edges[1:]):
            sel = (proj >= lo) & (proj < hi)
            if sel.any():
                cx.append(np.median(X[sel]))
                cz.append(np.median(Z[sel]))
        angle = float(np.arctan2(abs(vt[0][0]), abs(vt[0][1])))   # 0 = 진행방향과 평행
        dashes.append((np.array(cx), np.array(cz), angle))
    return dashes


class LaneFitter:
    def __init__(self):
        self.reset()

    def reset(self):
        self.s = None
        self.P = None
        self.time_since_meas = 0.0
        self.updates = 0

    @staticmethod
    def _H(z):
        z = np.asarray(z, float)
        return np.stack([np.ones_like(z), z, z * z], 1)

    def _predict(self, d, dt, yaw):
        # 1) 전방으로 d 만큼 이동한 지점에서 같은 곡선을 다시 표현
        F = np.array([[1, d, d * d], [0, 1, 2 * d], [0, 0, 1]])
        self.s = F @ self.s
        self.P = F @ self.P @ F.T
        # 2) 차량이 yaw [rad] 만큼 회전 (작은 각 근사: X' ≈ X - yaw*Z → b 감소)
        self.s[1] -= yaw
        self.P = self.P + np.diag((Q_STD ** 2) * max(dt, 1e-3))

    def _sigma_x(self, z):
        h = self._H([z])[0]
        return float(np.sqrt(h @ self.P @ h))

    def step(self, mask_bev, speed_mps, dt, yaw=None):
        """yaw: 지난 프레임 이후 차량 회전량 [rad, 오른쪽 +]. 모르면 None
        → '차량이 차선 곡률을 따라 돈다'고 가정 (yaw = 곡률 × 이동거리).
        실차 연결 후에는 조향 명령으로 계산한 값을 넣으면 더 정확해짐."""
        dashes = extract_dashes(mask_bev)
        if self.s is not None:
            d = max(speed_mps, 0.0) * dt
            if yaw is None:
                yaw = 2 * self.s[2] * d
            self._predict(d, dt, yaw)
            self.time_since_meas += dt
            if self.time_since_meas > LOST_TIMEOUT:
                self.reset()

        accepted, rejected = [], []
        if self.s is None:
            # 초기화: 차량 정면 근처 선분만, 직선 가정 prior 로 시작
            for X, Z, ang in dashes:
                ok = (abs(np.median(X)) < INIT_X_RANGE and np.median(Z) < INIT_Z_MAX
                      and ang < INIT_MAX_ANGLE)
                (accepted if ok else rejected).append((X, Z))
            if not accepted:
                return FitResult(False, rejected=rejected)
            X0 = np.median(np.concatenate([x for x, _ in accepted]))
            self.s = np.array([X0, 0.0, 0.0])
            self.P = np.diag(P0_STD ** 2)
        else:
            for X, Z, _ in dashes:
                pred = self._H(Z) @ self.s
                gate = GATE_BASE + 2 * self._sigma_x(float(np.median(Z)))
                (accepted if np.median(np.abs(X - pred)) < gate else rejected).append((X, Z))

        innovation = float('nan')
        if accepted:
            X = np.concatenate([x for x, _ in accepted])
            Z = np.concatenate([z for _, z in accepted])
            H = self._H(Z)
            r = X - H @ self.s
            innovation = float(np.median(np.abs(r)))
            R = np.eye(len(X)) * MEAS_STD ** 2
            S = H @ self.P @ H.T + R
            K = self.P @ H.T @ np.linalg.inv(S)
            self.s = self.s + K @ r
            self.P = (np.eye(3) - K @ H) @ self.P
            self.time_since_meas = 0.0
            self.updates += 1
            if abs(self.s[1]) > B_LIMIT or abs(self.s[2]) > C_LIMIT:
                self.reset()     # 말이 안 되는 곡선 → 버리고 다음 프레임에 재초기화
                return FitResult(False, n_dashes=len(accepted), accepted=accepted, rejected=rejected)

        sig = self._sigma_x(CONF_Z)
        conf = float(np.clip((CONF_SIGMA_ZERO - sig) / (CONF_SIGMA_ZERO - CONF_SIGMA_FULL), 0, 1))
        conf *= min(1.0, self.updates / WARMUP_UPDATES)   # 초기화 직후 한두 프레임은 믿지 않음
        a, b, c = (float(v) for v in self.s)
        return FitResult(conf > 0.0, a, b, c, conf, sig, len(accepted), innovation, accepted, rejected)
