"""BEV(버드아이뷰) 변환. 룰북 카메라 사양 + 이미지·bag 실측으로 만든 카메라 모델 기반.

- 수직 화각 62°, 640x360 → 초점거리 F = 180 / tan(31°) ≈ 299.6 px
- 소실점 실측 (319.6, 179.6) → 카메라 피치 ≈ 0 (수평 장착), 주점 (320, 180)
- 카메라 높이 CAM_H: 룰북 1.18 m는 '차량 원점' 기준. 지면 기준은 bag 실측 추정 1.3~1.5 m (확실하지 않음)
  → BEV의 '모양'은 높이와 무관하게 정확하고, 높이는 미터 '스케일'에만 영향을 줌.
BEV 좌표: X 오른쪽(+), Z 전방(+), 단위 m. 카메라 바로 아래 지면이 원점.
"""
import cv2
import numpy as np

F = 180.0 / np.tan(np.radians(31.0))
CX, CY = 320.0, 180.0
CAM_H = 1.40            # 추정값 (±0.1 m)
RES = 0.05              # m/px
X_HALF = 6.0            # 좌우 ±6 m
Z_MIN, Z_MAX = 2.5, 20.0
BEV_W = int(2 * X_HALF / RES)          # 240
BEV_H = int((Z_MAX - Z_MIN) / RES)     # 350


def bev_to_image_matrix(h=CAM_H):
    """BEV 픽셀(bx, by) → 원본 이미지 픽셀(u, v) 호모그래피.
    X = RES*bx - X_HALF, Z = Z_MAX - RES*by,  u = CX + F*X/Z,  v = CY + F*h/Z
    """
    return np.array([
        [F * RES, -CX * RES, -F * X_HALF + CX * Z_MAX],
        [0.0,     -CY * RES,  F * h + CY * Z_MAX],
        [0.0,     -RES,       Z_MAX],
    ])


_M = bev_to_image_matrix()


def warp(img, interp=cv2.INTER_NEAREST):
    """원본(또는 마스크) → BEV 이미지 (BEV_H x BEV_W). 위쪽이 먼 곳."""
    return cv2.warpPerspective(img, _M, (BEV_W, BEV_H), flags=interp | cv2.WARP_INVERSE_MAP)


def bev_px_to_m(bx, by):
    return RES * np.asarray(bx) - X_HALF, Z_MAX - RES * np.asarray(by)


def m_to_bev_px(X, Z):
    return (np.asarray(X) + X_HALF) / RES, (Z_MAX - np.asarray(Z)) / RES


def ground_to_image(X, Z, h=CAM_H):
    """지면 점 (X, Z) [m] → 원본 이미지 픽셀 (u, v). 디버그 그리기용."""
    X, Z = np.asarray(X, float), np.asarray(Z, float)
    return CX + F * X / Z, CY + F * h / Z
