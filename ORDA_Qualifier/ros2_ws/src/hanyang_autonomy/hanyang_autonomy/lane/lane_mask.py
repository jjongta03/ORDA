"""노란 중앙선 마스크: HSV 색검출 + 거리 대비 크기 필터(노란 차량 제거).

임계값 근거 (2fps 이미지 347장 실측, OpenCV HSV: H 0~180):
- 중앙선 H=18(햇빛) / 23(그림자), S 144~210  → H 15~24, S>=120, V>=80
- 노란 차량 H=20 / 26 → 색만으로 분리 불가 → 크기 필터로 제거
- 라바콘·빨간 차단봉 H 0~7 → 겹치지 않음
- 선분 면적 ≈ 0.065 * (y_bottom - 190)^2  (원근 효과). 3배 초과 덩어리는 차량 등으로 보고 제거
"""
import cv2
import numpy as np

YELLOW_LOWER, YELLOW_UPPER = (15, 120, 80), (24, 255, 255)
WHITE_LOWER, WHITE_UPPER = (0, 0, 215), (180, 60, 255)   # 흰 실선 (보관용, 현재 미사용)
ROI_TOP = 190            # 이 y 위(지평선 위)는 사용 안 함
MIN_AREA = 15            # 노이즈 제거 [px]
AREA_COEF = 0.065        # 선분 기대 면적 = AREA_COEF * (y_bottom - ROI_TOP)^2
MAX_AREA_RATIO = 3.0     # 기대 면적의 몇 배까지 선분으로 인정할지


def yellow_lane_mask(bgr, lower=YELLOW_LOWER, upper=YELLOW_UPPER, return_rejected=False):
    """BGR 이미지 → 중앙선 마스크(uint8, 0/255)."""
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, lower, upper)
    mask[:ROI_TOP] = 0
    n, labels, stats, _ = cv2.connectedComponentsWithStats(mask)
    keep = np.zeros_like(mask)
    rejected = np.zeros_like(mask)
    for k in range(1, n):
        x, y, w, h, area = stats[k]
        if area < MIN_AREA:
            continue
        expected = max(20.0, AREA_COEF * (y + h - ROI_TOP) ** 2)
        target = rejected if area / expected > MAX_AREA_RATIO else keep
        target[labels == k] = 255
    return (keep, rejected) if return_rejected else keep
