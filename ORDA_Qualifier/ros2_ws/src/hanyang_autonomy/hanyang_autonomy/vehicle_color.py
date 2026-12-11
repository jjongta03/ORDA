"""Classify a detected competition vehicle as blue when red/yellow paint is absent."""

import numpy as np
from PIL import Image


def is_blue_vehicle(frame, box):
    height, width = frame.shape[:2]
    x1, y1, x2, y2 = np.clip(np.rint(box).astype(int), 0, [width, height, width, height])
    # Focus on the middle of the box to reduce background and road pixels.
    margin_x = (x2 - x1) // 10
    margin_y = (y2 - y1) // 10
    crop = frame[y1 + margin_y:y2 - margin_y, x1 + margin_x:x2 - margin_x]
    if not crop.size:
        return False
    hue, saturation, value = np.asarray(
        Image.fromarray(crop[:, :, ::-1]).convert('HSV')
    ).transpose(2, 0, 1)
    # PIL hue uses 0..255. Red wraps across zero; yellow lies below 50.
    warm_paint = ((hue < 50) | (hue > 235)) & (saturation >= 100) & (value >= 70)
    # A single noisy pixel should not veto a vehicle-sized crop.
    min_pixels = max(2, int(np.ceil(warm_paint.size * 0.10)))
    return bool(np.count_nonzero(warm_paint) < min(min_pixels, warm_paint.size))
