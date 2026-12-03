"""Identify blue vehicle paint inside a YOLO box on a BGR image."""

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
    blue = (hue >= 135) & (hue <= 185) & (saturation >= 90) & (value >= 45)
    count = np.count_nonzero(blue)
    return bool(count >= 8 and count / blue.size >= 0.20)
