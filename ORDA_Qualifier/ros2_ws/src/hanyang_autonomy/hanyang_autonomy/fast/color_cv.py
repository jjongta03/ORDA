"""Traffic-light colour and blue-vehicle checks without Pillow/scipy (numpy + cv2 only).

Same decisions as hanyang_autonomy/light_color.py and vehicle_color.py: the HSV conversion reproduces Pillow's
RGB->HSV (0..255 hue, integer truncation) exactly, and scipy.ndimage.label (default 4-connectivity) is replaced by
cv2.connectedComponentsWithStats(connectivity=4). Checked against the originals in test/fast/test_color_cv.py.
"""
import cv2
import numpy as np


def pil_hsv(bgr):
    """Pillow's Image.convert('HSV') of the RGB version of a BGR uint8 image, as three uint8 planes."""
    b, g, r = (bgr[..., i].astype(np.int32) for i in range(3))
    maxc = np.maximum(np.maximum(r, g), b)
    minc = np.minimum(np.minimum(r, g), b)
    value = maxc.astype(np.uint8)
    flat = maxc == minc
    span = np.where(flat, 1, maxc - minc).astype(np.float32)
    s = span / np.where(maxc == 0, 1, maxc).astype(np.float32)
    rc = (maxc - r).astype(np.float32) / span
    gc = (maxc - g).astype(np.float32) / span
    bc = (maxc - b).astype(np.float32) / span
    # Pillow (Convert.c rgb2hsv_row) keeps h, s in C floats; '2.0 + rc - bc', 'h / 6.0' and '* 255.0' are evaluated
    # in double and stored back to float: mirror that exactly (bit-identical on all 2^24 colours).
    rd, gd, bd = rc.astype(np.float64), gc.astype(np.float64), bc.astype(np.float64)
    h = np.where(r == maxc, bc - gc,
                 np.where(g == maxc, (2.0 + rd - bd).astype(np.float32), (4.0 + gd - rd).astype(np.float32)))
    h = np.fmod(h.astype(np.float64) / 6.0 + 1.0, 1.0).astype(np.float32)
    hue = np.where(flat, 0, np.clip((h.astype(np.float64) * 255.0).astype(np.int32), 0, 255)).astype(np.uint8)
    sat = np.where(flat, 0, np.clip((s.astype(np.float64) * 255.0).astype(np.int32), 0, 255)).astype(np.uint8)
    return hue, sat, value


def classify_traffic_light(frame, box):
    x1, y1, x2, y2 = np.maximum(np.rint(box).astype(int), 0)
    crop = frame[y1:y2, x1:x2]
    if not crop.size:
        return 'unknown'
    h, w = crop.shape[:2]
    hue, sat, value = pil_hsv(crop)
    masks = {'red': (hue < 12) | (hue > 244), 'yellow': (hue >= 17) & (hue <= 48),
             'green': (hue >= 56) & (hue <= 115)}
    scores = {}
    for index, (color, mask) in enumerate(masks.items()):
        m = (mask & (sat >= 95) & (value >= 50)).astype(np.uint8)
        count, _, stats, _ = cv2.connectedComponentsWithStats(m, connectivity=4)
        for i in range(1, count):
            x, y, bw, bh, area = (int(v) for v in stats[i])
            cy = (2 * y + bh) / (2 * h)
            cx = (2 * x + bw) / (2 * w)
            if abs(cy - (0.22 + index * 0.28)) > 0.18 or abs(cx - 0.5) > 0.35:
                continue
            if area < max(2, w * h * 0.004):
                continue
            margin = max(1, round(bw / 2))
            nearby = value[max(0, y - margin):y + bh + margin, max(0, x - margin):x + bw + margin]
            if np.mean(nearby < 50) >= 0.25:
                scores[color] = max(scores.get(color, 0), area)
    ranked = sorted(scores, key=scores.get, reverse=True)
    if not ranked or (len(ranked) > 1 and scores[ranked[1]] >= scores[ranked[0]] * 0.5):
        return 'unknown'
    return ranked[0]


def is_blue_vehicle(frame, box):
    height, width = frame.shape[:2]
    x1, y1, x2, y2 = np.clip(np.rint(box).astype(int), 0, [width, height, width, height])
    margin_x = (x2 - x1) // 10
    margin_y = (y2 - y1) // 10
    crop = frame[y1 + margin_y:y2 - margin_y, x1 + margin_x:x2 - margin_x]
    if not crop.size:
        return False
    hue, saturation, value = pil_hsv(crop)
    warm_paint = ((hue < 50) | (hue > 235)) & (saturation >= 100) & (value >= 70)
    min_pixels = max(2, int(np.ceil(warm_paint.size * 0.10)))
    return bool(np.count_nonzero(warm_paint) < min(min_pixels, warm_paint.size))
