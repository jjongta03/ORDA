"""Color of a vertical ORDA signal inside an xyxy box on a BGR image."""
import numpy as np
from PIL import Image
from scipy import ndimage


def classify_traffic_light(frame, box):
    x1, y1, x2, y2 = np.maximum(np.rint(box).astype(int), 0)
    crop = frame[y1:y2, x1:x2]
    if not crop.size:
        return 'unknown'
    h, w = crop.shape[:2]
    hue, sat, value = np.asarray(Image.fromarray(crop[:, :, ::-1]).convert('HSV')).transpose(2, 0, 1)
    masks = {'red': (hue < 12) | (hue > 244), 'yellow': (hue >= 17) & (hue <= 48),
             'green': (hue >= 56) & (hue <= 115)}
    scores = {}
    for index, (color, mask) in enumerate(masks.items()):
        labels, _ = ndimage.label(mask & (sat >= 95) & (value >= 50))
        for i, bounds in enumerate(ndimage.find_objects(labels), 1):
            ys, xs = bounds
            cy = (ys.start + ys.stop) / (2 * h)
            cx = (xs.start + xs.stop) / (2 * w)
            if abs(cy - (0.22 + index * 0.28)) > 0.18 or abs(cx - 0.5) > 0.35:
                continue
            area = np.count_nonzero(labels[bounds] == i)
            if area < max(2, w * h * 0.004):
                continue
            margin = max(1, round((xs.stop - xs.start) / 2))
            nearby = value[max(0, ys.start-margin):ys.stop+margin,
                           max(0, xs.start-margin):xs.stop+margin]
            if np.mean(nearby < 50) >= 0.25:
                scores[color] = max(scores.get(color, 0), area)
    ranked = sorted(scores, key=scores.get, reverse=True)
    if not ranked or (len(ranked) > 1 and scores[ranked[1]] >= scores[ranked[0]] * 0.5):
        return 'unknown'
    return ranked[0]
