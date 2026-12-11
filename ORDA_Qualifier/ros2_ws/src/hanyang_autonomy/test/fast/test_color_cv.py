import unittest

import numpy as np

from hanyang_autonomy.fast.color_cv import classify_traffic_light, is_blue_vehicle, pil_hsv

try:   # the originals need Pillow + scipy (dev machine only)
    from PIL import Image
    from hanyang_autonomy.light_color import classify_traffic_light as light_ref
    from hanyang_autonomy.vehicle_color import is_blue_vehicle as blue_ref
except ImportError:
    Image = None


def signal(color, w=12, h=36):
    """Dark vertical signal box (BGR) with one lit lamp: red top, yellow middle, green bottom."""
    img = np.full((h, w, 3), 20, np.uint8)
    lamp = {'red': ((0, 0, 255), 0.22), 'yellow': ((0, 220, 255), 0.50), 'green': ((60, 220, 0), 0.78)}[color]
    cy = int(lamp[1] * h)
    img[cy - 3:cy + 3, w // 2 - 3:w // 2 + 3] = lamp[0]
    return img


class ColorCvTest(unittest.TestCase):
    def test_signal_colours(self):
        for color in ('red', 'yellow', 'green'):
            img = signal(color)
            self.assertEqual(classify_traffic_light(img, [0, 0, img.shape[1], img.shape[0]]), color)
        dark = np.full((36, 12, 3), 20, np.uint8)
        self.assertEqual(classify_traffic_light(dark, [0, 0, 12, 36]), 'unknown')
        self.assertEqual(classify_traffic_light(dark, [5, 5, 5, 5]), 'unknown')

    def test_blue_vehicle(self):
        blue = np.zeros((40, 60, 3), np.uint8); blue[:] = (200, 60, 20)
        red = np.zeros((40, 60, 3), np.uint8); red[:] = (30, 30, 220)
        self.assertTrue(is_blue_vehicle(blue, [0, 0, 60, 40]))
        self.assertFalse(is_blue_vehicle(red, [0, 0, 60, 40]))
        self.assertFalse(is_blue_vehicle(blue, [10, 10, 10, 10]))

    @unittest.skipIf(Image is None, 'Pillow/scipy not installed')
    def test_hsv_matches_pillow(self):
        rng = np.random.default_rng(1)
        rgb = rng.integers(0, 256, (1, 300000, 3), dtype=np.uint8)
        ref = np.asarray(Image.fromarray(rgb).convert('HSV'))
        h, s, v = pil_hsv(rgb[..., ::-1].copy())
        np.testing.assert_array_equal(np.stack([h, s, v], -1), ref)

    @unittest.skipIf(Image is None, 'Pillow/scipy not installed')
    def test_matches_original_helpers(self):
        rng = np.random.default_rng(2)
        for _ in range(300):
            img = rng.integers(0, 256, (30, 14, 3), dtype=np.uint8)
            img[rng.random(img.shape[:2]) < 0.6] = 15          # mostly dark, like a signal housing
            box = [0, 0, 14, 30]
            self.assertEqual(classify_traffic_light(img, box), light_ref(img, box))
            self.assertEqual(is_blue_vehicle(img, box), blue_ref(img, box))
        for color in ('red', 'yellow', 'green'):
            img = signal(color)
            self.assertEqual(classify_traffic_light(img, [0, 0, 12, 36]), light_ref(img, [0, 0, 12, 36]))


if __name__ == '__main__':
    unittest.main()
