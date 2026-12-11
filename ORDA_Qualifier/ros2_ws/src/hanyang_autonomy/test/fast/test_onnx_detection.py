import unittest
from pathlib import Path

import numpy as np

from hanyang_autonomy.fast.onnx_detector import CLASSES, OnnxDetector, decode, letterbox, nms, stride_vector

MODEL = Path(__file__).resolve().parents[2] / 'models' / 'fast_detector.onnx'


class OnnxDetectionTest(unittest.TestCase):
    def test_letterbox_camera_frame(self):
        img, gain, pad = letterbox(np.zeros((360, 640, 3), np.uint8), 384, 640)
        self.assertEqual(img.shape, (384, 640, 3))
        self.assertEqual((gain, pad), (1.0, (0, 12)))
        self.assertTrue((img[:12] == 114).all() and (img[-12:] == 114).all() and (img[12:-12] == 0).all())
        img, gain, pad = letterbox(np.zeros((180, 320, 3), np.uint8), 384, 640)
        self.assertEqual((img.shape, gain, pad), ((384, 640, 3), 2.0, (0, 12)))

    def test_strides(self):
        s = stride_vector(384, 640)
        self.assertEqual(len(s), 5040)
        self.assertEqual([int((s == k).sum()) for k in (8, 16, 32)], [3840, 960, 240])

    def test_nms(self):
        boxes = np.array([[0, 0, 10, 10], [1, 0, 11, 10], [20, 20, 30, 30]], np.float32)
        self.assertEqual(nms(boxes, np.array([0.9, 0.8, 0.7], np.float32), 0.5).tolist(), [0, 2])
        self.assertEqual(nms(boxes, np.array([0.9, 0.8, 0.7], np.float32), 0.9).tolist(), [0, 1, 2])

    def test_decode_class_aware_and_back_to_frame(self):
        n = 5040
        strides = stride_vector(384, 640)
        xywh = np.zeros((4, n), np.float32)
        scores = np.zeros((len(CLASSES), n), np.float32)
        # two overlapping candidates of different classes at stride 8 (both kept), one weaker duplicate (dropped)
        for i, (cls, conf, dx) in enumerate([(0, 0.9, 0.0), (1, 0.8, 0.0), (0, 0.6, 0.1)]):
            xywh[:, i] = [40 + dx, 30, 2, 4]             # grid units -> (320, 240) px, 16 x 32 px
            scores[cls, i] = conf
        rows = decode(xywh, scores, strides, 1.0, (0, 12), (360, 640))
        self.assertEqual(rows[:, 5].tolist(), [0, 1])
        np.testing.assert_allclose(rows[0, :4], [312, 212, 328, 244])
        self.assertTrue(len(decode(xywh, scores * 0.1, strides, 1.0, (0, 12), (360, 640))) == 0)

    @unittest.skipUnless(MODEL.is_file(), 'models/fast_detector.onnx missing')
    def test_model_runs(self):
        det = OnnxDetector(MODEL, threads=1)
        rows = det(np.zeros((360, 640, 3), np.uint8))
        self.assertEqual(rows.shape[1], 6)


if __name__ == '__main__':
    unittest.main()
