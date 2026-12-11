"""YOLO11n detector on ONNX + cv2.dnn (numpy + cv2 only; no rclpy so it is testable without ROS).

Pre/post-processing mirrors ultralytics 8.4.220 predict on models/best.pt (imgsz 640 on a 640x360 frame = letterbox
to 384x640 with grey 114, best class per box, conf 0.25, class-aware NMS IoU 0.5 = PREDICT_IOU, max 300, boxes back
to the frame and clipped). models/fast_detector.onnx (tools_fast/export_onnx.py) stops before the Detect head's stride
multiply, which OpenCV 4.6 cannot run; it is applied in decode(). Checked identical to ultralytics on 654 frames.
"""
import cv2
import numpy as np

CLASSES = ('person', 'vehicle', 'traffic_light', 'finish_line', 'barrier_closed', 'barrier_open')
STRIDES = (8, 16, 32)
MAX_WH = 7680          # ultralytics class offset for class-aware NMS


def letterbox(frame, height, width):
    """ultralytics LetterBox(new_shape=(height, width), auto=False, center=True). Returns image, gain, (padx, pady)."""
    h, w = frame.shape[:2]
    r = min(height / h, width / w)
    new_w, new_h = int(round(w * r)), int(round(h * r))
    dw, dh = (width - new_w) / 2, (height - new_h) / 2
    if (w, h) != (new_w, new_h):
        frame = cv2.resize(frame, (new_w, new_h), interpolation=cv2.INTER_LINEAR)
    top, bottom = int(round(dh - 0.1)), int(round(dh + 0.1))
    left, right = int(round(dw - 0.1)), int(round(dw + 0.1))
    out = cv2.copyMakeBorder(frame, top, bottom, left, right, cv2.BORDER_CONSTANT, value=(114, 114, 114))
    return out, r, (left, top)


def stride_vector(height, width):
    return np.concatenate([np.full((height // s) * (width // s), s, np.float32) for s in STRIDES])


def nms(boxes, scores, iou):
    """torchvision.ops.nms: suppress boxes with IoU > iou against a higher-scoring kept box."""
    order = np.argsort(-scores, kind='stable')
    x1, y1, x2, y2 = boxes.T
    areas = (x2 - x1) * (y2 - y1)
    keep = []
    while order.size:
        i = order[0]
        keep.append(i)
        rest = order[1:]
        w = np.maximum(0.0, np.minimum(x2[i], x2[rest]) - np.maximum(x1[i], x1[rest]))
        h = np.maximum(0.0, np.minimum(y2[i], y2[rest]) - np.maximum(y1[i], y1[rest]))
        inter = w * h
        overlap = inter / (areas[i] + areas[rest] - inter + 1e-12)
        order = rest[overlap <= iou]
    return np.array(keep, dtype=int)


def decode(xywh_grid, cls_scores, strides, gain, pad, shape, conf=0.25, iou=0.5, max_det=300, max_nms=30000):
    """Model outputs (4, N) grid-unit xywh and (C, N) sigmoid scores -> rows [x1, y1, x2, y2, conf, cls] in the frame."""
    xywh = (xywh_grid * strides).T                      # (N, 4) pixels in the letterboxed image
    scores = cls_scores.T                               # (N, C)
    best = scores.max(1)
    cls = scores.argmax(1)
    keep = best > conf
    xywh, best, cls = xywh[keep], best[keep], cls[keep]
    if not len(best):
        return np.zeros((0, 6), np.float32)
    if len(best) > max_nms:
        top = np.argsort(-best, kind='stable')[:max_nms]
        xywh, best, cls = xywh[top], best[top], cls[top]
    xyxy = np.empty_like(xywh)
    xyxy[:, :2] = xywh[:, :2] - xywh[:, 2:] / 2
    xyxy[:, 2:] = xywh[:, :2] + xywh[:, 2:] / 2
    idx = nms(xyxy + cls[:, None].astype(np.float32) * MAX_WH, best, iou)[:max_det]
    xyxy, best, cls = xyxy[idx], best[idx], cls[idx]
    xyxy[:, [0, 2]] -= pad[0]
    xyxy[:, [1, 3]] -= pad[1]
    xyxy /= gain
    xyxy[:, [0, 2]] = xyxy[:, [0, 2]].clip(0, shape[1])
    xyxy[:, [1, 3]] = xyxy[:, [1, 3]].clip(0, shape[0])
    return np.concatenate([xyxy, best[:, None], cls[:, None].astype(np.float32)], 1).astype(np.float32)


class OnnxDetector:
    def __init__(self, path, height=384, width=640, threads=2):
        self.net = cv2.dnn.readNetFromONNX(str(path))
        self.net.setPreferableBackend(cv2.dnn.DNN_BACKEND_OPENCV)
        self.net.setPreferableTarget(cv2.dnn.DNN_TARGET_CPU)
        self.outputs = list(self.net.getUnconnectedOutLayersNames())
        self.height, self.width = height, width
        self.strides = stride_vector(height, width)
        cv2.setNumThreads(threads)

    def __call__(self, frame_bgr, conf=0.25, iou=0.5):
        image, gain, pad = letterbox(frame_bgr, self.height, self.width)
        blob = cv2.dnn.blobFromImage(image, 1 / 255.0, (self.width, self.height), swapRB=True, crop=False)
        self.net.setInput(blob)
        out = dict(zip(self.outputs, self.net.forward(self.outputs)))
        boxes = next(v for v in out.values() if v.shape[1] == 4)[0]
        scores = next(v for v in out.values() if v.shape[1] == len(CLASSES))[0]
        return decode(boxes, scores, self.strides, gain, pad, frame_bgr.shape[:2], conf, iou)
