"""Estimate object distances from calibrated ORDA LiDAR scans."""
import json
from pathlib import Path

import numpy as np


def load_calibration(path):
    data = json.loads(Path(path).read_text(encoding='utf-8-sig'))
    k, d, t = (np.asarray(data[key], dtype=float)
               for key in ('K', 'D', 'T_camera_laser'))
    if (k.shape != (3, 3) or t.shape != (4, 4) or d.ndim != 1
            or d.size not in (0, 4, 5, 8, 12, 14)
            or not all(np.isfinite(a).all() for a in (k, d, t))
            or min(k[0, 0], k[1, 1]) <= 0
            or not np.allclose(k[2], [0, 0, 1])
            or not np.allclose(t[3], [0, 0, 0, 1])):
        raise ValueError('Invalid distance calibration')
    rotation = t[:3, :3]
    if not np.allclose(rotation.T @ rotation, np.eye(3), atol=1e-4) or not np.isclose(
            np.linalg.det(rotation), 1.0, atol=1e-4):
        raise ValueError('T_camera_laser must contain a rigid rotation')
    return {'K': k, 'D': d, 'T_camera_laser': t}


def project_scan(scan, calibration):
    ranges = np.asarray(scan.ranges, dtype=float)
    if not np.isfinite([scan.angle_min, scan.angle_increment, scan.range_min,
                        scan.range_max]).all() or scan.angle_increment == 0:
        return np.empty((0, 2)), np.empty(0)
    # Max-range beams may represent no hit.
    valid = np.isfinite(ranges) & (ranges >= scan.range_min) & (ranges < scan.range_max)
    angles = scan.angle_min + np.flatnonzero(valid) * scan.angle_increment
    xy = ranges[valid, None] * np.column_stack((np.cos(angles), np.sin(angles)))
    return project(xy, calibration)


def estimate(box, pixels, ranges):
    x1, y1, x2, y2 = box
    margin = (x2-x1)*0.15
    u, v = pixels.T
    hits = np.sort(ranges[(u >= x1+margin) & (u <= x2-margin) & (v >= y1) & (v <= y2)])
    if len(hits) < 3:
        return None, "few_hits"
    if hits[-1]-hits[0] > max(0.35, np.median(hits)*0.12):
        return None, "mixed_depth"
    return float(np.median(hits)), "candidate"


def project(xy, calibration):
    import cv2
    transform = np.asarray(calibration["T_camera_laser"], dtype=float).reshape(4,4)
    cam = xy @ transform[:3,:2].T + transform[:3,3]
    valid = cam[:,2] > 0.01
    if not valid.any():
        return np.empty((0,2)), np.empty(0)
    distortion = np.asarray(calibration["D"],dtype=float)
    uv, _ = cv2.projectPoints(cam[valid], np.zeros(3), np.zeros(3),
                             np.asarray(calibration["K"],dtype=float).reshape(3,3),
                             distortion if distortion.size else None)
    return uv.reshape(-1,2), np.linalg.norm(xy[valid],axis=1)
