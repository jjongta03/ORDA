"""Evidence for one avoidance target: camera vehicle box + LiDAR stationarity, then pass.

Coordinates follow bev/avoidance: X right, Z forward from the camera ground point, metres.
Thresholds are initial estimates; tune in the simulator.
"""
from dataclasses import dataclass
import json
import math

from . import bev


@dataclass
class ConfirmConfig:
    min_box_confidence: float = 0.5
    max_detection_age_sec: float = 0.3
    box_margin_px: float = 20.0
    max_object_speed_mps: float = 1.0
    min_track_sec: float = 0.3
    min_track_samples: int = 3
    track_gate_m: float = 1.5
    track_timeout_sec: float = 0.5
    side_angle_deg: float = 60.0
    clear_scans: int = 3
    band_margin_m: float = 0.3
    pass_zone_max_m: float = 2.5   # pass is judged beside/just ahead, where the lane fit is reliable


def vehicle_boxes(payload, min_confidence):
    """Parse /autonomy/perception/detections -> (stamp_ns, [xyxy]) of vehicle boxes, or None."""
    data = json.loads(payload)
    if not isinstance(data, dict) or data.get('schema_version') != 1 or data.get('valid') is not True:
        return None
    stamp = data['stamp']
    boxes = []
    for obj in data.get('objects', []):
        if (isinstance(obj, dict) and obj.get('label') == 'vehicle'
                and type(obj.get('confidence')) in (int, float) and obj['confidence'] >= min_confidence):
            box = [float(v) for v in obj['xyxy']]
            if len(box) == 4 and all(math.isfinite(v) for v in box):
                boxes.append(tuple(box))
    return int(stamp['sec']) * 1_000_000_000 + int(stamp['nanosec']), boxes


class VehicleConfirmer:
    def __init__(self, config=None, lidar_behind_camera_m=1.05):
        self.cfg = config or ConfirmConfig()
        self.lidar_behind = lidar_behind_camera_m
        self.detections = None
        self.reset()

    def reset(self):
        self.last = None         # (camera_match, object_speed or None) of the latest check, for logs
        self.track = []          # (t_s, z_min, x_center_rel, speed, camera_match)
        self.band = None         # centre-line-relative lateral band of the confirmed target
        self.seen_beside = False
        self.clear = 0

    def set_detections(self, stamp_ns, boxes):
        self.detections = (stamp_ns, boxes)

    def _camera_match(self, points, scan_ns):
        if self.detections is None:
            return False
        stamp_ns, boxes = self.detections
        if abs(stamp_ns - scan_ns) / 1e9 > self.cfg.max_detection_age_sec:
            return False
        pts = [(x, z) for x, z in points if z > 0.5]
        if len(pts) < 2:
            return False
        us, vs = bev.ground_to_image([p[0] for p in pts], [p[1] for p in pts])
        m = self.cfg.box_margin_px
        v_near = float(max(vs))                     # nearest point = lowest image row
        for x1, y1, x2, y2 in boxes:
            inside = sum(x1 - m <= u <= x2 + m for u in us)
            if 2 * inside >= len(pts) and y1 <= v_near <= y2 + m:
                return True
        return False

    def check(self, obstacle, scan_ns, speed_mps):
        """obstacle = (x_min_rel, x_max_rel, z_min, raw_points) from AvoidancePlanner."""
        x_min, x_max, z_min, points = obstacle
        t, xc = scan_ns / 1e9, (x_min + x_max) / 2
        if self.track:
            lt, lz, lx, ls, _ = self.track[-1]
            predicted = lz - max(0.0, ls) * (t - lt)
            if (t - lt > self.cfg.track_timeout_sec or t <= lt or abs(xc - lx) > self.cfg.track_gate_m
                    or abs(z_min - predicted) > self.cfg.track_gate_m):
                self.track = []
        camera = self._camera_match(points, scan_ns)
        self.track.append((t, z_min, xc, speed_mps, camera))
        self.track = self.track[-10:]
        self.last = (camera, None)
        first, last = self.track[0], self.track[-1]
        span = last[0] - first[0]
        if len(self.track) < self.cfg.min_track_samples or span < self.cfg.min_track_sec:
            return False
        ego = sum(s[3] for s in self.track) / len(self.track)
        object_speed = ego + (last[1] - first[1]) / span       # closing at ego speed => stationary
        self.last = (camera, object_speed)
        recent = self.track[-3:]
        ok = (abs(object_speed) <= self.cfg.max_object_speed_mps
              and 2 * sum(s[4] for s in recent) >= len(recent) + 1)
        if ok:
            self.band = (x_min - self.cfg.band_margin_m, x_max + self.cfg.band_margin_m)
            self.seen_beside = False
            self.clear = 0
        return ok

    def passed(self, clusters, fit):
        """True after the target band was seen beside the car and then stayed clear."""
        if self.band is None:
            return False
        in_band = False
        side = math.radians(self.cfg.side_angle_deg)
        for cluster in clusters:
            for x, z in cluster:
                if z <= self.cfg.pass_zone_max_m and self.band[0] <= x - fit.x_at(z) <= self.band[1]:
                    in_band = True
                    if abs(math.atan2(x, z + self.lidar_behind)) >= side:
                        self.seen_beside = True
        self.clear = 0 if in_band else self.clear + 1
        return self.seen_beside and self.clear >= self.cfg.clear_scans
