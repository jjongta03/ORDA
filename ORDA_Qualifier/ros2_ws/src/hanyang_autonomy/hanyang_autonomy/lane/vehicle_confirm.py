"""Avoidance zone and target evidence (team rule).

The zone starts when a corridor LiDAR obstacle coincides with a blue vehicle box (first_car)
and ends when a traffic light is seen. Inside the zone every corridor obstacle is avoided by
LiDAR (the parked cars after the blue one are not blue). A target is passed once LiDAR no
longer sees it beside/just ahead for a few scans, after the planner has covered its distance.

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
    min_blue_matches: int = 1      # blue-box matches on one LiDAR track that start the zone
    # The zone starts only once the blue car's box is at least this tall (fraction of the image
    # height; 0 = any size). Run 155400 started it ~100 m early and bypassed a roadside object.
    min_blue_box_height_ratio: float = 0.0
    zone_end_light_frames: int = 2 # consecutive frames with a traffic light that end the zone
    track_gate_x_m: float = 1.5    # lateral jump that means a different object
    track_gate_z_m: float = 3.0    # far LiDAR returns are sparse; tolerate range jitter
    track_timeout_sec: float = 0.5
    clear_scans: int = 3
    band_margin_m: float = 0.3
    pass_zone_max_m: float = 2.5   # pass is judged beside/just ahead, where the lane fit is reliable
    pass_tail_m: float = 3.5       # ego body behind the LiDAR (estimate) still beside the target


def vehicle_boxes(payload, min_confidence):
    """Parse /autonomy/perception/detections -> (stamp_ns, [xyxy] of blue first_car vehicles,
    number of confident vehicles of any colour, number of confident traffic lights), or None."""
    data = json.loads(payload)
    if not isinstance(data, dict) or data.get('schema_version') != 1 or data.get('valid') is not True:
        return None
    stamp = data['stamp']
    boxes, vehicles, lights = [], 0, 0
    for obj in data.get('objects', []):
        if not (isinstance(obj, dict) and type(obj.get('confidence')) in (int, float)
                and obj['confidence'] >= min_confidence):
            continue
        if obj.get('label') == 'traffic_light':
            lights += 1
        elif obj.get('label') == 'vehicle':
            vehicles += 1
            box = [float(v) for v in obj['xyxy']]
            if obj.get('first_car') is True and len(box) == 4 and all(math.isfinite(v) for v in box):
                boxes.append(tuple(box))
    return int(stamp['sec']) * 1_000_000_000 + int(stamp['nanosec']), boxes, vehicles, lights


class VehicleConfirmer:
    def __init__(self, config=None, lidar_behind_camera_m=1.05):
        self.cfg = config or ConfirmConfig()
        self.lidar_behind = lidar_behind_camera_m
        self.detections = None
        self.image_height = None # of the latest detection frame (pixels)
        self.zone_box_ratio = None # blue box height ratio of the match that started the zone
        self.zone = False        # avoidance zone: from the blue car until a traffic light
        self.light_frames = 0
        self.reset()

    def reset(self):
        self.last = None         # camera match of the latest check, for logs
        self.track = None        # (t_s, z_min, x_center_rel, speed) of the tracked LiDAR target
        self.matches = 0         # blue-box matches over that track's lifetime
        self.band = None         # centre-line-relative lateral band of the confirmed target
        self.clear = 0
        self.clear_distance = 0.0

    def set_detections(self, stamp_ns, boxes, vehicles=0, lights=0):
        self.detections = (stamp_ns, boxes, vehicles)
        self.light_frames = self.light_frames + 1 if lights else 0
        if self.zone and self.light_frames >= self.cfg.zone_end_light_frames:
            self.zone = False

    def _camera_match(self, points, scan_ns):
        if self.detections is None:
            return False
        stamp_ns, boxes, _ = self.detections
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
                ratio = (y2 - y1) / self.image_height if self.image_height else None
                if (not self.zone and self.cfg.min_blue_box_height_ratio > 0
                        and (ratio is None or ratio < self.cfg.min_blue_box_height_ratio)):
                    continue                        # blue car still far: no zone yet
                self.last_ratio = ratio
                return True
        return False

    def observe_zone_marker(self, clusters, fit, scan_ns, road_min, road_max):
        """The first blue car marks the zone even when it is in the adjacent lane."""
        if self.zone or self.light_frames or not self.detections or not self.detections[1]:
            return
        for cluster in clusters:
            points = [(x, z) for x, z in cluster if 1.0 < z <= 30.0]
            if len(points) < 2:
                continue
            x, z = min(points, key=lambda point: point[1])
            if road_min <= x - fit.x_at(z) <= road_max and self._camera_match(points, scan_ns):
                self.zone = True
                self.zone_box_ratio = self.last_ratio
                return

    def check(self, obstacle, scan_ns, speed_mps):
        """obstacle = (x_min_rel, x_max_rel, z_min, raw_points) from AvoidancePlanner.

        Inside the avoidance zone every corridor obstacle is a target. Outside it, a LiDAR target
        (followed scan to scan) that matches a blue vehicle box min_blue_matches times, at any
        distance, starts the zone."""
        x_min, x_max, z_min, points = obstacle
        t, xc = scan_ns / 1e9, (x_min + x_max) / 2
        if self.track is not None:
            lt, lz, lx, ls = self.track
            predicted = lz - max(0.0, ls) * (t - lt)
            if (t - lt > self.cfg.track_timeout_sec or t <= lt or abs(xc - lx) > self.cfg.track_gate_x_m
                    or abs(z_min - predicted) > self.cfg.track_gate_z_m):
                self.matches = 0                       # a different object: start over
        camera = self._camera_match(points, scan_ns)
        self.track = (t, z_min, xc, speed_mps)
        self.matches += camera
        self.last = camera
        if camera and self.matches >= self.cfg.min_blue_matches and not self.zone and not self.light_frames:
            if not self.zone:
                self.zone_box_ratio = getattr(self, 'last_ratio', None)
            self.zone = True
            self.light_frames = 0
        ok = self.zone
        if ok:
            self.band = (x_min - self.cfg.band_margin_m, x_max + self.cfg.band_margin_m)
            self.clear = 0
        return ok

    def passed(self, clusters, fit, travelled_m):
        """True once the target band beside/just ahead of the LiDAR has been empty for clear_scans
        and the car has moved pass_tail_m further, so its rear is past the target too."""
        if self.band is None:
            return False
        in_band = any(z <= self.cfg.pass_zone_max_m and self.band[0] <= x - fit.x_at(z) <= self.band[1]
                      for cluster in clusters for x, z in cluster)
        if in_band:
            self.clear, self.clear_distance = 0, 0.0
        else:
            self.clear += 1
            if self.clear > 1:
                self.clear_distance += max(0.0, travelled_m)
        return self.clear >= self.cfg.clear_scans and self.clear_distance >= self.cfg.pass_tail_m
