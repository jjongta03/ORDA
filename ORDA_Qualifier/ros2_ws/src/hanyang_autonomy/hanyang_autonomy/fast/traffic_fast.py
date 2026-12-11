"""Shorter green confirmation once the car is held at the stop size.

False greens next to red/yellow (YOLO colour flicker) were seen only on far boxes (height <= 0.131 of
the image, 97 runs on 2026-12-09); the light we stop for is ~0.239 tall and never showed one. So while
held at a near light the green hold is near_hold_sec instead of the configured traffic_green_hold_sec.
"""
from dataclasses import replace

from ..traffic import TrafficController


class FastTraffic(TrafficController):
    def __init__(self, config, near_hold_sec=0.1, near_height_ratio=0.2):
        super().__init__(config)
        self.base_config = config
        self.near_config = replace(config, traffic_green_hold_sec=min(near_hold_sec,
                                                                       config.traffic_green_hold_sec))
        self.near_height_ratio = near_height_ratio

    def update(self, frame):
        near = self.hold and self.last_size >= self.near_height_ratio
        self.config = self.near_config if near else self.base_config
        return super().update(frame)
