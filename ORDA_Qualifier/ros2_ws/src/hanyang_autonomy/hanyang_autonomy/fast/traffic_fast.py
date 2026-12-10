"""Shorter green confirmation once the car is held at the stop size.

False greens next to red/yellow (YOLO colour flicker) were seen only on far boxes (height <= 0.131 of
the image, 97 runs on 2026-12-09); the light we stop for is ~0.239 tall and never showed one. So while
held at a near light the green hold is near_hold_sec instead of the configured traffic_green_hold_sec.
"""
import time
from dataclasses import replace

from ..traffic import TrafficController, TrafficDecision


class FastTraffic(TrafficController):
    def __init__(self, config, near_hold_sec=0.1, near_height_ratio=0.2, lost_release_sec=0.0, clock=time.monotonic):
        super().__init__(config)
        # Held for a light that then left the view (car stopped askew after a weave: batch 1210-2009 base-1
        # waited 150 s in HOLD_LOST, no result). After lost_release_sec without any light box while held, the
        # hold is released (0 = never). Only a lost-perception recovery: a visible light is always obeyed.
        self.lost_release_sec = lost_release_sec
        self.clock = clock
        self.lost_since = None
        self.released = False
        self.base_config = config
        self.near_config = replace(config, traffic_green_hold_sec=min(near_hold_sec,
                                                                       config.traffic_green_hold_sec))
        self.near_height_ratio = near_height_ratio

    def update(self, frame):
        near = self.hold and self.last_size >= self.near_height_ratio
        self.config = self.near_config if near else self.base_config
        decision = super().update(frame)
        if self.lost_release_sec <= 0:
            return decision
        if getattr(decision, 'phase', None) == 'HOLD_LOST':
            now = self.clock()
            self.lost_since = now if self.lost_since is None else self.lost_since
            if now - self.lost_since >= self.lost_release_sec:
                self.hold = self.approaching = False
                self.target = None
                self.sizes.clear()
                self.last_size = 0.0
                self.released = True
                self.decision = TrafficDecision()
                return self.decision
        else:
            self.lost_since = None
        return decision
