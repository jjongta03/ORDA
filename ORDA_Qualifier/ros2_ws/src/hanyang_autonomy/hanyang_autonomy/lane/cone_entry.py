"""Turn from the main road into the cone area when its barrier is open (lap 2+).

Course (simulator captures 2026-12-04): the cone area is grass on the LEFT of the road. A
barrier pole stands on the left road edge; when open (camera label barrier_open) the car turns
left past it into the area. The cone module takes over once the observer sees the corridor
entry ahead (main route_mode becomes CONE). Distances come from speed integration.

Course (team, 2026-12-04): turn left right after the barrier; no curb; the winding cone path
starts about one car length from the road and leads back to the start road (traffic light).
PASS triggers when the pole box is tall at the left edge, the pole then ~7 m ahead and ~5 m left
of the camera (bev.py projection). LiDAR map of run 214149 (origin = car at PASS, X right, Y
forward): the corridor rows start near (-10.5, 20) and (-9, 27) and head ~75 deg left of the
road; a building corner lies at X < -11, Y 3..15. Full left lock gives R ~15 m at 4 m/s but
R ~10 m at 2 m/s (LiDAR map fits of runs 215400 and 221508).

Slow turns (2 m/s) stalled at the road edge in 3 of 5 runs. A manual entry recorded on
2026-12-04 (manual_20261204_223837) shows the way in: ~16 m before the pole the driver drifts to
the left road edge, passes right beside the pole, then turns hard left and crosses the sidewalk
at ~30 deg at 8-11 m/s (the speed then drops 11 -> 4 m/s, a bump the car needs momentum for).
So the entry shifts the lane line left before the pole, keeps ~8 m/s and turns at the pole.
The turn ends early when main switches to the cone module, else after turn_m; then the car
creeps straight.
"""
from dataclasses import dataclass
import math

from . import bev


@dataclass
class EntryConfig:
    min_confidence: float = 0.5
    confirm_frames: int = 2
    left_max_x_ratio: float = 0.5     # barrier box centre must be in the left half
    # The pole is beside the car when its box is tall (near) and at the left edge. Far away it can
    # also sit at the left edge while the road curves, so height is required (2026-12-04 run).
    passed_x_ratio: float = 0.25
    near_height_ratio: float = 0.45   # box height / image height
    lost_min_height_ratio: float = 0.4  # lost from view counts as passed only after it was this tall
    approach_max_m: float = 120.0     # pole never came near: give up and drive on
    speed_mps: float = 8.0            # speed when PASS triggers (pole ~pass_distance_m ahead)
    # Approach at full speed and brake late: cap = sqrt(speed^2 + 2 decel (d - pass_distance)),
    # d = ground distance of the pole box bottom (bev.py camera model) less the distance driven.
    approach_decel_mps2: float = 4.0
    pass_distance_m: float = 7.0
    # Drift to the left road edge before the pole: the lane line target moves by shift_offset_m
    # (left = negative, the lane controller drives on the centre line) at shift_rate metres per
    # metre driven, starting when the pole is shift_start_m ahead.
    shift_start_m: float = 20.0
    shift_offset_m: float = -2.5
    shift_rate: float = 0.2
    # Turn start relative to the pole (negative = before it). The pole distance at PASS comes
    # from its box bottom, since PASS itself fires anywhere 8-10 m before the pole. Faster turns
    # are wider, so above turn_offset_ref_mps the turn starts turn_offset_slope m earlier per
    # m/s: +0.5 m entered at 8 and 12 m/s, was late at 16 m/s (clipped cones), and -3 m at
    # 8 m/s was too early (next to the building) - runs 224307/224529/224741/225217.
    turn_offset_m: float = 0.5
    turn_offset_ref_mps: float = 12.0
    turn_offset_slope: float = 0.5
    turn_steering: float = -100.0     # full left lock
    turn_speed_mps: float = 8.0       # momentum to cross the road edge (manual entry: 8-11 m/s)
    turn_m: float = 20.0              # cap; normally the cone module takes over first
    straighten_steering: float = 0.0
    straighten_m: float = 0.0         # 0: no counter-steer phase
    search_m: float = 10.0            # creep straight while the cone observer looks for the corridor
    lost_sec: float = 0.6             # pole gone from view this long: it is beside the car


class ConeEntry:
    def __init__(self, config=None):
        self.cfg = config or EntryConfig()
        self.reset()

    def reset(self):
        self.phase = 'IDLE'
        self.seen = 0
        self.distance = 0.0
        self.last_seen_ns = None
        self.max_height = 0.0
        self.pole_m = None            # estimated distance ahead to the pole (APPROACH)
        self.turn_at = 0.0            # PASS: distance to drive before turning
        self.offset_m = 0.0           # lateral shift of the lane line target (left < 0)
        self.done = False             # entered (or gave up) once; never re-trigger

    @staticmethod
    def ground_distance(box, height):
        """Forward ground distance [m] of a box bottom (bev.py model, scaled to the image)."""
        scale = height / 360.0
        below = box[3] - bev.CY * scale
        return bev.F * scale * bev.CAM_H / below if below > 1.0 else None

    def observe(self, stamp_ns, width, height, boxes):
        """boxes: confident barrier_open xyxy from the camera frame at stamp_ns."""
        if self.done:
            return
        c = self.cfg
        left = [b for b in boxes if (b[0] + b[2]) / 2 <= c.left_max_x_ratio * width]
        distances = [d for d in (self.ground_distance(b, height) for b in left) if d is not None]
        if self.phase == 'IDLE':
            self.seen = self.seen + 1 if left else 0
            if self.seen >= c.confirm_frames:
                self.phase, self.last_seen_ns, self.distance = 'APPROACH', stamp_ns, 0.0
                self.max_height = 0.0
                self.pole_m = min(distances, default=None)
        elif self.phase == 'APPROACH':
            if left:
                self.last_seen_ns = stamp_ns
                if distances:
                    self.pole_m = min(distances)
                self.max_height = max(self.max_height, max((b[3] - b[1]) / height for b in left))
                if any((b[0] + b[2]) / 2 <= c.passed_x_ratio * width
                       and (b[3] - b[1]) / height >= c.near_height_ratio for b in left):
                    pole = min(distances) if distances else c.pass_distance_m
                    self.phase, self.distance = 'PASS', 0.0
                    self.turn_at = max(0.0, pole + c.turn_offset_m)
            elif ((stamp_ns - self.last_seen_ns) / 1e9 > c.lost_sec
                  and self.max_height >= c.lost_min_height_ratio):
                self.phase, self.distance = 'PASS', 0.0          # left the view beside the car
                self.turn_at = max(0.0, (self.pole_m or 0.0) + c.turn_offset_m)

    def route_is_cone(self):
        """Main switched to the cone module: the entry is complete."""
        if self.phase != 'IDLE':
            self.phase, self.done = 'IDLE', True
        self.offset_m = 0.0

    def step(self, speed_mps, dt):
        """-> (steering or None to keep lane steering, speed cap or None).
        offset_m is the lateral shift to add to the lane controller target meanwhile."""
        c = self.cfg
        if self.phase == 'IDLE':
            self.offset_m = 0.0
            return None, None
        moved = max(0.0, speed_mps) * max(0.0, dt)
        self.distance += moved
        shifting = self.phase == 'PASS' or (
            self.phase == 'APPROACH' and self.pole_m is not None and self.pole_m <= c.shift_start_m)
        target = c.shift_offset_m if shifting else 0.0
        limit = c.shift_rate * moved
        self.offset_m += max(-limit, min(limit, target - self.offset_m))
        if self.phase == 'APPROACH':
            if self.distance > c.approach_max_m:
                self.phase, self.done, self.offset_m = 'IDLE', True, 0.0   # never came near: drive on
                return None, None
            if self.pole_m is None:
                return None, c.speed_mps                          # no distance yet: be safe
            self.pole_m = max(0.0, self.pole_m - moved)
            room = max(0.0, self.pole_m - c.pass_distance_m)
            return None, math.sqrt(c.speed_mps ** 2 + 2.0 * c.approach_decel_mps2 * room)
        if self.phase == 'PASS':
            early = c.turn_offset_slope * max(0.0, speed_mps - c.turn_offset_ref_mps)
            if self.distance >= self.turn_at - early:
                self.phase, self.distance = 'TURN_IN', 0.0
            return None, c.turn_speed_mps
        if self.phase == 'TURN_IN':
            if self.distance >= c.turn_m:
                self.phase = 'STRAIGHTEN' if c.straighten_m > 0 else 'SEARCH'
                self.distance = 0.0
            return c.turn_steering, c.turn_speed_mps
        if self.phase == 'STRAIGHTEN':
            if self.distance >= c.straighten_m:
                self.phase, self.distance = 'SEARCH', 0.0
            return c.straighten_steering, c.turn_speed_mps
        if self.phase == 'SEARCH':
            if self.distance >= c.search_m:
                self.phase, self.done = 'FAILED', True
            return 0.0, c.turn_speed_mps
        return 0.0, 0.0                                       # FAILED: stop

    @property
    def active(self):
        return self.phase not in ('IDLE',)
