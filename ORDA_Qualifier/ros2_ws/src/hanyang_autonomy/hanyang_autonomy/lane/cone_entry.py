"""Turn from the main road into the cone area when its barrier is open (lap 2+).

Course (simulator captures 2026-12-04): the cone area is grass on the LEFT of the road. A
barrier pole stands on the left road edge; when open (camera label barrier_open) the car turns
left past it into the area. The cone module takes over once the observer sees the corridor
entry ahead (main route_mode becomes CONE). Distances come from speed integration; the turn is
open loop with the cone team's steering model (100 = 0.55 rad, wheelbase 2.5 m). All values
are initial estimates for tuning in the simulator.
"""
from dataclasses import dataclass


@dataclass
class EntryConfig:
    min_confidence: float = 0.5
    confirm_frames: int = 2
    left_max_x_ratio: float = 0.5     # barrier box centre must be in the left half
    passed_x_ratio: float = 0.2       # pole considered at the image edge (beside) below this
    speed_mps: float = 4.0
    after_pole_m: float = 3.0         # drive on after the pole leaves the view, then turn
    turn_steering: float = -60.0      # left
    turn_m: float = 7.6               # ~60 deg at R ~7.3 m
    straighten_steering: float = 60.0
    straighten_m: float = 7.6
    search_m: float = 15.0            # creep straight while the cone observer looks for the corridor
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
        self.done = False             # entered (or gave up) once; never re-trigger

    def observe(self, stamp_ns, width, boxes):
        """boxes: confident barrier_open xyxy from the camera frame at stamp_ns."""
        if self.done:
            return
        c = self.cfg
        left = [b for b in boxes if (b[0] + b[2]) / 2 <= c.left_max_x_ratio * width]
        if self.phase == 'IDLE':
            self.seen = self.seen + 1 if left else 0
            if self.seen >= c.confirm_frames:
                self.phase, self.last_seen_ns = 'APPROACH', stamp_ns
        elif self.phase == 'APPROACH':
            if left:
                self.last_seen_ns = stamp_ns
                if min((b[0] + b[2]) / 2 for b in left) <= c.passed_x_ratio * width:
                    self.phase, self.distance = 'PASS', 0.0
            elif (stamp_ns - self.last_seen_ns) / 1e9 > c.lost_sec:
                self.phase, self.distance = 'PASS', 0.0          # left the view at the edge

    def route_is_cone(self):
        """Main switched to the cone module: the entry is complete."""
        if self.phase != 'IDLE':
            self.phase, self.done = 'IDLE', True

    def step(self, speed_mps, dt):
        """-> (steering or None to keep lane steering, speed cap or None)."""
        c = self.cfg
        if self.phase in ('IDLE', 'APPROACH'):
            return None, (c.speed_mps if self.phase == 'APPROACH' else None)
        self.distance += max(0.0, speed_mps) * max(0.0, dt)
        if self.phase == 'PASS':
            if self.distance >= c.after_pole_m:
                self.phase, self.distance = 'TURN_IN', 0.0
            return None, c.speed_mps
        if self.phase == 'TURN_IN':
            if self.distance >= c.turn_m:
                self.phase, self.distance = 'STRAIGHTEN', 0.0
            return c.turn_steering, c.speed_mps
        if self.phase == 'STRAIGHTEN':
            if self.distance >= c.straighten_m:
                self.phase, self.distance = 'SEARCH', 0.0
            return c.straighten_steering, c.speed_mps
        if self.phase == 'SEARCH':
            if self.distance >= c.search_m:
                self.phase, self.done = 'FAILED', True
            return 0.0, c.speed_mps
        return 0.0, 0.0                                       # FAILED: stop

    @property
    def active(self):
        return self.phase not in ('IDLE',)
