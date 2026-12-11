"""Measured exit preparation and timestamp-preserving control-source handoff."""
import math

from ..cone_transition import ConeTransition, midpoint
from ..decision import Sample


class FastConeTransition(ConeTransition):
    def __init__(self, config, min_exit_distance_m=20.0):
        super().__init__(config)
        self.min_exit_distance_m = min_exit_distance_m

    def step(self, now, sensor_stamp_ns, speed, scan=None):
        # A virtual centre line may remain valid until the final pair disappears.
        # Prepare its measured exit while that pair is still observed, rather
        # than requiring a missing-corridor/SAFE_STOP tick to enter TAIL first.
        value = self.measurement
        c = self.config
        if (self.active and not self.failed and self.phase == 'TRACK'
                and self.distance >= max(c.cone_exit_min_distance_m, self.min_exit_distance_m)
                and self.current_pair and self.full_seen and self.pair
                and self.pair_seen_at is not None and 0 <= now - self.pair_seen_at <= .35
                and value is not None and value.scan_valid and sensor_stamp_ns is not None
                and -c.future_stamp_tolerance_sec <= (sensor_stamp_ns - value.stamp_ns) / 1e9
                    <= c.result_max_sensor_age_sec
                and self.road_fresh(now, sensor_stamp_ns) and self.road_streak >= 5
                and 2 < math.hypot(*self.road.center) < 18):
            x, y = midpoint(self.pair)
            if x < c.cone_exit_turn_lead_m and abs(y) < 1.8:
                self.phase = 'TAIL'
        # Reuse the original merge geometry, obstacle stop, clearance, budgets
        # and asphalt-entry completion conditions without changing their values.
        return super().step(now, sensor_stamp_ns, speed, scan)


def install_exit_sample(engine, result, now, sensor_stamp_ns, received_at):
    """Switch from scan -> road -> lane clocks only at a verified handoff.

    Each producer has its own monotonic sensor sequence. A fresh road/lane frame
    may precede the last scan; the shared cone slot must accept that first frame.
    Keep its actual sensor stamp AND original receipt time, including duplicates.
    Ordinary results still use DecisionEngine.update's ordering checks.
    """
    c = engine.config
    if (not result.valid or result.confidence < c.min_confidence
            or sensor_stamp_ns is None or received_at is None
            or not 0 <= now - received_at <= c.result_timeout_sec
            or not -c.future_stamp_tolerance_sec <= (sensor_stamp_ns - result.stamp_ns) / 1e9
                <= c.result_max_sensor_age_sec):
        return False
    engine.samples['cone'] = Sample(result, received_at)
    return True
