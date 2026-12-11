"""Measured small-swing cruise; the original obstacle/braking caps still win."""
import math


class ZoneCruise:
    def __init__(self, base_mps, cruise_mps, small_offset_m=1.5, settled_mps=16.0):
        self.base_mps, self.cruise_mps = base_mps, max(base_mps, cruise_mps)
        self.small_offset_m = small_offset_m
        self.settled_mps=min(self.cruise_mps,max(base_mps,settled_mps))
        self.reset()

    def reset(self):
        self.since_ns = self.last_ns = None
        self.wanted_mps=self.base_mps
        self.diagnostics = dict(reason='inactive', cap_mps=self.base_mps)

    def update(self, stamp_ns, *, active, state, offset, target, correction,
               lateral_m, heading_rad, steering, confidence, limit_reason):
        values=(offset,target,correction,lateral_m,heading_rad,steering,confidence)
        error=abs(offset+correction-lateral_m)
        settled=(self.base_mps>0 and self.cruise_mps>self.base_mps and active and state=='PASSING'
              and all(math.isfinite(v) for v in values) and confidence>=0.5
              and abs(target-offset)<0.05 and error<=2.0
              and abs(heading_rad)<=0.25 and abs(steering)<=65.0
              and not limit_reason)
        small=(settled and max(abs(offset),abs(target))<self.small_offset_m
               and error<=1.0 and abs(heading_rad)<=0.18 and abs(steering)<=45.0)
        wanted=self.cruise_mps if small else self.settled_mps if settled else self.base_mps
        good=wanted>self.base_mps
        if not good or wanted!=self.wanted_mps or (self.last_ns is not None and
                        not 0<stamp_ns-self.last_ns<=200_000_000):
            self.since_ns=None
        if good and self.since_ns is None:
            self.since_ns=stamp_ns
        stable=good and stamp_ns-self.since_ns>=150_000_000
        self.last_ns=stamp_ns
        self.wanted_mps=wanted
        cap=wanted if stable else self.base_mps
        self.diagnostics=dict(reason=('measured_small_swing' if small else 'measured_settled') if stable else
            'confirming' if good else 'base_guard',cap_mps=cap,error_m=error,
            heading_rad=heading_rad,steering=steering)
        return cap
