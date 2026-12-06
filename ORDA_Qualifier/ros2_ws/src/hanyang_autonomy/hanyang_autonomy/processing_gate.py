"""Throttle optional work only while fresh main status permits it."""
import json
import math


class ProcessingGate:
    def __init__(self, role, enabled=False, standby_hz=None, status_timeout=.25):
        if role not in ('lane', 'road'):
            raise ValueError('Unknown processing role')
        self.role, self.enabled = role, enabled
        self.standby_hz = standby_hz if standby_hz is not None else (8. if role == 'lane' else 1.)
        if (type(enabled) is not bool or not math.isfinite(self.standby_hz)
                or self.standby_hz <= 0 or not 0 < status_timeout <= .5):
            raise ValueError('Invalid processing schedule')
        self.status_timeout = status_timeout
        self.status = self.received_at = self.status_stamp = None
        self.last_processed = self.last_profile = None
        self.processed = self.skipped = 0

    def observe(self, payload, now):
        try:
            if len(payload) > 65536:
                raise ValueError('Oversized main status')
            d = json.loads(payload)
            if (not isinstance(d, dict) or type(d.get('schema_version')) is not int or d['schema_version'] != 1
                    or d.get('route_mode') not in ('LANE', 'CONE')
                    or d.get('mode') not in ('WAIT', 'LANE', 'CONE', 'SAFE_STOP', 'SIGNAL_WAIT', 'BARRIER_WAIT', 'FINISHED')
                    or d.get('cone_phase') not in ('TRACK', 'TAIL', 'MERGE', 'HANDOFF')
                    or type(d.get('sensor_stamp_ns')) is not int or d['sensor_stamp_ns'] < 0):
                raise ValueError('Invalid main status')
            stamp = d['sensor_stamp_ns']
            if self.status_stamp is not None and stamp <= self.status_stamp:
                return False  # Duplicate messages cannot renew standby permission.
            self.status, self.received_at, self.status_stamp = d, now, stamp
            return True
        except (ValueError, TypeError, RecursionError):
            self.status = None
            return False

    def profile(self, now):
        if (not self.enabled or self.status is None or self.received_at is None
                or not 0 <= now - self.received_at <= self.status_timeout):
            return 'active'  # Missing/malformed/stale status restores full processing.
        s = self.status
        if self.role == 'lane':
            return ('standby' if s['mode'] == 'CONE' and s['route_mode'] == 'CONE'
                    and s['cone_phase'] == 'TRACK' else 'active')
        return 'active' if s['route_mode'] == 'CONE' else 'standby'

    def allow(self, now):
        profile = self.profile(now)
        period = 1. / self.standby_hz if profile == 'standby' else .08 if self.role == 'road' else 0.
        resume = profile == 'active' and self.last_profile == 'standby'
        self.last_profile = profile
        if not resume and self.last_processed is not None and now - self.last_processed < period:
            self.skipped += 1
            return False
        self.last_processed = now
        self.processed += 1
        return True

    def reset(self):
        self.status = self.received_at = self.status_stamp = None
        self.last_processed = self.last_profile = None
