"""Lane node with an extra lateral shift requested by fast_main (pedestrian "pass behind").

Run under the node name lane_node instead of the original lane node:
  python3 -m hanyang_autonomy.fast.fast_lane --ros-args -r __node:=lane_node --params-file ...

/autonomy/fast/lane_shift (Float32, metres, + right): requested shift from the configured lane offset.
The applied shift follows it at shift_rate_m_per_m per metre travelled, only while the avoidance
planner is NORMAL, no avoidance zone is armed and the cone entry is IDLE (otherwise it returns to 0).
The avoidance planner's base offset moves with it, so its LiDAR corridor and emergency arc check the
shifted path. {applied, allowed} is published as JSON on /autonomy/fast/lane_shift_applied.
"""
import json
import time
from dataclasses import replace

import rclpy
from rcl_interfaces.msg import ParameterDescriptor
from std_msgs.msg import Float32, String
from orda_interfaces.msg import OrdaDriveCommand

from ..lane.avoidance import AvoidDecision
from ..lane_node import LaneNode
from .zone_corridor import CorridorConfig, ZoneCorridor
from .entry_path import OutsideEntry
from .zone_speed import ZoneCruise

SHIFT_TOPIC = '/autonomy/fast/lane_shift'
APPLIED_TOPIC = '/autonomy/fast/lane_shift_applied'


class FastLaneNode(LaneNode):
    def __init__(self):
        super().__init__()
        ro = ParameterDescriptor(read_only=True)
        self.shift_rate = float(self.declare_parameter('fast_shift_rate_m_per_m', 0.15, ro).value)
        self.shift_max = float(self.declare_parameter('fast_shift_max_m', 3.6, ro).value)
        self.shift_timeout = float(self.declare_parameter('fast_shift_timeout_sec', 0.5, ro).value)
        # Zone speed by swing size: the small swings past the blue car and the last parked car hold at
        # 18 m/s, the 3.7 m swing around the yellow car needs 15 (16.5 hit it once, run 204359).
        # Off (0): ZS1-12 -0.43 s in the zone but 2/12 lost the lane at the yellow swing (respawns).
        self.zone_speed_cfg = self.zone_speed
        self.avoid.cfg = replace(self.avoid.cfg, return_confirm_sec=float(
            self.declare_parameter('fast_return_confirm_sec', 0.25, ro).value))
        self.return_zone = False
        self.lane_alignment = None
        self.zone_small_speed = float(self.declare_parameter('fast_zone_small_speed_mps', 0.0, ro).value)
        self.zone_small_offset = float(self.declare_parameter('fast_zone_small_offset_m', 1.5, ro).value)
        self.zone_settled_speed=float(self.declare_parameter('fast_zone_settled_speed_mps',16.0,ro).value)
        self.zone_cruise = ZoneCruise(self.zone_speed_cfg,
            min(self.zone_small_speed, self.avoid.cfg.speed_limit_mps),self.zone_small_offset,self.zone_settled_speed)
        self.zone_cruise_observed = False
        # Parked-car zone: corridor-centre planner instead of the per-obstacle bypass (zone_corridor.py).
        self.corridor_enabled = bool(self.declare_parameter('fast_corridor_enabled', False, ro).value)
        cdef = CorridorConfig()
        ccfg = CorridorConfig(**{k: type(getattr(cdef, k))(self.declare_parameter('corridor_' + k, getattr(cdef, k), ro).value)
                                 for k in cdef.__dataclass_fields__})
        self.corridor = ZoneCorridor(ccfg)
        self.corridor_active = False
        original_update = self.avoid.update

        def zone_update(ranges, angle_min, angle_inc, fit, speed_mps, dt, range_min=0.15, range_max=35.0, **kw):
            if self.corridor_enabled and self.entry.phase == 'IDLE' and (
                    self.confirm.zone or (self.corridor_active and abs(self.corridor.offset) > 0.05)):
                if not self.corridor_active:
                    self.corridor.reset()
                    self.corridor_active = True
                    self.get_logger().info('fast corridor ON')
                clusters = self.avoid._clusters(ranges, angle_min, angle_inc, range_min, range_max)
                base = self.avoid.base_offset_m
                if not self.confirm.zone:
                    clusters = []          # zone over: straight back to the base lane
                aim, cap = self.corridor.update(clusters, fit, speed_mps, dt, base)
                b = self.corridor.bounds
                self.get_logger().info(
                    f'fast corridor {self.corridor.reason} bounds={b[0]:+.2f}..{b[1]:+.2f} '
                    f'target={self.corridor.target:+.2f} offset={self.corridor.offset:+.2f} aim={aim:+.2f} '
                    f'ego={self.corridor.ego:+.2f} cap={cap:.1f} v={speed_mps:.1f}', throttle_duration_sec=0.2)
                return AvoidDecision(True, aim, cap)
            if self.corridor_active:
                self.corridor_active = False
                self.get_logger().info('fast corridor OFF')
            d = original_update(ranges, angle_min, angle_inc, fit, speed_mps, dt, range_min, range_max, **kw)
            # Traffic-light detection may disarm the zone before the physical
            # return is finished. Keep its existing cap until measured alignment.
            self.return_zone = ((self.return_zone or self.confirm.zone) and d.active)
            if (self.return_zone and (not self.confirm.zone or self.avoid.state=='RETURN')
                    and self.zone_speed_cfg > 0):
                d.speed_limit_mps = (self.zone_speed_cfg if d.speed_limit_mps is None
                                     else min(d.speed_limit_mps, self.zone_speed_cfg))
            self.fallback_policy(d, speed_mps)
            return self.person_release(d)

        self.avoid.update = zone_update
        self.entry_far_pole_m = float(self.declare_parameter('fast_shift_entry_far_pole_m', 50.0, ro).value)
        self.person_hold_release = bool(self.declare_parameter('fast_person_hold_release', True, ro).value)
        self.person_match_m = float(self.declare_parameter('fast_person_match_m', 4.0, ro).value)
        self.people = []
        self.people_at = None
        self.person_matched_at = None
        self.create_subscription(String, '/autonomy/fast/people', self.on_people, 1)
        # No YOLO detections (scoring-server DNF 2026-12-10, run F1_ND: the zone never armed without the blue
        # car's box, the car stopped behind the yellow parked car for good): after fallback_sec of LiDAR scans
        # without a detection frame, bypass any obstacle in the path (all_obstacles); restored when frames return.
        self.detect_fallback_sec = float(self.declare_parameter('fast_detection_fallback_sec', 10.0, ro).value)
        self.detections_at = None
        self.scans_since = None
        self.detect_fallback = False
        self.avoid_cfg_normal = self.avoid.cfg
        self.fb_stop_since = None
        self.fb_bypassing = False
        self.shift_target = 0.0
        self.shift_target_at = None
        self.shift_applied = 0.0
        self.shift_tick = None
        self.base_offset = self.avoid.base_offset_m
        self.outside_entry = bool(self.declare_parameter('fast_outside_entry', False, ro).value)
        if self.outside_entry:
            # Same road/vehicle margins as the existing avoidance planner. This
            # is an entry-only lateral target, not a change to the normal lane.
            room = self.avoid.cfg.vehicle_half_width_m+self.avoid.cfg.margin_m+0.2
            outside = min(2.0, max(0.0, self.avoid.cfg.road_max_m-room-self.base_offset))
            self.entry = OutsideEntry(self.entry.cfg, outside_m=outside)
            self.create_subscription(OrdaDriveCommand,'/orda/vehicle/command',self.on_entry_command,1)
        # Shift range inside the road bounds used by the avoidance planner (run 193056: a -3.6 m shift
        # from the -2.0 m lane left the road six times).
        c = self.avoid.cfg
        room = c.vehicle_half_width_m + c.margin_m + 0.2
        self.shift_min = max(-self.shift_max, min(0.0, c.road_min_m + room - self.base_offset))
        self.shift_max = min(self.shift_max, max(0.0, c.road_max_m - room - self.base_offset))
        self.get_logger().info(f'fast shift range {self.shift_min:+.2f}..{self.shift_max:+.2f} m')
        self.create_subscription(Float32, SHIFT_TOPIC, self.on_shift, 1)
        self.shift_pub = self.create_publisher(String, APPLIED_TOPIC, 1)
        compute = self.pipeline.controller.compute

        self.fit_slope = 0.0
        self.line_x = 0.0

        def shifted_compute(fit, speed_mps, extra_offset_m=0.0):
            self.fit_slope = float(fit.b)     # car yaw against the lane (dX/dZ of the centre line)
            self.line_x = float(fit.x_at(6.0))   # last seen centre line, for the lost-lane search
            self.lane_alignment = dict(stamp_ns=self.last_stamp_ns, valid=bool(fit.valid),
                confidence=float(fit.confidence),
                lateral_m=float(-fit.x_at(0.0)-self.avoid.base_offset_m),
                heading_rad=float(fit.heading_at(0.0)))
            ctrl=compute(fit, speed_mps, extra_offset_m + self.shift_applied)
            a=self.avoid
            self.zone_cruise_observed=True
            self.zone_speed=self.zone_cruise.update(self.last_stamp_ns,
                active=(self.confirm.zone and not self.corridor_enabled and self.entry.phase=='IDLE'),
                state=a.state,offset=a.offset,target=a.target,correction=a.correction,
                lateral_m=self.lane_alignment['lateral_m'],heading_rad=fit.heading_at(0.),
                steering=ctrl.steering_command,confidence=fit.confidence,limit_reason=a.limit_reason)
            if self.corridor_enabled:
                self.zone_speed=0.0
            return ctrl

        self.pipeline.controller.compute = shifted_compute

    def on_entry_command(self,msg):
        if self.entry.phase!='IDLE':
            self.entry.observe_command(msg.steering_command)

    def on_detections(self, msg):
        self.detections_at = time.monotonic()
        if self.detect_fallback:
            self.detect_fallback = False
            self.avoid.cfg = self.avoid_cfg_normal
            self.fb_bypassing = False
            self.get_logger().info('fast: detections back, obstacle bypass needs vehicle confirmation again')
        super().on_detections(msg)

    def on_scan(self, msg):
        now = time.monotonic()
        if self.scans_since is None:
            self.scans_since = now
        ref = self.detections_at if self.detections_at is not None else self.scans_since
        if (self.detect_fallback_sec > 0 and not self.detect_fallback and now - ref >= self.detect_fallback_sec):
            self.detect_fallback = True
            self.get_logger().warning(f'fast: no detection frame for {now - ref:.1f} s -> obstacles that hold '
                                      f'the car 2 s are bypassed without vehicle confirmation')
        super().on_scan(msg)

    def fallback_policy(self, d, speed_mps):
        """Without detections: bypass an obstacle only after it held the car 2 s (a parked car), back to
        normal once that bypass is over; a pinned planner with the car stopped 3 s is reset (F3_ND: bypassing
        everything deadlocked on roadside clutter, both_bypass_sides_blocked)."""
        if not self.detect_fallback:
            return
        from dataclasses import replace as dc_replace
        a, now = self.avoid, time.monotonic()
        held = d.speed_limit_mps is not None and d.speed_limit_mps < 0.5 and abs(speed_mps) < 0.3
        self.fb_stop_since = (self.fb_stop_since or now) if held else None
        stopped = 0.0 if self.fb_stop_since is None else now - self.fb_stop_since
        if a.cfg.all_obstacles:
            if a.state != 'NORMAL':
                self.fb_bypassing = True
            elif self.fb_bypassing:
                a.cfg, self.fb_bypassing = self.avoid_cfg_normal, False
                self.get_logger().info('fast fallback: bypass done, vehicle confirmation required again')
        if stopped >= 3.0 and a.limit_reason in ('both_bypass_sides_blocked', 'new_obstacle_no_bypass',
                                                 'obstacle_immediately_ahead', 'no_feasible_bypass'):
            reason = a.limit_reason
            a.reset()
            a.cfg, self.fb_bypassing, self.fb_stop_since = self.avoid_cfg_normal, False, None
            self.get_logger().warning(f'fast fallback: planner pinned ({reason}) 3 s -> reset')
        elif (stopped >= 2.0 and not a.cfg.all_obstacles
              and a.limit_reason in ('unclassified_obstacle', 'unclassified_clearance_wait')):
            a.cfg = dc_replace(self.avoid_cfg_normal, all_obstacles=True)
            self.fb_stop_since = None
            self.get_logger().warning('fast fallback: held 2 s by an unconfirmed obstacle -> bypass it')

    def on_people(self, msg):
        try:
            self.people = [tuple(float(v) for v in p[:4]) for p in json.loads(msg.data)]
            self.people_at = time.monotonic()
        except (ValueError, TypeError, IndexError):
            self.people = []

    def person_release(self, d):
        """Drop the 'unclassified' LiDAR hold when its obstacle is a camera-tracked person: the
        pedestrian planner (crossing windows + TTC brake) decides for people."""
        a = self.avoid
        if (not self.person_hold_release or d.active or d.speed_limit_mps is None or self.confirm.zone
                or a.limit_reason not in ('unclassified_obstacle', 'unclassified_clearance_wait')):
            return d
        now = time.monotonic()
        if self.people_at is None or now - self.people_at > 0.5:
            return d
        if a.limit_reason == 'unclassified_obstacle':
            o = a.corridor_obstacle
            if o is None or not any(abs(o[2] - z) <= self.person_match_m for z, *_ in self.people):
                return d
            self.person_matched_at = now
        elif self.person_matched_at is None or now - self.person_matched_at > 1.0:
            return d
        self.get_logger().info(f'fast person release {a.limit_reason} limit={d.speed_limit_mps:.1f}',
                               throttle_duration_sec=0.3)
        return AvoidDecision(False, 0.0, None)

    def on_shift(self, msg):
        self.shift_target = max(self.shift_min, min(self.shift_max, float(msg.data)))
        self.shift_target_at = time.monotonic()

    def shift_allowed(self):
        e = self.entry
        # Lap 2: the cone entry is in APPROACH from ~100 m before the barrier (CW3 lies inside it).
        # Pedestrian shifts stay allowed while the pole is far, so the car is back in lane 1 before
        # the entry shift (shift_rate 0.15 m/m: 3.6 m back in 24 m).
        far = (e.phase == 'APPROACH' and self.entry_far_pole_m > 0
               and (e.pole_m is None or e.pole_m > self.entry_far_pole_m))
        entry_idle = (not self.entry_enabled) or e.phase == 'IDLE' or far
        return self.avoid.state == 'NORMAL' and not self.confirm.zone and entry_idle

    def update_shift(self):
        now = time.monotonic()
        dt = 0.0 if self.shift_tick is None else max(0.0, min(0.2, now - self.shift_tick))
        self.shift_tick = now
        target = self.shift_target
        allowed = self.shift_allowed()
        if self.shift_target_at is None or now - self.shift_target_at > self.shift_timeout or not allowed:
            target = 0.0
        step = self.shift_rate * max(0.0, self.speed_mps) * dt + 0.5 * dt   # creeps even when slow
        self.shift_applied += max(-step, min(step, target - self.shift_applied))
        if self.avoid.state == 'NORMAL':
            self.avoid.base_offset_m = self.base_offset + self.shift_applied
        elif abs(self.shift_applied) > 1e-3:
            # Avoidance started while shifted: hand it the plain lane (its offsets are relative).
            self.shift_applied = 0.0
            self.avoid.base_offset_m = self.base_offset
    def publish_shift(self):
        self.shift_pub.publish(String(data=json.dumps({'applied': round(self.shift_applied, 3),
                                                       'allowed': bool(self.shift_allowed()),
                                                       'min': self.shift_min, 'max': self.shift_max,
                                                       'slope': round(self.fit_slope, 4),
                                                       'line_x': round(self.line_x, 3),
                                                       'avoid_reason': self.avoid.limit_reason or '',
                                                       'alignment': self.lane_alignment})))

    def update_zone_cap(self):
        self.zone_speed = self.zone_speed_cfg
        if self.corridor_enabled:
            self.zone_speed = 0.0       # the corridor planner sets its own speed
            return

    def on_image(self, msg):
        previous_stamp = self.last_stamp_ns
        self.lane_alignment = None
        self.zone_cruise_observed=False
        try:
            self.update_zone_cap()
            self.update_shift()
            if self.outside_entry and self.entry.phase == 'APPROACH':
                # Obstacle/emergency checks must follow the shifted corridor.
                # update_shift restores the normal base outside this phase.
                self.avoid.base_offset_m += self.entry.offset_m
        except Exception as error:     # never break lane driving over the shift
            self.get_logger().warning(f'fast shift failed: {error}', throttle_duration_sec=1.0)
            self.shift_applied = 0.0
            self.avoid.base_offset_m = self.base_offset
        super().on_image(msg)
        if not self.zone_cruise_observed:
            self.zone_cruise.reset()
        if self.last_stamp_ns != previous_stamp:
            self.publish_shift()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = FastLaneNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
