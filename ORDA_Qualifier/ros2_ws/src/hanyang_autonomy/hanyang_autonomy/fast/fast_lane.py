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
import math
import time

import rclpy
from rcl_interfaces.msg import ParameterDescriptor
from std_msgs.msg import Float32, String

from ..lane.avoidance import AvoidDecision
from ..lane_node import LaneNode
from .entry_tune import ReturnSmoother, base_passes, curve_overshoot_correction, leaving_left, mask_boxes, people_leaving_path, preview_offset, release_stays, scaled_pursuit
from .zone_corridor import CorridorConfig, ZoneCorridor
from .zone_line import ZoneLine, ZoneLineConfig

SHIFT_TOPIC = '/autonomy/fast/lane_shift'
APPLIED_TOPIC = '/autonomy/fast/lane_shift_applied'


class FastLaneNode(LaneNode):
    def __init__(self):
        super().__init__()
        ro = ParameterDescriptor(read_only=True)
        self.shift_rate = float(self.declare_parameter('fast_shift_rate_m_per_m', 0.15, ro).value)
        self.shift_max = float(self.declare_parameter('fast_shift_max_m', 3.6, ro).value)
        # Debug frames 1211-0050: the car entered the parked-car zone still shifted into lane 2 by the first
        # crosswalk (blue car in lane 2 straight ahead -> swing back to lane 1, then the yellow-car swing).
        self.shift_return_rate = float(self.declare_parameter('fast_shift_return_m_per_m', 0.0, ro).value)
        self.shift_timeout = float(self.declare_parameter('fast_shift_timeout_sec', 0.5, ro).value)
        # Zone speed by swing size: the small swings past the blue car and the last parked car hold at
        # 18 m/s, the 3.7 m swing around the yellow car needs 15 (16.5 hit it once, run 204359).
        # Off (0): ZS1-12 -0.43 s in the zone but 2/12 lost the lane at the yellow swing (respawns).
        self.zone_speed_cfg = self.zone_speed
        self.zone_small_speed = float(self.declare_parameter('fast_zone_small_speed_mps', 0.0, ro).value)
        self.zone_small_offset = float(self.declare_parameter('fast_zone_small_offset_m', 1.5, ro).value)
        # Zone entry run-in: from zone ON until the first bypass starts the car stays in its lane, so it may
        # drive at this speed there (the avoidance hold still brakes for range / confirmation); zone_speed_mps
        # from the first bypass to zone OFF (yellow-car swing unchanged). 0 = off.
        self.zone_free_speed = float(self.declare_parameter('fast_zone_free_speed_mps', 0.0, ro).value)
        self.zone_bypassed = False
        # True: the free speed whenever the bypass is idle (NORMAL), not only before the first bypass;
        # LiDAR range braking (avoid hold) still slows the car for the next car ahead.
        self.zone_free_any = bool(self.declare_parameter('fast_zone_free_any_normal', False, ro).value)
        # Free speed once a bypass has been done (the left bend follows the zone; 22.2 lost the lane there,
        # batch 1212-1857 za222-4). 0 = fast_zone_free_speed_mps.
        self.zone_free_after = float(self.declare_parameter('fast_zone_free_after_mps', 0.0, ro).value)
        # Far range: a LiDAR obstacle in the corridor ahead -> brake along this deceleration so the car is at
        # zone_speed_mps when it is fast_zone_approach_start_m away (the bypass is planned from ~14 m). 0 = off.
        self.zone_app_decel = float(self.declare_parameter('fast_zone_approach_decel_mps2', 0.0, ro).value)
        self.zone_app_start = float(self.declare_parameter('fast_zone_approach_start_m', 16.0, ro).value)
        self.zone_done_one = False
        # Back from a bypass the car can cross its lane at 20-25 deg and run off the left edge (5 of 190 runs, RESPAWN):
        # when its line this far ahead passes the left limit (right of the centre line +), slow down so the steering
        # rate straightens it in fewer metres. 0 m/s = off.
        self.zone_left_mps = float(self.declare_parameter('fast_zone_left_guard_mps', 0.0, ro).value)
        self.zone_left_m = float(self.declare_parameter('fast_zone_left_guard_m', -3.2, ro).value)
        self.zone_left_preview = float(self.declare_parameter('fast_zone_left_guard_preview_m', 8.0, ro).value)
        self.zone_left_on = False
        # Parked-car zone: corridor-centre planner instead of the per-obstacle bypass (zone_corridor.py).
        self.corridor_enabled = bool(self.declare_parameter('fast_corridor_enabled', False, ro).value)
        cdef = CorridorConfig()
        ccfg = CorridorConfig(**{k: type(getattr(cdef, k))(self.declare_parameter('corridor_' + k, getattr(cdef, k), ro).value)
                                 for k in cdef.__dataclass_fields__})
        self.corridor = ZoneCorridor(ccfg)
        self.corridor_active = False
        # Parked-car zone at full speed: one line through the gaps from remembered LiDAR returns (zone_line.py).
        self.zone_line_enabled = bool(self.declare_parameter('fast_zone_line_enabled', False, ro).value)
        zdef = ZoneLineConfig()
        zcfg = ZoneLineConfig(**{k: type(getattr(zdef, k))(self.declare_parameter('zline_' + k, getattr(zdef, k), ro).value)
                                 for k in zdef.__dataclass_fields__})
        self.zone_line = ZoneLine(zcfg)
        self.zone_line_active = False
        self.zone_line_failed = False
        self.zone_line_stall = 0.0
        original_update = self.avoid.update

        def zone_update(ranges, angle_min, angle_inc, fit, speed_mps, dt, range_min=0.15, range_max=35.0, **kw):
            if self.zone_line_failed and not self.confirm.zone and self.avoid.state == 'NORMAL':
                self.zone_line_failed = False          # next zone: try the line again
            if self.zone_line_enabled and not self.zone_line_failed and self.entry.phase == 'IDLE' and (
                    self.confirm.zone or (self.zone_line_active and abs(self.last_avoid_offset) > 0.05)):
                if not self.zone_line_active:
                    self.zone_line.reset()
                    self.zone_line_active = True
                    self.get_logger().info('fast zone line ON')
                clusters = self.avoid._clusters(ranges, angle_min, angle_inc, range_min, range_max)
                if not self.confirm.zone:
                    clusters = []          # zone over: remembered returns only, then back to the base lane
                cc = self.pipeline.controller.cfg
                look = min(cc.lookahead_max_m, max(cc.lookahead_min_m, cc.lookahead_base_m + cc.lookahead_gain_s * max(0.0, speed_mps)))
                zl = self.zone_line
                aim, cap = zl.update(clusters, fit, speed_mps, dt, self.avoid.base_offset_m, look, bool(self.confirm.zone))
                pl = zl.plan
                self.get_logger().info(
                    f'fast zone line {zl.reason} aim={aim:+.2f} ego={zl.ego:+.2f} '
                    f'plan@0/10/20/30={pl[0][1]:+.2f}/{pl[10][1]:+.2f}/{pl[20][1]:+.2f}/{pl[30][1]:+.2f} '
                    f'cor={zl.correction:+.2f} obs={len(zl.cells)} cap={"-" if cap is None else f"{cap:.1f}"} v={speed_mps:.1f}',
                    throttle_duration_sec=0.1)
                held = cap is not None and cap < 0.5 and abs(speed_mps) < 0.3
                self.zone_line_stall = (self.zone_line_stall + dt) if held else 0.0
                if self.zone_line_stall > 2.0:
                    # Stuck behind a closed gap (or after contact): hand the rest of the zone to the bypass planner.
                    self.zone_line_failed, self.zone_line_active, self.zone_line_stall = True, False, 0.0
                    self.get_logger().warning('fast zone line: held 2 s -> bypass planner for the rest of the zone')
                else:
                    self.last_avoid_offset = float(aim)
                    return AvoidDecision(True, aim, cap)
            if self.zone_line_active:
                self.zone_line_active = False
                self.get_logger().info('fast zone line OFF')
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
            a = self.avoid
            # Vehicle-sized corridor obstacle in the zone: plan the bypass from vehicle_reach_m instead of
            # detection_max (yellow car: the 3.4 m swing started at 14 m and the car lagged ~3 m behind the
            # plan -> obstacle_immediately_ahead, lane lost, RESPAWN in ~1/3 of runs). Small returns keep 14 m.
            o = a.corridor_obstacle
            wide = o is not None and (o[1] - o[0]) >= self.vehicle_width_m
            if self.vehicle_reach_m > 0:
                a.cfg.detection_max_m = (self.vehicle_reach_m if self.confirm.zone and a.state == 'NORMAL' and wide
                                         else self.detection_max_base)
            prev = (a.state, a.target, a.extent, a.side)
            d = original_update(ranges, angle_min, angle_inc, fit, speed_mps, dt, range_min, range_max, **kw)
            self.fallback_policy(d, speed_mps)
            # Bypass target re-associated to a narrow return beside the car being passed (0.3-0.7 m wide) and
            # widened by it (+3.6..+3.7 m): keep the previous target (batch 1210-1943 base-2, cone20-3).
            if (self.narrow_guard_m > 0 and prev[0] in ('AVOID_OUT', 'PASSING') and a.state in ('AVOID_OUT', 'PASSING')
                    and prev[2] is not None and a.extent is not None and a.side == prev[3]
                    and (prev[2][1] - prev[2][0]) >= self.narrow_guard_m > (a.extent[1] - a.extent[0])
                    and a.side * (a.target - prev[1]) > 0.05):
                self.get_logger().info(f'fast narrow guard: target {a.target:+.2f} -> {prev[1]:+.2f} '
                                       f'(extent {a.extent[0]:+.2f}..{a.extent[1]:+.2f})', throttle_duration_sec=0.3)
                over = a.side * (a.offset - prev[1])
                a.target, a.extent = prev[1], prev[2]
                if over > 0:
                    a.offset -= a.side * over
                    d = AvoidDecision(d.active, d.offset_m - a.side * over, d.speed_limit_mps)
            # An obstacle the base lane passes anyway (third car, right of the centre line): the planner held the car
            # just clear of it at +0.8..+2.2 m until it was behind, then returned late in the exit bend (75 runs
            # 1213: lap 1 26.87 s, 13/59 exit swings, against 26.59 s, 1/16 without that detour). Go back at once.
            if (self.side_return and self.confirm.zone and a.state in ('AVOID_OUT', 'PASSING') and a.extent is not None
                    and base_passes(a.extent, a.side, a.target, a.base_offset_m,
                                    a.cfg.vehicle_half_width_m + a.cfg.margin_m + 0.05)):
                self.get_logger().info(f'fast side return: target {a.target:+.2f} -> +0.00 offset {a.offset:+.2f} '
                                       f'(extent {a.extent[0]:+.2f}..{a.extent[1]:+.2f})')
                a.target = 0.0
            d = self.drift_cap(d)
            d = self.person_release(d)
            if self.avoid_preview_gain > 0 and a.state in ('AVOID_OUT', 'RETURN') and d.active:
                cc = self.pipeline.controller.cfg
                look = min(cc.lookahead_max_m, max(cc.lookahead_min_m, cc.lookahead_base_m + cc.lookahead_gain_s * max(0.0, speed_mps)))
                aimed = preview_offset(d.offset_m, a.target + (d.offset_m - a.offset), a.cfg.lateral_per_m, look,
                                       self.avoid_preview_gain)
                if abs(aimed - d.offset_m) > 1e-3:
                    self.get_logger().info(f'fast avoid preview {d.offset_m:+.2f} -> {aimed:+.2f} ({a.state}, L={look:.1f})',
                                           throttle_duration_sec=0.3)
                    d = AvoidDecision(d.active, aimed, d.speed_limit_mps)
            if self.cone_handoff_pending and fit is not None and fit.valid:
                # Back on the road after the cones: start the lane target where the car really is and
                # converge at the return rate (gs run 18:06: 1.2 m left of the lane at 15 m/s -> weave).
                start = max(-3.0, min(3.0, -fit.x_at(0.0) - self.avoid.base_offset_m))
                self.return_smoother.offset = start
                self.handoff_until = time.monotonic() + 3.0      # slower convergence right after the exit
                self.cone_handoff_pending = False
                self.get_logger().info(f'fast cone hand-off: lane target from {start:+.2f} m')
            rate = self.return_smoother.per_m
            if self.handoff_per_m > 0 and time.monotonic() < self.handoff_until:
                self.return_smoother.per_m = self.handoff_per_m
            smooth = self.return_smoother.apply(d.offset_m, speed_mps, dt,
                                                episode_over=self.avoid.state == 'NORMAL' and not self.confirm.zone)
            self.return_smoother.per_m = rate
            if abs(smooth - d.offset_m) > 1e-3:
                self.get_logger().info(f'fast return smoothing {smooth:+.2f} (planner {d.offset_m:+.2f}) '
                                       f'{self.avoid.state} v={speed_mps:.1f}', throttle_duration_sec=0.3)
                d = AvoidDecision(d.active, smooth, d.speed_limit_mps)
            self.last_avoid_offset = float(d.offset_m)     # incl. the return smoother after the zone
            return d

        # Gentle return to the base lane after a bypass (entry_tune.ReturnSmoother); 0 = off.
        self.return_smoother = ReturnSmoother(
            float(self.declare_parameter('fast_return_per_m', 0.12, ro).value),
            float(self.declare_parameter('fast_return_min_rate_mps', 0.5, ro).value))
        self.avoid.update = zone_update
        # Bypass target at most this far beyond the no-drift requirement (extent + half width + margin + 0.05);
        # < 0 = off. The planner adds the car's lag behind its own offset ('drift', up to 1 m) to the bypass
        # and only ever widens it, so the yellow-car bypass ratcheted from +2.5 to +3.2 m (full lane 2), the red
        # car then blocked that line and the car swung back (1212 R1b: 2 swings; 1211 DNF: offset +4.03).
        self.drift_cap_m = float(self.declare_parameter('fast_avoid_drift_cap_m', -1.0, ro).value)
        # Aim the lane controller at the bypass plan's offset at the look-ahead point (entry_tune.preview_offset).
        self.avoid_preview_gain = float(self.declare_parameter('fast_avoid_preview_gain', 0.0, ro).value)
        self.vehicle_reach_m = float(self.declare_parameter('fast_vehicle_reach_m', 0.0, ro).value)
        self.vehicle_width_m = float(self.declare_parameter('fast_vehicle_width_m', 1.2, ro).value)
        self.side_return = bool(self.declare_parameter('fast_avoid_side_return', False, ro).value)
        self.narrow_guard_m = float(self.declare_parameter('fast_narrow_guard_m', 0.0, ro).value)
        self.detection_max_base = float(self.avoid.cfg.detection_max_m)
        self.post_cone_lane2 = bool(self.declare_parameter('fast_post_cone_lane2', False, ro).value)
        self.post_cone_lane2_on = False
        self.cone_handoff_smooth = bool(self.declare_parameter('fast_cone_handoff_smooth', True, ro).value)
        self.cone_handoff_pending = False
        self.last_route_mode = None
        # After the cone exit the target moved at 0.12 m/m but the car lagged ~1.7 m behind it (v6) -> weave.
        self.handoff_per_m = float(self.declare_parameter('fast_cone_handoff_per_m', 0.06, ro).value)
        self.handoff_until = 0.0
        # Cone entry pursuit corrected by the simulator yaw gain (entry_tune.scaled_pursuit); 1 = original.
        self.entry_pursuit_gain = float(self.declare_parameter('fast_entry_pursuit_gain', 2.0, ro).value)
        if self.entry_pursuit_gain != 1.0:
            ecfg = self.entry.cfg
            self.entry.pursuit = lambda x, y: scaled_pursuit(x, y, self.entry_pursuit_gain,
                                                             ecfg.wheelbase_m, ecfg.max_wheel_angle_rad)
        self.get_logger().info(f'fast entry pursuit gain {self.entry_pursuit_gain}, return '
                               f'{self.return_smoother.per_m} m/m')
        self.entry_far_pole_m = float(self.declare_parameter('fast_shift_entry_far_pole_m', 50.0, ro).value)
        self.person_hold_release = bool(self.declare_parameter('fast_person_hold_release', True, ro).value)
        self.person_match_m = float(self.declare_parameter('fast_person_match_m', 4.0, ro).value)
        # Never release the LiDAR stop for a person this close (gs run 18:15: runner first seen 16 m ahead at
        # 15 m/s after the cone exit, the 0 m/s hold was released at ~7 m, PEDESTRIAN +15 s).
        self.person_release_min_m = float(self.declare_parameter('fast_person_release_min_m', 8.0, ro).value)
        # Closer than that: release only for people already past the middle of the path and running out of it, at
        # least this far beside the car on arrival (gs 1213-1905/1912: the hold braked 19.4 -> 13.4 m/s behind
        # runners that had just cleared the path 5 m ahead, 3 of 10 runs). 0 = off.
        self.person_release_clear_m = float(self.declare_parameter('fast_person_release_clear_m', 0.0, ro).value)
        self.person_release_before_m = float(self.declare_parameter('fast_person_release_before_m', 0.0, ro).value)
        self.people = []
        self.people_at = None
        self.people_seen = ([], None)      # last non-empty list: a close runner's box leaves the image
        self.person_leaving_at = None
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
        self.fit_a = None
        self.last_avoid_offset = 0.0

        # Off by default (fast_curve_match_gain 0): remove the excess bend steering at speed.
        self.curve_match_gain = float(self.declare_parameter('fast_curve_match_gain', 0.0, ro).value)
        right_max = float(self.declare_parameter('fast_avoid_right_steer_max', 999.0, ro).value)
        self.avoid_right_max = right_max if right_max < 100.0 else None
        self.zone_bypass_count, self.zone_last_state = 0, 'NORMAL'   # bypasses since zone ON (1 = yellow car)
        ecfg = self.entry.cfg
        self.curve_need = 100.0 * ecfg.wheelbase_m / (ecfg.yaw_gain * ecfg.max_wheel_angle_rad)

        def shifted_compute(fit, speed_mps, extra_offset_m=0.0):
            self.fit_slope = float(fit.b)     # car yaw against the lane (dX/dZ of the centre line)
            self.line_x = float(fit.x_at(6.0))   # last seen centre line, for the lost-lane search
            self.fit_a = float(fit.a) if fit.valid else None   # centre line at the car (measured ego position)
            out = compute(fit, speed_mps, extra_offset_m + self.shift_applied)
            if (out is not None and self.avoid_right_max is not None and self.confirm.zone
                    and self.avoid.state in ('AVOID_OUT', 'PASSING') and self.avoid.target > 0.3
                    and self.zone_bypass_count == 1):
                # Rightward bypass (yellow car) on the zone's left bend: the swing comes from less left
                # steering; a right command (+12..+39) turned the camera off the line (lane_lost PASSING,
                # batches 1212-1857..1958, 5 runs).
                out.steering_command = min(out.steering_command, self.avoid_right_max)
            if out is not None and self.curve_match_gain > 0:
                cc = self.pipeline.controller.cfg
                corr = curve_overshoot_correction(out.curvature, out.lookahead_m, cc.k_e, cc.k_psi,
                                                  self.curve_need, self.curve_match_gain)
                out.steering_command = max(-100.0, min(100.0, out.steering_command + corr))
            return out

        self.pipeline.controller.compute = shifted_compute
        # Vehicle boxes (YOLO) are blacked out before the yellow centre-line mask (entry_tune.mask_boxes).
        self.mask_vehicles = bool(self.declare_parameter('fast_lane_mask_vehicles', False, ro).value)
        self.vehicle_boxes, self.vehicle_boxes_at, self.vehicle_src = [], None, (640, 360)
        original_fit = self.pipeline.fit

        def masked_fit(bgr, speed_mps, dt):
            raw = bgr
            if (self.mask_vehicles and self.vehicle_boxes and self.vehicle_boxes_at is not None
                    and time.monotonic() - self.vehicle_boxes_at <= 0.25):
                bgr = mask_boxes(bgr, self.vehicle_boxes, self.vehicle_src)
            fit = original_fit(bgr, speed_mps, dt)
            if self.dump_dir:
                try:
                    self.dump_frame(raw, fit, speed_mps)
                except Exception as error:      # debugging aid only
                    self.get_logger().warning(f'fast dump failed: {error}', throttle_duration_sec=5.0)
            return fit

        self.pipeline.fit = masked_fit
        # Debug frames (zone, cone entry/exit): camera + centre-line fit + planned line, to dump_dir (cwd-relative).
        self.dump_dir = str(self.declare_parameter('fast_dump_dir', '', ro).value)
        self.dump_max = int(self.declare_parameter('fast_dump_max', 400, ro).value)
        self.dump_every = int(self.declare_parameter('fast_dump_every', 3, ro).value)
        self.dump_n = self.dump_seen = 0
        self.dump_t0 = time.monotonic()
        if self.dump_dir:
            import os
            self.dump_dir = os.path.join(self.dump_dir, time.strftime('%m%d-%H%M%S'))
            os.makedirs(self.dump_dir, exist_ok=True)
            self.get_logger().info(f'fast dump frames to {os.path.abspath(self.dump_dir)}')

    def on_detections(self, msg):
        self.detections_at = time.monotonic()
        if self.mask_vehicles:
            try:
                from ..judgment import decode_detections
                frame = decode_detections(msg.data)
                self.vehicle_boxes = [tuple(o.xyxy) + (o.confidence,) for o in frame.objects if o.label == 'vehicle']
                self.vehicle_src = (frame.image_width, frame.image_height)
                self.vehicle_boxes_at = time.monotonic()
            except (ValueError, TypeError, AttributeError):
                self.vehicle_boxes = []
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

    def on_status(self, msg):
        super().on_status(msg)
        try:
            mode = json.loads(msg.data).get('route_mode')
        except Exception:
            return
        if self.cone_handoff_smooth and self.last_route_mode == 'CONE' and mode == 'LANE':
            self.cone_handoff_pending = True
        if self.post_cone_lane2 and self.last_route_mode == 'CONE' and mode == 'LANE' and not self.post_cone_lane2_on:
            self.post_cone_lane2_on = True
            self.get_logger().info('fast post-cone: driving on to lane 2')
        self.last_route_mode = mode

    def dump_frame(self, bgr, fit, speed_mps):
        import cv2
        from ..lane import bev
        handoff = self.last_route_mode == 'CONE' or self.entry.phase != 'IDLE' or self.post_cone_lane2_on
        if not (self.confirm.zone or self.avoid.state != 'NORMAL' or handoff) or self.dump_n >= self.dump_max:
            return
        self.dump_seen += 1
        if self.dump_seen % max(1, self.dump_every):
            return
        img = bgr.copy()
        h, w = img.shape[:2]
        sx, sy = w / 640.0, h / 360.0

        def draw(xfun, colour):
            pts = []
            for k in range(25):
                z = 3.0 + k * 0.7
                u, v = bev.ground_to_image(xfun(z), z)
                if 0 <= u < 640 and 0 <= v < 360:
                    pts.append((int(u * sx), int(v * sy)))
            for p, q in zip(pts, pts[1:]):
                cv2.line(img, p, q, colour, 2)
        if fit is not None and fit.valid:
            draw(fit.x_at, (0, 255, 255))                                            # centre line fit
            base = self.avoid.base_offset_m
            draw(lambda z: fit.x_at(z) + base + self.avoid.offset, (255, 0, 255))     # planned line
        for x1, y1, x2, y2, conf in (self.vehicle_boxes or []):
            fx, fy = w / self.vehicle_src[0], h / self.vehicle_src[1]
            cv2.rectangle(img, (int(x1 * fx), int(y1 * fy)), (int(x2 * fx), int(y2 * fy)), (0, 0, 255), 1)
        a = self.avoid
        text = (f't={time.monotonic() - self.dump_t0:6.2f} v={speed_mps:4.1f} zone={int(self.confirm.zone)} {a.state} '
                f'off={a.offset:+.2f} tgt={a.target:+.2f} ego={0.0 if a.ego is None else a.ego:+.2f} '
                f'fit={"ok" if fit is not None and fit.valid else "--"} {self.entry.phase} {self.last_route_mode}')
        cv2.putText(img, text, (4, 14), cv2.FONT_HERSHEY_SIMPLEX, 0.38, (255, 255, 255), 1, cv2.LINE_AA)
        import os
        cv2.imwrite(os.path.join(self.dump_dir, f'{self.dump_n:04d}.jpg'), img, [cv2.IMWRITE_JPEG_QUALITY, 80])
        self.dump_n += 1

    def on_people(self, msg):
        try:
            self.people = [tuple(float(v) for v in p[:4]) for p in json.loads(msg.data)]
            self.people_at = time.monotonic()
            if self.people:
                self.people_seen = (self.people, self.people_at)
        except (ValueError, TypeError, IndexError):
            self.people = []

    def drift_cap(self, d):
        a = self.avoid
        if (self.drift_cap_m < 0 or a.state not in ('AVOID_OUT', 'PASSING') or a.extent is None
                or a.side not in (-1, 1)):
            return d
        half = a.cfg.vehicle_half_width_m + a.cfg.margin_m + 0.05
        if a.side > 0:
            limit = max(0.0, a.extent[1] + half + self.drift_cap_m - a.base_offset_m)   # never past the base lane
            over = a.target - limit
        else:
            limit = min(0.0, a.extent[0] - half - self.drift_cap_m - a.base_offset_m)
            over = limit - a.target
        if over <= 0.01:
            return d
        self.get_logger().info(f'fast drift cap: target {a.target:+.2f} -> {limit:+.2f} '
                               f'(extent {a.extent[0]:+.2f}..{a.extent[1]:+.2f})', throttle_duration_sec=0.3)
        a.target = limit
        if a.side * (a.offset - limit) > 0:          # already beyond: come back at the planner's rate
            a.state = 'AVOID_OUT'
        elif a.state == 'AVOID_OUT' and abs(a.offset - limit) < 0.01:
            a.state = 'PASSING'                       # on the capped line (the planner compared the wider one)
        return d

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
            seen, seen_at = self.people_seen
            if (self.person_release_clear_m > 0 and o is not None and o[2] < self.person_release_min_m
                    and seen_at is not None and now - seen_at <= 0.4
                    and people_leaving_path(seen, now - seen_at, self.speed_mps, o[2], self.person_match_m,
                                            self.person_release_clear_m, before_m=self.person_release_before_m)):
                self.person_leaving_at = now
                self.get_logger().info(f'fast person leaving the path: LiDAR hold released z={o[2]:.1f} '
                                       f'v={self.speed_mps:.1f} age={now - seen_at:.2f} people={seen[:3]}',
                                       throttle_duration_sec=0.1)
                return AvoidDecision(False, 0.0, None)
            # Same runners a moment later: at 2-5 m their boxes break up (new short tracks), the hold came back and
            # braked 13.8 -> 10.3 m/s (gs dc6-4). Keep the release while the car could not stop before them anyway.
            if (self.person_release_clear_m > 0 and o is not None and self.person_leaving_at is not None
                    and now - self.person_leaving_at <= 0.4 and o[2] < self.person_release_min_m
                    and release_stays(o[2], self.speed_mps)):
                self.get_logger().info(f'fast person leaving the path: release kept z={o[2]:.1f} '
                                       f'v={self.speed_mps:.1f}', throttle_duration_sec=0.1)
                return AvoidDecision(False, 0.0, None)
            if o is None or not any(abs(o[2] - z) <= self.person_match_m for z, *_ in self.people):
                return d
            if o[2] < self.person_release_min_m:
                self.get_logger().info(f'fast person close: LiDAR hold kept z={o[2]:.1f} v={self.speed_mps:.1f} '
                                       f'age={-1.0 if seen_at is None else now - seen_at:.2f} people={seen[:4]}',
                                       throttle_duration_sec=0.05)
                self.person_matched_at = None      # a close person keeps the hold, also the clearance wait
                return d
            self.person_matched_at = now
        elif ((self.person_matched_at is None or now - self.person_matched_at > 1.0)
              and (self.person_leaving_at is None or now - self.person_leaving_at > 0.5)):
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
        if self.post_cone_lane2_on and allowed:
            # Cone exit merges from the left road edge turning right: aim for lane 2 so the turn can finish
            # wider instead of being cut at lane 1 (overshoot/weave). Only the last crosswalk and the finish follow.
            target = max(target, self.shift_max)
        rate = self.shift_rate
        if self.shift_return_rate > 0 and abs(target) < abs(self.shift_applied):
            rate = self.shift_return_rate       # back to lane 1 sooner (zone follows the first crosswalk)
        step = rate * max(0.0, self.speed_mps) * dt + 0.5 * dt   # creeps even when slow
        self.shift_applied += max(-step, min(step, target - self.shift_applied))
        if self.avoid.state == 'NORMAL':
            self.avoid.base_offset_m = self.base_offset + self.shift_applied
        elif abs(self.shift_applied) > 1e-3:
            # Avoidance started while shifted: hand it the plain lane (its offsets are relative).
            self.shift_applied = 0.0
            self.avoid.base_offset_m = self.base_offset
        self.shift_pub.publish(String(data=json.dumps({'applied': round(self.shift_applied, 3),
                                                       'allowed': bool(allowed),
                                                       'min': self.shift_min, 'max': self.shift_max,
                                                       'slope': round(self.fit_slope, 4),
                                                       'line_x': round(self.line_x, 3),
                                                       # measured car position right of the configured lane
                                                       'ego_x': (None if self.fit_a is None
                                                                 else round(-self.fit_a - self.base_offset, 3)),
                                                       'avoid_reason': self.avoid.limit_reason or '',
                                                       'entry': self.entry_state(),
                                                       'avoiding': self.avoid.state != 'NORMAL',
                                                       'zone': bool(self.confirm.zone),
                                                       'avoid_offset': round(self.last_avoid_offset, 3)})))

    def entry_state(self):
        """Cone entry phase and brake profile, for the pedestrian timing in fast_main."""
        e = self.entry
        if not self.entry_enabled or e.phase == 'IDLE':
            return None
        c = e.cfg
        return {'phase': e.phase, 'pole_m': None if e.pole_m is None else round(float(e.pole_m), 2),
                'v': float(c.turn_speed_mps if e.phase != 'APPROACH' else c.speed_mps),
                'a': float(c.approach_decel_mps2), 'pass': float(c.pass_distance_m)}

    def update_zone_cap(self):
        self.update_zone_speed()
        if self.zone_left_mps <= 0:
            return
        if not (self.confirm.zone and self.zone_done_one and self.avoid.state in ('NORMAL', 'RETURN')):
            self.zone_left_on = False
        elif self.fit_a is not None:        # line lost: keep the last decision
            on = leaving_left(-self.fit_a, self.fit_slope, self.zone_left_preview, self.zone_left_m, self.zone_left_on)
            if on and not self.zone_left_on:
                self.get_logger().info(f'fast zone left guard: ego={-self.fit_a:+.2f} slope={self.fit_slope:+.2f} '
                                       f'v={self.speed_mps:.1f} {self.avoid.state}')
            self.zone_left_on = on
        if self.zone_left_on:
            self.zone_speed = min(self.zone_speed, self.zone_left_mps) if self.zone_speed > 0 else self.zone_left_mps

    def update_zone_speed(self):
        if self.corridor_enabled or self.zone_line_enabled:
            self.zone_speed = 0.0       # the corridor planner sets its own speed
            return
        if self.zone_free_speed > self.zone_speed_cfg > 0:
            if not self.confirm.zone:
                self.zone_bypassed = False
                self.zone_done_one = False
            elif self.avoid.state != 'NORMAL':
                self.zone_bypassed = True
                self.zone_done_one = True
            elif self.zone_free_any:
                self.zone_bypassed = False
            free = self.zone_free_speed
            if self.zone_done_one and self.zone_free_after > 0:
                free = min(free, max(self.zone_speed_cfg, self.zone_free_after))
            obstacle = getattr(self.avoid, 'corridor_obstacle', None)
            if (self.zone_app_decel > 0 and self.confirm.zone and self.avoid.state == 'NORMAL'
                    and obstacle is not None):
                room = max(0.0, float(obstacle[2]) - self.zone_app_start)
                free = min(free, math.sqrt(self.zone_speed_cfg ** 2 + 2.0 * self.zone_app_decel * room))
            # Outside the zone the cap is not applied: keep the free speed ready for the zone ON frame.
            self.zone_speed = self.zone_speed_cfg if self.zone_bypassed else max(self.zone_speed_cfg, free)
            return
        if self.zone_small_speed <= self.zone_speed_cfg or self.zone_speed_cfg <= 0:
            return
        swing = max(abs(self.avoid.offset), abs(self.avoid.target))
        self.zone_speed = self.zone_small_speed if swing < self.zone_small_offset else self.zone_speed_cfg

    def count_zone_bypass(self):
        state = self.avoid.state
        if not self.confirm.zone:
            self.zone_bypass_count = 0
        elif state == 'AVOID_OUT' and self.zone_last_state in ('NORMAL', 'RETURN'):
            self.zone_bypass_count += 1
        self.zone_last_state = state

    def on_image(self, msg):
        try:
            self.count_zone_bypass()
            self.update_zone_cap()
            self.update_shift()
        except Exception as error:     # never break lane driving over the shift
            self.get_logger().warning(f'fast shift failed: {error}', throttle_duration_sec=1.0)
            self.shift_applied = 0.0
            self.avoid.base_offset_m = self.base_offset
        super().on_image(msg)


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
