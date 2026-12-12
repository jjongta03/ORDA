# FAST — lap-time work log (branch `laptime_fast`)

Tools (development only, not used while driving):
- `tools_fast/run_trial.py NAME [--launch fast.launch.py] [--set node.param=value ...]` — unattended trial:
  endpoint → stack → recorder → `ORDA_Qualifier.exe --result-dir C:\orda_fast_results\<run> --evaluation`
  → wait for `race-*.json` (or timeout) → clean up. Run data: `~/fast_runs/<stamp>_<name>/`.
- `tools_fast/analyze.py RUN [--timeline]` — race result + distance, slow episodes, mode changes.
- `tools_fast/montage.py RUN t0 t1 step out.jpg` — camera frames (2 Hz) tiled with time/speed.
- `tools_fast/simshot.ps1` — captures the simulator window only (never the desktop).

## Facts measured (2026-12-09)
- Result file `race-<id>.json`: `status`, `totalSeconds` (driving clock), `penaltySeconds`, `lapSeconds`,
  `recoveries`, `penalties[{timeSeconds, seconds, reason}]`. Final record = totalSeconds + penaltySeconds.
  Written when lap 2 finishes; the car is frozen at the finish line.
- `--evaluation`: MANUAL off, the car starts by itself; no HUD needed.
- The race clock runs from simulator start (≈ Unity sensor stamp). The start light is red → yellow → green;
  green comes ≈ 8.4 s after launch. That part of the record cannot be reduced except for reaction time.
- One lap ≈ 350–360 m (speed integral), not 680–720 m as the bag table suggested.
- Lap 1 completes ≈ 40 m before the finish-line light; that light turns red right then
  (seen at the same box height 0.097 in two runs) and turns green ≈ 6.5–6.8 s later. In lap 2 it stays green.
- Consequence: floor ≈ 8.4 (start) + ~17 (lap 1 to lap line) + ~6.8 (light) + ~18 (lap 2, accel from stop)
  ≈ 50 s with zero other slow-downs. 45 s is not reachable with this light; aim for ~50.

## Rule judgements (conservative)
- Recorder/run script subscribe only; the stack keeps one command publisher. Simulator is started/killed as a
  whole process like the official script (no manipulation of its state).
- Screenshots: simulator window only, for development, not used by the driving code.

## Rule judgements (fast/)
- Pedestrian planner (`fast/pedestrians.py`): uses only YOLO person boxes of the current frames (bearing from box centre,
  range from box bottom with the camera height) and the vehicle speed for odometry. No positions, timetables or course
  coordinates. "Pass before" decides per frame from the measured lateral speed. Allowed under 2.9 (sensor-based).
- Weave cap / ResumeLimiter / cone caps: functions of the current lane controller output, measured speed and the cone
  module phase. No course coordinates.
- "Held" runs (5 of ~70: 171044, 173143, 180903, 183641, 184505): always at t=12.2 s, ~191 m of lap 1, beside the
  closed cone barrier, the camera image freezes for good while the command and the reported speed stay 22.2 m/s and
  the race never ends. Same symptom as the car being held after the finish. Not reproducible on demand.
  `analyze.py` prints INVALID; fast_main has an image-based stuck guard (stop + 1 s reverse) to test whether
  the car can be released. The race clock starts at first motion; a lap ends at the checkerboard after the light.
- Lateral shift behind crossing pedestrians (`fast/fast_lane.py` + `fast/pedestrians.py`): decided per frame from the
  tracked people (bearing/range/odometry) and bounded by the road limits the existing avoidance planner already uses.
  No positions or timetables. The lane-1 light turns red when the car reaches ~337 m and green 5.75 s later (measured);
  we never anticipate it (that would be a timetable).
- Lost-lane search (`LaneSearch`, run 1209_201736 EX3): the slalom around the parked yellow car left the car facing
  the right road edge, the centre line out of view, and main waited in SAFE_STOP for good. After 1 s stopped with
  lane_invalid/lane_low_confidence the car creeps at 3 m/s steering towards where the line was last seen (lane fit,
  no map), backs up straight after 2.5 s, repeats. Any other stop reason (perception timeout etc.) still stops.
- Near-light green hold (`fast/traffic_fast.py`): 0.1 s confirmation instead of 0.3 s only while held at the stop
  size. Scanned 97 runs: every short green next to red/yellow was a far box (<= 0.131 of the image height); none at
  the stop size (~0.239). Conservative rule kept for far lights. Signal-violation risk judged ~0, gain ~0.2 s.
- Lane search worked live twice (ZS9, ZS12): the car got moving again, at the cost of one off-course respawn each (better than a 600 s stall).

## 2026-12-09 evening: new instructions (target < 42 s)
- Runs held beside the closed barrier (simulator bug) are INVALID: rerun, excluded from statistics.
  **Superseded 2026-12-10 (simulator v3, cone-entrance invisible-wall fix, already live on the scoring server):** a run
  held anywhere counts as a FAILURE, not void. On v3 the hold beside the barrier was not seen in 25 runs (5 official
  flow + 20 dev; the old simulator had it in ~3-4% of runs: 12/413 guard firings at 150-260 m + 5 earlier holds).
  25 clean runs are consistent with a fix but do not prove it (P(0 of 25) = 0.47 at 3%); counting it as a failure is
  the conservative reading either way. `tools_fast/analyze.py` now prints FAIL instead of INVALID.
- Lap-1 light, measured on 14+ runs: green until the car passes ~335-339 m (odometer from first motion), then
  red directly (no yellow seen in any run); green again 5.75 s after the trigger. The checkerboard starts ~3-4 m
  in front of where we stop (~363 m), i.e. >= 25 m past the trigger: even at 22.2 m/s it is crossed ~1.1 s after
  the switch, on red (+10 s). Passing before red is impossible. A timed rolling approach (arrive at the line as
  it turns green, using the measured 5.75 s) would save ~2.7 s, but it drives by a stored timetable instead of the
  sensed light state: NOT implemented (conservative reading of rulebook 2.9); left for the human to decide.
  Creeping closer to the line on the sensed red would save only ~0.15 s.
- Parked-car zone, `fast/zone_corridor.py`: the team allows the prior that the parked cars stand in lane 2, 1, 2.
  Used only as "an obstacle left of the centre line bounds the corridor on the left, right of it on the right".
  The lateral move starts when LiDAR sees the obstacle within 20 m; the corridor (both sides) is measured by LiDAR
  every scan, the car keeps its lane when the measured corridor allows and brakes if the gap is narrower than the
  car. No stored positions, times or distances (rulebook 2.9).
- Lap-1 light can be classified 'unknown' until ~356 m (run CF14_3): the existing traffic logic does not brake for a
  far unknown light and the car overran the line (SIGNAL +10). Rare (1 in ~100 runs); not changed yet.

## 2026-12-10 (B) Current parked-car avoidance (existing `lane/avoidance.py` + `lane_node.py`, used unchanged by fast)
- Zone: `VehicleConfirmer` arms it when a YOLO first_car (blue) box >= 4 % of the image height matches a LiDAR
  obstacle; a traffic light in view ends it. In the zone lane_node caps speed at `zone_speed_mps` (fast.yaml 15).
- Every LiDAR scan: clusters (gap 0.75 m) -> lane frame through the lane fit (X = x - fit.x_at(z)).
  Corridor = the band from the car's measured position to the planned line, +-(half width 0.9 + margin 0.6).
- NORMAL: nearest corridor obstacle -> hold speed `sqrt(2*12*(z-6))` ("unclassified_obstacle" until vehicle_check,
  "target_confirmation_or_range" until 2 consistent scans AND the obstacle within `detection_max_m` = 14 m).
  Then bypass side = the feasible side (inside road +-3.6, clear of other local obstacles) nearest the base lane:
  target = obstacle edge +- (0.9 + 0.6 + 0.05 + drift). State AVOID_OUT.
- AVOID_OUT/PASSING: offset moves at max(1.75 m/s, 0.35 m per m); target re-widened from newer scans; a new
  obstacle in the chosen path triggers a new bypass (third car). Correction integrates the drift (cut corners).
  `obstacle_immediately_ahead`: any point < 2.5 m ahead within the body width of the car's measured position -> 0.
- PASSING -> RETURN after remaining (obstacle z + 8 m) is used up, passage confirmed and the base lane clear;
  RETURN moves the offset back to 0 (`return_wait_clear` creeps while the base lane is occupied).
- Emergency arc: points on the arc to the lookahead point within stopping distance cap the speed.

### Hesitation ("멈칫") cause, runs GD4, BL2, LS4 (same in all)
- ~225 m, during AVOID_OUT around the 2nd (yellow, lane 1) car: plan X ~ +1.4 m but the car is still at ~ -0.7 m
  (it starts the 3.4 m swing only at <= 14 m and moves 0.35 m/m). The yellow car's rear corner gets < 2.5 m ahead of
  the car's real position -> `obstacle_immediately_ahead` limit 0 for ~0.2 s, the yellow line leaves the view
  (lane_lost, glitch hold) -> 15 -> 10 m/s and ~1 s to recover. The same late swing explains the yellow-car
  collisions at higher zone speeds (Z165_8, AG4).
- Earlier holds at 180-200 m are `target_confirmation_or_range` on the blue car (lane 2, no bypass needed).

## 2026-12-10 YOLO failure on the scoring server (claude_v1 DNF): what was checked on v3
- Container conditions reproduced locally: no network (`unshare -rn`), empty HOME, read-only HOME. ultralytics 8.4.220
  imports in 0.9 s, loads models/best.pt, first predict 1.9 s; it only writes its settings file (falls back when HOME is
  read-only). So YOLO does not need the network and does not hang on start.
- **Cause (final): ultralytics, scipy and Pillow are not installed on the scoring server** (requirements.txt is not
  installed there). The second submission already used registered entry points and still had no YOLO, so `python3 -m`
  was not the cause; ultralytics itself works offline, so the only explanation left is that it is absent.
  Without it object_detection dies at import (reproduced locally: `import ultralytics` fails when the user
  site-packages are not visible).
- Rule for all further work: zero external dependencies. Only the evaluation base set (stdlib, rclpy, numpy, cv2,
  cv_bridge, ROS messages). YOLO moves to ONNX + `cv2.dnn`; scipy/Pillow uses are removed from the started nodes.

## 2026-12-10 zero external dependencies: YOLO on ONNX + cv2.dnn
- `fast/onnx_detector.py` (numpy + cv2 only) + `fast/onnx_detection.py` (node `object_detection`, executable
  `fast_detection`): same `/autonomy/perception/detections` JSON as the ultralytics node. `fast/color_cv.py` replaces
  `light_color.py` (Pillow + scipy) and `vehicle_color.py` (Pillow): Pillow's RGB->HSV reproduced bit-for-bit on all
  2^24 colours (float/double steps of Convert.c), `scipy.ndimage.label` -> `cv2.connectedComponentsWithStats(4)`.
- Model: `models/fast_detector.onnx` = team `models/best.pt` (YOLO11n, 6 classes) exported by
  `tools_fast/export_onnx.py` at 384x640, opset 12, graph cut before `/model.23/Mul_2` (the Detect stride multiply:
  OpenCV 4.6.0 fails a shape assertion there; the attention block runs fine). The strides 8/16/32 are applied in numpy.
- Post-processing mirrors ultralytics 8.4.220 predict: letterbox (grey 114, 360 -> 384 rows), best class, conf 0.25,
  class-aware NMS (offset 7680) with IoU **0.5** (`PREDICT_IOU` when iou is unset; 0.7 left 55 duplicates), max 300.
- Check on 654 camera frames from 3 v3 runs (system Python, cv2 4.6.0, numpy 1.26, no user site-packages):
  same number of objects on every frame, same labels / signal colours / blue flags, max box/conf difference 4e-4;
  42 ms per frame offline, 53-60 ms in the running stack (ultralytics: ~50 ms).
- Stack test with `PYTHONNOUSERSITE=1` (no ultralytics/torch/scipy, numpy 1.26, cv2 4.6): OX_NS1-3 dev 45.82 / 46.52 /
  46.47 s, 0 penalties; official flow (native_ros.sh run, non-symlink build, --evaluation) V3ONNX_1-5 all FINISHED, see
  LAPTIME_LOG. No import errors; the no-perception fallback never triggered.
- requirements.txt removed (nothing outside the base set is used by the started nodes). The old ultralytics node is
  still in the package for comparison (`detector:=yolo`), but is not started by default.
- Known cosmetic issue: on ctrl-c shutdown fast_detection can exit with "terminate called without an active
  exception" (OpenCV thread pool during interpreter exit); only after the race ends.

## 2026-12-10 evening: cone section, removing needless slow-downs (parkgisu)
- Entry plateau (10 m/s, ~2.2 s): user log 12-06 shows PASS lasts ~0.25 s before the entrance-gap steering starts
  TURN_IN (-23 -> -100 in ~1.3 s), so the plateau is the turn itself; earlier tests at 12/14/16 failed (cones, wide swing).
  Not changed: late braking inside PASS would gain < 0.1 s and risks starting the turn above 10 m/s.
- `fast_cone_glitch_hold_sec` 0.3 (fast/shaping.py): a cone_invalid SAFE_STOP frame replays the last CONE command
  (only if the last good decision was CONE; perception/raw-obstacle/signal/sensor stops are never held). Same rule
  basis as the lane glitch hold: current sensor results only, no positions or timetables.
- `fast_cone_track_speed_mps` 16 -> 19 (C19 evidence). Both changes still need v3 runs (record + cone hits).
- Estimated floor with the lap-1 light (start accel ~2.2 s + light stop/wait/accel ~8 s + 2 laps at 22.2 m/s):
  ~41-42 s. 40 s needs the light wait itself to shrink, which the conservative rule reading excludes.
- v3 runs on gs PC (12-10 17:34-17:43): corridor cap 19 -> 3/3 corridor lost at its end, merge at 19 m/s, CONE/RESPAWN;
  reverted to 16 (2 runs: 46.60 clean; 69.82 with PEDESTRIAN +15).
- PEDESTRIAN +15 (lap 2, crosswalk before the barrier): no ped cap logged for ~4 s before the hit: pass-before was
  decided with t_rear at the current 22 m/s while the cone entry APPROACH braked the car to 10 m/s. Now the pass-before
  and window timing use a speed ceiling (entry brake profile + current caps): `fast_ped_speed_ceiling`.
  Rule basis: same sensor-based tracker; the ceiling is the car's own planned speed, no positions or times.
- Entry pursuit gain 2.0 (`fast_entry_pursuit_gain`): curvature / measured yaw gain 0.5. Return smoothing 0.12 m/m
  (`fast_return_per_m`) after bypasses. Both sensor-relative only.

## 2026-12-10 night: gs PC unattended batches (code/run_orda_batch.ps1, v3, --evaluation)
| batch | variants (runs) | result |
| --- | --- | --- |
| 1928 | base / ped_off / zone15 (3) | ped stop curve on: lap 1 +4 s (LiDAR person hold braked hard at ~4 m), 1 DNF; ped_off 45.30/45.31/46.66 |
| 1943 | base / cone20 / zone16 (3) | 4/9 failed at the lap-1 yellow car (zone small-swing 18 m/s) |
| 1957 | zfix / zfix_cone20 (4) | vehicle reach 18 m: extrapolated fit misplaced the blue car, stalls/VEHICLE/DNF: 1 clean in 8 |
| 2009 | base / cone20 (4), commit 445d404 | 7/7 finished clean (45.21-46.01), 1 run stuck in HOLD_LOST at the lap-1 light -> lost-light release |
- Kept: entry 12 m/s + entrance pursuit x2 (yaw gain), corridor sight cap <= 19, merge lead, ped timing ceiling,
  LiDAR person hold < 6 m. Reverted: k_ff, corridor 19 flat, cone glitch hold, ped stop curve, zone 17/18 m/s,
  detection 16/18 m, hand-off smoothing, avoid glitch hold.
- Rule note: fast_traffic_lost_release_sec releases a red hold only after 10 s with no light box at all (lost
  perception recovery, a visible light is always obeyed); not a timed start.
- 12-12 22:40 룰 판단(zone line home line): 정지차량 구간이 시작됐다고 인식(파란 차 박스 + LiDAR)한 뒤에만, "주차 차량은 차선 안에 서 있고 1·2차선이 번갈아 나온다"는
  사람이 허용한 순서 정보(12-12 22:10 방침: "순서 사전 정보는 인식 시점에만 사용")로 두 차선 사이 선(중앙선 기준 +0.3 m, 차선 상대값)을 목표로 둔다.
  좌표·거리·시간 저장 없음, 실제 경계는 그 순간 LiDAR(16 m 이내)로 다시 제한. 출발 후 경과시간·위치 기반 동작이 아니므로 허용으로 판단.
