# claude_v1 — lap-time stack (fast)

- **Base commit**: `2e6093a` (branch `laptime_fast`), tag `claude_v1-45.8s`.
- Everything new lives in `hanyang_autonomy/fast/`, `config/fast.yaml`, `launch/fast.launch.py`, `test/fast/`, `tools_fast/`.
  The existing nodes (`lane/`, perception, YOLO, cone modules) are imported and reused; only the main node and the
  lane node are replaced by subclasses (`fast_main`, `fast_lane`). There is still exactly one command publisher.
- The submission entry point (`launch/participant.launch.py`) is changed in a **separate commit** on this branch
  (existing code; use only after the team agrees). Without that commit the official run starts the team's original stack.

## 2-lap result (verification, 2026-12-10 11:31, same PC, fast.yaml defaults, `--evaluation`)

| run | final (s) | lap 1 / lap 2 (s) | penalties |
| --- | --- | --- | --- |
| V1_1 | 46.08 | 27.31 / 18.77 | 0 |
| V1_2 | **45.63** | 26.70 / 18.93 | 0 |
| V1_3 | 45.65 | 27.00 / 18.66 | 0 |
| V1_4 | 45.74 | 27.00 / 18.74 | 0 |
| V1_5 | 45.76 | 26.74 / 19.01 | 0 |
| **summary** | **5/5 penalty-free, mean 45.77, best 45.63** | mean 26.95 / 18.82 | none |

Earlier runs of the same setting (HY1-10): 10/10 penalty-free, mean 45.78 s, best 45.53 s.
Team baseline before this work: about 56 s.

### Segment times (mean of V1_1-5; odometer from first motion)

| segment | odometer | time (s) | min speed (m/s) |
| --- | --- | --- | --- |
| crosswalk 1 (lap 1) | 110-200 m | 4.46 | 13.4-14.9 |
| parked-car zone | 185-300 m | 7.23 | 13.0-14.9 (0 dips, 0 contacts) |
| crosswalk 2 (lap 1) | 300-340 m | 1.82 | 16.0-22.2 |
| lap-1 light | ~335 m trigger | ~7 s wait (red until 5.75 s after the trigger, fixed) | 0 |
| crosswalk 3 (lap 2) | 470-535 m | 3.03 | 15.0-22.2 |
| cone section | 535-640 m | 7.77 | 10.0 (entry), mean 13.4, 0 cone hits |
| crosswalk 4 (lap 2) | 620-665 m | 2.51 | 13.6-14.0 |

## How to run

Development (as used for all measurements):

```bash
# terminal 1: connection server
ros2 launch orda_runtime runtime.launch.py
# Windows: start simulator/ORDA_Qualifier.exe (MANUAL: OFF; --result-dir <dir> --evaluation for scored runs)
# terminal 2: the fast stack (one command publisher; do not start drive.launch.py at the same time)
ros2 launch hanyang_autonomy fast.launch.py
```

Unattended trial with result parsing: `python3 tools_fast/run_trial.py NAME --launch fast.launch.py --timeout 150`
(override parameters with `--set node.param=value`, floats written as `12.0`).
Per-run summaries: `tools_fast/seg_summary.py`, `tools_fast/zone_metrics.py`, `tools_fast/analyze.py`.

Official (after the entry-point commit): `실행.bat` builds `ros2_ws/src/hanyang_autonomy` and runs
`participant.launch.py`, which now starts the same nodes as `fast.launch.py`.

## Main changes and parameters (config/fast.yaml)

**Crosswalks** (`fast/pedestrians.py`, `fast/crossing.py`): camera tracks of each person (bearing + range, ego odometry)
give lateral position x and crossing speed vx.
- `xw_method: hybrid`: the original planner (pass before them / crossing cap / move right behind runners), but while it
  moves the car to lane 2 behind runners there is no speed cap when the window check says lane 2 is clear at full speed
  (no braking during a lane change). TTC / in-path brakes are never lifted. `xw_runner_slow_factor: 1.0`,
  `xw_window_margin_sec: 0.2`.
- The car returns to lane 1 once the people are past (`shift_hold_m`), then drives the inner line again.
- `fast_person_hold_release: true`, `fast_person_match_m: 4.0`: lane_node's LiDAR "unclassified obstacle" hold is lifted
  only when its obstacle is within 4 m of a camera-tracked person; the pedestrian planner decides for people.
  (Removed a 22 -> 9.5 m/s drop behind runners already clear: crosswalk 1 -0.45 s.)

**Parked cars** (existing `lane/avoidance.py`, parameters only):
- `zone_speed_mps: 15.0`, `avoid_lateral_per_m: 0.5` (was 0.35; the late swing around the yellow lane-1 car caused an
  `obstacle_immediately_ahead` stop and a 15 -> 10 m/s dip in about half the runs; with 0.5: 0 dips, 0 contacts).
- `avoid_vehicle_half_width_m: 0.9`, `avoid_margin_m: 0.6`, road +-3.6 m, `avoid_detection_max_m: 14` (18 rejected).
- Zone 16.5 / 18 m/s were tested: no contacts, zone -0.4 / -0.9 s, but the car then reaches crosswalk 3 earlier and
  meets its runner (lap 2 +0.6..+2.8 s); 18 averaged 46.20 s, so 15 stays.

**Cone section**: entry 10 m/s (`entry_speed_mps`, `entry_turn_speed_mps`), corridor cap `fast_cone_track_speed_mps` 16,
exit 12, 14 m/s for 15 m after the cones. Cap 19 is safe (10/10 runs, 0 cone hits) and 0.18 s faster in the section but
did not improve the 2-lap mean; entry 12/14/16 failed (cone hits / stalls).

**Light**: `fast_near_green_hold_sec: 0.1` (green confirmation once the light is near), late hard braking for red.

**Recovery guards** (`fast/shaping.py`): resume from measured speed, glitch hold 0.3 s, stuck guard (commanded fast but
not moving -> stop, reverse, retry), lost-lane search, back-up only when the avoidance planner reports being pinned.

## Known problems

- **Stop beside the barrier**: simulator bug; the attempt is void and repeated (not counted).
- Over 45 runs of this setting family on 12-10: 42 penalty-free, 1 void (simulator did not start), and:
  - crosswalk 2 runner never detected before contact (PEDESTRIAN +15): ~1 in 25-35 runs. The camera sees it only
    9-21 m ahead; slowing there costs +4.3 s at the lap-1 light, so it is accepted.
  - signal overrun at the lap-1 light (SIGNAL +10): ~1 in 50; the light is recognised late (braking from ~352 m).
  - cone hit (CONE +3): ~1 in 40.
  - lane lost at the zone exit while accelerating (RESPAWN +10): seen at zone 16.5, not at 15 in these runs.
- This PC's results may differ from the evaluation server; compare settings on the same machine.

## Rule judgements (rulebook 2.9)

- No coordinates, no stored path, no ground truth, no time-based script. Every action starts from what the camera,
  LiDAR or speed sensor sees at that moment.
- Parked cars: the known order (lane 2, lane 1, lane 2) is not hard-coded as a path. Each bypass starts when that car
  is confirmed by camera (YOLO box) + LiDAR cluster, and the side is chosen only if LiDAR shows it clear inside the road.
- Pedestrians: decisions use the tracked person's position and speed at that moment; patterns measured across runs
  were used only to choose parameters.
- The lap-1 light: a timed rolling approach (using the measured 5.75 s red) would save ~2.7 s but drives on a stored
  timetable, so it is **not** implemented (left for the team to decide).
- Lap 1 never tries the closed barrier; lap 2 takes the cone section.

## Official-flow check (after the entry-point commit ed925d9)

2026-12-10 11:41: the claude_v1 package (`git archive claude_v1`) placed in a copy of the release folder
(`scripts/` + `orda_interfaces`, `orda_runtime`, `orda_tools` from the official distribution) and started with the
backend `실행.bat` uses (`scripts/native_ros.sh run`: validate_submission PASS (112 files) -> clean colcon build ->
runtime -> `orda_runtime supervise` -> `participant.launch.py`), then `ORDA_Qualifier.exe --result-dir ... --evaluation`.
The distribution folder itself was not modified.

| status | total | lap 1 / lap 2 | penalties | recoveries |
| --- | --- | --- | --- | --- |
| FINISHED, 5 checkpoints | **45.52 s** | 26.71 / 18.81 | 0 | 0 |

## claude_v1_fix (2026-12-10): scoring-server DNF "green start light, stationary > 30 s"

Cause (final, 2026-12-10): **ultralytics (and scipy, Pillow) are not installed on the scoring server.**
- The second submission (claude_v1_fix: registered entry points, no `python3 -m`) still ran without YOLO, so
  `python3 -m` was not the cause.
- ultralytics works offline once installed (checked: no network, empty or read-only HOME -> loads and predicts in ~2 s),
  so the only remaining explanation is that the package is not there: `object_detection` dies at `import ultralytics`,
  perception never publishes and the old main node held `SAFE_STOP perception_missing` (first submission: DNF).
  requirements.txt is evidently not installed by the scoring server.
- Earlier guesses, now withdrawn: missing requirements.txt (the first ZIP had it), `python3 -m` start failure.
- Consequence: the submission must not depend on anything outside the evaluation environment's base set
  (Python stdlib, rclpy, numpy, cv2, cv_bridge, ROS messages). Next step: YOLO via ONNX + `cv2.dnn`, no scipy/Pillow.

Changes:
- `requirements.txt` in the package root: ultralytics==8.4.220, scipy==1.18.1, Pillow==10.2.0 (the repository had none).
- `setup.py` entry points `fast_main`, `fast_lane`; `fast.launch.py` starts them with `Node(executable=...)` (no `python3 -m`).
- `fast_main`: no perception result for 10 s (`fast_perception_fallback_sec`) with camera/LiDAR/speed present ->
  lane + LiDAR-only driving (lights/people unseen: a missed light is +10 s, a DNF loses the run); real results switch it
  off. While stopped, the stop reason is logged once a second (`fast stop: mode=... reason=... perception_age=...`).
- `fast_lane`: no detection frame for 10 s -> an obstacle that holds the car 2 s is bypassed without the YOLO vehicle
  confirmation; back to normal after the bypass; a pinned planner with the car stopped 3 s is reset. `fast_main` then
  also backs the car off an unconfirmed obstacle it is wedged against.
- The normal path (perception present) is unchanged: same parameters as claude_v1.

Check on a copy of the release folder, normal (non-symlink) colcon build of `git archive claude_v1_fix`, entry point
`participant.launch.py` (commit 2a193d1):

| scenario | result | total (s) | penalties |
| --- | --- | --- | --- |
| normal official flow (`scripts/native_ros.sh run`, simulator after port open) | FINISHED | 45.59 | 0 |
| simulator first, stack +20 s | FINISHED | 45.83 | 0 |
| simulator first, stack +40 s | FINISHED | 52.88 | 0 |
| simulator first, stack +60 s | FINISHED | 46.01 | 0 |
| object_detection 30 s late | FINISHED | 50.12 | 0 |
| no object_detection | FINISHED | 80.02 / 114.08 | 25 / 48 s (signal, pedestrian, respawn, cone) |

Earlier rounds on the same scenarios showed pedestrian/respawn penalties in time-shifted starts (the simulator's
pedestrians run on its own clock, so a late start meets them at other moments); these runs never entered the fallback.

Submission ZIP (2026-12-10): `hanyang_autonomy.zip` built with the distribution's `scripts/submit.sh` from commit e49456d,
unpacked into a fresh release copy and run through the official flow: FINISHED 45.46 s, 0 penalties.

## Scoring-server results

| submission | commit / tag | server result | notes |
| --- | --- | --- | --- |
| 1st | claude_v1 (`python3 -m` start, ultralytics YOLO) | DNF (green start light, stationary > 30 s), TOTAL 0.00 s | ultralytics not installed on the server -> no detections |
| 2nd | claude_v1_fix (entry points, ultralytics YOLO + fallback) | no YOLO on the server | confirmed the cause: ultralytics/scipy/Pillow not installed |
| **3rd** | **claude_v1-fix2 (`94addef`), ONNX + cv2.dnn, zero external deps** | **FINISHED 45.72 s (lap 1 27.05 / lap 2 18.67), 0 penalties** | server video: stop at the red light, parked-car zone bypassed normally, lap-2 cone entry -> ONNX detection works on the server. Tag `claude_v1-server-45.72s` |

Local reference for the same ZIP (v3 simulator, official flow, user site-packages hidden): SHOW_fix2_zip 45.79 s
(26.59 / 19.20), 0 penalties; V3ONNX_1-5 and OXB_1-10 in LAPTIME_LOG. The server time matches the local runs
(local dev mean 45.72 s), so local v3 measurements are a good predictor of the server.
