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
