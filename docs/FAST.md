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
- Runs with a frozen camera image and a constant full-speed command for 20 s+ (3 of ~45) are simulator stalls, not
  driving results; `analyze.py` prints INVALID for them.
