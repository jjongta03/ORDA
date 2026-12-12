# Lap-time log (`laptime_fast`)

final = totalSeconds + penaltySeconds from the simulator's race-*.json (this laptop, --evaluation).

| time | commit | run | final | drive | pen | laps | what changed / notes |
| --- | --- | --- | --- | --- | --- | --- | --- |
| 12-09 16:04 | d032490 | baseline4 (drive.launch) | 74.38 | 64.38 | 10 RESPAWN | 31.19 / 33.19 | baseline; respawn on the cone exit turn |
| 12-09 16:06 | d032490 | baseline5 (drive.launch) | 74.11 | 64.11 | 10 RESPAWN | 30.99 / 33.12 | same |
| 12-09 16:08 | d032490 | baseline6 (drive.launch) | DNF | | | | cone exit: stopped facing a building (cone_invalid) |
| 12-09 15:55 | d032490 | baseline1/3 | DNF | | | | (before frame capture) drove 1.1–1.6 km without a result; cause unknown |
| 12-09 16:12 | d032490 | noentry (fast, entry_enabled=false) | DNF | | | | lap 2 rotation route: stuck behind the red parked car (obstacle_immediately_ahead) |
| 12-09 16:19 | c5be9de+ | fastA1/A2 (fast_main: pass speed, glitch hold 0.25 s, cone exit cap) | DNF | | | | held 22 m/s into the left curve after the red car, ran off inside edge; stuck after respawn |
| 12-09 16:26 | c5be9de+ | fastB1 (cone exit cap 12, post-cone 14 m/s for 15 m; old limiter, no glitch hold) | **52.33** | 52.33 | 0 | 31.01 / 21.32 | cone exit clean |
| 12-09 16:27 | c5be9de+ | fastB2 (same) | 55.18 | 55.18 | 0 | 31.63 / 23.55 | extra stops: lap-1 crosswalk before light, lap-2 pedestrian near finish |
| 12-09 16:33 | +ped | ped15 (judge stops 15 m short of people) | 51.66 | 51.66 | 0 | 32.45 / 19.21 | pedestrians run left at ~6 m/s once the car is ~30-35 m away |
| 12-09 16:37 | +ped | pedC1 / pedC2 (fast/pedestrians.py crossing planner, judge person stop off) | DNF / 50.88 | | 0 | 31.93 / 18.96 | C1: cone corridor lost at its end (TRACK), stuck |
| 12-09 16:43 | +ped standoff | pedD1 / pedD2 | DNF / DNF | | | | both: cone corridor lost at its end at 22 m/s |
| 12-09 16:49 | +cone track cap 16 | coneE1/E2/E3 | DNF / DNF / 55.72 | | 0 | | corridor still lost in TRACK |
| 12-09 16:57 | +lost-corridor merge | coneF1/F2/F3 | DNF / 55.52 / 57.65 | | 0 / 0 / 3 CONE | | F1: lap-1 stall, zone started by pedestrians matching the far blue car box |
| 12-09 17:04 | +box margin 8 px, ped |x|<=10 | G1/G2/G3 | 51.19 / **44.99** / DNF | | 0 / 0 / - | 31.92/19.27, 26.41/18.57 | G2 no slow-down at parked cars; G3 hit the red parked car at 18 m/s |
| 12-09 17:10 | zone 15 | H1/H2/H3 | stall / 57.65 / 53.32 | | - / CONE 3 / 0 | | H1: simulator stall (frozen image, constant command) |
| 12-09 17:17 | +glitch hold 0.3 | I1/I2/I3 | 87.30 / 76.21 / stall | | PED 15 (+CONE 3) / PED 15 | | 2nd crosswalk: people appear 13 m ahead from behind a building; braking put the car on the crossing |
| 12-09 17:25 | +ped pass-before | J1/J2/J3 | 52.27 / 81.24 / 81.46 | | 0 / PED / PED | | |
| 12-09 17:30 | +pass-before gap model, commit hysteresis | K1/K2/K3 | 46.33 / stall / 81.41 | 28.21/18.12 | 0 / - / PED | | |
| 12-09 17:36 | +gap uses measured lateral speed x1.15, ignore people behind bumper | L1-L4 | 52.11 / 51.98 / 51.69 / DNF | | CONE 3 / CONE 3 / 0 / - | | L4: cone entry SEARCH->FAILED (1 of ~20) |
| 12-09 17:44 | +cone entry 10 m/s | M1-M4 | 46.65 / 75.14 / 47.44 / 54.92 | | 0 / RESPAWN / 0 / 0 | | M4: lane node 2-frame zero speed in parked-car curve, limiter re-ramped from 0 |
| 12-09 17:51 | +ResumeLimiter (ramp from measured speed) | N1-N4 | 46.64 / 71.95 / 46.68 / 46.72 | 27.9/18.7 | 0 / RESPAWN / 0 / 0 | | N2: growing steering weave at 22 m/s after the parked-car curve |
| 12-09 17:58 | +steer cap one-sided (>55 -> 16 m/s) | O1-O5 | 51.88 / 51.66 / 51.71 / DNF / 51.85 | | 0 | 32/19.7 | capped at normal curve exit -> too slow to pass before the 2nd-crosswalk pedestrians: lap 1 +4 s |
| 12-09 18:07 | steer cap only on +-42 within 1.2 s (weave) | P1-P5 | 46.68 / stall / 46.50 / 46.63 / 46.56 | 27.9/18.6 | 0 | | |
| 12-09 18:16 | same, baked into fast.yaml | Q1-Q3 | 46.58 / 51.07 / 46.57 | | 0 | | |
| 12-09 18:22 | weave cap only >= 16.5 m/s | R1/R2 | 46.46 / 46.58 | 27.9/18.6 | 0 | | |
| 12-09 18:25 | zone 18 m/s (test) | Z18_1-4 | 74.71 / 45.89 / 46.48 / 46.41 | | RESPAWN / 0 / 0 / 0 | | rejected: 1 of 4 off road, gain <= 0.7 s |
| 12-09 18:32 | crossing cap plans accel 4 m/s^2 | S1-S4 | 46.61 / 85.40 / 46.36 / held | | 0 / PED / 0 | | S2: braked for a person seen 19 m ahead at 21 m/s, could not stop |
| 12-09 18:40 | pass when the car cannot stop (brake model 15 m/s^2 + 0.2 s) | T1-T5 | 46.71 / 46.40 / 46.64 / held / 46.50 | | 0 | | |
| 12-09 18:51 | + image-based stuck guard | U1-U6 | 46.36 / 46.65 / 46.49 / 46.66 / 46.58 / 46.46 | 27.8/18.6 | 0 | | 6/6 clean |
| 12-09 19:01 | cone caps 18/13/16 (test) | V1-V4 | 76.36 / 46.15 / 45.97 / held | | PED / 0 / 0 | | |
| 12-09 19:09 | + stuck guard reverse 1.6 s | W1-W6 | 46.62 / 46.18 / 46.95 / 46.71 / 69.58 / 46.12 | | W5 RESPAWN at the cone exit (corridor lost at 18) | | cone caps rejected |
| 12-09 19:18 | ped standoff 3 m, margin 0.3 s (test) | X1-X5 | 46.43 / 86.30 / 46.54 / 81.78 / 46.33 | | 2 x PED | | rejected |
| 12-09 19:29 | fast_lane: lateral shift behind crossing people | SH1-SH3 | 46.32 / 182.01 / 46.56 | | SH2 6 x RESPAWN | | SH2: -3.6 m (left) shift off the road |
| 12-09 19:34 | + shift range from road bounds (right only) | SHB1-SHB5 | 46.04 / 46.25 / 46.27 / 45.67 / 46.31 | 27.5/18.6 | 0 | | |
| 12-09 19:42 | + bearing corrected by lane slope (test) | SHC1-SHC5 | 80.56 / 46.72 / 46.72 / 46.68 / 46.64 | | SHC1 PED | | overcorrected; shift held from the cone exit into the last crosswalk |
| 12-09 19:50 | slope off, shift only on a steady lane, runners only | SHD1-SHD6 | 46.24 / 46.42 / 46.15 / 46.30 / 46.16 / 46.31 | 27.65/18.6 | 0 | | 6/6 clean, mean 46.26 |
| 12-09 19:59 | zone 15 m/s cap only after the first avoidance move (test) | ZA1-ZA10 | 52.37 / 46.13 / 52.24 / 46.80 / 46.44 / 46.38 / 46.30 / 46.40 / 46.03 / 46.37 | 27.64/18.6 | ZA1, ZA3 CONE (cone exit, not related) | | no lap-1 gain; off |
| 12-09 20:14 | cone exit 13 / post-cone 16 m/s (test) | EX1-EX6 | 45.89 / 46.36 / stall / 46.03 / 52.26 / 46.24 | 27.7/18.4 | EX5 CONE | | -0.25 s lap 2 but 1 cone hit in 5: rejected. EX3 stalled in lap 1 (below) |
| 12-09 20:25 | lost-lane search (SAFE_STOP lane_invalid, stopped 1 s: creep 3 m/s towards the last seen line) | LS1-LS6 | 46.41 / 46.12 / 46.76 / 46.41 / 46.24 / 46.51 | 27.75/18.66 | 0 | | never triggered in normal runs; fixes EX3-type stall (untested live) |
| 12-09 20:34 | zone cap 16.5 m/s (test) | Z165_1-12 | 46.28 / 45.78 / 45.68 / 46.28 / 46.15 / 45.99 / 46.07 / stall / 46.39 / 45.86 / 46.36 / 46.24 | 27.4/18.7 | Z165_8 hit the yellow parked car at 16.5 and stayed pinned (avoid obstacle_immediately_ahead) | | -0.45 s lap 1 but 1/12 collision + stall: rejected, zone stays 15 |
| 12-09 20:54 | near-light green hold 0.1 s (box >= 0.2 while held; far boxes keep 0.3) | NG1-NG12 | 46.69 / 46.76 / 46.75 / 46.49 / 46.43 / 46.29 / 52.07 / 46.86 / 46.51 / 46.43 / 46.44 / 46.24 | 27.9/18.7 | 0 (NG7 stopped for runners at the 2nd crosswalk) | | light: lap1 - t(337 m) 7.45 -> 7.24 s; no false green release; pre-light times varied (crosswalk 1 timing) |
| 12-09 21:13 | zone cap by swing size (18 m/s below 1.5 m offset, else 15) (test) | ZS1-ZS12 | 46.10 / 46.15 / 46.53 / 46.34 / 45.86 / 46.19 / 46.09 / 46.07 / 106.64 / 45.99 / 45.91 / 71.86 | 27.3/18.7 | ZS9, ZS12 lost the lane at the yellow swing; lane search freed the car, then RESPAWN (+10) | | zone -0.43 s but 2/12 failures: off (fast_zone_small_speed_mps 0) |
| 12-09 21:31 | aggressive: zone small-swing 18 + cone exit 13 / post-cone 16 (test) | AG1-AG4 | 45.71 / 80.76 / 90.11 / stall | | AG2, AG3 PED at the last crosswalk (runners first seen at 17.8 m after the faster exit); AG4 pinned on the yellow car | | rejected |
| 12-09 21:39 | blocked-in-LANE unblock (target 0 'lane_selected', stopped 2 s -> reverse 1.5 s) | UB1-UB4 | 46.88 / 81.96 / 46.95 / 46.73 | 28.0/18.8 | UB2 PED at the 2nd crosswalk (late runner, planner reacted at 13.4 m at 22 m/s, can't-stop -> pass) | | unblock never fired; crosswalk-1 timing slow this batch (150-180 m 2.0-2.4 s vs 1.7-1.8) |
| 12-09 22:01 | cone entry staircase 12/14/16 (CE*) | CE12_1..CE16_4 | void x12 | | | | integer param (12 vs 12.0) killed lane_node; nothing measured, rerun pending |
| 12-09 22:36 | corridor planner 18 m/s + ordered crosswalk choice + TTC brake (test) | ZC1-ZC4 | 69.14 / 61.93 / 101.19 / 46.75 | | 3/4 VEHICLE (yellow car) | 25% | corridor started from the crosswalk shift (+1.6) and swung across; rejected |
| 12-09 22:42 | corridor: hold current line, 25 m window, 15 m/s, no drift correction (test) | ZD1-ZD4 | 99.28 / 70.12 / 64.20 / 89.69 | | 4/4 VEHICLE (car runs 0.4-0.8 m inside the plan in the curve), lap-2 PED/RESPAWN | 0% | rejected |
| 12-09 22:49 | corridor + steady-state drift correction, crosswalk changes off (test) | ZE1-ZE4 | 95.51 / 81.93 / 64.85 / 81.97 | | 2 VEHICLE, 3 PED (2nd crosswalk timing after the zone) | 0% | rejected; features off by default |
| 12-09 22:55 | baseline check (all new features off) | BL1-BL4 | 46.25 / 46.44 / 80.89 / 46.54 | 27.7/18.7 | BL3 lane lost at zone end (264 m) -> RESPAWN | 75% | baseline reproduces |
| 12-09 23:02 | cone entry 12 m/s (CF12_1-8) | CF12 | 45.95 / 46.18 / 71.78 / 71.89 / 57.45 / void / 45.96 / 51.77 | lap2 18.2-18.5 clean | CONE x2, cone-exit RESPAWN x1, lap-1 RESPAWN x1 (zone) | lap-2 clean 3/8 | lap 2 -0.4 s when clean; < 80 %: rejected |
| 12-09 23:02 | cone entry 14 m/s (CF14_1-4) | CF14 | 51.63 / void / 71.32 / 51.61 | lap2 20.8-20.9 | CONE x2, CF14_2 stalled at the entry, CF14_3 SIGNAL (light classified 'unknown' until 356 m, overran) | 0/4 | rejected |
| 12-09 23:02 | cone entry 16 m/s (CF16_1-4) | CF16 | void / 51.83 / 55.77 / 51.47 | lap2 19.8-21.1 | CONE x2; CF16_1 pushed into the left curb after the zone, 20 s at 22 m/s command | 0/4 | rejected; entry stays 10 |
| 12-09 23:29 | stuck guard also on "command >= 8, measured < 2 m/s for 1.5 s"; unblock only for the planner's pinned reasons | GD1-GD4 | 46.80 / 47.01 / 46.45 / 46.52 | 27.8/18.9 | 0 | 100% | guards never fired before the finish |
| 12-09 23:35 | ordered crosswalk choice + TTC 1.2 s (test, zone unchanged) | OC1-OC4 | 46.72 / void / 81.06 / 81.58 | | 2 PED (pass-before let the car run into a runner; window check skipped) | 25% | |
| 12-09 23:43 | + window check always, brake when unsafe, TTC over the whole pass (test) | OC5-OC8 | 81.75 / 85.51 / 85.55 / 96.80 | | 3 PED, OC8 7 x CONE | 0% | rejected; ordered_choice / TTC stay off |

### 2026-12-10 (A) crosswalk methods, 10 runs each, rotated (CW_<method>_1..10). Segment = odometer window, time/min speed
| method | final records | penalty-free | clean mean | CW1 time / min v | CW2 | penalties |
| --- | --- | --- | --- | --- | --- | --- |
| legacy (method 3: slow when crossing, shift behind runners) | 76.85P 51.81 46.66 46.33 46.37 46.46 46.76 59.86 46.41 46.67 | 9/10 | 46.55 (7 normal runs) | 5.17-5.58 / 9.8-11.5 | 1.72-1.88 | 1 PED (CW2, stopped at 354 m) |
| win ((a) lane1 full / (b) lane2 full / (c) brake) | 52.40 85.74P 85.81P 85.84P 46.36 46.46 52.54C 85.68P 52.20 46.41 | 5/10 | 46.41 | 5.31-5.78 / 6.2-9.9 | 1.70-2.16 | 4 PED (all CW2: braked late for the runner and stopped in its path at 348-351 m), 1 CONE |
| m2 (lane 2 on sight, stop + go 1 s) | 46.09 76.76P 85.85P 46.66 46.25 56.82 54.53 77.14P 46.27 void | 6/9 | 46.32 | 5.20-6.69 / 2.3-9.9 | 1.71-1.91 | 3 PED (CW2, moved right towards the runner) |
| m1 (slow approach 15, full speed when safe) | 85.53P 55.74 55.71 85.61P 55.70 85.61P 56.86 56.90 85.45P 55.66 | 6/10 | 55.7 | 5.55-5.98 / 8.3-10.0 | 1.80-4.55 | 4 PED (CW4 at 668 m stopped), lap 1 +4.3 s (missed light phase) every run |
- Teammate note "entering an occupied crosswalk sends the car back": not reproduced. In 197 result files every
  recovery has a RESPAWN or PEDESTRIAN penalty; no silent reset.
- Pattern (sensor-referenced, ped_pattern.py): CW1 lap 1: 2-4 runners leave the right edge (x +6..+8.6) when the car is 32-36 m away,
  5-6 m/s leftwards. CW2: one runner at x +8 only 9-21 m ahead. CW3/CW4 (lap 2): people already moving away left.
- Slower CW2 (min < ~15 m/s) costs +4.3 s on lap 1 (the light is caught in a later phase): never brake at CW2 unless forced.
- Loss common to all methods: after CW1, lane_node's LiDAR 'unclassified_obstacle' hold (the crossing people in the corridor)
  caps 22 -> 9.5-11 m/s at 150-157 m (~1.3 s). Next: release that hold when the obstacle is a camera-tracked person.
- Decision: legacy kept (best penalty-free rate and equal clean time); win/m2/m1 remain selectable (xw_method), default legacy.
| 12-10 01:20 | LiDAR 'unclassified' hold released when its obstacle matches a camera-tracked person (fast_person_hold_release, default on) | PR1-PR10 | 46.07 46.29 46.15 45.99 45.86 46.29 45.87 45.92 46.95 51.92C | 27.2-27.7 / 18.6 | 1 CONE (cone section) | 9/10 penalty-free, mean 46.15 | CW1 4.86-5.09 s (legacy 5.17-5.58), 0 PED; adopted |

### 2026-12-10 (B) parked-car zone, zone speed 15, rotated 10 rounds (zone = odometer 185-300 m; dip = below 12.5 after reaching 14)
| config | finals | penalty-free | zone time | min v | dips | veh hits | zone stalls | other |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| baseline PR1-10 (lateral 0.35/m, detect 14 m) | see above | 9/10 | 7.16-7.45 | 9.5-15.0 | 4/10 runs | 0 | 0 | obstacle_immediately_ahead at ~225-232 m |
| ZD18 detection_max 18 m | 46.15 59.52 71.10V 46.06 45.91 46.51 46.20 void 46.19 46.43 | 7/9 | 6.91-7.72 | 6.2-15 | 5/9 | 1 | 2 (new_obstacle_no_bypass, 14 s / 21 s) | rejected |
| ZL50 lateral 0.5/m | 46.19 46.34 46.50 46.04 52.06C 46.17 46.38 45.91 76.84P 45.78 | 8/10 | 6.85-7.04 | 13.9-15.0 | 0/10 | 0 | 0 | CONE (cone section), PED (CW2 runner never detected) | adopted |
| ZDL both | 46.09 45.77 46.52 46.18 46.41 65.91S 46.11 46.06 45.88 46.14 | 9/10 | 6.95-7.56 | 7.3-15 | 4/10 | 0 | 0 | SIGNAL (light braking began only at 352 m) | |
- CW2 PED in ZL50_9 and CW_legacy_1: 21 -> 0 m/s at 353 m with no pedestrian reason before: the runner was never detected
  (camera sees it only 9-21 m ahead). About 3 in 70 runs (~0.6 s expected); slowing at CW2 costs +4.3 s at the light. Accepted.

### 2026-12-10 rotation HY / Z165 / Z18 (lateral 0.5 default), 10 rounds
| config | finals | penalty-free | mean clean | zone | CW1 | lap 2 | notes |
| --- | --- | --- | --- | --- | --- | --- | --- |
| HY hybrid crosswalk (slow factor 1.0, margin 0.2), zone 15 | 45.83 45.89 45.86 45.63 46.09 45.78 45.53 45.86 45.59 45.76 | 10/10 | 45.78 | 6.96-7.19 | 4.29-5.04 | 18.64-19.29 | adopted (xw_method hybrid in fast.yaml) |
| Z165 zone 16.5, legacy crosswalk | 45.97 78.55R 46.25 45.99 45.55 void 45.60 46.39 45.82 45.59 | 8/9 | 45.90 | 6.42-6.68 | 4.51-5.59 | 18.59-19.27 | 1 RESPAWN (lane lost at 233 m, obstacle_immediately_ahead) |
| Z18 zone 18, legacy crosswalk | 45.64 void 46.11 66.34S 45.69 46.02 46.38 45.83 46.71 45.69 | 8/9 | 46.01 | 6.06-6.18 (-0.9 s) | 4.63-5.54 | 18.64-20.39 | zone gain lost at CW3: arriving earlier meets the CW3 runner (22 -> 9-11 m/s, no lane shift: cone entry in APPROACH blocks shifts); 1 SIGNAL |
- CW3 pedestrians depend on the arrival time (sim clock), CW3 runner = same pattern as CW1 (from the right, x +7, 5-6 m/s).
- Next: allow the pedestrian lane shift while the cone entry is in APPROACH and the pole is > 50 m away (E50).
| 12-10 10:45 | live demo: current code (hybrid) + zone 18 (G2's zone speed; the exact G2 code was never committed) | LIVE_Z18 | 45.94 | 26.23 / 19.71 | 0 | zone 6.19 s, 0 dips; CW3 down to 9.8 m/s (runner, no lane shift) | |
| 12-10 10:48 | live demo: hybrid crosswalk, zone 15 (E50 off) | LIVE_HY | 45.88 | 27.21 / 18.67 | 0 | CW1 4.26 s, zone 7.22 s 0 dips, CW2 slowed to 16 m/s, CW3 22.2 (no runner) | |

### 2026-12-10 11:05 cone section causes (HY1-10 + PR1-10, 20 runs, odometer 535-640 m)
- Section time 7.68-7.98 s (105 m; 4.7 s at 22.2), mean 13.4 m/s, min 10.0 every run, 1 CONE in 20 (PR10).
- Before the entry: braking starts at 530-538 m, from `cone_entry` APPROACH limit sqrt(10^2 + 2*15*(pole - pass)),
  22 -> 10 m/s in ~0.7 s; then 10 m/s (entry_speed / entry_turn_speed) from ~543 m to 562-568 m (PASS + TURN_IN,
  full lock -95..-100 into the mouth) = ~2.2 s. Entry 12/14/16 failed before (12: 3/8 clean, 14/16: 0/4): the sharp turn needs it.
- In the corridor (CONE mode 562-568 -> 608-613 m, 46 m): target 'cone_selected' 16 = fast shaping cap cone_track_speed 16
  (cone_speed is 22.2); the car accelerates 10 -> 16 at 5 m/s^2 and holds 16.
- 8 of 20 runs: one 'cone_invalid' SAFE_STOP frame near the corridor end (~604 m, 16 -> 11.6 m/s).
- After: cone_exit 12 (TAIL/MERGE), post_cone 14 for 15 m, then 5 m/s^2 ramp; reaches 18 m/s only at ~640 m.
- Tests: C19 = corridor cap 19 (entry unchanged); C19D = + entry_approach_decel 18 (brake later).

### 2026-12-10 10:59 zone speed with HY baseline (hybrid crosswalk, lateral 0.5), 5 rounds rotated
| zone speed | finals | penalty-free | zone (185-300 m) | min v / dips / veh hits | CW3 time / min v | lap 1 / lap 2 |
| --- | --- | --- | --- | --- | --- | --- |
| 15 (HY1-10, earlier today) | 45.53-46.09, mean 45.78 | 10/10 | 6.96-7.19 s | 12.6-15.0 / 0 / 0 | 2.83-3.37 / 15.0-21.8 | 26.5-27.4 / 18.6-19.3 |
| 16.5 (HZ165) | void, 45.62, 45.81, 46.26, 71.93R | 3/4 | 6.53-6.73 s | 12.8-15.2 / 0 / 0 | 3.18-3.71 / 7.6-15.5 | 26.3-26.7 / 19.1-20.0 |
| 18 (HZ18) | 46.17, 47.16, 45.63, 46.23, 45.82, mean 46.20 | 5/5 | 6.07-6.23 s | 14.2-15.4 / 0 / 0 | 3.45-5.52 / 0.0-12.6 | 25.7-26.3 / 19.3-21.5 |
- No parked-car contact at any speed (also Z165/Z18 earlier: 0 VEHICLE in 18 runs), so per-car offsets were not changed:
  the 0.5 m/m swing clears the yellow and third car at 18 m/s.
- HZ165_5 RESPAWN: lane lost at 291 m accelerating out of the zone (16 -> 20 m/s, steer cap at 286 m, lane_invalid 291 m).
- Zone 18 saves 0.9 s in the zone and lap 1 is 25.7-26.3 s (best lap 1 so far), but the car then meets the CW3 runner
  (arrival-time dependent): CW3 +0.6..+2.6 s, lap 2 +0.6..+2.8 s. Net: 18 is 0.4 s slower on average than 15.
  Zone 18 only pays if CW3 can be passed without braking (crosswalk logic frozen by request -> not pursued now).

### 2026-12-10 11:15 cone corridor cap / later entry braking (HY baseline), 5 rounds rotated
| config | finals | penalty-free | cone section 535-640 m | vmin / vavg | CONE hits | lap 2 |
| --- | --- | --- | --- | --- | --- | --- |
| HY (cap 16, approach decel 15) | mean 45.78 | 10/10 | 7.68-7.98 (mean 7.81) | 10.0 / 13.1-13.5 | 0 | 18.64-19.29 |
| C19 corridor cap 19 | 45.79 46.04 46.08 45.88 45.84 | 5/5, mean 45.93 | 7.56-7.78 (mean 7.63) | 10.0 / 13.4-13.8 | 0 | 18.59-19.43 |
| C19D cap 19 + approach decel 18 | 46.14 void 45.56 46.45 45.57 | 4/4, mean 45.93 | 7.48-7.99 (mean 7.65) | 5.9-10.0 / 13.1-13.9 | 0 | 18.52-19.54 |
- Cap 19 saves ~0.18 s in the section with 0 cone hits, but lap 2 varies by +-0.4 s with CW3/CW4 pedestrian timing;
  not better than HY on the 2-lap mean -> not adopted (candidate for later, safe).
- Braking later (decel 18) did not move the brake point (530-538 m) measurably; C19D_4 dipped to 5.9 m/s at the entry.
- Remaining entry loss is the 10 m/s plateau (~2.2 s over ~22 m PASS/TURN_IN); entry speed 12+ failed before.

### 2026-12-10 11:31 claude_v1 verification (commit 2e6093a, fast.yaml defaults, no overrides)
| run | final | lap 1 / lap 2 | penalties | CW1 | zone | CW2 | CW3 | CW4 | cone 535-640 |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| V1_1 | 46.08 | 27.31 / 18.77 | 0 | 4.41 | 7.35 | 2.13 | 2.89 | 2.56 | 7.79 |
| V1_2 | 45.63 | 26.70 / 18.93 | 0 | 4.31 | 7.19 | 1.73 | 3.22 | 2.46 | 7.76 |
| V1_3 | 45.65 | 27.00 / 18.66 | 0 | 4.61 | 7.20 | 1.74 | 2.87 | 2.58 | 7.81 |
| V1_4 | 45.74 | 27.00 / 18.74 | 0 | 4.66 | 7.20 | 1.76 | 2.92 | 2.51 | 7.73 |
| V1_5 | 45.76 | 26.74 / 19.01 | 0 | 4.31 | 7.20 | 1.74 | 3.24 | 2.45 | 7.78 |
- 5/5 penalty-free, mean 45.77 s, best 45.63 s. Unit tests: test/fast 45 OK, test/ 270 passed 13 skipped.

## 2026-12-10 laptime_fast takes the claude_v1_fix commits (entry points, requirements.txt, start/perception fallback)
- LF_FIX1 (fast.launch.py, dev build): FINISHED 45.71 s (26.74 / 18.97), 0 penalties. Further experiments build on this.

## 2026-12-10 submission ZIP check (claude_v1_fix e49456d)
- `hanyang_autonomy.zip` (official submit.sh, 113 files, 10,803,566 B zipped / 12,459,108 B unpacked), unpacked into a fresh
  release copy, official flow `scripts/native_ros.sh run` (non-symlink build) + simulator `--evaluation`:
  **FINISHED 45.46 s (26.74 / 18.72), 0 penalties**. Nodes started: fast_main, object_detection, perception_judge, fast_lane.

---
---

# ===== v3 교체 (2026-12-10 15:38): simulator v3 (simulator/ dated 2026-12-05, cone-entrance invisible-wall fix) =====
All measurements below are on v3. Do not compare directly with the rows above (old simulator).
Runs held beside the barrier are no longer void: they count as failures.

| date | commit | runs | totals (s) | laps (s) | penalties | notes |
| --- | --- | --- | --- | --- | --- | --- |
| 12-10 15:40 | claude_v1 f5a942a, official flow (native_ros.sh run, non-symlink build, participant.launch.py, --evaluation) | V3OFF_1-5 | 45.36 / 45.53 / 45.61 / 46.26 / 46.11 (mean 45.77) | 26.56-27.69 / 18.51-19.50 | 0 | 5/5 FINISHED, lap-2 cone entry 5/5; stuck guard only after the finish |
| 12-10 15:50 | laptime_fast 5a9689f (same driving code), fast.launch.py, dev build | V3B_1-20 | mean 45.82, best 45.31, worst 46.84 | 26.74-27.63 / 18.55-19.57 | 0 | 20/20 FINISHED, cone entry 20/20, 0 vehicle hits, 0 respawns; no hold before 600 m (old sim: ~3-4 %) |
| 12-10 16:31 | laptime_fast f4b1c37 ONNX detector, dev, PYTHONNOUSERSITE=1 (no ultralytics/torch/scipy, cv2 4.6, numpy 1.26) | OX_NS1-3 | 45.82 / 46.52 / 46.47 | 26.65-27.73 / 18.75-19.67 | 0 | 3/3 FINISHED |
| 12-10 16:37 | f4b1c37 official flow (fresh v3 copy, non-symlink build, --evaluation), whole session PYTHONNOUSERSITE=1 | V3ONNX_1-5 | 48.63+3 / 45.59 / 46.49 / 45.70 / 46.56 | 26.69-27.24 / 18.78-21.94 | 1 CONE (run 1) | 5/5 FINISHED, cv2 4.6.0, 0 import errors, fallback never on. Run 1: crossing pedestrian slowed lap 2 before the cone approach, cone hit at the cone-exit merge (cone module; detections are identical to YOLO) |
| 12-10 16:43 | f4b1c37 ONNX, dev, PYTHONNOUSERSITE=1 | OXB_1-10 | 45.57 / 45.96 / 45.59 / 45.56 / 45.64 / 45.78 / 46.00 / 45.51 / 45.69 / 45.89 (mean 45.72) | 26.60-27.29 / 18.67-19.29 | 0 | 10/10 FINISHED. ONNX total: 17/18 penalty-free (YOLO on v3: 25/25) |
| 12-10 | **SCORING SERVER** 3rd submission, claude_v1-fix2 `94addef` (ONNX detector) | server | **45.72 FINISHED** | 27.05 / 18.67 | 0 | server video: red-light stop, parked-car bypass, lap-2 cone entry all normal. Local same ZIP: 45.79 (SHOW_fix2_zip) |

# ===== 무인 개선 세션 (2026-12-11 20:30~, 시작점 laptime_fast 03065ff, 단계: 보행자 → 정지차량 → 라바콘) =====
Tool: `tools_fast/batch.sh` (run_trial, participant.launch.py, --evaluation, PYTHONNOUSERSITE=1, recorder without camera). CW = crosswalk odometer window (run_report.py).

| date | commit | batch | totals (s) | penalties | section (s) | notes |
| --- | --- | --- | --- | --- | --- | --- |
| 12-11 20:31 | 03065ff | B0 base ×3 | 44.97 / 44.73 / 45.15 (mean 44.95) | 0 | CW1 2.85 / 2.55 / 2.55 (vmin 14.1 / 18.1 / 16.1) | baseline (HO1211 official 46.28 / 44.98) |
| 12-11 20:36 | 03065ff + dodge (uncommitted) | D1 dodge ×2 (stopped) | 76.54 (+15 PED) / 45.37 | 1 PEDESTRIAN | CW1 3.30 / 2.40 | run 1: lap-1 signal crosswalk, runner from behind a building at z=9 m, new TTC brake (0.4 s, front..rear) stopped the car in front of them -> +15. Fix: ttc_front_only |
| 12-11 20:40 | b81f3b4 dodge (ttc_front_only) | D2 ×5 | 45.38 / 44.94 / 44.73 / 45.11 / 46.45 | 0 | CW1 2.70 / 2.25 / 2.50 / 2.70 / 3.20 (mean 2.67) | late runners -> hybrid brake; early return to lane 1 -> LiDAR hold |
| 12-11 20:47 | b81f3b4 dodge + min speed cut + lane-1 hold | D3 ×5 | 45.29 / 44.86 / 44.88 / 45.03 / 45.36 | 0 | CW1 3.00 / 2.70 / 2.70 / 2.95 / 2.80 (mean 2.83) | runners spread x=+4..+10, car lateral 1 m in 0.85 s: dodge infeasible at speed |
| 12-11 20:54 | b81f3b4 dodge + shift rate 0.30 (both) | D4 ×4 | 45.96 / 45.04 / sim start failure / 45.46 | 0 | CW1 3.10 / 2.95 / 2.35 (mean 2.80) | run 3: simulator froze after init (image still, car never moved) - infrastructure |
| 12-11 21:05 | **stage 1 closed** | | | | | D2-D4: 3 batches without CW1 gain (baseline 2.65). Keep xw_method hybrid. v3 check: passing runners in the other lane at 1.4-3 m (LiDAR) gave no penalty/reset; stopping 2 m in front of one did (+15) |
| 12-11 21:03 | b81f3b4, zone_speed 16.5 | Z165 ×5 | 70.50 (SIGNAL+10 at start) / 45.09 / 71.86 (RESPAWN) / 44.98 / 45.24 | 2 | zone loss 1.14-1.23 (base ~1.5), min gap 1.06-1.74 m | run 1: camera late, first frame no light box -> left on red (start gate added). run 3: zone exit at 16.5 still 1-2 m out on the left curve, accelerated to 20, steer -100, lane lost |
| 12-11 21:11 | + fast_start_gate_sec 3 | Z165b ×5 | 45.28 / 44.83 / 44.88 / 44.99 / 45.51 | 0 | zone loss 1.12-1.23, gap 1.23-1.66 m; lap 1 26.34-26.63 (base 26.8-27.0) | start gate opened on green 5/5 |
| 12-11 21:19 | + zone exit hold 16.5 (v1) | Z165x ×1 | NO_RESULT | - | - | hold ended at once (offset read as 0 after the zone) -> same exit failure (2nd of 11). Fixed: smoothed offset + 8 m settled |
| 12-11 21:23 | zone 16.5 + start gate + zone exit hold 18 (v2) | Z165y ×6 | 45.55 / 45.01 / 69.67 (RESPAWN) / no result / 45.41 / 45.24 | 1+ | zone loss 1.15-1.20 but exit hold costs ~0.25 (zone->signal 0.33-0.39 vs 0.26) | run 3: lane lost on the yellow-car swing (+3.2 m) at 16.5, min gap 0.69 m. 16.5 total: 3 failures / 17 -> not adopted |
| 12-11 21:34 | lane-1 zone entry: fast_shift_max_m 0 + avoid_margin 0.45, zone 15 | A1 ×5 | 75.99 / 81.32 / 76.18 / 46.01 / 76.11 | 4× PEDESTRIAN +15 (26.9 s, signal crosswalk) | zone loss 1.40-1.56 (no gain), gap ~1.5 m; CW1 3.55-3.90 (worse) | lane-1 zone pass works (5/5, yellow-third gap passed) but without the lane-2 ped shift late runners at the signal crosswalk are hit |
| 12-11 21:45 | **stage 2 closed** | | | | | Z165b / Z165y / A1: no adoptable zone gain (16.5: -0.3 s but 3/17 failures; lane-1 entry: no gain, ped +15). Keep zone 15 / hybrid. Adopt start gate 3 s (safety, 16/16 opened on green) |
| 12-11 21:41 | 33ebc2f, entry 13/13 | E13 ×5 | 45.07 / 44.79 / 44.78 / 44.80 / 45.41 (mean 44.97) | 0 | turn-in+corridor 4.05 / 3.95 / 3.85 / 3.80 / 3.85 (mean 3.90; base 4.09 over 18 runs); lap 2 mean 18.17 (base ~18.2) | stage 3 ladder |
| 12-11 21:48 | 33ebc2f, entry 14/14 | E14 ×5 | 44.69 / 44.74 / 44.77 / 44.76 / 44.59 (mean 44.71) | 0 | turn-in+corridor 3.90 / - / 3.95 / 3.75 / 3.70; lap 2 17.94 / 17.77 / 18.14 / 17.95 / 17.95 (mean 17.95) | |
| 12-11 21:55 | 33ebc2f, entry 15/15 | E15 ×5 | 44.98 / 48.75 / 44.84 / 44.87 / 44.93 | 0 | turn-in+corridor 3.65 / 3.60 / 3.65 / 3.65 / 3.80 (mean 3.67); lap 2 18.06 / 18.66 / 18.14 / 18.00 / 18.10 | run 2 lap 1: LiDAR person hold at the signal crosswalk (+3 s, unrelated) |
| 12-11 22:02 | 33ebc2f, entry 16/16 | E16 ×5 | 44.76 / 45.08 / 44.68 / 44.71 / 44.81 (mean 44.81) | 0 | turn-in+corridor - / 3.65 / 3.45 / 3.75 / 3.55; lap 2 18.07 / 17.42 / 17.71 / 17.92 / 18.00 (mean 17.82) | |
| 12-11 22:09 | 33ebc2f, entry 16/16 | E16b ×5 | 44.77 / 44.64 / 44.69 / 44.75 / 44.80 | 0 | ti+co 3.30 / 3.60 / 3.65 / 3.45 / 3.80; lap 2 18.05 / 18.17 / 17.69 / 17.80 / 18.24 | **entry 16 adopted**: 10/10 clean, mean 44.77, lap 2 mean 17.91 |
| 12-11 22:16 | d3dead8, entry 18/18 | E18 ×5 | 44.71 / 44.78 / DNF / 44.88 / 50.74 | DNF | lap 2 17.62 / 17.64 / - / 18.12 / 19.04 | run 3: stuck in the corridor (cone_invalid + obstacle hold) -> 18 rejected, 16 kept |
| 12-11 22:25 | d3dead8 (entry 16) grid | G16 off-1.0 ×4 / off0.0 ×4 / gain2.5 ×4 | -1.0: 44.70 / 44.89 / 44.96 / sim-fail; 0.0: sim-fail / 44.76 / 44.84 / 44.74; gain 2.5: 44.66 / 44.81 / 44.73 / 44.64 | 0 | ti+co -1.0: 3.48, 0.0: 3.63, gain 2.5: 3.81 (16 base 3.58) | no change > 0.1 s -> keep -0.5 / 2.0. 2 simulator start failures (no camera) |
| 12-11 22:46 | d3dead8 (entry 16) corridor/exit | C1 sightend14 ×4 / sightdec10 ×4 / post20 ×4 | sightend14: 44.98 / DNF / 50.79 (CONE+3) / 44.94; sightdec10: 45.31 / 44.66 / 45.02 / 44.75; post20: 44.81 / 50.74 (CONE+3) / 44.84 / 44.86 | 2 CONE, 1 DNF | sightdec10 lap 2 17.94 (16 base 17.91) | all rejected. The DNF was the entry itself at 16: LiDAR guard flipped the turn-in steer -100 -> +15 (clr 0.79), car went straight, hit -> entry 16 ~1 failure / 31 |
| 12-11 23:05 | entry 14/14 | E14b ×5 | 48.43 / 44.83 / 44.81 / 44.66 / 44.99 | 0 | lap 2 19.61 (pedestrian slowdowns at the signal crosswalk and CW3) / 17.96 / 17.64 / 17.67 / 18.00 | **entry 14 adopted** (E14+E14b 10/10 clean, no entry failure; lap 2 = 16's within noise, 16 had 1 entry DNF/31) |
| 12-11 23:12 | **stage 3 closed** | | | | | entry 14 adopted; entry offset/gain grid, corridor sight end/decel, post-cone 20: no gain or cone hits |
| 12-11 23:12 | 9a10ff2 official flow (fresh v3 copy, PYTHONNOUSERSITE=1) | OFF ×5 | DNF / 45.04 / 44.68 / 44.98 / 45.79 | DNF 1 | run 1: lap 1 parked-car zone, avoid offset swung to +4.03 (steer -91), lane lost after zone OFF -> SAFE_STOP -> wedged creeping at steer +50 until the 300 s cutoff. Not the entry change (lap 1). First on baseline zone 15 in ~60 runs | 5 more official runs |
| 12-11 23:23 | 9a10ff2 official flow | OFF ×5 (6-10) | 44.98 / 45.15 / 44.80 / 44.78 / 44.75 | 0 | official 10: 9/10 clean, mean 44.99, best 44.68, 1 lap-1 DNF (unchanged code path) | merged to claude_v1, tag claude_v1-44.99s |
| 12-12 01:03 | ped_return_when_clear (new, fast/pedestrians.py) | R1 ×2 + chk2 ×1 | 44.69 / 44.80 / 44.83 | 0 | ego at zone ON +0.64 / +0.25 / +0.20 (before: +3.54..+3.70); zone 4.80 / 4.75 / 4.65 s (base 4.6-5.1); zone lane changes 2 (before 3) | A-(1). The hybrid planner kept the CW1 shift by inertia until the zone revoked it. R1 runs 3-5 + chk1: simulator start failures from leftover FastDDS shm -> batch.sh now cleans shm and retries start failures |
| 12-12 01:16 | ped_return_when_clear | R1b ×5 | 44.65 / 44.71 / 44.80 / 44.65 / 44.70 | 0 | R1+R1b 8/8 clean, mean 44.73; ego at zone ON +0.16..+0.64; zone 4.55-5.00 s (unchanged) | **adopted** (fast.yaml) as the base for the zone work |
| 12-12 01:24 | + fast_corridor_enabled (corridor planner, retest: the old rejection was the crosswalk shift) | CZ1 ×5 | 45.33 / 45.05 / 91.53 (2 VEHICLE) / DNF / 45.06 | 2 VEHICLE, 1 DNF | clearance to the yellow car 0.46-0.60 m | rejected again |
| 12-12 01:34 | avoid_margin_m 0.5 / 0.4 | M1 ×5 each | 0.5: 45.15 / 57.41 (2 CONE, lap 2) / 44.63 / 44.85 / start-fail; 0.4: 44.74 / 44.94 / 44.78 / 44.86 / 44.68 | 2 CONE | zone 4.65-5.20 s, 4 lane changes, clearance 1.2-1.7 m: no change | rejected (the swing is not set by the margin) |
| 12-12 01:55 | fast_avoid_drift_cap_m 0.2 | DC1 ×5 | 50.97 (CW1 runner brake) / 44.96 / 44.71 / start-fail / 66.93 (VEHICLE +5) | VEHICLE | clearance to yellow 0.47-0.66 m (was 1.3-1.7) | rejected: the drift term protects clearance while the car lags its target |
| 12-12 02:05 | zone_speed 16.5 / 16.5 + avoid_lateral_per_m 0.7 | Z2a ×5 each | 16.5: 45.69 / 44.83 / 44.73 / 45.14 / 44.81; +lpm0.7: 45.11 / 45.25 / 44.79 / 44.78 / 45.49 | 0 (10/10) | zone 4.05-4.85 s (base 4.55-5.0); lap 1 26.24-26.57 (base ~26.8); lap 2 18.4-19.25 (CW3 pedestrians met at another phase) | best 44.73. Signal: wait from stop to green is a constant 4.3-4.4 s in all runs (car-triggered, not a fixed cycle) -> earlier arrival = earlier departure |
| 12-12 02:19-11:29 | (no work: batch finished without a completion watcher, session idle 9 h) | | | | | |
| 12-12 11:50 | zone_speed 17.5 | Z3 ×4 | 44.67 / 45.26 / 44.74 / 45.02 | 0 (4/4) | lap 1 25.95-26.54; lap 2 18.2-19.3 | best 44.67 |
| 12-12 12:00 | zone_speed 18.5 | Z4 ×4 | 45.39 / 46.06 / 46.28 / 45.40 | 0 (4/4) | **lap 1 25.65-25.82 (-1 s)**; lap 2 19.6-20.5 | CW3 loss vs signal departure is deterministic (pedestrian schedule fixed): go >= 25.7 s -> ~0, 25.4-25.6 -> 0.1-0.3, 25.0-25.3 -> 0.6-1.1 s. Faster lap 1 meets the CW3 runners; crossing cap brakes 22 -> ~5 m/s (standoff 6.5 m, margin 0.45 s, W 1.7, accel 4). Next: CW3 cap tuning on zone 18.5 |
| 12-12 12:15 | zone 18.5 + ped_crossing_standoff_m 5.5 / 4.5 | P1 ×4 each | 5.5: 44.86 / 44.76 / 45.88 / 45.06 (4/4); 4.5: 44.81 / 63.82 (3 CONE after exit) / 45.03 / 72.02 (lap-1 RESPAWN) | | 5.5: CW3 loss 0.6-1.1 (6.5: 1.5-2.8) | best 44.76 |
| 12-12 12:30 | zone 18.5 + so 5.5 + time_margin 0.40 / so 5.0 | P2 ×4 each | tm0.40: 46.57 / 45.46 / 45.03 / DNF; so5.0: 45.00 / 44.94 / 44.76 / 46.19 | DNF 1 | lap 2 18.4-20.8 | CW3 loss vs signal departure (all 1212 runs): go 24.5-24.7 -> 1.5-2.8 s, 24.8-25.2 -> 0.6-1.2, 25.3-25.5 -> 0.03-0.44. ~2 s CW3 loss per 1 s earlier departure -> a faster lap 1 does not pay with this CW3 behaviour. Zone stage paused (3 settings without a total gain), zone stays 15; next B (cone exit/corridor) |
| 12-12 12:21 | fast_cone_exit_speed_mps 13 / 14 (zone 15) | B1 ×4 each | 13: 44.91 / 45.59 / 45.30 / 45.14; 14: **44.28** / 45.91 / 44.78 / 52.21 (CONE, exit stall) | 14: 1 CONE | 14: lap 2 17.37 / 18.27 / 17.90; corridor 2.65, exit->22 2.05 (loss 0.40) | **ex14 adopted (attack): best 44.28, mean_ok 44.99, 3/4** |
| 12-12 12:32 | 6add051 official flow (fresh v3 copy, PYTHONNOUSERSITE=1) | OFF ×3 | 45.23 / 47.07 / 46.44 | 0 | lap 2 18.54 / 20.20 / 19.45 (pedestrian phase) | runs: OK -> **ZIP hanyang_autonomy_fast_44.28s.zip, tag fast-44.28s** |
| 12-12 12:40 | exit 15 / post_cone 19 (on exit 14) | B2 ×4 each | ex15: 45.53 / 44.70 / 45.46 / 45.18; pc19: **44.36** / 44.78 / 44.78 / 45.06 | 0 (8/8) | pc19 lap 2 17.77-18.37 | ex15 no gain; pc19 best 44.36, mean_ok 44.74 (ex14 alone 44.99) -> B3: pc20 + pc19 repeat |
| 12-12 12:46 | post_cone 20 / 19 repeat (exit 14) | B3 ×4 each | pc20: 44.73 / 45.18 / 45.02 / 45.01; pc19: 45.59 / 45.36 / 45.41 / 44.64 | 0 | pc19 over 8: best 44.36, mean ~45.0 | post_cone stays 18 (no gain beyond pedestrian-phase noise) |
| 12-12 12:56 | traffic_brake_decel 12 (wrong node lane_node -> no effect) | S1 ×3 | 45.91 / 46.69 / 45.81 | 0 | braking unchanged | invalid, rerun S1b on hanyang_autonomy |
| 12-12 13:00 | traffic_brake_decel_mps2 12 (hanyang_autonomy) | S1b ×3 | 44.91 / 44.76 / 44.96 | 0 | braking 1.9-2.1 s (20: 1.1); stop->green 3.7-3.9 s (20: 4.3); brake start->green 5.8 (20: 5.4) | green ~fixed time after an upstream point (> ~20 m before the stop). Rolling through at green would need ~4 s of absorbed wait inside the ~80-130 m the light is visible: max ~0.3-0.5 s, low priority. decel stays 20 |
| 12-12 13:10 | corridor sight margin 3.6 / sight decel 8.5 (exit 14) | C2 ×4 each | sm3.6: 47.63 / 46.73 / 45.64 / 45.56; sd8.5: 80.89 (PEDESTRIAN +15 at CW4 after an exit weave) / 44.77 / 44.98 / 45.96 | PED 1 | corridor 2.60-3.00 s in all (unchanged) | corridor parameters exhausted. After the exit hand-off the steering swings -80..-100 then +30..+63 in nearly every run (car not aligned at hand-off) -> exit alignment next: fast_merge_lead_latency_sec |
| 12-12 13:16 | fast_merge_lead_latency_sec 0.10 / 0.05 (exit 14) | MG1 ×4 each | 0.10: 44.73 / 44.79 / 58.04 (2 CONE) / 45.18; 0.05: 44.33 / 44.92 / 44.97 / 45.42 | 2 CONE | hand-off swing unchanged (-85..-100 then +35..+53); the lead scaling never fires (merge steering only -47..-53 at 14 m/s) | no gain; next: cone_merge_steering_gain 2.2 / 2.4 (merge under-steers) |
| 12-12 13:26 | cone_merge_steering_gain 2.2 / 2.4 (exit 14) | MG2 ×4 each | 2.2: 44.98 / 45.31 / 44.83 / 44.75; 2.4: 45.01 / 44.66 / 44.68 / 45.06 | 0 (8/8) | merge steering -50..-71 (2.0: -47..-53); hand-off overshoot +2..+23 (2.0: +35..+63) | exit more stable, mean_ok 44.85 (2.4); next 2.6 / 2.8 |
| 12-12 13:38 | cone_merge_steering_gain 2.6 / 2.8 | MG3 ×4 each | 2.6: 46.08 / 45.11 / 44.93 / 45.04; 2.8: 44.84 / 45.21 / 44.91 / 44.83 | 0 (8/8) | overshoot +1..+8 but no better totals | **2.4 adopted** (fast.yaml) |
| 12-12 13:48 | exit 15 / post_cone 20 (merge gain 2.4) | EX2 ×4 each | ex15: 44.96 / 45.52 / 44.94 / 44.71 (mean 45.03); pc20: 45.07 / 44.76 / 44.96 / 45.03 (mean 44.95) | 0 | lap 1 26.54-27.19 with lap 2 17.75-18.70: the slower lap 1, the faster lap 2 | no gain. **Pedestrian gates (all 1212 runs, race time = time since first motion):** CW3 runner crosses x=0 at 34.4-34.5 s, CW4 runner (from the right) at ~42.2-42.9 s, in every run. Finish line is ~16 m after the CW4 line (44.28 run: line at odo ~670, finish 686). Passing behind the CW4 runner -> floor ~43.9 s; 42 s needs passing in front of both (CW3 before ~33.9, CW4 before ~42.0: ~1.5-2 s faster everywhere). Next: lane 2 after the cones (runner from the right leaves lane 2 ~0.7 s earlier) |
| 12-12 13:58 | corridor sight_end 13 / 14, sight memory hold 0.4 s | SE1 ×4 each | se13: 44.94 / 45.04 / 44.69 / 44.93 (mean 44.90); se14: 44.93 / 46.93 / 45.13 / 44.91; sh04: 45.16 / 44.96 / 44.79 / 44.83 (mean 44.94) | 0 (12/12) | corridor 2.35-3.0 s (unchanged within noise) | no gain: totals sit at the CW4 pedestrian gate (~44.7-45.0) whatever the cone section does. Corridor stage closed until the gates change |
| 12-12 14:13 | fast_post_cone_lane2 true (lane_node) / + merge target offset 2.0 | PL2 ×4 each | pl2: **44.23** / 45.09 / 44.38 / 50.24 (CONE +3 at 42.7, nothing near the car in LiDAR; same failure seen in baseline B1_ex14_4, MG1); pl2m2: 45.24 / 44.74 / 45.04 / 45.82 | CONE 1 | CW4 loss 0.31-0.44 in 3 of 4 pl2 runs (base 0.5-1.3) | **pl2 new best 44.23, mean_ok 44.57** (base 44.85). Confirming with PL3 ×8 |
| 12-12 14:23 | zone_speed 20 / 21.5 (pass-in-front feasibility) | Z6 ×4 each | zs20: 81.04 (RESPAWN+VEHICLE) / 44.71 / 44.98 / 45.59; zs21.5: 70.58R / 44.77 / 71.94R / 100.89 (R+PED) | RESPAWN 4, VEHICLE 1, PED 1 | zs20 clean runs: zone 4.20-4.45 s (15: 4.7-5.0), signal arrival 19.1-19.4 (15: ~19.5), CW3 loss 0.7-1.1 | zone speed buys only ~0.4 s (remaining loss: tgt<22 + steer_cap in the slalom); departure ~29.4 is far from the ~27.7 needed to beat the CW3 runner. 21.5: 3/4 RESPAWN at 20-21.5 s. **Pass-in-front regime not reachable with the zone speed; dropped.** Zone stays 15 |
| 12-12 14:35 | fast_post_cone_lane2 true (confirmation) | PL3 ×8 (7 valid) | 45.36 / 44.94 / 44.54 / 44.78 / 44.47 / 44.94 / 45.01 | 0 | PL2+PL3 clean: mean 44.77 (base 44.85), 10/11 | **adopted** (best 44.23). Car reaches odo 500 m at 33.8±0.1 s in all runs (CW3 gate); the CW4 runner is already in the path when first seen (~42.1 s, z~33) |
| 12-12 14:50 | post_cone 20 / 22.2, exit 15 (on lane2) | L2X ×4 each | pc20: 44.51 / 44.52 / 44.84 / 44.48 (mean 44.59); pc22.2: 44.31 / 44.81 / 44.91 / 44.56 (mean 44.65); ex15: 45.34 / 45.36 / 45.12 / 44.56 | 0 (12/12) | remaining CW4 loss: pedestrian vx sign flips (+3 m/s for a leftward runner) right after the lane-2 shift (car yaws back left, slope_factor 0) -> crossing cap 4-6 m/s for 0.2-0.3 s, plus LiDAR unclassified hold | **pc20 adopted** (most consistent so far). Next: ped_slope_factor 0.4 / 0.6 |
| 12-12 15:08 | ped_slope_factor 0.4 / 0.6 (lane2 + pc20) | SF1 ×4 each | sf0.4: 44.58 / 44.30 / 44.40 / 44.43 (mean **44.43**); sf0.6: 44.49 / 44.86 / 44.51 / 44.74 (mean 44.65) | 0 (8/8) | CW4 loss sf0.4 0.23-0.69; CW1-3 unchanged | **sf0.4 adopted** (best mean so far). Next 0.3 / 0.2 |
| 12-12 15:18 | ped_slope_factor 0.3 / 0.2; fast_person_release_min_m 4 (on sf0.4) | SF2 ×4 each | sf0.3: 44.23 / 44.63 / 44.41 / 44.24 (mean **44.38**); sf0.2: 44.58 / 44.79 / 44.29 / 44.51 (mean 44.54); rm4: 44.94 / 45.44 / 44.87 / 44.35 (mean 44.90) | 0 (12/12) | | **sf0.3 adopted** (ties best 44.23); rm4 rejected |
| 12-12 16:22 | post_cone 21 / exit 14.5 / ped_time_margin 0.40 (on acf9447) | N1 ×4 each | pc21: 68.94 (RESPAWN at 47.4) / 44.34 / 44.42 / 44.31; ex14.5: 44.34 / 44.78 / 81.99 (PED +15 at 19.4, lap 1 CW2) / 44.45; tm0.40: 44.39 / 44.57 / 44.26 / 45.30 | RESPAWN 1, PED 1 | | no gain over acf9447 (best 44.23, mean 44.38). Exit/post-cone stage: 3 settings without gain -> back to the zone on the lane-2 base (Z7) |
| 12-12 16:40 | zone_speed 17.5 / 18.5 (on acf9447, lane2) | Z7 ×4 each | zs17.5: **44.14** / 44.89 / 44.86 / 44.67 (mean 44.64); zs18.5: 44.71 / 44.76 / 44.87 / 45.61 (mean 44.98) | 0 (8/8) | lap 1 26.0-26.4 (15: 26.7-27.2) -> CW3 loss 1.0-1.8 (entry:APPROACH + pedestrian cap); the 44.14 run had lap 1 26.81 (no zone gain) | best 44.14 is noise (slow-zone run); zone stays 15. Same CW3 gate as Z2a-Z4 |
| 12-12 16:50 | entry_speed 14.5 / entry_approach_decel 18 (lane_node) | E1 ×4 each | es14.5: 44.41 / 50.99 (CONE +3 at 42.9) / 44.49 / 44.27; ad18: 44.67 / 44.34 / 44.24 / 44.19 (mean 44.36) | CONE 1 | | **ad18 adopted** (best 44.19, mean 44.36, 4/4); next ad20 |
| 12-12 17:00 | entry_approach_decel 20 / 19 | E2 ×4 each | ad20: 45.07 / 44.49 / 44.48 / 44.68 (mean 44.68); ad19: 45.06 / 45.08 / 45.60 / 44.28 (mean 45.00) | 0 | | worse -> stays 18. Run-to-run spread ~±0.35 s: 4-run comparisons cannot resolve < ~0.2 s. Next: 12 repeats of 8488c9c (solid mean + best-of-N) |
| 12-12 17:12 | repeat of 8488c9c (attack base) | BASE12 ×12 | 44.86 / 44.59 / 44.32 / 44.44 / 44.43 / 44.52 / 44.27 / 45.02 / 44.59 / 44.31 / 44.69 / 44.62 | 0 (12/12) | | **base: best 44.27, mean 44.56, 12/12** (reference for further 4-run tests: a variant must beat ~44.3 mean to count) |
| 12-12 17:25 | fast_post_cone_m 10 / 5 | PM1 ×4 each | pm10: 44.61 / 45.00 / 44.56 / 45.02 (mean 44.80); pm5: 44.81 / 45.43 / 44.67 / 44.32 (mean 44.81) | 0 | | worse than base (44.56) -> stays 15 |
| 12-12 17:36 | corridor sight hold 0.4 / sight decel 10 / both (on 8488c9c) | C3 ×4 each | sh04: 44.51 / 44.21 / 44.64 / 45.19 (mean 44.64); sd10: 44.33 / 44.33 / 45.68 / 44.75 (mean 44.77); both: 44.42 / **44.09** / 44.29 / **44.09** (mean **44.22**) | 0 (12/12) | both: CW4 line (670 m) 43.37-43.71 (base 43.6-44.3) | **both adopted** (new best 44.09, mean 44.22). With lane 2 the cone section now reaches the total |
| 12-12 17:51 | on 482a13b: sight decel 12 / hold 0.6 / sight end 13 | C4 ×4 each | sd12: 45.04 / 44.45 / 44.51 / 44.04 (mean 44.51); sh06: 44.06 / 50.29 (CONE +3 at 42.7) / **43.99** / 44.50 (mean_ok 44.18); se13: 44.49 / 44.21 / 44.06 / 44.51 (mean 44.32) | CONE 1 | | **hold 0.6 adopted** (new best 43.99, 0.29 under fast-44.28: ZIP needs <= 43.98). Next hold 0.8 + 0.6 confirm |
| 12-12 18:07 | on 4c2a517 (hold 0.6): hold 0.8 / cone_track 20 / base repeat | C5 ×4 each | sh08: 44.09 / NO_RESULT (simulator crash, Unity crash handler at ~14 s) / 44.09 / 44.99; ct20: 44.59 / 44.14 / 44.21 / 44.64 (mean 44.40); base: 44.49 / 44.86 / 44.46 / 44.56 (mean 44.59) | 0 | | hold 0.6 over 7 clean runs: mean 44.42 (C4's 44.18 was partly luck). Corridor family (sd10 + hold 0.4-0.8, 19 clean runs) mean ~44.37 vs BASE12 44.56 -> ~0.2 s real. No change |
| 12-12 18:22 | on 4c2a517: entry_turn_speed 15 / exit 15 / base repeat | E3 ×4 each | ets15: 44.33 / 44.34 / 44.68 / 44.56 (mean 44.48); ex15: 44.76 / 44.06 / 44.46 / 44.16 (mean 44.36); base: 44.04 / 44.08 / 44.54 / 44.74 (mean 44.35) | 0 (12/12) | | no gain; 4c2a517 over 11 clean runs: mean ~44.39, best 43.99. Entry/exit stage closed (3 settings) |
| 12-12 18:36 | repeat of 4c2a517 | BEST12 ×12 (11 valid; trial 7 failed to start and batch.sh re-printed trial 6's RESULT) | 44.22 / 44.99 / 44.84 / 44.43 / 44.04 / 44.14 / 44.06 / 44.43 / 44.11 / 44.71 / 44.42 | 0 | | 4c2a517 over 22 clean runs: mean ~44.40, best 43.99. Next: ped_crossing_standoff 5.0 / 4.0 (CW4 crossing cap plans 6.5 m short of the line) |
| 12-12 18:54 | ped_crossing_standoff_m 5.0 / 4.0 (on 4c2a517) | PS1 ×4 each | so5.0: 44.70 / **43.98** (43.976) / 44.12 / 44.58 (mean 44.34); so4.0: 44.81 / 44.59 / 44.36 / 44.59 (mean 44.59) | 0 (8/8) | | **so5.0 adopted**: best 43.976 = 0.3007 s under fast-44.28 (44.277) -> ZIP flow (official 3x) |
| 12-12 19:05 | official flow f777ee1 ×3 (fresh v3 copy, PYTHONNOUSERSITE=1) | off_f777ee1_1-3 | 44.44 / 44.54 / 44.37 | 0 (3/3 FINISHED) | submit.sh PASS 135 files | **ZIP `hanyang_autonomy_fast_43.98s.zip`, tag fast-43.98s = f777ee1** |
| 12-12 19:09 | on f777ee1: standoff 5.5 / 4.5 / time_margin 0.40 | PS2 ×4 each | so5.5: 44.65 / 44.36 / **43.94** / 44.14 (mean 44.27); so4.5: 44.04 / 44.59 / 44.09 / 44.64 (mean 44.34); tm0.40: 44.37 / 44.54 / 44.08 / 44.42 (mean 44.35) | 0 (12/12) | standoff 4.0-6.5 flat within noise (6.5: 44.40/22, 5.5: 44.27, 5.0: 44.34, 4.5: 44.34, 4.0: 44.59) | **5.5 adopted** (new best 43.94; ZIP needs <= 43.68) |
| 12-12 19:26 | on f3bb457: ped_assumed_min_speed 5 / ped_corridor_half_width 1.5 / post_cone 21 | PS3 ×4 each | ams5: 44.28 / 44.24 / 51.88 (CONE +3) / 44.32; chw1.5: 44.39 / 44.12 / 44.53 / 44.54 (mean 44.40); pc21: 44.27 / 44.02 / **43.86** / 44.44 (mean **44.15**) | CONE 1 | | **pc21 adopted** (new best 43.86); next pc22 + pc21 confirm |
| 12-12 19:41 | on 0a0e541 (pc21): post_cone 22 / base repeat | PC22 ×4 each | pc22: 44.17 / 44.42 / 44.09 / 44.53 (mean 44.30); base: 44.19 / 44.22 / 44.34 / 44.23 (mean 44.25) | 0 (8/8) | | pc21 over 8 runs: mean 44.20, best 43.86. Stays 21. Next: fast_shift_max 4.0 / 4.4 (further right in lane 2: the CW4 runner from the right clears sooner) |
| 12-12 19:50 | fast_shift_max 4.0 / 4.4 (both clamped to +3.9 by avoid road_max 3.6 - room 1.7 - base -2.0) | SM1 ×4 each | 44.24 / 44.24 / 44.02 / 44.29; 44.76 / 44.31 / 44.22 / 44.08 (8 runs mean 44.27) | 0 | | no gain (pc21 base 44.20) |
| 12-12 20:01 | xw_release_full lane2 / any (new, d415167) | RW1 ×4 each | lane2: 44.20 / 45.62 / 44.43 / 44.18 (mean 44.61); any: 44.18 / 45.38 / 44.34 / 43.96 (mean 44.46) | 0 (8/8) | offline replay (/tmp/rw/replay.py): the release fires only in a few frames; mostly a near-standing track inside the band (z~22, x -0.6, vx -0.3) keeps a window conflict | no gain; stays off |
| 12-12 20:12 | on 0a0e541: sight margin 3.0 / cone_track 19.5 | C6 ×4 each | sm3.0: 44.26 / 44.38 / 44.38 / 44.19 (mean 44.30); ct19.5: 44.56 / 44.89 / 44.51 / 44.48 (mean 44.61) | 0 | | no gain; corridor closed (ct20, sm3.0, ct19.5) |
| 12-12 20:31 | 0a0e541 repeat (best-of-N) | BEST12b ×12 | 44.56 / 44.46 / 44.51 / 44.37 / 44.33 / 44.52 / 44.59 / (8: car never moved, green light, camera_missing ×201: sim link fault, excluded) / 101.29 (RESPAWN 23.6 after CW2 in_path brake + PEDESTRIAN 52.1) / 44.14 / 44.07 / 44.18 | 1 run RESPAWN+PED | | best 44.07, mean_ok 44.37 (10/11); 0a0e541 over 18 runs mean ~44.31 |
| 12-12 20:41 | on 0a0e541: lane_node fast_shift_rate_m_per_m 0.18 / 0.21 (base 0.15) | SR1 ×4 each | sr18: 44.23 / 44.31 / 44.17 / 110.09 (RESPAWN 20.7 + PEDESTRIAN 61.4); sr21: 44.69 / DNF (BARRIER_WAIT stall) / DNF (zone both_bypass_sides_blocked) / 44.43 | sr18 1, sr21 2 DNF | the rate also drives lap-1 pedestrian shifts | no gain; stays 0.15 |
| 12-12 20:56 | on 0a0e541: entry_speed + entry_turn_speed 16 / 15 (both, lane_node; base 14) | E4 ×4 each | e16: DNF / 44.92 / 44.49 / 70.46 (RESPAWN 48.6); e15: 44.13 / **43.97** / 44.51 / 44.14 (mean 44.19, lap 2 17.04-17.42) | e16 1 DNF + 1 RESPAWN | | e16 rejected; e15 promising -> E5 (e15 confirm + 15.5) |
| 12-12 21:09 | entry 15 confirm / 15.5 | E5 ×4 each | e15: 44.46 / 44.16 / DNF / 50.93 (slow, no penalty); e155: DNF / DNF / 44.58 / 44.59 | 3 DNF | | entry 15+ unreliable; stays 14. Best setting remains 0a0e541 (best 43.86) |
| 12-12 21:09 | on 0a0e541: entry 15 confirm / 15.5 | E5 ×4 each | e15: 44.46 / 44.16 / DNF (entry=FAILED in the mouth) / 50.93; e15.5: DNF (start SIGNAL_WAIT stall) / DNF (entry=FAILED) / 44.58 / 44.59 | 3 DNF | e15 over 8 runs: 6 clean, mean 44.23 (base 44.31, within noise), 1 entry failure | rejected; entry stays 14 (stage closed again) |
| 12-12 21:30 | analysis (no runs): lap-1 red stop | - | stop box height 0.245-0.263 in all runs (start line 0.283) -> stop ~1.5 m behind the start line, consistent; odometer 359-371 m spread is drift. Release 25.1-26.0 s; near green hold already 0.1 s | | | signal: nothing to gain |
| 12-12 21:45 | 0a0e541 official flow (fresh v3 copy, PYTHONNOUSERSITE=1) | SHOW4 ×1 | **44.08** (26.87 / 17.21), pen 0, recov 0; submit.sh PASS 135 files | 0 | earlier SHOW1-3 voided: a parallel headless Claude session (PID 52218, batch PA1) shared the simulator (taskkill / port 10000 clash) | ZIP hanyang_autonomy_fast_43.86s.zip, tag fast-43.86s (user OK to submit) |
| 12-12 21:34 | on 0a0e541: ped_crossing_accel_mps2 4.5 / 5 (base 4) | PA1 ×4 each | pa4.5: 44.48 / 44.49 / 70.57 (RESPAWN: zone bypass offset 3.6->4.1->3.0->-1.0, lane_invalid, off road) / 46.13; pa5: 50.53 / 44.66 / 50.34 / DNF | 1 RESPAWN, 1 DNF | another Claude session ran a show run in between (port busy, first PA1 start aborted) | rejected |
| 12-12 22:16 | **new: zone line planner** (fast/zone_line.py, lane_node fast_zone_line_enabled; no zone speed cap) | ZL1 ×4 | 60.46 (VEHICLE 18.5) / NO_RESULT / 61.16 (VEHICLE 19.2) / 60.42 (VEHICLE 18.3); lap 1 36.3-37.3 | 3 VEHICLE | yellow car's right edge seen only at 12.8 m: beyond the lane-fit range (~15 m) the extrapolated centre line puts far returns ~2 m too far left; the car also stayed at X -2.15 against aim +0.6 (curve inside cut) | rejected -> trust 16 m + home line between lanes (ZL2) |
| 12-12 22:26 | zone line + home_X 0.3 (line between the lanes from zone start), trust 16 m | ZL2 ×4 | 60.72 (VEHICLE 18.5) / NO_RESULT / NO_RESULT / 106.18 (VEHICLE + PEDESTRIAN) | VEHICLE | plan was on +0.3 but the car tracked at -0.7..-0.5 (0.8 m inside cut in the left bend), correction only when steady; emergency checked the plan line, not the car -> hit the yellow car at full speed | -> correction always + emergency band ego..plan + home 0.4 (ZL3) |
| 12-12 22:38 | zone line, correction always, emergency band with lag prediction, home_X 0.4 | ZL3 ×4 | 4 × NO_RESULT (contact with the yellow car at 22.2, then 'closed' cap 0 deadlock) | 4 DNF | car reached X -0.2..+0.07 (still 0.4-0.6 short of plan); yellow car's right side measured -0.31..-0.72 from the fitted line (not -1.0); yellow/red gap ~2.0-2.3 m -> a straight thread is too tight | -> home_X 1.0 (LiDAR hi bound clips it for red/blue) + stall hand-over to the bypass planner (ZL4) |
| 12-12 22:53 | zone line home_X 1.0 + stall hand-over | ZL4 ×4 | 64.14 / 71.56 / 95.53 (RESPAWN) / 120.85 (VEHICLE, RESPAWN, CONE); lap 1 46-82 s | 0 clean-fast | at the yellow car 'closed s=0': per-point side by sign of X flipped the yellow car's side returns to the right near the line (fit error) -> brake 22 -> 13, swerve into lane 2, stopped at the red car | -> side by cluster mean X (ZL5) |
| 12-12 23:01 | zone line + side by cluster mean, home_X 1.0 | ZL5 ×4 | **44.84 (lap 1 25.99, clean)** / 69.51 (VEHICLE 17.2) / 66.46 (VEHICLE 19.6) / 64.77 (VEHICLE 19.9) | 3 VEHICLE | yellow car passed in all 4; red car (left side +1.6..+1.8) seen only within the 16 m trust range while the bend's correction (+1.2) still pushed right; clean run dipped to 16 m/s by shaping steer_cap (S-swing) | -> home 0.2 after a lane-1 car, correction leak 0.5/s, max 1.0 (ZL6) |
| 12-12 23:07 | + home_after_left_X 0.2, correction leak | ZL6 ×4 | 51.24 / NO_RESULT / 68.03 (VEHICLE 17.2) / 76.21 | 1 VEHICLE, 1 DNF | replay of run 1: beside the yellow car returns at X ~0 counted on both sides (frame noise when straddling the line) -> 'closed s=0' brake to 0 | -> no closure/emergency brake nearer than 6 m + steer_cap threshold 60 (ZL7) |
| 12-12 23:16 | + no brake < 6 m, steer_cap 60 | ZL7 ×4 | NO_RESULT (wedged on the blue car: overshoot to X +1.4 while easing to home) / 75.51 (**lap 1 25.39**, zone clean; PEDESTRIAN lap 2) / NO_RESULT (closure 6 m at red, stalled) / 46.04 (zone clean at 22.2, lap 1 27.95) | 2 DNF | full-speed zone passes clean in 2 of 4; failures = tracking overshoot (lead 4 m + correction) | -> zone line speed 19, lead 2, correction max 0.6 (ZL8) |
| 12-12 23:27 | zone line capped 19, lead 2, correction max 0.6, home 1.0 | ZL8 ×4 | 45.26 (lap 1 27.79) / 98.79 (RESPAWN + 2 VEHICLE) / NO_RESULT / 44.57 (lap 1 27.42) | 1 crash, 1 DNF | clean runs still overshoot towards the red car (aim X ~1.5 vs its side +1.6) -> brake 19 -> 5 m/s; lap 1 = red-light arrival + ~3.6-4.1 s (green follows arrival) | -> home 0.7 (ZL9) |
