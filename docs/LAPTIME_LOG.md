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
