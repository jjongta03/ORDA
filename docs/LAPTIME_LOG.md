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
