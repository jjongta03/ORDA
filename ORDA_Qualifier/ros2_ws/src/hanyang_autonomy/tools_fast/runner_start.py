"""When does a crosswalk runner start, and where is the car then? (dev tool, recorded runs only)

usage: runner_start.py ODO_FROM ODO_TO RUN [RUN ...]
For detections while the car's odometer is in [ODO_FROM, ODO_TO] (e.g. 430 545 for CW3 in lap 2), people are
tracked with the pedestrian planner. Prints per run: first person seen (time, car odometer, z, x), first moving
person (|vx| >= 2 m/s, >= 3 points) with the car's distance to it, and times relative to the car's first motion
(node clock) and in simulator stamp time since the first-motion stamp.
"""
import json
import sys

from hanyang_autonomy.fast.pedestrians import PedestrianConfig
from hanyang_autonomy.fast.crossing import CrossingConfig, CrossingPlanner
from hanyang_autonomy.judgment import decode_detections

o0, o1 = float(sys.argv[1]), float(sys.argv[2])
print(f'{"run":26s} {"lap1":>6s} | {"seen t":>6s} {"odo":>6s} {"z":>5s} {"x":>5s} | {"move t":>6s} {"sim t":>6s} '
      f'{"odo":>6s} {"z":>5s} {"x":>5s} {"vx":>5s} | {"xwalk s":>7s}')
for run in sys.argv[3:]:
    rows = [json.loads(line) for line in open(run + '/rec.jsonl')]
    tm = next(x['t'] for x in rows if x['topic'] == 'speed' and x['data'] > 0.05)
    p = CrossingPlanner(PedestrianConfig(), CrossingConfig())
    p.shift_bounds = (-0.4, 3.6)
    v, odo, last_t, stamp0 = 0.0, 0.0, None, None
    seen = moving = None
    for x in rows:
        if x['topic'] == 'speed':
            if last_t is not None and x['t'] >= tm:
                odo += v * (x['t'] - last_t)
            v, last_t = x['data'], x['t']
            continue
        if x['topic'] != '/autonomy/perception/detections':
            continue
        frame = decode_detections(json.dumps(x['data']))
        st = frame.stamp_ns / 1e9
        if stamp0 is None and x['t'] >= tm:
            stamp0 = st
        p.update(st, frame, v, shift=0.0, shift_allowed=True)
        if not o0 <= odo <= o1:
            continue
        t = x['t'] - tm
        for z, px, vx, n in p.people:
            if 0 < z < 60:
                if seen is None:
                    seen = (t, odo, z, px)
                if moving is None and n >= 3 and abs(vx) >= 2.0:
                    moving = (t, st - (stamp0 or st), odo, z, px, vx, odo + z)
        if moving:
            break
    lap = '-'
    try:
        import glob
        r = json.load(open(glob.glob(run + '/race-*.json')[0]))
        lap = f"{r['lapSeconds'][0]:.2f}"
    except Exception:
        pass
    name = run.rstrip('/').split('/')[-1][12:]
    s = (f'{seen[0]:6.2f} {seen[1]:6.1f} {seen[2]:5.1f} {seen[3]:+5.1f}' if seen else f'{"-":>6s} {"":6s} {"":5s} {"":5s}')
    m = (f'{moving[0]:6.2f} {moving[1]:6.2f} {moving[2]:6.1f} {moving[3]:5.1f} {moving[4]:+5.1f} {moving[5]:+5.1f} | {moving[6]:7.1f}'
         if moving else '-')
    print(f'{name:26s} {lap:>6s} | {s} | {m}')
