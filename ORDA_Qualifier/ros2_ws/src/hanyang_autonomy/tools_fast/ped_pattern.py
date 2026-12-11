"""Pedestrian start pattern per crosswalk: python3 tools_fast/ped_pattern.py RUN...
For each crosswalk zone (odometer windows), the first moment a track is a runner (n>=4, |vx|>=2.5):
car odometer, range z to the runner, lateral x (lane-relative, + right), vx; and the number of runners."""
import json
import sys

from hanyang_autonomy.fast.pedestrians import PedestrianPlanner
from hanyang_autonomy.judgment import decode_detections

ZONES = [('CW1', 100, 175), ('CW2', 290, 362), ('CW3', 470, 545), ('CW4', 620, 690)]
for run in sys.argv[1:]:
    try:
        rows = [json.loads(l) for l in open(run + '/rec.jsonl')]
    except OSError:
        continue
    sp = [x for x in rows if x['topic'] == 'speed']
    if not any(x['data'] > 0.05 for x in sp):
        continue
    tm = next(x['t'] for x in sp if x['data'] > 0.05)
    p = PedestrianPlanner()
    v = 0.0; d = 0.0; lt = None
    seen = {}
    out = {}
    for x in rows:
        if x['topic'] == 'speed':
            if lt is not None:
                d += v * (x['t'] - lt)
            lt, v = x['t'], x['data']
            continue
        if x['topic'] != '/autonomy/perception/detections':
            continue
        zone = next((zn for zn, a, b in ZONES if a <= d <= b), None)
        if zone is None:
            continue
        frame = decode_detections(json.dumps(x['data']))
        p.update(frame.stamp_ns / 1e9, frame, v)
        for tr, (z, xx, vx, n) in zip(p.tracks, p.people):
            if n >= 4 and abs(vx) >= 2.5 and abs(vx) <= 12 and id(tr) not in seen and z > 0:
                seen[id(tr)] = 1
                out.setdefault(zone, []).append((round(d), round(x['t'] - tm, 2), z, xx, vx, round(v, 1)))
    name = run.rstrip('/').split('/')[-1][5:]
    for zone, a, b in ZONES:
        r = out.get(zone, [])
        if r:
            f = r[0]
            print(f'{name:14s} {zone} n={len(r)} first: odo={f[0]} t={f[1]} z={f[2]} x={f[3]:+.1f} vx={f[4]:+.1f} v={f[5]}'
                  + ('  others z/x: ' + ' '.join(f'{q[2]}/{q[3]:+.1f}' for q in r[1:4]) if len(r) > 1 else ''))
