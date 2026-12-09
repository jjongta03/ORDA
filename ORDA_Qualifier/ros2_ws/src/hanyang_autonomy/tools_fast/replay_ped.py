#!/usr/bin/env python3
"""Replay recorded detections through fast.pedestrians.PedestrianPlanner. usage: replay_ped.py RUN t0 t1"""
import json, sys
from hanyang_autonomy.judgment import decode_detections
from hanyang_autonomy.fast.pedestrians import PedestrianPlanner

run, t0, t1 = sys.argv[1], float(sys.argv[2]), float(sys.argv[3])
rows = [json.loads(l) for l in open(run + '/rec.jsonl')]
tm = next(r['t'] for r in rows if r['topic'] == 'speed' and r['data'] > 0.05)
p = PedestrianPlanner()
v = 0.0
for r in rows:
    if r['topic'] == 'speed':
        v = r['data']
    if r['topic'] == '/autonomy/perception/detections':
        frame = decode_detections(json.dumps(r['data']))
        cap = p.update(frame.stamp_ns / 1e9, frame, v)
        t = r['t'] - tm
        if t0 <= t <= t1 and (cap is not None):
            print(f'{t:6.2f} v={v:4.1f} cap={cap:5.1f} {p.reason}')
