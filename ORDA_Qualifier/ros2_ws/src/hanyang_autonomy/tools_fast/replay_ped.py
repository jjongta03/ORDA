"""Replay recorded detections through the pedestrian planner: python3 tools_fast/replay_ped.py RUN T0 T1 [k=v ...]"""
import json
import sys
from dataclasses import replace

from hanyang_autonomy.fast.pedestrians import PedestrianConfig, PedestrianPlanner
from hanyang_autonomy.fast.crossing import CrossingConfig, CrossingPlanner
from hanyang_autonomy.judgment import decode_detections

run, t0, t1 = sys.argv[1], float(sys.argv[2]), float(sys.argv[3])
over, xover = {}, {}
for kv in sys.argv[4:]:
    k, v = kv.split('=')
    if k.startswith('xw_'):
        k = k[3:]
        xover[k] = type(getattr(CrossingConfig(), k))(v if v not in ('false', 'False') else '')
    else:
        over[k] = type(getattr(PedestrianConfig(), k))(v if v not in ('false', 'False') else '')
p = CrossingPlanner(replace(PedestrianConfig(), **over), replace(CrossingConfig(), **xover))
p.shift_bounds = (-0.4, 3.6)
rows = [json.loads(l) for l in open(run + '/rec.jsonl')]
tm = next(x['t'] for x in rows if x['topic'] == 'speed' and x['data'] > 0.05)
v, applied = 0.0, 0.0
for x in rows:
    if x['topic'] == 'speed':
        v = x['data']
    if x['topic'] == '/autonomy/fast/lane_shift_applied':     # recorded applied shift (lags the request)
        d = x['data'] if isinstance(x['data'], dict) else json.loads(x['data'])
        applied = float(d.get('applied', 0.0))
    if x['topic'] != '/autonomy/perception/detections':
        continue
    t = x['t'] - tm
    frame = decode_detections(json.dumps(x['data']))
    p.update(frame.stamp_ns / 1e9, frame, v, shift=applied, shift_allowed=True)
    if t0 <= t <= t1:
        cap = '-' if p.cap is None else f'{p.cap:4.1f}'
        print(f'{t:6.2f} v={v:4.1f} cap={cap} applied={applied:+.1f} shift={p.shift_request:+.1f} {p.reason[:50]} {p.people[:3]}')
