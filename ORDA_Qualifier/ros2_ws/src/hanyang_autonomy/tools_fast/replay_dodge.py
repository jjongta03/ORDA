"""Replay recorded detections through the crossing planner with a simulated lane shift (dev tool).
python3 tools_fast/replay_dodge.py RUN T0 T1 [ped_k=v | xw_k=v ...]
Speed and applied shift are the recorded ones (the real car's), so only the decisions are new."""
import json
import sys
from dataclasses import replace

from hanyang_autonomy.fast.pedestrians import PedestrianConfig
from hanyang_autonomy.fast.crossing import CrossingConfig, CrossingPlanner
from hanyang_autonomy.judgment import decode_detections


def conv(proto, v):
    if isinstance(proto, bool):
        return v.lower() == 'true'
    return type(proto)(v)


run, t0, t1 = sys.argv[1], float(sys.argv[2]), float(sys.argv[3])
over, xover = {}, {'method': 'dodge', 'runner_slow_factor': 1.0, 'window_margin_sec': 0.2}
pover = {'shift_hold_m': 8.0}
MEASURED = 'measured' in sys.argv
for kv in [a for a in sys.argv[4:] if a != 'measured']:
    k, v = kv.split('=')
    if k.startswith('xw_'):
        xover[k[3:]] = conv(getattr(CrossingConfig(), k[3:]), v)
    else:
        pover[k[4:] if k.startswith('ped_') else k] = conv(getattr(PedestrianConfig(), k[4:] if k.startswith('ped_') else k), v)
p = CrossingPlanner(replace(PedestrianConfig(), **pover), replace(CrossingConfig(), **xover))
p.shift_bounds = (-0.4, 3.6)
rows = [json.loads(l) for l in open(run + '/rec.jsonl')]
tm = next(x['t'] for x in rows if x['topic'] == 'speed' and x['data'] > 0.05)
v, shift, last = 0.0, 0.0, None
for x in rows:
    if x['topic'] == 'speed':
        v = x['data']
    if x['topic'] == '/autonomy/fast/lane_shift_applied' and isinstance(x['data'], dict):
        d = x['data']
        if MEASURED:
            e = d.get('ego_x')
            shift = (2.0 - (d['line_x'] - 6.0 * d['slope'])) if e is None else float(e)
        else:
            shift = float(d.get('applied', 0.0))     # the real car's shift (tracking stays consistent)
    if x['topic'] != '/autonomy/perception/detections':
        continue
    t = x['t'] - tm
    frame = decode_detections(json.dumps(x['data']))
    p.dbg_t = t
    p.update(frame.stamp_ns / 1e9, frame, v, shift=shift, shift_allowed=True)
    if t0 <= t <= t1:
        cap = '-' if p.cap is None else f'{p.cap:4.1f}'
        print(f'{t:6.2f} v={v:4.1f} cap={cap} req={p.shift_request:+.1f} shift={shift:+.2f} {p.reason[:46]:46s} '
              f'{[(z, x_, vx) for z, x_, vx, n in p.people[:3]]}')
