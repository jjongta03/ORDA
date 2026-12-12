"""Dev tool: replay a recorded run's scans through fast/zone_line.py (offline, not used by the stack).
Usage: PYTHONPATH=. python3 tools_fast/replay_zone_line.py RUN_DIR t_from t_to [key=value ...]"""
import json, sys
from hanyang_autonomy.fast.zone_line import ZoneLine, ZoneLineConfig
from hanyang_autonomy.lane.avoidance import AvoidancePlanner, AvoidConfig


class Fit:
    def __init__(self, a, b, c): self.a, self.b, self.c = a, b, c
    def x_at(self, z): return self.a + self.b * z + self.c * z * z


d, ta, tb = sys.argv[1], float(sys.argv[2]), float(sys.argv[3])
kw = dict(a.split('=') for a in sys.argv[4:])
cfg = ZoneLineConfig(**{k: type(getattr(ZoneLineConfig(), k))(v) for k, v in kw.items()})
zl = ZoneLine(cfg)
ap = AvoidancePlanner(AvoidConfig())
base = -2.0
rows = [json.loads(l) for l in open(d + '/rec.jsonl')]
sp = [(r['t'], r['data']) for r in rows if r['topic'] == 'speed']
t0 = next(t for t, v in sp if v > 0.1)
v = 0.0; fit = None; last_scan = None; ego = None; odo = 0.0; prev = None
for r in rows:
    tp, dd, rt = r['topic'], r['data'], r['t'] - t0
    if tp == 'speed':
        if prev is not None: odo += v * (r['t'] - prev)
        prev, v = r['t'], dd
    elif tp == '/autonomy/fast/lane_shift_applied' and dd.get('ego_x') is not None:
        a = -(dd['ego_x'] + base); b = dd['slope']; c = (dd['line_x'] - a - 6 * b) / 36.0
        fit = Fit(a, b, c)
    elif tp == 'scan' and fit is not None and ta <= rt <= tb:
        dt = 0.1 if last_scan is None else r['t'] - last_scan
        last_scan = r['t']
        n = len(dd['r'])
        cl = ap._clusters(dd['r'], dd['a0'], dd['da'], 0.15, 35.0)
        look = min(12.0, max(4.0, 4.0 + 0.25 * v))
        off, cap = zl.update(cl, fit, v, dt, base, look)
        pl = zl.plan
        pick = lambda s: pl[min(len(pl) - 1, int(s))][1]
        print(f'{rt:6.2f} odo={odo:6.1f} v={v:4.1f} ego={-fit.a:+.2f} aim_off={off:+.2f} cap={"-" if cap is None else f"{cap:4.1f}"} '
              f'plan@0/5/10/20/30={pick(0):+.2f}/{pick(5):+.2f}/{pick(10):+.2f}/{pick(20):+.2f}/{pick(30):+.2f} '
              f'cor={zl.correction:+.2f} obs={len(zl.obstacles())} {zl.reason}')
