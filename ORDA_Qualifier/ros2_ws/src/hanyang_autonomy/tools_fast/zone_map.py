"""Dev tool: lane-frame map of LiDAR returns (offline analysis of a recorded run, not used by the stack).
Lane frame: X = metres right of the yellow centre line, s = odometer + forward distance.
Lane fit reconstructed from /autonomy/fast/lane_shift_applied (a = 2 - ego_x for base -2, b = slope,
line_x = fit at 6 m -> c). Usage: python3 zone_map.py RUN_DIR t_from t_to [base_offset]"""
import json, math, sys
d, ta, tb = sys.argv[1], float(sys.argv[2]), float(sys.argv[3])
base = float(sys.argv[4]) if len(sys.argv) > 4 else -2.0
rows = [json.loads(l) for l in open(d + '/rec.jsonl')]
sp = [(r['t'], r['data']) for r in rows if r['topic'] == 'speed']
t0 = next(t for t, v in sp if v > 0.1)
odo = 0.0; prev = None; v = 0.0; fit = None; pts = []; ego = []
for r in rows:
    tp, dd, rt = r['topic'], r['data'], r['t'] - t0
    if tp == 'speed':
        if prev is not None: odo += v * (r['t'] - prev)
        prev, v = r['t'], dd
    elif tp == '/autonomy/fast/lane_shift_applied' and dd.get('ego_x') is not None:
        a = -(dd['ego_x'] + base); b = dd['slope']; c = (dd['line_x'] - a - 6 * b) / 36.0
        fit = (a, b, c)
        if ta <= rt <= tb: ego.append((odo, -a, rt, v))
    elif tp == 'scan' and fit and ta <= rt <= tb:
        a, b, c = fit
        for i, rr in enumerate(dd['r']):
            if rr <= 0.15 or rr > 35: continue
            ang = dd['a0'] + i * dd['da']
            Z = rr * math.cos(ang) - 1.05; X = -rr * math.sin(ang)
            if Z < -1 or Z > 30: continue
            Xl = X - (a + b * Z + c * Z * Z)
            if -6 < Xl < 6: pts.append((odo + Z, Xl))
# grid: rows = s (1 m), cols = X (0.5 m) from -5.5 to 5.5
if not pts: sys.exit('no points')
s0 = int(min(p[0] for p in pts)); s1 = int(max(p[0] for p in pts)) + 1
cols = [x * 0.5 - 5.5 for x in range(23)]
grid = {}
for s, X in pts:
    k = (int(s), int((X + 5.5) / 0.5)); grid[k] = grid.get(k, 0) + 1
egos = {}
for o, x, rt, vv in ego: egos[int(o)] = (x, rt, vv)
print('      s  ' + ''.join('|' if abs(c) < 0.01 else ('.' if c % 1 else ':') for c in cols) + '   ego(X) t v')
for s in range(s0, s1):
    line = ''
    for j in range(23):
        n = grid.get((s, j), 0)
        line += '#' if n >= 3 else ('+' if n else ' ')
    e = egos.get(s)
    if e:
        j = int((e[0] + 5.5) / 0.5)
        if 0 <= j < 23: line = line[:j] + 'E' + line[j + 1:]
    print(f'{s:7d}  {line}   ' + (f'{e[0]:+.2f} {e[1]:.2f} {e[2]:.1f}' if e else ''))
