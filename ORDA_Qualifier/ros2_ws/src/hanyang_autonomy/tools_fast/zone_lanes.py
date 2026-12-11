"""Parked-car zone lane use per run: python3 tools_fast/zone_lanes.py RUN...
ego_x (lane_shift_applied: measured lateral from lane 1's line, + right; lane 2 ~ +3.6) at zone ON, number of
lane changes (ego_x crossing 1.8 m with 0.4 m hysteresis) from 2 s before zone ON to 2 s after zone OFF,
zone time, lap 1 / total, LiDAR min clearance in the zone (from run_report)."""
import glob
import json
import subprocess
import sys

for run in sys.argv[1:]:
    run = run.rstrip('/')
    try:
        rows = [json.loads(l) for l in open(run + '/rec.jsonl')]
    except OSError:
        continue
    ap = []
    for r in rows:
        if r['topic'] != '/autonomy/fast/lane_shift_applied':
            continue
        a = r['data']
        if isinstance(a, dict) and isinstance(a.get('data'), str):
            a = json.loads(a['data'])
        ap.append((r['t'], a))
    zon = [t for t, a in ap if a.get('zone')]
    res = glob.glob(run + '/race-*.json')
    fin = '-'
    if res:
        j = json.load(open(res[0]))
        fin = f"{j['totalSeconds'] + j['penaltySeconds']:.2f} {[p['reason'] for p in j['penalties']]}"
    if not zon:
        print(f'{run.split("/")[-1]:28s} no zone  final {fin}')
        continue
    t_on, t_off = zon[0], zon[-1]
    ego_on = next((a['ego_x'] for t, a in ap if t >= t_on and a.get('ego_x') is not None), None)
    side, changes, path = None, 0, []
    for t, a in ap:
        if t_on - 2.0 <= t <= t_off + 2.0 and a.get('ego_x') is not None:
            x = a['ego_x']
            s = side
            if x > 2.2:
                s = 2
            elif x < 1.4:
                s = 1
            if side is not None and s != side:
                changes += 1
                path.append(f'{t - t_on:+.1f}s->L{s}')
            side = s
    clr = ''
    try:
        out = subprocess.run([sys.executable, 'tools_fast/run_report.py', run], capture_output=True, text=True).stdout
        z = [l for l in out.splitlines() if l.strip().startswith('zone ')]
        c = [l for l in out.splitlines() if 'lidar min clearance' in l]
        clr = (z[0].split('T')[1].split('loss')[0].strip() + 's ' if z else '') + (c[0].split('clearance')[1].strip() if c else '')
    except Exception as e:  # noqa
        clr = repr(e)
    print(f'{run.split("/")[-1]:28s} ego@on {ego_on:+.2f} changes {changes} {" ".join(path)} | zone {clr} | final {fin}')
