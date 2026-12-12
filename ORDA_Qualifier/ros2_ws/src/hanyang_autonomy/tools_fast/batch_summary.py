"""Per-variant summary of batches: python3 tools_fast/batch_summary.py TAG [TAG...]
best (penalty-free runs only), mean of penalty-free runs, success rate (penalty-free finished / valid runs),
lap times, zone time and lane changes (zone_lanes). Start failures (car never moved) are not counted."""
import glob
import json
import os
import re
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
for tag in sys.argv[1:]:
    runs = sorted(glob.glob(os.path.expanduser(f'~/fast_runs/1*_{tag}_*')))
    groups = {}
    for r in runs:
        m = re.match(rf'.*_{re.escape(tag)}_(.+)_(\d+)$', r)
        if not m:
            continue
        stack = os.path.join(r, 'stack.log')
        if not os.path.exists(stack) or 'mode=LANE' not in open(stack, errors='replace').read():
            continue                                   # simulator start failure
        res = glob.glob(r + '/race-*.json')
        g = groups.setdefault(m.group(1), [])
        if not res:
            g.append((None, 'DNF', r))
            continue
        j = json.load(open(res[0]))
        fin = j['totalSeconds'] + j['penaltySeconds']
        pens = [p['reason'] for p in j['penalties']]
        laps = [round(x, 2) for x in j['lapSeconds']]
        ok = j.get('status') == 'FINISHED' and not pens and j.get('recoveries', 0) == 0
        g.append((fin if ok else None, f'{fin:.2f} {laps} {",".join(pens)}', r))
    for name, g in groups.items():
        good = [x[0] for x in g if x[0] is not None]
        best = f'{min(good):.2f}' if good else '-'
        mean = f'{sum(good) / len(good):.2f}' if good else '-'
        print(f'{tag}/{name}: best {best} mean_ok {mean} success {len(good)}/{len(g)}')
        for fin, desc, r in g:
            z = subprocess.run([sys.executable, os.path.join(HERE, 'zone_lanes.py'), r], capture_output=True, text=True,
                               cwd=os.path.dirname(HERE)).stdout.strip()
            zs = re.search(r'changes (\d).*\| zone ([\d.]+s)?', z)
            print(f'    {desc:40s} zone {zs.group(2) if zs and zs.group(2) else "-"} ch {zs.group(1) if zs else "-"}')
