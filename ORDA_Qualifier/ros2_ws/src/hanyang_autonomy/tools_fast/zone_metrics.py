"""Parked-car zone metrics per run: python3 tools_fast/zone_metrics.py RUN...
zone = odometer 185..300 m (lap 1). dips = falls below cap-2.5 after reaching cap-1 (ZONE_CAP env, default 15).
holds = lane_node 'avoid hold'/'avoid diag' reasons with limit < 12 in the zone (first 4)."""
import bisect
import glob
import json
import re
import sys

A, B = 185.0, 300.0
for run in sys.argv[1:]:
    run = run.rstrip('/')
    name = run.split('/')[-1][5:]
    f = glob.glob(run + '/race-*.json')
    try:
        rows = [json.loads(l) for l in open(run + '/rec.jsonl')]
    except OSError:
        continue
    sp = [(x['t'], x['data']) for x in rows if x['topic'] == 'speed']
    if not f or not any(v > 0.05 for _, v in sp):
        print(f'{name:16s} VOID'); continue
    res = json.load(open(f[0]))
    D = []; d = 0.0; lt = None; v = 0.0
    for t, vv in sp:
        if lt is not None:
            d += v * (t - lt)
        lt, v = t, vv
        D.append((t, d, v))
    inz = [(t, dd, vv) for t, dd, vv in D if A <= dd <= B]
    if not inz:
        print(f'{name:16s} no zone'); continue
    ztime = inz[-1][0] - inz[0][0]
    vmin = min(vv for *_, vv in inz)
    # dip: below (zone cap - 2.5) after having been within 1 m/s of the cap (cap = ZONE_CAP env, 15)
    cap = float(__import__('os').environ.get('ZONE_CAP', '15'))
    dips = 0; armed = False
    for _, _, vv in inz:
        if vv >= cap - 1.0:
            armed = True
        elif armed and vv < cap - 2.5:
            dips += 1; armed = False
    ts = [t for t, *_ in D]
    holds = []
    for l in open(run + '/stack.log', errors='ignore'):
        m = re.search(r'\[(\d{10}\.\d+)\] \[lane_node\]: avoid (?:hold|diag \w+) limit=([\d.]+) reason=(\w+)', l)
        if m and float(m.group(2)) < 12:
            k = min(len(D) - 1, bisect.bisect(ts, float(m.group(1))))
            if A <= D[k][1] <= B:
                holds.append(f'{D[k][1]:.0f}:{m.group(3)[:18]}')
    pens = [p['reason'].split()[0] for p in res['penalties']]
    veh = sum(1 for p in pens if p == 'VEHICLE'); resp = sum(1 for p in pens if p == 'RESPAWN')
    print(f'{name:16s} final={res["totalSeconds"] + res["penaltySeconds"]:6.2f} zone={ztime:5.2f}s vmin={vmin:4.1f} '
          f'dips={dips} veh={veh} resp={resp} pen={",".join(pens) or "-"} holds={" ".join(list(dict.fromkeys(holds))[:4])}')
