"""One line per run: result, penalties and segment times. python3 tools_fast/seg_summary.py RUN..."""
import glob
import json
import sys

SEGS = [('CW1', 110, 200), ('ZONE', 180, 300), ('CW2', 300, 340), ('CW3', 470, 535), ('CW4', 620, 665)]
for run in sys.argv[1:]:
    run = run.rstrip('/')
    name = run.split('/')[-1][5:]
    f = glob.glob(run + '/race-*.json')
    res = json.load(open(f[0])) if f else None
    try:
        rows = [json.loads(l) for l in open(run + '/rec.jsonl')]
    except OSError:
        rows = []
    sp = [x for x in rows if x['topic'] == 'speed']
    if not res or not any(x['data'] > 0.05 for x in sp):
        print(f'{name:16s} VOID'); continue
    tm = next(x['t'] for x in sp if x['data'] > 0.05)
    d = 0.0; lt = None; v = 0.0; marks = {}; vmin = {}; shift = {}; sh = 0.0
    for x in rows:
        if x['topic'] == '/autonomy/fast/lane_shift_applied':
            sh = x['data'].get('applied', 0.0)
        if x['topic'] != 'speed':
            continue
        if lt is not None:
            d += v * (x['t'] - lt)
        lt, v = x['t'], x['data']
        for s, a, b in SEGS:
            if a <= d <= b:
                marks.setdefault(s, [x['t'], x['t']])[1] = x['t']
                vmin[s] = min(vmin.get(s, 99), v)
                shift[s] = max(shift.get(s, 0.0), sh)
    pens = ','.join(p['reason'].split()[0] for p in res['penalties']) or '-'
    segs = ' '.join(f'{s}={marks[s][1]-marks[s][0]:5.2f}/{vmin[s]:4.1f}' + (f'/sh{shift[s]:.1f}' if s.startswith('CW') else '')
                    for s, *_ in SEGS if s in marks)
    print(f'{name:16s} {res["status"][:3]} final={res["totalSeconds"]+res["penaltySeconds"]:6.2f} '
          f'laps={"/".join(f"{l:.2f}" for l in res["lapSeconds"])} pen={pens} | {segs}')
