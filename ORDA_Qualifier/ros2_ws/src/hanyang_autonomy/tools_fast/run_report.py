#!/usr/bin/env python3
"""Per-run report (dev tool): result, sections, crosswalks, LiDAR clearance.

usage: run_report.py RUN_DIR [--brief]
RUN_DIR holds stack.log or native-ros.log (fast trace lines), race-*.json and optionally rec.jsonl
(fast_recorder: speed + scan). Race time = log time - first motion. Odometer = integral of the traced
speed (gaps > 0.4 s clipped, WSL clock jumps). Crosswalk windows are odometer ranges measured on v3
(analysis only; the driving code never uses positions).
"""
import collections
import glob
import json
import math
import os
import re
import sys

CW = [('CW1', 120, 175), ('CW2', 290, 350), ('CW3', 470, 540), ('CW4', 610, 670)]
HALF_W, FRONT, REAR_SEEN = 0.9, 2.05, 0.0   # LiDAR frame: car front 2.05 m ahead, side beams at 90 deg


def load(run):
    log = next((os.path.join(run, n) for n in ('stack.log', 'native-ros.log') if os.path.exists(os.path.join(run, n))), None)
    L = open(log, errors='replace').read().splitlines()
    rj = glob.glob(os.path.join(run, 'race-*.json'))
    res = json.load(open(rj[0])) if rj else None
    return L, res


def trace(L):
    R = []
    for l in L:
        m = re.search(r'\[(\d+\.\d+)\].*fast trace v=([-\d.]+) tgt=([-\d.]+) steer=([-+\d]+) mode=(\S+) reason=(\S*)'
                      r'.*? cap=(\S+) cone=(\S+) entry=(\S+) avoid=(\S+)', l)
        if m:
            R.append([float(m[1]), float(m[2]), float(m[3]), int(m[4]), m[5], m[6], m[7], m[8], m[9], m[10]])
    return R


def label(r):
    t, v, tgt, st, mode, reason, cap, cone, entry, avoid = r
    if mode not in ('LANE', 'CONE'):
        return mode + ':' + reason.split(':')[0]
    if cap != '-':
        return 'cap:' + cap
    if reason.startswith('ped'):
        return 'ped'
    if entry != '-':
        return 'entry:' + entry
    if mode == 'CONE':
        return 'cone:' + cone
    if avoid != '-':
        return 'avoid:' + avoid
    if tgt < 21.5:
        return 'tgt<22'
    return 'accel/other'


def main():
    run = sys.argv[1]
    brief = '--brief' in sys.argv
    L, res = load(run)
    R = trace(L)
    if not R:
        print(run, 'no trace'); return
    t0 = next(r[0] for r in R if r[1] > 0.3)
    s, S = 0.0, []
    for a, b in zip(R, R[1:]):
        S.append((a[0] - t0, s, a))
        s += max(0.0, a[1]) * min(b[0] - a[0], 0.4)
    S.append((R[-1][0] - t0, s, R[-1]))

    def odo(tr):
        return min(S, key=lambda p: abs(p[0] - tr))[1]

    pats = {'zone ON': 'avoid zone ON', 'zone OFF': 'avoid zone OFF', 'signal wait': 'SIGNAL_WAIT: waiting_for_green',
            'cone APPROACH': 'cone entry IDLE -> APPROACH', 'cone TURN_IN': 'cone entry PASS -> TURN_IN',
            'CONE selected': 'CONE: cone_selected', 'cone exit': 'cone exit:'}
    E = {}
    for l in L:
        m = re.search(r'\[(\d+\.\d+)\]', l)
        if not m:
            continue
        t = float(m[1]) - t0
        for k, p in pats.items():
            if p in l and t > 1.0 and k not in E:
                E[k] = t
    total = res['totalSeconds'] if res else S[-1][0]
    status = res['status'] if res else 'NO_RESULT'
    pen = [(round(p['timeSeconds'], 1), p['reason']) for p in res['penalties']] if res else []
    laps = [round(x, 2) for x in res['lapSeconds']] if res else []
    final = total + (res['penaltySeconds'] if res else 0)
    print(f'RESULT {os.path.basename(run.rstrip("/"))} {status} final {final:.2f} drive {total:.2f} laps {laps} '
          f'pen {pen} recov {res["recoveries"] if res else "-"}')

    def win(name, ta, tb):
        pts = [p for p in S if ta <= p[0] < tb]
        if len(pts) < 2:
            print(f'  {name:22s} -'); return None
        T = pts[-1][0] - pts[0][0]; d = pts[-1][1] - pts[0][1]
        lab = collections.Counter()
        for a, b in zip(pts, pts[1:]):
            lab[label(a[2])] += (b[0] - a[0]) * (1 - max(0, a[2][1]) / 22.2)
        top = ', '.join(f'{k} {v:.2f}' for k, v in lab.most_common(3) if v >= 0.05)
        print(f'  {name:22s} {ta:5.1f}-{tb:5.1f}s {pts[0][1]:4.0f}-{pts[-1][1]:4.0f}m T {T:5.2f} loss {T - d / 22.2:5.2f} '
              f'vmin {min(p[2][1] for p in pts):5.1f}  [{top}]')
        return T

    def t_at(x):
        return next((p[0] for p in S if p[1] >= x), None)

    scans = []
    rec = os.path.join(run, 'rec.jsonl')
    if os.path.exists(rec):
        tm = None
        for line in open(rec):
            x = json.loads(line)
            if x['topic'] == 'speed' and tm is None and x['data'] > 0.05:
                tm = x['t']
            if x['topic'] == 'scan' and tm is not None:
                scans.append((x['t'] - tm, x['data']))

    def clearance(ta, tb):
        best = None
        for t, d in scans:
            if not ta <= t <= tb:
                continue
            for i, r in enumerate(d['r']):
                if r <= 0.15 or r > 8:
                    continue
                a = d['a0'] + i * d['da']
                fx, lx = r * math.cos(a), r * math.sin(a)  # forward, left
                dx = max(0.0, fx - FRONT, REAR_SEEN - fx)
                dy = max(0.0, abs(lx) - HALF_W)
                g = math.hypot(dx, dy)
                if best is None or g < best[0]:
                    best = (g, t, fx, lx)
        return best
    print('SECTIONS')
    try:
        first22 = next(p[0] for p in S if p[2][1] >= 22.1)
        tw = next(p[0] for p in S if p[0] > 5 and p[2][4] == 'SIGNAL_WAIT')
        dec = max(p[0] for p in S if p[0] < tw and p[2][2] >= 21.5)
        reg = next(p[0] for p in S if p[0] > tw and p[2][1] >= 22.1)
        xe = next((p[0] for p in S if p[0] > E['cone exit'] and p[2][1] >= 22.0), total)
        W = [('start', 0, first22), ('to zone', first22, E['zone ON']), ('zone', E['zone ON'], E['zone OFF']),
             ('zone->signal', E['zone OFF'], dec), ('signal brake+wait+go', dec, reg),
             ('lap2->cone approach', reg, E['cone APPROACH']), ('cone approach', E['cone APPROACH'], E['cone TURN_IN']),
             ('cone turn-in', E['cone TURN_IN'], E['CONE selected']), ('corridor', E['CONE selected'], E['cone exit']),
             ('exit->22', E['cone exit'], xe)]
        for w in W:
            win(*w)
            if w[0] == 'zone' and scans:
                c = clearance(w[1], w[2])
                if c:
                    print(f'      lidar min clearance {c[0]:.2f} m at {c[1]:.1f}s (fwd {c[2]:+.1f}, left {c[3]:+.1f})')
    except (StopIteration, KeyError, ValueError) as e:
        print('  sections incomplete', repr(e))
    print('CROSSWALKS (odometer windows; clearance = LiDAR min distance to the car front half, m)')
    for name, a, b in CW:
        ta, tb = t_at(a), t_at(b)
        if ta is None or tb is None:
            print(f'  {name} -'); continue
        T = win(name, ta, tb)
        c = clearance(ta, tb) if scans else None
        if c:
            print(f'      lidar min clearance {c[0]:.2f} m at {c[1]:.1f}s (fwd {c[2]:+.1f}, left {c[3]:+.1f})')
    if not brief:
        print('EVENTS', ' '.join(f'{k}@{v:.1f}' for k, v in sorted(E.items(), key=lambda kv: kv[1])))


if __name__ == '__main__':
    main()
