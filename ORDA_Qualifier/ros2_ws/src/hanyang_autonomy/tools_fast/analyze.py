#!/usr/bin/env python3
"""Summarise a recorded trial (rec.jsonl from fast_recorder.py).

Prints: start time, total driving time, distance, time below 5 m/s, and a timeline of
mode/reason changes with time and distance, plus stop episodes (v < 1 m/s) with the reason.
usage: analyze.py RUN_DIR [--timeline]
"""
import json
import sys
from pathlib import Path


def load(path):
    rows = []
    with open(path) as f:
        for line in f:
            try:
                rows.append(json.loads(line))
            except ValueError:
                pass
    return rows


def main():
    run = Path(sys.argv[1])
    show_timeline = '--timeline' in sys.argv
    for race in sorted(run.glob('race-*.json')):
        r = json.loads(race.read_text())
        pens = ', '.join(f"{p['reason']}@{p['timeSeconds']:.1f}" for p in r.get('penalties', []))
        print(f"RESULT {r['status']} final={r['totalSeconds'] + r['penaltySeconds']:.2f} "
              f"(drive {r['totalSeconds']:.2f} + pen {r['penaltySeconds']:.0f}) laps={[round(x, 2) for x in r['lapSeconds']]} "
              f"recov={r.get('recoveries')} [{pens}]")
    else:
        if not list(run.glob('race-*.json')):
            print('RESULT none (no race file)')
    frames = sorted((run / 'frames').glob('*.jpg')) if (run / 'frames').exists() else []
    if len(frames) > 20:
        sizes = [f.stat().st_size for f in frames[-20:]]
        if len(set(sizes)) == 1:
            print('FAIL (v3: no longer void): camera frames frozen at the end (car held)')
    rows = load(run / 'rec.jsonl')
    cmds = [r['data'] for r in rows if r['topic'] == 'cmd'][-400:]
    if len(cmds) == 400 and min(c['v'] for c in cmds) > 20 and max(c['steer'] for c in cmds) - min(c['steer'] for c in cmds) < 1.0:
        print('FAIL (v3: no longer void): constant full-speed command for the last 20 s (car held; old-sim runs 171044/173143/180903)')
    speeds = [(r['t'], r['data']) for r in rows if r['topic'] == 'speed']
    if not speeds:
        print('no speed data')
        return
    t_move = next((t for t, v in speeds if v > 0.05), None)
    if t_move is None:
        print('car never moved')
        return
    dist = 0.0
    slow = 0.0
    trace = []
    for (t0, v0), (t1, v1) in zip(speeds, speeds[1:]):
        dt = t1 - t0
        if dt > 1.0:
            continue
        if t1 >= t_move:
            dist += 0.5 * (v0 + v1) * dt
            if v1 < 5.0:
                slow += dt
        trace.append((t1, v1, dist))
    t_end = speeds[-1][0]
    print(f'run {run.name}')
    print(f'moving from first motion: {t_end - t_move:.1f} s recorded, distance {dist:.0f} m, '
          f'below 5 m/s {slow:.1f} s, mean {dist / max(t_end - t_move, 1e-3):.1f} m/s')

    def dist_at(t):
        best = 0.0
        for tt, _, d in trace:
            if tt > t:
                break
            best = d
        return best

    def v_at(t):
        best = 0.0
        for tt, v, _ in trace:
            if tt > t:
                break
            best = v
        return best

    last = None
    events = []
    for r in rows:
        if r['topic'] == '/autonomy/main/status' and isinstance(r['data'], dict):
            d = r['data']
            key = (d.get('mode'), d.get('reason'), d.get('route_mode'))
            if key != last:
                events.append((r['t'], key))
                last = key
        if r['topic'] == '/autonomy/fast/status' and isinstance(r['data'], dict):
            d = r['data']
            key = (d.get('phase'), d.get('reason'))
            if key != last:
                events.append((r['t'], key))
                last = key
    if show_timeline:
        for t, key in events:
            print(f'{t - t_move:7.2f}s {dist_at(t):6.0f}m v={v_at(t):5.1f}  {key}')
    # stop/slow episodes
    print('slow episodes (v < 8 m/s after start):')
    in_ep = None
    for t, v, d in trace:
        if t < t_move + 5:
            continue
        if v < 8.0 and in_ep is None:
            in_ep = (t, d, v)
            vmin = v
        elif in_ep is not None:
            vmin = min(vmin, v)
            if v >= 8.0:
                reasons = sorted({k for tt, k in events if in_ep[0] - 2 <= tt <= t})
                print(f'  {in_ep[0] - t_move:6.1f}s..{t - t_move:6.1f}s ({t - in_ep[0]:4.1f}s) at {in_ep[1]:.0f} m, '
                      f'vmin {vmin:.1f}  {reasons[:4]}')
                in_ep = None
    if in_ep is not None:
        print(f'  {in_ep[0] - t_move:6.1f}s..end at {in_ep[1]:.0f} m (unfinished)')


if __name__ == '__main__':
    main()
