"""Dev tool: lap-1 profile from a run's rec.jsonl (speed, fast-status phase/cap, shift, zone flag).
Usage: python3 lap1_profile.py RUN_DIR [t_from t_to step]"""
import json, sys
d = sys.argv[1]
ta, tb, step = (float(x) for x in sys.argv[2:5]) if len(sys.argv) > 4 else (0.0, 24.0, 0.25)
rows = [json.loads(l) for l in open(d + '/rec.jsonl')]
sp = [(r['t'], r['data']) for r in rows if r['topic'] == 'speed']
t0 = next(t for t, v in sp if v > 0.1)
state = {'v': 0, 'odo': 0, 'phase': '', 'cap': 0, 'reason': '', 'ego': 0, 'line': 0, 'zone': False, 'avoid': '', 'off': 0, 'cmd': 0, 'steer': 0, 'mode': ''}
prev = None; nxt = ta
for r in rows:
    rt = r['t'] - t0; tp = r['topic']; dd = r['data']
    if tp == 'speed':
        if prev is not None: state['odo'] += state['v'] * (r['t'] - prev)
        prev = r['t']; state['v'] = dd
    elif tp == '/autonomy/fast/status':
        state['phase'] = dd.get('phase', ''); state['cap'] = dd.get('speed', 0)
    elif tp == '/autonomy/main/status':
        state['reason'] = dd.get('reason', '')[:60]; state['mode'] = dd.get('mode', '')
    elif tp == '/autonomy/fast/lane_shift_applied':
        state.update(ego=dd['ego_x'], line=dd['line_x'], zone=dd['zone'], avoid=dd['avoid_reason'], off=dd['avoid_offset'], app=dd['applied'])
    elif tp == 'cmd':
        state['cmd'] = dd['v']; state['steer'] = dd['steer']
    if rt >= nxt and rt <= tb:
        nxt += step
        s = state
        print(f"{rt:6.2f} {s['odo']:6.1f}m v={s['v']:5.1f} cmd={s['cmd']:5.1f} st={s['steer']:+4.0f} sh={s.get('app',0):4.1f} ego={s['ego']:+5.2f} line={s['line']:+5.2f} "
              f"Z={'Y' if s['zone'] else '-'} off={s['off']:+4.1f} {s['mode']}:{s['reason'][:40]} {s['avoid']}")
