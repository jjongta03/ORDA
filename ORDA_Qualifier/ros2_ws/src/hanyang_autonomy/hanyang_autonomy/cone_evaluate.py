"""Offline, arrival-ordered evaluation; never publish sensors or vehicle commands."""
import argparse
from dataclasses import asdict, replace
import json
import math
from pathlib import Path
import statistics
import time

from .cone_detection import ConeConfig, ConeStream, observation_dict


def read_bag(path):
    try:
        import rosbag2_py
        from rclpy.serialization import deserialize_message
        from sensor_msgs.msg import LaserScan
    except ImportError as error:
        raise RuntimeError('Source ROS 2 Jazzy with rosbag2_py to read a bag; JSON input needs no ROS') from error
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(path), storage_id=''),
                rosbag2_py.ConverterOptions('', ''))
    first = None
    records = []
    while reader.has_next():
        topic, data, received = reader.read_next()
        if first is None:
            first = received
        if topic != '/orda/scan':
            continue
        msg = deserialize_message(data, LaserScan)
        records.append({'elapsed': (received-first)/1e9, 'receipt_ns': received, 'scan': {
            'ranges': [float(r) if math.isfinite(r) else None for r in msg.ranges],
            'angle_min': float(msg.angle_min), 'angle_increment': float(msg.angle_increment),
            'range_min': float(msg.range_min), 'range_max': float(msg.range_max),
            'stamp_ns': msg.header.stamp.sec*10**9+msg.header.stamp.nanosec,
            'source_frame_id': msg.header.frame_id,
        }})
    return records


def quantiles(values):
    if not values:
        return None
    values = sorted(values)
    return {'min': values[0], 'median': statistics.median(values),
            'p95': values[min(len(values)-1, int(.95*len(values)))], 'max': values[-1]}


def evaluate(records, config, windows=()):
    stream = ConeStream(config)
    outputs, runtimes, dropped = [], [], 0
    for row in records:
        scan = dict(row['scan'])
        scan['ranges'] = [math.inf if value is None else value for value in scan['ranges']]
        start = time.perf_counter()
        result = stream.process(**scan)
        elapsed_ms = (time.perf_counter()-start)*1000
        if result is None:
            dropped += 1
            continue
        runtimes.append(elapsed_ms)
        outputs.append({'elapsed': row['elapsed'], 'receipt_ns': row['receipt_ns'],
                        'observation': observation_dict(result, config)})
    metrics = []
    for window in windows:
        selected = [r for r in outputs if window['start_s'] <= r['elapsed'] < window['end_s']]
        flags = [r['observation']['corridor_valid'] for r in selected]
        missing_runs, current = [], 0
        for flag in flags:
            if flag:
                missing_runs.append(current)
                current = 0
            else:
                current += 1
        missing_runs.append(current)
        metrics.append({**window, 'frames': len(flags), 'corridor_frames': sum(flags),
                        'corridor_fraction': sum(flags)/len(flags) if flags else None,
                        'longest_no_corridor_run_frames': max(missing_runs, default=0)})
    widths = [g['width_m'] for r in outputs if r['observation']['corridor_valid']
              for g in r['observation']['gates']]
    return {'input_frames': len(records), 'output_frames': len(outputs),
            'ignored_duplicate_or_old_frames': dropped,
            'valid_scan_frames': sum(r['observation']['valid'] for r in outputs),
            'corridor_frames': sum(r['observation']['corridor_valid'] for r in outputs),
            'processing_ms': quantiles(runtimes), 'gate_width_m': quantiles(widths),
            'windows': metrics, 'config': asdict(config)}, outputs


def timeline_svg(baseline, tuned, windows, duration):
    def tx(t):
        return 170+980*t/max(duration,1)
    items=['<svg xmlns="http://www.w3.org/2000/svg" width="1200" height="310">',
           '<rect width="1200" height="310" fill="#101827"/>',
           '<text x="30" y="35" fill="white" font-size="22">Recorded run: corridor candidate availability</text>']
    for window in windows:
        color = '#14532d' if window.get('expect_corridor') else '#334155'
        items.append(f'<rect x="{tx(window["start_s"])}" y="62" width="{tx(window["end_s"])-tx(window["start_s"])}" height="143" fill="{color}"/>')
    for label,rows,y in [('Initial bounds',baseline,100),('Tuned',tuned,160)]:
        items.append(f'<text x="20" y="{y+6}" fill="white" font-size="18">{label}</text>')
        for row in rows:
            x=tx(row['elapsed'])
            color='#c084fc' if row['observation']['corridor_valid'] else '#475569'
            items.append(f'<path d="M{x:.2f} {y-16} v32" stroke="{color}" stroke-width="2"/>')
    for t in range(0,int(duration)+1,5):
        items.append(f'<text x="{tx(t)}" y="237" fill="#cbd5e1" font-size="15">{t}s</text>')
    items.append('<text x="30" y="280" fill="#cbd5e1" font-size="16">Purple: corridor candidate. Green bands: reviewed cone scenes. One run; not detection accuracy.</text></svg>')
    return '\n'.join(items)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    inputs=parser.add_mutually_exclusive_group(required=True)
    inputs.add_argument('--bag',type=Path)
    inputs.add_argument('--scans-json',type=Path)
    parser.add_argument('--windows',type=Path)
    parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args()
    records=read_bag(args.bag) if args.bag else json.loads(args.scans_json.read_text(encoding='utf-8'))
    if not records:
        parser.error('No /orda/scan messages found')
    windows=json.loads(args.windows.read_text(encoding='utf-8')) if args.windows else []
    tuned=ConeConfig()
    initial=replace(tuned,max_width_m=5.,expected_width_m=3.,max_pair_forward_skew_m=1.2,
                    max_object_diameter_m=.65,max_object_depth_m=.55)
    baseline_metrics,baseline_rows=evaluate(records,initial,windows)
    tuned_metrics,tuned_rows=evaluate(records,tuned,windows)
    report={'source':str(args.bag or args.scans_json),
            'scope':'Scene-window availability on one calibration recording; not cone precision or independent-run validation.',
            'baseline_note':'Initial numeric bounds evaluated with current pairing implementation.',
            'initial_bounds':baseline_metrics,'tuned':tuned_metrics}
    args.output.mkdir(parents=True,exist_ok=True)
    (args.output/'summary.json').write_text(json.dumps(report,indent=2,allow_nan=False),encoding='utf-8')
    for name,rows in [('initial_bounds',baseline_rows),('tuned',tuned_rows)]:
        (args.output/f'{name}.jsonl').write_text('\n'.join(json.dumps(r,allow_nan=False) for r in rows),encoding='utf-8')
    (args.output/'comparison.svg').write_text(timeline_svg(baseline_rows,tuned_rows,windows,
                                                          max(r['elapsed'] for r in records)),encoding='utf-8')
    print(json.dumps({'initial_bounds':baseline_metrics,'tuned':tuned_metrics},indent=2,allow_nan=False))


if __name__=='__main__':
    main()
