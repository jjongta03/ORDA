"""ROS-free scan replay and SVG preview. Synthetic demo is not driving evidence."""
import argparse
from html import escape
import json
import math
from pathlib import Path

from .cone_detection import ConeConfig, ConeDetector, encode_observation, scan_points


def demo_scan(scene='curve'):
    circles = []
    for x in (2.0, 4.0, 6.0, 8.0):
        center = 0.045 * (x - 2.0)**2 if scene == 'curve' else 0.0
        for side in (-1, 1):
            if scene == 'one_side' and side == -1:
                continue
            circles.append((x, center + side * 1.5, 0.18))
    ranges = []
    for i in range(121):
        angle = -math.pi / 2 + i * math.pi / 120
        ux, uy = math.cos(angle), math.sin(angle)
        hits = []
        if scene != 'empty':
            for x, y, radius in circles:
                projection = x * ux + y * uy
                discriminant = radius**2 - (x*x + y*y - projection**2)
                if projection > 0 and discriminant >= 0:
                    hits.append(projection - math.sqrt(discriminant))
            # Wide wall behind cones, intentionally inside sensor measurement range.
            if ux > 0.01:
                hits.append(11.0 / ux)
        ranges.append(min(hits) if hits and min(hits) <= 35.0 else math.inf)
    return {'ranges': ranges, 'angle_min': -math.pi/2, 'angle_increment': math.pi/120,
            'range_min': 0.15, 'range_max': 35.0, 'stamp_ns': 10**9,
            'source_frame_id': 'synthetic_lidar'}


def render_svg(scan, result, config, title='LiDAR cone observations'):
    points = scan_points(scan['ranges'], scan['angle_min'], scan['angle_increment'],
                         scan['range_min'], scan['range_max'], config)
    def xy(x, y):
        return 450 - y * 45, 730 - x * 45
    def circle(x, y, radius, color):
        sx, sy = xy(x, y)
        return f'<circle cx="{sx:.1f}" cy="{sy:.1f}" r="{radius}" fill="{color}"/>'
    parts = ['<svg xmlns="http://www.w3.org/2000/svg" width="1000" height="820" viewBox="0 0 1000 820">',
             '<rect width="1000" height="820" fill="#101827"/>',
             f'<text x="40" y="42" fill="white" font-size="24">{escape(title)}</text>',
             f'<text x="40" y="72" fill="#cbd5e1" font-size="15">{escape(result.reason)} | '
             f'gates={len(result.gates)} | geometry score={result.confidence:.2f}</text>']
    for x in range(0, 14, 2):
        _, sy = xy(x, 0)
        parts.append(f'<path d="M90 {sy} H810" stroke="#334155"/>')
        parts.append(f'<text x="55" y="{sy+5}" fill="#94a3b8" font-size="14">{x}m</text>')
    for y in range(-8, 9, 2):
        sx, _ = xy(0, y)
        parts.append(f'<path d="M{sx} 100 V730" stroke="#334155"/>')
    parts.extend(circle(p[1], p[2], 2, '#64748b') for p in points)
    lookup = {p.id: p for p in result.candidates}
    for gate in result.gates:
        left, right = lookup[gate.left_id], lookup[gate.right_id]
        x1, y1 = xy(left.x_m, left.y_m)
        x2, y2 = xy(right.x_m, right.y_m)
        parts.append(f'<path d="M{x1} {y1} L{x2} {y2}" stroke="#a78bfa" stroke-width="2"/>')
    if result.gates:
        coords = ' '.join(f'{xy(g.x_m,g.y_m)[0]},{xy(g.x_m,g.y_m)[1]}' for g in result.gates)
        parts.append(f'<polyline points="{coords}" fill="none" stroke="#e879f9" stroke-width="4"/>')
    colors = {'left': '#38bdf8', 'right': '#fb923c', 'unknown': '#fde047'}
    for p in result.candidates:
        parts.append(circle(p.x_m, p.y_m, 6, colors[p.side]))
    parts.append(circle(0, 0, 7, '#f87171'))
    parts.append('<path d="M450 715 V680 M440 690 L450 680 L460 690" stroke="white" fill="none" stroke-width="2"/>')
    for i, (label, color) in enumerate((('Raw scan', '#64748b'), ('Left candidates', '#38bdf8'),
                                      ('Right candidates', '#fb923c'), ('Unassigned', '#fde047'),
                                      ('Gate centers', '#e879f9'))):
        parts.append(f'<text x="815" y="{130+i*30}" fill="{color}" font-size="15">{label}</text>')
    parts.append('<text x="40" y="780" fill="#cbd5e1" font-size="14">Frame: vehicle origin, +x forward, +y left; units m. Points are surface estimates.</text>')
    parts.append('</svg>')
    return '\n'.join(parts)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument('--demo', choices=('straight', 'curve', 'one_side', 'empty'))
    source.add_argument('--scan-json', type=Path)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    if args.demo:
        scan = demo_scan(args.demo)
    else:
        scan = json.loads(args.scan_json.read_text(encoding='utf-8'))
        scan['ranges'] = [math.inf if r is None else float(r) for r in scan['ranges']]
    config = ConeConfig()
    result = ConeDetector(config).detect(**scan)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    if result.valid:
        args.output.write_text(render_svg(scan, result, config,
                               'SYNTHETIC DEMO - '+args.demo if args.demo else 'Recorded scan'), encoding='utf-8')
    else:
        raise ValueError(f'Cannot preview invalid scan: {result.reason}')
    args.output.with_suffix('.json').write_text(encode_observation(result, config), encoding='utf-8')
    print(f'{args.output}: {result.reason}, {len(result.candidates)} candidates, {len(result.gates)} gates')


if __name__ == '__main__':
    main()
