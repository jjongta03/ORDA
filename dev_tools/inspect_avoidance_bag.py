#!/usr/bin/env python3
"""Render synchronized camera and LiDAR frames from a ROS 2 bag, without ROS.

Requires: pip install rosbags opencv-python-headless numpy
Example: python dev_tools/inspect_avoidance_bag.py BAG_DIR --start 11 --end 15
Bag timestamps are used to pair messages; this does not simulate vehicle motion.
"""
import argparse
import math
from pathlib import Path
import sys

import cv2
import numpy as np
from rosbags.highlevel import AnyReader

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'ORDA_Qualifier/ros2_ws/src/hanyang_autonomy'))
from hanyang_autonomy.lane import LanePipeline  # noqa: E402
from hanyang_autonomy.lane.avoidance import AvoidancePlanner  # noqa: E402


def image_bgr(msg):
    if msg.encoding not in ('rgb8', 'bgr8') or msg.step < msg.width * 3:
        raise ValueError(f'Unsupported image: {msg.encoding}, step={msg.step}')
    data = np.asarray(msg.data, dtype=np.uint8).reshape(msg.height, msg.step)[:, :msg.width * 3]
    frame = data.reshape(msg.height, msg.width, 3)
    return cv2.cvtColor(frame, cv2.COLOR_RGB2BGR) if msg.encoding == 'rgb8' else frame.copy()


def render(frame, scan, fit, planner, decision, elapsed, scan_age):
    canvas = np.full((600, 640, 3), 28, dtype=np.uint8)
    scale, cx, bottom = 37.0, 320, 565

    def pixel(x, z):
        return int(cx + x * scale), int(bottom - z * scale)

    for z in range(0, 16, 2):
        cv2.line(canvas, pixel(-8, z), pixel(8, z), (65, 65, 65), 1)
        cv2.putText(canvas, str(z), pixel(-8, z), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (180, 180, 180), 1)
    for x in range(-8, 9, 2):
        cv2.line(canvas, pixel(x, 0), pixel(x, 15), (65, 65, 65), 1)
    c = planner.cfg
    if fit.valid:
        zs = np.linspace(c.detection_min_m, c.detection_max_m, 80)
        half = c.vehicle_half_width_m + c.margin_m
        for offset, color in [(0, (0, 255, 255)), (planner.base_offset_m - half, (255, 150, 0)),
                              (planner.base_offset_m + half, (255, 150, 0)),
                              (planner.base_offset_m + decision.offset_m, (255, 0, 255))]:
            pts = np.array([pixel(fit.x_at(z) + offset, z) for z in zs], np.int32)
            cv2.polylines(canvas, [pts], False, color, 2)
    for i, r in enumerate(scan.ranges):
        if not math.isfinite(r) or not scan.range_min <= r <= scan.range_max:
            continue
        theta = scan.angle_min + i * scan.angle_increment
        x = c.angle_sign * r * math.sin(theta)
        z = r * math.cos(theta) - c.lidar_behind_camera_m
        if -8 <= x <= 8 and 0 <= z <= 15:
            inside = (fit.valid and c.detection_min_m <= z <= c.detection_max_m and
                      abs(x - fit.x_at(z) - planner.base_offset_m) <= c.vehicle_half_width_m + c.margin_m)
            cv2.circle(canvas, pixel(x, z), 3, (0, 0, 255) if inside else (200, 200, 200), -1)
    cv2.circle(canvas, pixel(0, 0), 5, (0, 255, 0), -1)
    cv2.putText(canvas, 'X right +, Z forward + (m)', (8, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (230, 230, 230), 1)
    cv2.putText(canvas, f't={elapsed:.2f}s scan_age={scan_age:.3f}s conf={fit.confidence:.2f}', (8, 40), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (230, 230, 230), 1)
    cv2.putText(canvas, f'{planner.state} offset={decision.offset_m:+.2f} limit={decision.speed_limit_mps}', (8, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (230, 230, 230), 1)
    cv2.putText(canvas, 'yellow: lane  blue: corridor  magenta: target  red: corridor points', (8, 585), cv2.FONT_HERSHEY_SIMPLEX, 0.36, (230, 230, 230), 1)
    camera = cv2.resize(frame, (640, 360))
    left = np.full((600, 640, 3), 28, np.uint8)
    left[:360] = camera
    cv2.putText(left, 'Recorded camera image', (8, 385), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (230, 230, 230), 1)
    return np.concatenate((left, canvas), axis=1)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('bag', type=Path)
    p.add_argument('--start', type=float, default=10.0, help='seconds from bag start')
    p.add_argument('--end', type=float, default=16.0)
    p.add_argument('--interval', type=float, default=0.5)
    p.add_argument('--output', type=Path, default=Path('.avoidance_debug'))
    args = p.parse_args()
    if args.start < 0 or args.end < args.start or args.interval <= 0:
        p.error('require 0 <= start <= end and interval > 0')
    args.output.mkdir(parents=True, exist_ok=True)
    pipeline, planner = LanePipeline(), AvoidancePlanner()
    speed, scan, scan_time, last_image, last_scan, decision = 0.0, None, None, None, None, None
    next_output = args.start
    with AnyReader([args.bag]) as reader:
        topics = {'/orda/camera/front/image_raw', '/orda/scan', '/orda/vehicle/speed'}
        connections = [c for c in reader.connections if c.topic in topics]
        if {c.topic for c in connections} != topics:
            raise ValueError('Bag is missing required camera, scan or speed topic')
        start = reader.start_time
        for connection, ts, raw in reader.messages(connections=connections):
            elapsed = (ts - start) / 1e9
            if elapsed > args.end:
                break
            msg = reader.deserialize(raw, connection.msgtype)
            if connection.topic == '/orda/scan':
                scan, scan_time = msg, ts
            elif connection.topic == '/orda/vehicle/speed':
                if math.isfinite(msg.data):
                    speed = float(msg.data)
            else:
                dt = 0.033 if last_image is None else max(0.001, min((ts - last_image) / 1e9, 0.2))
                last_image = ts
                frame = image_bgr(msg)
                fit = pipeline.fit(frame, speed, dt)
                age = (ts - scan_time) / 1e9 if scan_time is not None else float('inf')
                if scan is not None and 0 <= age <= 0.5 and scan_time != last_scan:
                    scan_dt = 0.1 if last_scan is None else (scan_time - last_scan) / 1e9
                    decision = planner.update(scan.ranges, scan.angle_min, scan.angle_increment, fit,
                                              speed, scan_dt, scan.range_min, scan.range_max)
                    last_scan = scan_time
                if elapsed >= next_output and scan is not None and decision is not None:
                    output = args.output / f'frame_{elapsed:07.3f}.png'
                    cv2.imwrite(str(output), render(frame, scan, fit, planner, decision, elapsed, age))
                    print(f'{output} state={planner.state} offset={decision.offset_m:+.2f} scan_age={age:.3f} confidence={fit.confidence:.2f}')
                    next_output += args.interval


if __name__ == '__main__':
    main()
