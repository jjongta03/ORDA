#!/usr/bin/env python3
"""Tile recorded frames (frames/*.jpg) between t0..t1 seconds after first motion. usage: montage.py RUN t0 t1 step out.jpg"""
import glob, json, os, sys
import cv2
import numpy as np

run, t0, t1, step, out = sys.argv[1], float(sys.argv[2]), float(sys.argv[3]), float(sys.argv[4]), sys.argv[5]
tm = None
sp = []
for line in open(os.path.join(run, 'rec.jsonl')):
    r = json.loads(line)
    if r['topic'] == 'speed':
        sp.append((r['t'], r['data']))
        if tm is None and r['data'] > 0.05:
            tm = r['t']
frames = sorted((float(os.path.basename(f)[:-4]) - tm, f) for f in glob.glob(os.path.join(run, 'frames/*.jpg')))
tiles = []
want = t0
for t, f in frames:
    if t >= want and t <= t1:
        img = cv2.imread(f)
        v = min(sp, key=lambda s: abs(s[0] - tm - t))[1]
        cv2.putText(img, f'{t:.1f}s {v:.1f}m/s', (5, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)
        tiles.append(img)
        want = t + step
cols = 4
while len(tiles) % cols:
    tiles.append(np.zeros_like(tiles[0]))
rows = [np.hstack(tiles[i:i + cols]) for i in range(0, len(tiles), cols)]
cv2.imwrite(out, np.vstack(rows), [cv2.IMWRITE_JPEG_QUALITY, 60])
