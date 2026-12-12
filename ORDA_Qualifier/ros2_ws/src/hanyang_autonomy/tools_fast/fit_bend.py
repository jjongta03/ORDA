"""Max centre-line bend during the parked-car bypass: |centre@10 - centre@0| on 'avoid diag' lines whose
state is AVOID_OUT / PASSING / RETURN (lane_node log). Usage: fit_bend.py RUN_DIR [RUN_DIR ...]"""
import re
import sys

PAT = re.compile(r'avoid diag (\w+) .*?centre@0/5/10=([-+\d.]+)/([-+\d.]+)/([-+\d.]+)')
for run in sys.argv[1:]:
    bends = []
    for line in open(f'{run}/stack.log', errors='replace'):
        m = PAT.search(line)
        if m and m.group(1) in ('AVOID_OUT', 'PASSING', 'RETURN'):
            c0, c5, c10 = (float(m.group(i)) for i in (2, 3, 4))
            bends.append((round(abs(c10 - c0), 2), m.group(1)))
    top = max(bends) if bends else None
    print(run.rstrip('/').split('/')[-1], 'max bend', top, 'n', len(bends))
