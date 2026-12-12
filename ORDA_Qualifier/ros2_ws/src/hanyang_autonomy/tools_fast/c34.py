"""Gate-free lap-2 metric: CW4 window end - CW3 window end (s), from run_report sections.
The signal green and the CW3 runner fix when the car leaves CW3, so totals carry ~+-0.2 s of gate jitter;
this difference isolates turn-in + corridor + exit + merge. Usage: c34.py RUN [RUN ...] (prints per run + mean)."""
import re
import subprocess
import sys
from pathlib import Path

here = Path(__file__).parent
vals = []
for run in sys.argv[1:]:
    out = subprocess.run([sys.executable, str(here / 'run_report.py'), run], capture_output=True, text=True).stdout
    fin = re.search(r'final ([\d.]+)', out)
    pen = re.search(r"pen \[(.*?)\]", out)
    c3 = re.search(r'^  CW3 +[\d.]+- *([\d.]+)s', out, re.M)
    c4 = re.search(r'^  CW4 +[\d.]+- *([\d.]+)s', out, re.M)
    name = Path(run).name[12:]
    if not (fin and c3 and c4):
        print(f'{name:22s} -')
        continue
    d = float(c4.group(1)) - float(c3.group(1))
    clean = not (pen and pen.group(1).strip())
    if clean:
        vals.append(d)
    print(f'{name:22s} final {fin.group(1):>6s} cw3_end {c3.group(1):>5s} cw4_end {c4.group(1):>5s} c34 {d:.2f}'
          + ('' if clean else ' (penalty)'))
if vals:
    print(f'mean c34 (clean) {sum(vals) / len(vals):.2f} n={len(vals)}')
