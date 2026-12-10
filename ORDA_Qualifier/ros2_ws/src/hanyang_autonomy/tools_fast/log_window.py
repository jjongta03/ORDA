# Dev tool (not started by the stack): analyse a native-ros.log with the fast_main 5 Hz trace. Usage: python3 <this> <native-ros.log> [args]
import re,sys
L=open(sys.argv[1]).read().splitlines(); a,b=float(sys.argv[2]),float(sys.argv[3])
t0=None
for l in L:
    m=re.search(r'\[(\d+\.\d+)\]',l)
    if not m: continue
    t=float(m[1])
    if t0 is None and 'fast trace v=' in l and float(re.search(r'v=([-\d.]+)',l)[1])>0.3: t0=t
    if t0 is None: continue
    r=t-t0
    if a<=r<=b and ('fast trace' in l or 'lane_node' in l or 'CONE' in l or 'LANE:' in l or 'SAFE_STOP' in l or 'cone' in l):
        if 'inference' in l or 'ped:' in l: continue
        print(f'{r:6.2f}', re.sub(r'^.*?\]: ','',l)[:200])
