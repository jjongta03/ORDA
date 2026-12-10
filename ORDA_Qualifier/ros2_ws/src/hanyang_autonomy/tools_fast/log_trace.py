# Dev tool (not started by the stack): analyse a native-ros.log with the fast_main 5 Hz trace. Usage: python3 <this> <native-ros.log> [args]
import re,sys
L=open(sys.argv[1]).read().splitlines()
rows=[]
for l in L:
    m=re.search(r'\[(\d+\.\d+)\].*fast trace v=([-\d.]+) tgt=([-\d.]+) steer=([-+\d]+) mode=(\S+) reason=(\S*) cap=(\S+) cone=(\S+) entry=(\S+) avoid=(\S+)',l)
    if m: rows.append((float(m[1]),float(m[2]),float(m[3]),int(m[4]),m[5],m[6],m[7],m[8],m[9],m[10]))
t0=next(r[0] for r in rows if r[1]>0.3)  # first motion
# loss = dt*(1 - v/22.2) attributed to a label
from collections import defaultdict
loss=defaultdict(float); dist=0
def label(r):
    t,v,tgt,st,mode,reason,cap,cone,entry,avoid=r
    if mode!='LANE' and mode!='CONE': return mode+':'+reason.split(':')[0]
    if cap!='-' : return 'cap:'+cap
    if reason.startswith('ped'): return 'ped'
    if entry!='-' : return 'entry:'+entry
    if mode=='CONE': return 'cone:'+cone
    if avoid!='-': return 'avoid:'+avoid
    if tgt<21.5: return 'tgt<22:'+reason
    return 'accel/other'
prev=None
for r in rows:
    if r[0]<t0: continue
    if prev:
        dt=r[0]-prev[0]; dist+=prev[1]*dt
        loss[label(prev)]+=dt*(1-max(0,prev[1])/22.2)
    prev=r
T=prev[0]-t0
print(f'trace span {T:.1f}s dist {dist:.0f}m  ideal@22.2 {dist/22.2:.1f}s  total loss {sum(loss.values()):.1f}s')
for k,v in sorted(loss.items(),key=lambda x:-x[1]):
    if v>0.05: print(f'  {v:5.2f}s {k}')
# timeline compact: every 1s
print('t   v   tgt  steer mode reason cap entry')
last=-9
for r in rows:
    if r[0]<t0: continue
    t=r[0]-t0
    if t-last>=1.0:
        print(f'{t:5.1f} {r[1]:4.1f} {r[2]:4.1f} {r[3]:+4d} {r[4]} {r[5][:22]} {r[6]} {r[8]} {r[9][:20]}'); last=t
