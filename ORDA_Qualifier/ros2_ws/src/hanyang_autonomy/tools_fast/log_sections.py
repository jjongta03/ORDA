# Dev tool (not started by the stack): analyse a native-ros.log with the fast_main 5 Hz trace. Usage: python3 <this> <native-ros.log> [args]
import re,sys
L=open(sys.argv[1]).read().splitlines()
rows=[]
for l in L:
    m=re.search(r'\[(\d+\.\d+)\].*fast trace v=([-\d.]+) tgt=([-\d.]+) steer=([-+\d]+) mode=(\S+) reason=(\S*) cap=(\S+) cone=(\S+) entry=(\S+) avoid=(\S+)',l)
    if m: rows.append([float(m[1]),float(m[2]),float(m[3]),int(m[4]),m[5],m[6],m[7],m[8],m[9],m[10]])
ev=[]
for l in L:
    m=re.search(r'\[(\d+\.\d+)\]',l)
    if m and re.search(r'zone ON|zone OFF|cone entry IDLE -> APPROACH|CONE: cone_selected|cone exit|SIGNAL_WAIT: w',l):
        ev.append((float(m[1]),re.sub(r'^.*?\]: ','',l)[:28]))
t0=next(r[0] for r in rows if r[1]>0.3)
# real time per interval: if dt>0.4 (clock jump) estimate dt from distance assuming avg speed: unknown -> use 0.2
s=0; T=0; pts=[]
for a,b in zip(rows,rows[1:]):
    if a[0]<t0: continue
    dt=b[0]-a[0]
    if dt>0.4: dt=0.25
    v=max(0,(a[1]+b[1])/2); s+=v*dt; T+=dt; pts.append((T,s,a[1],a))
print(f'clean time {T:.1f}s distance {s:.0f}m')
def at(tlog):
    # map log time -> (T,s)
    best=min(pts,key=lambda p:abs(p[3][0]-tlog)); return best[0],best[1]
marks=[(0,0,'start')]+[(*at(t),n) for t,n in ev if t>=t0]
marks.append((pts[-1][0],pts[-1][1],'end'))
prev=marks[0]
for m in marks[1:]:
    dT=m[0]-prev[0]; ds=m[1]-prev[1]
    ideal=ds/22.2
    print(f'{prev[2][:26]:27s} -> {m[2][:26]:27s} {ds:6.0f} m {dT:5.1f} s  (22.2: {ideal:4.1f} s, loss {dT-ideal:4.1f})')
    prev=m
