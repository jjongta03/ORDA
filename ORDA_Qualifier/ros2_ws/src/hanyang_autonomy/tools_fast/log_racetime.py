import re,sys
f,ta,tb=sys.argv[1],float(sys.argv[2]),float(sys.argv[3]); L=open(f,errors='replace').read().splitlines()
tr=[l for l in L if 'fast trace v=' in l]
t0=next(float(re.search(r'\[(\d+\.\d+)\]',l)[1]) for l in tr if float(re.search(r'v=([-\d.]+)',l)[1])>0.3)
skip=('inference','fast stop:','Publisher already')
for l in L:
    m=re.search(r'\[(\d+\.\d+)\]',l)
    if not m: continue
    t=float(m[1])-t0
    if ta<=t<=tb and not any(k in l for k in skip):
        body=re.sub(r'^.*?\[(hanyang_autonomy|lane_node|object_detection|perception_judge|cone_observer|road_observer)\]: ','',l)
        if 'fast trace' in body:
            body=re.sub(r'fast trace ','',body)
        print(f'{t:6.2f} {body[:170]}')
