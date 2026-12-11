"""Read-only candidate04 incident analysis from metadata, without a simulator.

No raw detection boxes, track identities or ground-truth positions were recorded.
Do not treat the fitted, rounded pedestrian coordinates as ground truth.
"""
import argparse
import bisect
from collections import Counter
import hashlib
import json
from pathlib import Path
import re
import statistics

p=argparse.ArgumentParser()
p.add_argument('--records-root',type=Path,default=Path('output/pipeline_latency_20261210'))
p.add_argument('--output',type=Path,default=Path('output/candidate04_pedestrian_20261211'))
a=p.parse_args();a.output.mkdir(parents=True,exist_ok=True)
names=['vehicle_candidate_01']+[f'best04_repeat_{n:02}' for n in range(1,7)]

def distribution(v):
    v=sorted(v)
    return (dict(n=len(v),min=v[0],median=statistics.median(v),p95=v[round(.95*(len(v)-1))],max=v[-1])
            if v else dict(n=0))

def latest(rows,t):
    i=bisect.bisect_right([r['t'] for r in rows],t)-1
    return rows[i] if i>=0 else None

report=dict(definitions=dict(
    time='Elapsed WSL monotonic time from first main LANE after the start signal. ROS sensor stamps and official penalty times are retained separately.',
    event_pairing='Official PEDESTRIAN events paired in time order with abrupt reported-speed resets (>8 m/s to <0.1 m/s in <0.1 s). Consistent sensor-minus-official offset supports that pairing; this is not a documented common clock origin.',
    ages='Local TCP arrival/callback/inference/command timings, not absolute Unity exposure latency.',
    limits='No raw camera, raw scan, full detection objects, pedestrian track IDs, committed flags or full fast status were stored. Which exact track or internal branch caused a nonbinding cap cannot be proved from these records.'),runs=[])

for name in names:
    folder=a.records_root/name
    events=[];manifest=[]
    for f in sorted((folder/'trace').glob('*.jsonl')):
        manifest.append(dict(file=f.name,bytes=f.stat().st_size,sha256=hashlib.sha256(f.read_bytes()).hexdigest()))
        for line in f.open():
            e=json.loads(line)
            if e['stage'] in ('publish_begin','callback_begin','callback_end','tcp_packet','infer_end'):
                events.append(e)
    events.sort(key=lambda e:e['t'])
    def select(stage,topic=None,node=None):
        return [e for e in events if e['stage']==stage and (topic is None or e.get('topic')==topic)
                and (node is None or e.get('node')==node)]
    statuses=select('publish_begin','/autonomy/main/status')
    commands=select('publish_begin','/orda/vehicle/command','hanyang_autonomy')
    lanes=select('publish_begin','/autonomy/lane/result')
    detections=select('callback_begin','/autonomy/perception/detections','hanyang_autonomy')
    detection_pub=select('publish_begin','/autonomy/perception/detections','object_detection')
    camera=select('callback_begin','/orda/camera/front/image_raw','hanyang_autonomy')
    packets={e['stamp']:e for e in select('tcp_packet','/orda/camera/front/image_raw')}
    infer=select('infer_end')
    origin=next(e['t'] for e in statuses if e['mode']=='LANE')
    cone_start=next((e['t'] for e in statuses if e['mode']=='CONE'),None)
    lane_back=next((e['t'] for e in statuses if cone_start is not None and e['t']>cone_start and e['mode']=='LANE'),None)
    official=json.loads(next((folder/'results').glob('*.json')).read_text(encoding='utf-8-sig'))
    row=dict(name=name,official=official,trace_manifest=manifest,
             cone_start_s=None if cone_start is None else (cone_start-origin)/1e9,
             lane_handoff_s=None if lane_back is None else (lane_back-origin)/1e9)
    if name!='best04_repeat_03':
        row['pedestrian_penalties']=sum(x['reason'].startswith('PEDESTRIAN') for x in official['penalties'])
        row['whole_race_dnn_ms']=distribution([e['duration_ns']/1e6 for e in infer])
        report['runs'].append(row)
        continue

    logs=[];previous={}
    maps={'hanyang_autonomy':statuses,'lane_node':lanes}
    for line in (folder/'stack.log').read_text(errors='replace').splitlines():
        m=re.search(r'\[(\d+)\.(\d+)\] \[(hanyang_autonomy|lane_node)\]: (.*)',line)
        if not m:continue
        text=m[4]
        if not any(k in text for k in ('ped:','person release','cone entry ','cone exit:','LANE: lane_selected','SAFE_STOP:')):continue
        wall=int(m[1])*10**9+int(m[2].ljust(9,'0')[:9]);node=m[3]
        candidates=[e for e in maps[node] if e['t']>=previous.get(node,0)-100_000_000]
        if not candidates:continue
        match=min(candidates,key=lambda e:abs(e['wall_ns']-wall))
        residual=abs(match['wall_ns']-wall)/1e6
        if residual>200:continue
        previous[node]=match['t']
        logs.append(dict(t=match['t'],elapsed_s=(match['t']-origin)/1e9,node=node,text=text,clock_match_ms=residual))

    drops=[b for x,b in zip(statuses,statuses[1:]) if x['current_speed']>=8 and b['current_speed']<.1
           and 0<(b['t']-x['t'])/1e9<.1]
    penalties=[x for x in official['penalties'] if x['reason'].startswith('PEDESTRIAN')]
    assert len(drops)>=len(penalties)==2
    incidents=[]
    for i,(penalty,drop) in enumerate(zip(penalties,drops),1):
        end=drop['t'];start=end-2_000_000_000
        cam=latest(camera,end)
        prev=max((s for s in statuses if s['t']<end),key=lambda e:e['t'])
        cmds=[e for e in commands if start<=e['t']<=end]
        hard=next((e for e in cmds if e['target']<=.01),None)
        full=[e for e in cmds if e['target']>=21.5]
        window=[e for e in statuses if start<=e['t']<=end]
        det=[e for e in detections if start<=e['t']<=end]
        dnn=[e for e in infer if start<=e['t']<=end]
        samples=[]
        for j in range(-20,6):
            t=end+j*100_000_000
            s=latest(statuses,t)
            # Command publication precedes its status by a fraction of a millisecond.
            # Pair a completed status with that tick, not a command from the next tick.
            c=latest(commands,s['t']);l=latest(lanes,c['t']);d=latest(detections,c['t'])
            packet=packets.get(d.get('stamp')) if d else None
            samples.append(dict(relative_to_reset_s=j*.1,elapsed_s=(t-origin)/1e9,
                mode=s.get('mode'),reason=s.get('reason'),reported_speed_mps=s.get('current_speed'),
                target_mps=c.get('target'),steering=c.get('steering'),
                entry_phase=l.get('entry',{}).get('phase'),
                detection_receipt_age_ms=(c['t']-d['t'])/1e6 if d else None,
                camera_tcp_to_command_ms=(c['t']-packet['t'])/1e6 if packet else None))
        event_logs=[e for e in logs if end-2.5e9<=e['t']<=end+.4e9]
        incident=dict(number=i,official_penalty=penalty,
            abrupt_reset_elapsed_s=(end-origin)/1e9,reset_sensor_stamp_s=cam['stamp']/1e9,
            sensor_minus_official_s=cam['stamp']/1e9-penalty['timeSeconds'],
            location='open-barrier APPROACH before cone entry' if end<cone_start else 'after cone-to-lane handoff',
            reported_speed_before_reset_mps=prev['current_speed'],
            reported_speed_after_reset_mps=drop['current_speed'],
            first_zero_command_before_reset_s=(end-hard['t'])/1e9 if hard else None,
            last_full_speed_command_before_reset_s=(end-full[-1]['t'])/1e9 if full else None,
            command_max_gap_ms=max((y['t']-x['t'])/1e6 for x,y in zip(cmds,cmds[1:])),
            detection_receipt_gap_ms=distribution([(y['t']-x['t'])/1e6 for x,y in zip(det,det[1:])]),
            inference_ms=distribution([e['duration_ns']/1e6 for e in dnn]),
            detector_expired_counter=max((e.get('expired',0) for e in dnn),default=None),
            status_reasons=dict(Counter(e['reason'] for e in window)),samples=samples,logs=event_logs)
        if hard:
            at=next(s for s in statuses if s['t']>=hard['t'])
            incident['first_zero_reported_speed_mps']=at['current_speed']
            incident['first_zero_same_control_cycle_as_reset']=abs(end-hard['t'])<2_000_000
            incident['stopping_distance_before_reset_using_existing_config_m']=prev['current_speed']**2/(2*15.)+prev['current_speed']*.2
        binding=[(c,next(s for s in statuses if s['t']>=c['t'])) for c in cmds]
        binding=[(c,s) for c,s in binding if s['reason'].startswith('ped:')]
        if binding:
            c,s=binding[0]
            following=next((x for x in commands if x['t']>c['t'] and x['target']>c['target']+1),None)
            incident['first_binding_pedestrian_command']=dict(
                elapsed_s=(c['t']-origin)/1e9,before_reset_s=(end-c['t'])/1e9,
                target_mps=c['target'],reported_speed_mps=s['current_speed'],reason=s['reason'],
                stopping_distance_using_existing_config_m=s['current_speed']**2/30+s['current_speed']*.2,
                next_increase_after_s=(following['t']-c['t'])/1e9 if following else None,
                next_increase_target_mps=following['target'] if following else None)
        incidents.append(incident)
    row['incidents']=incidents
    row['all_relevant_logs']=logs
    # Check each event on its own clock rather than assuming wall time is linear throughout a run.
    row['clock_notes']=dict(first_lane_wall_ns=next(e['wall_ns'] for e in statuses if e['t']==origin),
        first_lane_monotonic_ns=origin,
        sensor_minus_official_offsets_s=[i['sensor_minus_official_s'] for i in incidents])
    report['runs'].append(row)

(a.output/'incident_analysis.json').write_text(json.dumps(report,indent=2,ensure_ascii=False),encoding='utf-8')
bad=next(r for r in report['runs'] if r['name']=='best04_repeat_03')
for e in bad['incidents']:
    print(json.dumps({k:v for k,v in e.items() if k not in ('samples','logs')},indent=2))
    print('LOGS')
    for l in e['logs']:print(round(l['elapsed_s'],3),l['text'])
