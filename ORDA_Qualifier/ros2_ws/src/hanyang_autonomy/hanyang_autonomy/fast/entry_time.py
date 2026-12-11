"""Finite-horizon shooting for entry time at an unchanged target speed.

Candidate paths are ranked by simulated gate-entry time under the existing
preview controller, steering slew and bicycle/yaw mapping. Curvature is a
feasibility constraint, not the cost. Swept-body checks continue until the rear
has cleared the gate. This is a local predictive search, not a global optimum.
"""
import math
import time

import numpy as np

from .entry_optimization import OptimizedPath,curvature,resample


def quintic_path(left,right,length,start_curvature,start_scale,end_scale,offset):
    left,right=np.asarray(left,float),np.asarray(right,float)
    across=(left-right)/np.linalg.norm(left-right)
    end=(left+right)*.5+offset*across
    direction=np.array([across[1],-across[0]])
    if direction@end<0:direction=-direction
    h0,h1=length*start_scale,length*end_scale
    d0,d1=np.array([h0,0.]),direction*h1
    a2=np.array([0.,.5*start_curvature*h0*h0])
    b0,b1,b2=end-d0-a2,d1-d0-2*a2,-2*a2
    coefficients=np.array([np.zeros(2),d0,a2,10*b0-4*b1+.5*b2,
                           -15*b0+7*b1-b2,6*b0-3*b1+.5*b2])
    t=np.linspace(0.,1.,61)
    return resample(np.column_stack([t**i for i in range(6)])@coefficients)


def rollout_times(paths,left,right,obstacles,*,speed,initial_steering,wheelbase,max_angle,
                  yaw_gain,steering_rate,lookahead,half_width,margin,dt=.05,delay_steps=1):
    """Batch the existing pursuit law; return time only for collision-free entry.

    The delay is a prediction assumption, never an application speed/steer cap.
    All candidates share speed and actuator parameters.
    """
    paths=np.asarray(paths,float)
    count=len(paths)
    across=(np.asarray(left)-right)/math.dist(left,right)
    normal=np.array([across[1],-across[0]])
    gate=(np.asarray(left)+right)*.5
    if normal@gate<0:normal=-normal
    available=math.dist(left,right)*.5-half_width-margin
    # The same front/rear dimensions already used by the pedestrian planner.
    front,rear=1.0,3.5
    extension=gate+normal*(rear+lookahead+1.)
    paths=np.concatenate([paths,np.broadcast_to(extension,(count,1,2))],axis=1)
    ds=np.linalg.norm(np.diff(paths,axis=1),axis=2)
    stations=np.concatenate([np.zeros((count,1)),np.cumsum(ds,axis=1)],axis=1)
    positions=np.zeros((count,2))
    yaw=np.zeros(count)
    steering=np.full(count,float(initial_steering))
    delays=np.broadcast_to(np.asarray(delay_steps,dtype=int),(count,))
    if np.any((delays<1)|(delays>2)):raise ValueError('Expected one/two control-step delays')
    pending=[steering.copy(),steering.copy()]
    entry=np.full(count,np.inf)
    safe=np.ones(count,bool)
    clear=np.zeros(count,bool)
    index=np.arange(count)
    obstacles=np.asarray(obstacles,float).reshape(-1,2)
    horizon=min(4.,max(2.,float(stations[:,-2].max())/max(speed,.1)+.8))
    previous_right=np.full(count,np.inf)
    for step in range(math.ceil(horizon/dt)):
        nearest=np.argmin(np.sum((paths-positions[:,None,:])**2,axis=2),axis=1)
        target_s=stations[index,nearest]+lookahead
        segment=np.clip(np.sum(stations<target_s[:,None],axis=1)-1,0,paths.shape[1]-2)
        fraction=np.clip((target_s-stations[index,segment])/np.maximum(ds[index,segment],1e-6),0.,1.)
        target=paths[index,segment]+fraction[:,None]*(paths[index,segment+1]-paths[index,segment])
        delta=target-positions
        c,s=np.cos(yaw),np.sin(yaw)
        x=c*delta[:,0]+s*delta[:,1]
        y=-s*delta[:,0]+c*delta[:,1]
        k=2*y/np.maximum(x*x+y*y,1e-6)
        request=np.clip(-np.arctan(k*wheelbase/yaw_gain)/max_angle*100.,-100.,100.)
        pending.append(request)
        delayed=np.where(delays==1,pending[-2],pending[-3])
        pending.pop(0)
        steering+=np.clip(delayed-steering,-steering_rate*dt,steering_rate*dt)
        driven=yaw_gain*np.tan(-steering/100.*max_angle)/wheelbase
        dyaw=speed*dt*driven
        heading=yaw+dyaw*.5
        positions+=speed*dt*np.column_stack([np.cos(heading),np.sin(heading)])
        yaw+=dyaw
        c,s=np.cos(yaw),np.sin(yaw)
        if len(obstacles):
            rel=obstacles[None,:,:]-positions[:,None,:]
            ox=c[:,None]*rel[:,:,0]+s[:,None]*rel[:,:,1]
            oy=-s[:,None]*rel[:,:,0]+c[:,None]*rel[:,:,1]
            hit=np.any((ox>-rear-margin)&(ox<front+margin)&(np.abs(oy)<half_width+margin),axis=1)
            safe&=~(hit&~clear)
        gate_delta=positions-gate
        along=gate_delta@normal
        lateral=gate_delta@across
        right_delta=np.asarray(right)-positions
        right_x=c*right_delta[:,0]+s*right_delta[:,1]
        yaw_error=np.sin(yaw-math.atan2(normal[1],normal[0]))
        aligned=np.abs(lateral)+rear*np.abs(yaw_error)<=available
        arrived=(right_x<=1.)&(along>=-front)&aligned&np.isinf(entry)
        ratio=np.ones(count)
        finite=np.isfinite(previous_right)&(previous_right>1.)&(right_x<=1.)
        ratio[finite]=np.clip((previous_right[finite]-1.)/
            np.maximum(previous_right[finite]-right_x[finite],1e-8),0.,1.)
        entry[arrived]=(step+ratio[arrived])*dt
        previous_right=right_x
        clear|=(along>=rear+margin)&aligned
        if np.all(clear|~safe):break
    return np.where(safe&clear,entry,np.inf)


def optimize_entry_time(left,right,baseline,obstacles,*,speed,initial_steering,
                        start_curvature,wheelbase,max_angle,yaw_gain,steering_rate,
                        lookahead,half_width,margin,preferred=None):
    start=time.perf_counter()
    reference=resample(baseline)
    length=float(np.linalg.norm(np.diff(reference,axis=0),axis=1).sum())
    free=max(0.,math.dist(left,right)*.5-half_width-margin)
    # Search variables: endpoint tangent lengths and position inside the gate.
    # Numeric search limits do not add speed or acceleration limits.
    options=[(a,b,o) for a in (.6,.8,1.,1.2,1.4) for b in (.6,.8,1.,1.2,1.4)
             for o in (-free*.6,0.,free*.6)]
    if preferred is not None and tuple(preferred) not in options:options.insert(0,tuple(preferred))
    paths=[reference]
    parameters=[None]
    kmax=yaw_gain*math.tan(max_angle)/wheelbase
    for a,b,o in options:
        candidate=quintic_path(left,right,length,start_curvature,a,b,o)
        if np.max(np.abs(curvature(candidate)))<=kmax+1e-6:
            paths.append(candidate)
            parameters.append((a,b,o))
    common=dict(speed=speed,initial_steering=initial_steering,wheelbase=wheelbase,
                max_angle=max_angle,yaw_gain=yaw_gain,steering_rate=steering_rate,
                lookahead=lookahead,half_width=half_width,margin=margin)
    # Batch both delay scenarios in one loop to avoid doubling callback latency.
    both=rollout_times(paths+paths,left,right,obstacles,
        delay_steps=np.r_[np.ones(len(paths),int),np.full(len(paths),2,int)],**common)
    one,two=np.split(both,2)
    # Rank by the slower result: the path must work at both 50 and 100 ms delay.
    scores=np.maximum(one,two)
    winner=int(np.argmin(scores))
    baseline_time=float(scores[0])
    best=float(scores[winner])
    accepted=winner!=0 and math.isfinite(best) and (not math.isfinite(baseline_time) or best<baseline_time-.01)
    info=dict(objective='predicted_gate_entry_seconds',candidates=len(paths),
              baseline_seconds=baseline_time if math.isfinite(baseline_time) else None,
              predicted_seconds=best if math.isfinite(best) else None,
              baseline_feasible=math.isfinite(baseline_time),
              candidate_parameters=parameters[winner],accepted=accepted,
              delay_scenarios_ms=[50,100],speed_mps=speed,
              elapsed_ms=(time.perf_counter()-start)*1000,
              status='time_selected' if accepted else 'baseline_retained')
    return OptimizedPath(tuple(map(tuple,paths[winner])) if accepted else (),info)
