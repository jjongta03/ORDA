"""Local arc seed and constrained minimum-curvature entry path (NumPy only).

The racing-line radius formula is an INITIAL sharp-corner/constant-width model,
not an assertion that the observed cone funnel is a circular track. A projected
Gauss-Newton search then minimizes squared curvature within a bounded tube,
with fixed endpoint headings, measured-return clearance and steering bounds.
No speed/acceleration policy lives here. A feasible local solution is not a
global minimum-time guarantee.
"""
from dataclasses import dataclass
import math
import time

import numpy as np


def racing_radius(inner, outer, angle):
    if not (math.isfinite(inner) and math.isfinite(outer) and math.isfinite(angle)
            and 0.0 <= inner < outer and 0.0 < angle <= math.pi):
        raise ValueError('Invalid corner radii/angle')
    return inner+(outer-inner)/(1.0-math.cos(angle/2.0))


def resample(points, count=25):
    points = np.asarray(points, dtype=float)
    ds = np.linalg.norm(np.diff(points, axis=0), axis=1)
    s = np.r_[0.0, np.cumsum(ds)]
    keep = np.r_[True, ds>1e-7]
    points, s = points[keep], s[keep]
    if len(points)<2 or s[-1]<1.0:
        raise ValueError('Path too short')
    at = np.linspace(0.,s[-1],count)
    return np.column_stack([np.interp(at,s,points[:,i]) for i in (0,1)])


def arc_seed(left, right, clearance):
    left,right = np.asarray(left,float),np.asarray(right,float)
    gate=(left+right)*.5
    across=left-right
    width=float(np.linalg.norm(across))
    if width<=2*clearance or gate[0]<2.0:
        return None,dict(reason='gate_too_narrow_or_close')
    direction=np.array([across[1],-across[0]])/width
    if float(direction@gate)<0:direction=-direction
    angle=math.atan2(direction[1],direction[0])
    if not .2<angle<2.2 or gate[1]<=0:
        return None,dict(reason='not_a_left_corner')
    # A sharp virtual inner corner (Ri=0), usable gate width after vehicle and
    # clearance shrink. This assumption is explicit: no unobserved inner radius
    # is invented. Current pose/exit heading further bound the usable radius.
    usable=width-2*clearance
    formula=racing_radius(0.,usable,angle)
    radius_y=gate[1]/(1-math.cos(angle))
    radius_x=(gate[0]-gate[1]/math.tan(angle))/math.tan(angle/2)
    radius=min(formula,radius_y,radius_x)
    info=dict(model='sharp_virtual_corner',inner_radius=0.,usable_width=usable,
              angle_rad=angle,formula_radius=formula,radius=radius)
    if not math.isfinite(radius) or radius<=0:
        return None,dict(info,reason='current_pose_incompatible')
    tail=max(0.,(gate[1]-radius*(1-math.cos(angle)))/math.sin(angle))
    lead=gate[0]-tail*math.cos(angle)-radius*math.sin(angle)
    if lead<-.001:return None,dict(info,reason='turn_starts_behind_vehicle')
    lead=max(0.,lead)
    points=[(0.,0.)]
    if lead>.001:points.extend((float(x),0.) for x in np.linspace(0.,lead,6)[1:])
    points.extend((lead+radius*math.sin(a),radius*(1-math.cos(a)))
                  for a in np.linspace(0.,angle,41)[1:])
    if tail>.001:
        end=np.asarray(points[-1])
        points.extend(tuple(end+direction*d) for d in np.linspace(0.,tail,6)[1:])
    points[-1]=tuple(gate)
    return resample(points),dict(info,reason='arc_seed')


def curvature(points):
    """Signed circumcircle curvature; accepts a batch (..., N, 2)."""
    a=points[...,1:-1,:]-points[...,:-2,:]
    b=points[...,2:,:]-points[...,1:-1,:]
    cross=a[...,0]*b[...,1]-a[...,1]*b[...,0]
    denominator=np.linalg.norm(a,axis=-1)*np.linalg.norm(b,axis=-1)*np.linalg.norm(a+b,axis=-1)
    return 2*cross/np.maximum(denominator,1e-8)


def clearance_to_returns(path, obstacles):
    if len(obstacles)==0:return math.inf
    a,b=path[:-1],path[1:]
    ab=b-a
    rel=obstacles[:,None,:]-a[None,:,:]
    t=np.clip(np.sum(rel*ab[None,:,:],axis=-1)/np.maximum(np.sum(ab*ab,axis=-1),1e-9),0.,1.)
    distances=np.linalg.norm(rel-t[...,None]*ab[None,:,:],axis=-1)
    return float(distances.min())


def smooth_arc_endpoints(arc,left,right,start_curvature):
    """Quintic Hermite connection using arc length, measured headings and curvature.

    A pure circle still has nonzero curvature at the gate. Releasing that curve
    directly to the cone controller can over-rotate the car. Match the applied
    initial curvature and a straight, gate-normal terminal tangent instead.
    """
    gate=(np.asarray(left)+np.asarray(right))*.5
    across=np.asarray(left)-np.asarray(right)
    direction=np.array([across[1],-across[0]])/np.linalg.norm(across)
    if direction@gate<0:direction=-direction
    length=float(np.linalg.norm(np.diff(arc,axis=0),axis=1).sum())
    d0=np.array([length,0.])
    d1=direction*length
    a2=np.array([0.,.5*start_curvature*length*length])
    b0,b1,b2=gate-d0-a2,d1-d0-2*a2,-2*a2
    coefficients=np.array([np.zeros(2),d0,a2,
        10*b0-4*b1+.5*b2,-15*b0+7*b1-b2,6*b0-3*b1+.5*b2])
    t=np.linspace(0.,1.,101)
    return resample(np.column_stack([t**i for i in range(6)])@coefficients)


@dataclass
class OptimizedPath:
    points: tuple
    diagnostics: dict


def optimize_entry(left,right,legacy,obstacles,*,half_width,margin,max_curvature,
                   start_curvature=0.0,iterations=8,budget_ms=5.0):
    start=time.perf_counter()
    clearance=half_width+margin
    obstacles=np.asarray(obstacles,dtype=float).reshape(-1,2)
    obstacles=obstacles[np.isfinite(obstacles).all(axis=1)]
    reference,info=arc_seed(left,right,clearance)
    if reference is None:
        reference=resample(legacy)
        info['seed']='legacy'
    else:
        reference=smooth_arc_endpoints(reference,left,right,start_curvature)
        info.update(seed='arc_formula',smoothing='quintic_curvature_endpoints')
    def feasible(path):
        return (np.isfinite(path).all() and np.max(np.abs(curvature(path)))<=max_curvature+1e-6
                and clearance_to_returns(path,obstacles)>=clearance-1e-6)
    if not feasible(reference):
        alternative=resample(legacy)
        if feasible(alternative):
            reference=alternative
            info['seed']='legacy_feasible'
        else:
            return OptimizedPath((),dict(info,status='infeasible_seed',
                elapsed_ms=(time.perf_counter()-start)*1000))
    tangent=np.gradient(reference,axis=0)
    tangent/=np.maximum(np.linalg.norm(tangent,axis=1)[:,None],1e-8)
    normals=np.column_stack([-tangent[:,1],tangent[:,0]])
    variables=np.arange(3,len(reference)-3) # preserve endpoint heading/curvature
    tube=max(0.,min(1.0,(math.dist(left,right)-2*clearance)*.5))
    alpha=np.zeros(len(variables))
    offsets=np.zeros((len(variables),len(reference),2))
    offsets[np.arange(len(variables)),variables]=normals[variables]
    weights=np.sqrt((np.linalg.norm(np.diff(reference,axis=0),axis=1)[:-1]
                     +np.linalg.norm(np.diff(reference,axis=0),axis=1)[1:])*.5)
    def residual(path):return curvature(path)*weights
    path=reference.copy()
    initial=float(np.sum(residual(path)**2))
    cost=initial
    accepted=0
    for iteration in range(iterations):
        if (time.perf_counter()-start)*1000>=budget_ms:break
        residual0=residual(path)
        eps=1e-3
        jacobian=((residual(path[None,:,:]+eps*offsets)-residual0[None,:])/eps).T
        h=jacobian.T@jacobian+1e-6*np.eye(len(alpha))
        try:step=np.linalg.solve(h,-jacobian.T@residual0)
        except np.linalg.LinAlgError:break
        improved=False
        for scale in (1.,.5,.25,.125,.0625):
            candidate_alpha=np.clip(alpha+scale*step,-tube,tube)
            candidate=reference+np.sum(candidate_alpha[:,None,None]*offsets,axis=0)
            candidate_cost=float(np.sum(residual(candidate)**2))
            if candidate_cost<cost-1e-10 and feasible(candidate):
                path,alpha,cost=candidate,candidate_alpha,candidate_cost
                accepted+=1
                improved=True
                break
        if not improved:break
    info.update(status='feasible',objective_before=initial,objective_after=cost,
                accepted_iterations=accepted,tube_half_width=tube,
                minimum_return_clearance=clearance_to_returns(path,obstacles),
                peak_curvature=float(np.max(np.abs(curvature(path)))),
                elapsed_ms=(time.perf_counter()-start)*1000)
    return OptimizedPath(tuple(map(tuple,path)),info)
