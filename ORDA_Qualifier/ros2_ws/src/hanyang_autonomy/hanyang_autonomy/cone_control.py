"""Main-side observation validation and local cone-path steering."""
from dataclasses import dataclass, replace
import json
import math

from .protocol import DrivingResult
from .cone_speed import (plan_speed, simulator_speed_plan, pursuit_target, pursuit_curvature,
                         corridor_obstacle_distance, scan_xy, lidar_steering)


@dataclass(frozen=True)
class ConeMeasurement:
    stamp_ns: int
    valid: bool
    confidence: float
    centers: tuple[tuple[float,float], ...]
    scan_valid: bool = False
    candidates: tuple = ()
    boundaries: tuple = ()
    gate_widths: tuple = ()
    lidar_transform: tuple = (0.3, 0.0, 1.0)


def decode_cone_observation(payload):
    if len(payload)>32768:
        raise ValueError('Cone observation exceeds 32 KiB')
    try:
        data=json.loads(payload)
    except (RecursionError,TypeError) as error:
        raise ValueError('Invalid observation JSON') from error
    if not isinstance(data,dict) or data.get('schema')!='orda.cone_observations':
        raise ValueError('Wrong cone observation schema')
    if type(data.get('schema_version')) is not int or data['schema_version']!=1:
        raise ValueError('Unsupported observation version')
    if (data.get('frame_id'),data.get('axes'),data.get('units'))!=('base_link','x_forward_y_left','m'):
        raise ValueError('Cone observations must be vehicle-relative meters')
    stamp=data.get('stamp',{})
    if not isinstance(stamp,dict):
        raise ValueError('Missing sensor stamp')
    sec,ns=stamp.get('sec'),stamp.get('nanosec')
    if type(sec) is not int or type(ns) is not int or not 0<=sec<2**31 or not 0<=ns<10**9:
        raise ValueError('Invalid cone sensor stamp')
    for field in ('valid','corridor_valid'):
        if type(data.get(field)) is not bool:
            raise ValueError(f'{field} must be boolean')
    quality=data.get('confidence')
    if type(quality) not in (int,float) or not math.isfinite(quality) or not 0<=quality<=1:
        raise ValueError('Invalid cone confidence')
    gates=data.get('gates')
    if not isinstance(gates,list) or len(gates)>12:
        raise ValueError('Invalid cone gate list')
    centers=[]
    ids=set()
    for gate in gates:
        if not isinstance(gate,dict):
            raise ValueError('Invalid gate')
        x,y,width=gate.get('x_m'),gate.get('y_m'),gate.get('width_m')
        if any(type(v) not in (int,float) or not math.isfinite(v) for v in (x,y,width)):
            raise ValueError('Nonfinite gate geometry')
        if not 0<x<=35 or abs(y)>35 or not 0<width<=20:
            raise ValueError('Gate geometry is out of bounds')
        if centers and x<=centers[-1][0]:
            raise ValueError('Gates must advance forward')
        left,right=gate.get('left_id'),gate.get('right_id')
        if any(type(v) is not int or v<0 for v in (left,right)) or left==right:
            raise ValueError('Invalid gate IDs')
        if left in ids or right in ids:
            raise ValueError('A cone cannot be reused across gates')
        ids.update((left,right))
        centers.append((float(x),float(y)))
    usable=data['valid'] and data['corridor_valid']
    if data['corridor_valid'] and (not data['valid'] or len(centers)<2):
        raise ValueError('A usable corridor needs two supported gates')
    candidates=[]
    raw_candidates=data.get('candidates',[])
    if not isinstance(raw_candidates,list) or len(raw_candidates)>80:
        raise ValueError('Invalid cone candidates')
    lookup={}
    for item in raw_candidates:
        if not isinstance(item,dict):raise ValueError('Invalid candidate record')
        ident=item.get('id');x=item.get('x_m');y=item.get('y_m');q=item.get('quality')
        if type(ident) is not int or ident<0 or ident in lookup:
            raise ValueError('Invalid candidate ID')
        if any(type(v) not in (int,float) or not math.isfinite(v) for v in (x,y,q)) or not 0<=q<=1 or abs(x)>35 or abs(y)>35:
            raise ValueError('Invalid candidate geometry')
        lookup[ident]=(float(x),float(y));candidates.append((ident,float(x),float(y),float(q)))
    boundaries=tuple((lookup[g['left_id']],lookup[g['right_id']]) for g in gates
                     if g['left_id'] in lookup and g['right_id'] in lookup)
    transform=data.get('sensor_transform',{})
    if not isinstance(transform,dict):raise ValueError('Invalid sensor transform')
    offsets=(transform.get('forward_offset_m',.3),transform.get('left_offset_m',0.),transform.get('angle_sign',1.))
    if (any(type(v) not in (int,float) or not math.isfinite(v) for v in offsets)
            or abs(offsets[0])>5 or abs(offsets[1])>5 or offsets[2] not in (-1.,1.)):
        raise ValueError('Invalid sensor transform')
    return ConeMeasurement(sec*10**9+ns,usable,float(quality),tuple(centers),
                           data['valid'],tuple(candidates),boundaries,
                           tuple(float(g['width_m']) for g in gates),offsets)


def pursuit_command(centers,lookahead_m,wheelbase_m,max_wheel_angle_rad):
    """Pure pursuit in the declared vehicle frame; positive-left becomes negative command."""
    if not centers:
        return 0.0
    target=centers[-1]
    for previous,current in zip(centers,centers[1:]):
        if previous[0]<=lookahead_m<=current[0]:
            t=(lookahead_m-previous[0])/(current[0]-previous[0])
            target=(lookahead_m,previous[1]+t*(current[1]-previous[1]))
            break
    if lookahead_m<centers[0][0]:
        target=centers[0]
    x,y=target
    angle=math.atan2(2*wheelbase_m*y,x*x+y*y)
    return max(-100.,min(100.,-100*angle/max_wheel_angle_rad))


class MainConeController:
    def __init__(self,config):
        self.config=config
        self.measurement=None
        self.received_at=None
        self.invalid=False
        self.consecutive_valid=0
        self.speed_plan=None
        self.virtual_lane=None
        if config.cone_virtual_lane_enabled:
            from .cone_virtual_lane import VirtualLaneTracker
            self.virtual_lane=VirtualLaneTracker()
        self.raw_measurement=None
        self.clear_free=None
        self.clear_margin=None
        self.lidar_command=None

    def update(self,payload,now,sensor_stamp_ns,speed_mps=0.,steering=0.):
        value=decode_cone_observation(payload)
        if sensor_stamp_ns is None:
            return False
        if (value.stamp_ns-sensor_stamp_ns)/1e9>self.config.future_stamp_tolerance_sec:
            raise ValueError('Cone observation is ahead of sensor time')
        if self.measurement and value.stamp_ns<=self.measurement.stamp_ns:
            return False
        self.raw_measurement=value
        if self.virtual_lane is not None:
            fit=self.virtual_lane.update(value,speed_mps,steering,self.config)
            value=replace(value,valid=fit.valid,confidence=fit.confidence,
                          centers=fit.centers() if fit.valid else ())
        self.measurement=value
        self.received_at=now
        self.invalid=False
        self.consecutive_valid=(self.consecutive_valid+1 if value.valid
                                and value.confidence>=self.config.min_confidence else 0)
        return True

    def invalidate(self):
        self.invalid=True
        self.consecutive_valid=0
        if self.virtual_lane is not None:self.virtual_lane.reset()

    def problem(self,now,sensor_stamp_ns):
        if self.invalid:
            return 'cone_observation_invalid'
        value=self.measurement
        if value is None:
            return 'cone_observation_missing'
        if now-self.received_at>self.config.result_timeout_sec:
            return 'cone_observation_timeout'
        if sensor_stamp_ns is None:
            return 'sensor_stamp_missing'
        age=(sensor_stamp_ns-value.stamp_ns)/1e9
        if not -self.config.future_stamp_tolerance_sec<=age<=self.config.result_max_sensor_age_sec:
            return 'cone_observation_sensor_stamp_stale_or_future'
        if not value.valid:
            return 'cone_corridor_missing'
        if value.confidence<self.config.min_confidence:
            return 'cone_observation_low_confidence'
        return ''

    def driving_result(self,now,sensor_stamp_ns,speed_mps=0.0,scan=None):
        value=self.measurement
        self.speed_plan=None
        if value is None:
            return None
        good=not self.problem(now,sensor_stamp_ns)
        speed_limit=None
        target_centers=value.centers
        self.lidar_command=None
        if good and (self.config.cone_adaptive_enabled or self.config.cone_use_simulator_dynamics):
            age=max(0.,now-self.received_at,(sensor_stamp_ns-value.stamp_ns)/1e9)
            obstacle=corridor_obstacle_distance(scan,value.centers,
                self.config.cone_vehicle_half_width_m+self.config.cone_boundary_margin_m,value.lidar_transform)
            self.speed_plan=(simulator_speed_plan(value,self.config,speed_mps,obstacle)
                if self.config.cone_use_simulator_dynamics else plan_speed(value,self.config,speed_mps,age,obstacle))
            target_centers=(pursuit_target(value.centers,self.speed_plan.lookahead_m),)
            c=self.config
            if c.cone_clear_path_enabled and not c.cone_use_simulator_dynamics and scan is not None:
                points=scan_xy(scan,value.lidar_transform,c.cone_clear_max_range_m)
                pursuit=pursuit_command(target_centers,c.cone_lookahead_m,c.cone_wheelbase_m,
                                        c.cone_max_wheel_angle_rad)
                self.lidar_command,k,self.clear_margin,self.clear_free=lidar_steering(
                    points,pursuit,c,speed_mps)
                # Speed: free distance along the chosen arc; lateral limit from its driven curvature.
                L=max(1.0,c.cone_lookahead_m)
                target=(L,k*L*L/2.0)
                self.speed_plan=plan_speed(value,c,speed_mps,age,obstacle,free_m=self.clear_free,
                                           steer_target=target)
            speed_limit=self.speed_plan.speed_limit_mps
        if good and self.lidar_command is not None:
            steering=self.lidar_command
        else:
            steering=pursuit_command(target_centers,self.config.cone_lookahead_m,
                                     self.config.cone_wheelbase_m,self.config.cone_max_wheel_angle_rad) if good else 0.
        if good and self.virtual_lane is not None:
            steering,_=self.virtual_lane.fit.steering(speed_mps,self.config)
        return DrivingResult(value.stamp_ns,good,steering,value.confidence if good else 0.,
                             speed_limit_mps=speed_limit,active=good,completed=False)


def front_clearance(scan):
    if scan is None:
        return math.inf
    values=[r for i,r in enumerate(scan.ranges)
            if math.isfinite(r) and scan.range_min<=r<=scan.range_max
            and abs(scan.angle_min+i*scan.angle_increment)<=math.radians(10)]
    return min(values,default=math.inf)
