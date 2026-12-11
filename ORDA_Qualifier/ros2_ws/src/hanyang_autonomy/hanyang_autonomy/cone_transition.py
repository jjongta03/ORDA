"""Measured cone-tail continuation and asphalt-entry handoff to the main.

No map, simulator pose, lap or prerecorded route. Motion prediction is used only
for matching fresh cone returns, never to drive an unobserved missing corridor.
"""
import math
from .cone_control import pursuit_command
from .road_detection import decode_road,road_target
from .protocol import DrivingResult, SIM_FORWARD_SPEED_MPS
from .cone_speed import braking_speed, corridor_obstacle_distance

def midpoint(pair):return tuple((a+b)/2 for a,b in zip(*pair))

def normal(pair):
    left,right=pair
    x,y=left[1]-right[1],right[0]-left[0]
    length=math.hypot(x,y)
    return x/length,y/length

def transform(point,distance,yaw):
    x,y=point[0]-distance,point[1]
    c,s=math.cos(yaw),math.sin(yaw)
    return c*x+s*y,-s*x+c*y

def bezier_target(road,heading,lookahead=2.8):
    distance=math.hypot(*road.center)
    end,tangent=road_target(road,heading,ahead_m=max(4.,min(10.,distance*.8)))
    p1=(2.*heading[0],2.*heading[1])
    handle=max(2.,min(5.,distance*.45))
    p2=(end[0]-tangent[0]*handle,end[1]-tangent[1]*handle)
    previous=(0.,0.);length=0.
    for i in range(1,51):
        t=i/50;s=1-t
        point=(3*s*s*t*p1[0]+3*s*t*t*p2[0]+t**3*end[0],
               3*s*s*t*p1[1]+3*s*t*t*p2[1]+t**3*end[1])
        length+=math.dist(previous,point)
        if length>=lookahead:return point
        previous=point
    return end

def merge_steering(road,heading,config):
    _,(tx,ty)=road_target(road,heading)
    angle=math.atan2(ty,tx)
    # Tangential circular capture of the observed lane: D=R*(1-cos(angle)).
    # This starts the turn early enough to align within the road width instead
    # of aiming straight across the road and turning near its far edge.
    distance=ty*road.center[0]-tx*road.center[1]+1.2
    if abs(angle)>math.radians(25) and distance*angle>0 and abs(distance)>.2:
        curvature=(1-math.cos(angle))/distance
        return max(-100.,min(100.,-100*config.cone_merge_steering_gain*math.atan(config.cone_wheelbase_m*curvature)/config.cone_max_wheel_angle_rad))
    target=bezier_target(road,heading)
    if target[0]<=.2:return None
    return pursuit_command((target,),2.8,config.cone_wheelbase_m,config.cone_max_wheel_angle_rad)

class ConeTransition:
    def __init__(self,config):
        self.config=config
        self.active=False;self.phase='TRACK';self.completed=False
        self.pair=None;self.pair_seen_at=None;self.stamp_ns=None
        self.measurement=None;self.road=None;self.road_at=None
        self.road_streak=0;self.aligned_streak=0;self.heading=(1.,0.)
        self.last_tick=None;self.distance=0.;self.tail_distance=0.;self.merge_distance=0.
        self.merge_at=None;self.full_seen=False;self.current_pair=False
        self.reason='cone_tracking';self.failed=False
        self.road_direction=None
        self.entry_distance=None;self.gate_clear_distance=3.

    def activate(self,now):
        self.active=True;self.last_tick=now
        self.distance=self.tail_distance=self.merge_distance=0.
        self.failed=False;self.completed=False;self.phase='TRACK'
        self.merge_at=None;self.entry_distance=None;self.road_direction=None
        self.road_streak=self.aligned_streak=0;self.reason='cone_tracking'
        self.full_seen=bool(self.measurement and self.measurement.valid and self.measurement.boundaries)
        self.current_pair=self.full_seen
        self.pair=self.measurement.boundaries[-1] if self.full_seen else None
        if self.pair:self.heading=normal(self.pair)

    def disarm(self):
        self.active=False;self.last_tick=None

    def observe_road(self,payload,now,sensor_stamp_ns):
        value=decode_road(payload)
        if sensor_stamp_ns is None or (value.stamp_ns-sensor_stamp_ns)/1e9>self.config.future_stamp_tolerance_sec:
            raise ValueError('Road stamp is ahead of sensors')
        if self.road and value.stamp_ns<=self.road.stamp_ns:return
        consecutive=(self.road_at is not None and 0<=now-self.road_at<=self.config.result_timeout_sec
                     and 0<(value.stamp_ns-self.road.stamp_ns)/1e9<=self.config.result_max_sensor_age_sec)
        self.road_streak=(self.road_streak+1 if consecutive else 1) if value.valid and value.confidence>=self.config.min_confidence else 0
        self.aligned_streak=(self.aligned_streak+1 if consecutive else 1) if value.valid and value.aligned else 0
        self.road=value;self.road_at=now
        if self.phase=='MERGE' and value.valid and self.road_direction is not None:
            tx,ty=value.tangent
            dot=tx*self.road_direction[0]+ty*self.road_direction[1]
            if abs(dot)<math.cos(math.radians(40)):
                self.road_streak=self.aligned_streak=0
            else:
                self.road_direction=(tx,ty) if dot>=0 else (-tx,-ty)

    def observe(self,value,now,speed,steering):
        if self.stamp_ns is not None and value.stamp_ns<=self.stamp_ns:return
        dt=0. if self.stamp_ns is None else (value.stamp_ns-self.stamp_ns)/1e9
        if 0<dt<=self.config.sensor_timeout_sec and self.active:
            distance=max(0.,speed)*dt
            yaw=distance*math.tan(-steering*self.config.cone_max_wheel_angle_rad/100)/self.config.cone_wheelbase_m
            if self.pair:self.pair=tuple(transform(p,distance,yaw) for p in self.pair)
            self.heading=transform(self.heading,0.,yaw)
        elif dt>self.config.sensor_timeout_sec:
            self.pair=None
        self.stamp_ns=value.stamp_ns;self.measurement=value;self.current_pair=False
        if not value.scan_valid:return
        if self.phase in ('MERGE','HANDOFF'):return
        if value.valid and value.boundaries:
            self.pair=value.boundaries[-1];self.pair_seen_at=now
            self.current_pair=True;self.full_seen=True;self.heading=normal(self.pair)
            self.phase='TRACK';self.tail_distance=0.
            return
        if not self.active or not self.full_seen or self.pair is None:return
        chosen=[];used=set()
        for predicted in self.pair:
            choices=[c for c in value.candidates if c[0] not in used and c[3]>=.65
                     and math.hypot(c[1]-predicted[0],c[2]-predicted[1])<.85]
            if not choices:break
            best=min(choices,key=lambda c:math.hypot(c[1]-predicted[0],c[2]-predicted[1]))
            chosen.append((best[1],best[2]));used.add(best[0])
        if len(chosen)==2 and abs(math.dist(*chosen)-math.dist(*self.pair))<.8:
            self.pair=tuple(chosen);self.pair_seen_at=now;self.current_pair=True
            self.heading=normal(self.pair);self.phase='TAIL'

    def road_fresh(self,now,sensor_stamp_ns):
        return bool(self.road and self.road.valid and self.road_at is not None
                    and 0<=now-self.road_at<=self.config.result_timeout_sec
                    and sensor_stamp_ns is not None
                    and -self.config.future_stamp_tolerance_sec<=(sensor_stamp_ns-self.road.stamp_ns)/1e9<=self.config.result_max_sensor_age_sec)

    def exit_speed_limit(self,steering,speed,now,sensor_stamp_ns,scan=None):
        c=self.config
        if c.cone_use_simulator_dynamics:
            curvature=math.tan(-steering*c.cone_max_wheel_angle_rad/100)/c.cone_wheelbase_m
            horizon=(math.hypot(*self.road.center) if self.phase=='MERGE' and self.road
                     else max(0.,midpoint(self.pair)[0]) if self.pair else 0.)
            points=[]
            for i in range(1,25):
                s=min(12.,max(1.,horizon))*i/24
                points.append((math.sin(curvature*s)/curvature,(1-math.cos(curvature*s))/curvature)
                              if abs(curvature)>1e-6 else (s,0.))
            transform=self.measurement.lidar_transform if self.measurement else (.3,0.,1.)
            obstacle=corridor_obstacle_distance(scan,points,
                c.cone_vehicle_half_width_m+c.cone_boundary_margin_m,transform)
            return 0. if obstacle<=c.cone_test_stop_distance_m else SIM_FORWARD_SPEED_MPS
        if not c.cone_adaptive_enabled:return c.cone_tail_speed_mps
        limit=c.cone_merge_speed_mps if self.phase=='MERGE' else c.cone_tail_speed_mps
        curvature=math.tan(-steering*c.cone_max_wheel_angle_rad/100)/c.cone_wheelbase_m
        if abs(curvature)>1e-6:
            limit=min(limit,math.sqrt(c.cone_lateral_accel_mps2/abs(curvature)))
        stamp=self.road.stamp_ns if self.phase=='MERGE' and self.road else self.measurement.stamp_ns
        age=max(0.,(sensor_stamp_ns-stamp)/1e9)
        reserve=c.cone_horizon_margin_m+max(0.,speed)*age
        horizon=(math.hypot(*self.road.center) if self.phase=='MERGE' and self.road
                 else max(0.,midpoint(self.pair)[0]) if self.pair else 0.)
        limit=min(limit,braking_speed(horizon-reserve,0.,c.cone_braking_mps2,c.cone_reaction_time_sec))
        # Check the commanded local arc against raw returns as well as the
        # fresh cone/road observations. This is a stop bound, not a free-space map.
        points=[]
        for i in range(1,25):
            s=min(12.,max(1.,horizon))*i/24
            points.append((math.sin(curvature*s)/curvature,(1-math.cos(curvature*s))/curvature)
                          if abs(curvature)>1e-6 else (s,0.))
        transform=self.measurement.lidar_transform if self.measurement else (.3,0.,1.)
        obstacle=corridor_obstacle_distance(scan,points,
                    c.cone_vehicle_half_width_m+c.cone_boundary_margin_m,transform)
        if math.isfinite(obstacle):
            limit=min(limit,braking_speed(obstacle-reserve,0.,c.cone_braking_mps2,c.cone_reaction_time_sec))
        if self.phase=='MERGE' and self.entry_distance is not None:
            remaining=max(0.,c.cone_road_entry_clearance_m-(self.merge_distance-self.entry_distance))
            limit=min(limit,max(c.cone_handoff_speed_mps,
                braking_speed(remaining,c.cone_handoff_speed_mps,c.cone_braking_mps2,c.cone_reaction_time_sec)))
        return limit

    def step(self,now,sensor_stamp_ns,speed,scan=None):
        if not self.active or self.failed:return None
        dt=0. if self.last_tick is None else max(0.,min(.15,now-self.last_tick))
        self.last_tick=now;distance=max(0.,speed)*dt;self.distance+=distance
        if self.phase=='TAIL':self.tail_distance+=distance
        if self.phase=='MERGE':self.merge_distance+=distance
        if self.phase=='HANDOFF':
            return DrivingResult(self.road.stamp_ns,True,0.,self.road.confidence,active=False,completed=True)
        if (self.measurement is None or not self.measurement.scan_valid or sensor_stamp_ns is None
                or not -self.config.future_stamp_tolerance_sec<=(sensor_stamp_ns-self.measurement.stamp_ns)/1e9<=self.config.result_max_sensor_age_sec):
            self.reason='cone_scan_unavailable';return None
        fresh=self.road_fresh(now,sensor_stamp_ns)
        if self.phase=='TAIL' and self.pair and self.pair_seen_at is not None:
            x,y=midpoint(self.pair)
            # The final observed cross-section must approach the vehicle. Seeing
            # a road across the field, or merely losing cones, cannot finish it.
            if (self.distance>=self.config.cone_exit_min_distance_m and x<self.config.cone_exit_turn_lead_m and abs(y)<1.8
                    and now-self.pair_seen_at<=.35 and fresh and self.road_streak>=5
                    and 2<math.hypot(*self.road.center)<18):
                self.phase='MERGE';self.merge_at=now;self.merge_distance=0.
                self.road_direction=road_target(self.road,self.heading)[1]
                self.gate_clear_distance=max(3.,x+2.)
        if self.phase=='MERGE':
            if (now-self.merge_at>self.config.cone_merge_timeout_sec
                    or self.merge_distance>self.config.cone_merge_max_distance_m):
                self.failed=True;self.reason='cone_merge_budget_exceeded';return None
            if not fresh or self.road_streak<3:
                self.reason='cone_merge_road_missing';return None
            if self.road.near_road_fraction>.7 and self.road_streak>=5:
                if self.entry_distance is None:self.entry_distance=self.merge_distance
            else:self.entry_distance=None
            # The front camera's lowest ground pixels are ~3.4m ahead of the
            # vehicle reference. Seeing asphalt there alone is not yet entry.
            # Require measured advance past that observed near-road region and
            # clearance of the final cone cross-section before handing off.
            if (self.entry_distance is not None
                    and self.merge_distance-self.entry_distance>=self.config.cone_road_entry_clearance_m
                    and self.merge_distance>=self.gate_clear_distance):
                self.phase='HANDOFF';self.completed=True;self.reason='cone_asphalt_entry_confirmed'
                return DrivingResult(self.road.stamp_ns,True,0.,self.road.confidence,active=False,completed=True)
            steering=merge_steering(self.road,self.road_direction or self.heading,self.config)
            if steering is None:self.reason='cone_merge_target_behind';return None
            self.reason='cone_exit_merge'
            return DrivingResult(self.road.stamp_ns,True,steering,self.road.confidence,
                                 speed_limit_mps=self.exit_speed_limit(steering,speed,now,sensor_stamp_ns,scan),active=True)
        value=self.measurement
        if (self.phase=='TAIL' and self.current_pair and self.pair_seen_at is not None
                and now-self.pair_seen_at<=.3 and value is not None
                and sensor_stamp_ns is not None and 0<=(sensor_stamp_ns-value.stamp_ns)/1e9<=self.config.result_max_sensor_age_sec):
            if self.tail_distance>self.config.cone_tail_max_distance_m:
                self.reason='cone_tail_budget_exceeded';return None
            x,y=midpoint(self.pair);tx,ty=self.heading
            if tx<=.2:self.reason='cone_tail_heading_invalid';return None
            ahead=max(0.,(self.config.cone_lookahead_m-x)/tx)
            target=(x+tx*ahead,y+ty*ahead)
            steering=pursuit_command((target,),self.config.cone_lookahead_m,self.config.cone_wheelbase_m,self.config.cone_max_wheel_angle_rad)
            self.reason='cone_tail_fresh_pair'
            return DrivingResult(value.stamp_ns,True,steering,.65,
                                 speed_limit_mps=self.exit_speed_limit(steering,speed,now,sensor_stamp_ns,scan),active=True)
        self.reason='cone_tracking' if value and value.valid else 'cone_corridor_missing'
        return None
