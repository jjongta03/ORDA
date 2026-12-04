"""LiDAR virtual centre line; inspired by lane_drive 4175d7b's fitter/controller.

Vehicle coordinates throughout: x forward, y left, metres. Unlike the camera
pipeline this consumes cone points directly. Prediction only associates fresh
returns; it never makes an empty scan drivable or invents an exit signal.
"""
from dataclasses import dataclass
import math
import numpy as np


@dataclass(frozen=True)
class VirtualLane:
    valid: bool = False
    coefficients: tuple = (0., 0., 0.)
    horizon_m: float = 0.
    confidence: float = 0.
    left_count: int = 0
    right_count: int = 0
    residual_m: float = 0.
    width_m: float = 0.
    reason: str = 'uninitialised'

    def y(self, x):
        a,b,c=self.coefficients
        return a+b*x+c*x*x

    def slope(self, x):
        return self.coefficients[1]+2*self.coefficients[2]*x

    def centers(self):
        return tuple((float(x),float(self.y(x))) for x in np.linspace(.5,self.horizon_m,12))

    def steering(self, speed, config):
        # Same error + heading law as lane/controller.py; X_right = -y_left.
        look=min(self.horizon_m, config.cone_lookahead_max_m,
                 config.cone_lookahead_m+config.cone_lookahead_gain_sec*max(0.,speed))
        y=self.y(look); heading=math.atan(self.slope(look))
        z=min(self.horizon_m,max(2.5,max(0.,speed)*.4))
        curvature=2*self.coefficients[2]/(1+self.slope(z)**2)**1.5
        command=-(config.cone_lane_k_e*y+config.cone_lane_k_psi*heading
                  +config.cone_lane_k_ff*curvature)
        return max(-100.,min(100.,command)),look


class VirtualLaneTracker:
    def __init__(self):
        self.reset()

    def reset(self):
        self.state=None; self.P=None; self.stamp=None; self.last_good=None
        self.width=6.; self.horizon=0.
        self.fit=VirtualLane()

    @staticmethod
    def design(x):
        x=np.asarray(x,dtype=float)
        return np.column_stack((np.ones_like(x),x,x*x))

    @staticmethod
    def project(point, state):
        """Closest local normal foot, avoiding pairing staggered cones by x."""
        px,py=point; a,b,c=state
        x=px
        for _ in range(6):
            y=a+b*x+c*x*x; slope=b+2*c*x
            denominator=1+slope*slope+(y-py)*2*c
            if denominator<.2:break
            step=((x-px)+(y-py)*slope)/denominator
            x-=max(-2.,min(2.,step))
        slope=b+2*c*x
        norm=math.hypot(1.,slope)
        normal=(-slope/norm,1/norm)
        y=a+b*x+c*x*x
        signed=(px-x)*normal[0]+(py-y)*normal[1]
        return x,normal,signed

    def update(self, measurement, speed, steering, config):
        stamp=measurement.stamp_ns
        if self.stamp is not None and stamp<=self.stamp:return self.fit
        dt=0. if self.stamp is None else (stamp-self.stamp)/1e9
        self.stamp=stamp
        if (dt>config.sensor_timeout_sec or self.last_good is not None
                and (stamp-self.last_good)/1e9>config.result_timeout_sec):
            self.state=None;self.P=None;self.horizon=0.
        if self.state is not None and dt>0:
            d=max(0.,speed)*dt
            yaw=d*math.tan(-steering*config.cone_max_wheel_angle_rad/100)/config.cone_wheelbase_m
            # Re-express a sampled previous curve in the new vehicle frame.
            x=np.linspace(0.,max(4.,self.horizon),20)
            y=self.design(x)@self.state
            xx=np.cos(yaw)*(x-d)+np.sin(yaw)*y
            yy=-np.sin(yaw)*(x-d)+np.cos(yaw)*y
            self.state=np.linalg.lstsq(self.design(xx),yy,rcond=None)[0]
            F=np.array([[1,d,d*d],[0,1,2*d],[0,0,1.]])
            self.P=F@self.P@F.T+np.diag(np.array([.05,.6,.02])**2*dt)
            self.horizon=max(0.,self.horizon-d)
        if not measurement.scan_valid:
            self.fit=VirtualLane(reason='scan_invalid');return self.fit
        if self.state is None:
            if not measurement.valid or len(measurement.centers)<2:
                self.fit=VirtualLane(reason='need_initial_corridor');return self.fit
            points=np.asarray(measurement.centers)
            H=self.design(points[:,0])
            # A weak curvature prior also makes a two-gate seed well posed.
            self.state=np.linalg.lstsq(np.vstack((H,[0,0,20.])),
                np.r_[points[:,1],0.],rcond=None)[0]
            self.P=np.diag(np.array([1.,.3,.02])**2)
            if measurement.gate_widths:self.width=float(np.median(measurement.gate_widths))
            self.horizon=float(points[-1,0])
        predicted=self.state.copy()
        selected=[]
        for ident,x,y,q in measurement.candidates:
            if q<.55 or not .25<x<min(32.,max(12.,self.horizon+6.)):continue
            foot,normal,distance=self.project((x,y),predicted)
            side=1 if distance>=0 else -1
            if foot<-.5 or abs(abs(distance)-self.width/2)>1.:
                continue
            selected.append((ident,x,y,side,normal,foot))
        left=sum(p[3]>0 for p in selected);right=len(selected)-left
        if min(left,right)<1 or len(selected)<4 or max(p[5] for p in selected)-min(p[5] for p in selected)<3.:
            self.fit=VirtualLane(left_count=left,right_count=right,width_m=self.width,
                                 reason='insufficient_fresh_boundaries')
            return self.fit
        state=predicted.copy()
        for _ in range(3):
            centers=[]
            for _,x,y,side,_,_ in selected:
                _,normal,_=self.project((x,y),state)
                centers.append((x-side*self.width/2*normal[0],y-side*self.width/2*normal[1]))
            points=np.asarray(centers)
            H=self.design(points[:,0])
            residual=points[:,1]-H@state
            weights=np.minimum(1.,.3/np.maximum(abs(residual),1e-6))
            W=np.sqrt(weights)
            state=np.linalg.lstsq(np.vstack((H*W[:,None],[0,0,4.])),
                np.r_[points[:,1]*W,4*predicted[2]],rcond=None)[0]
        residual=points[:,1]-H@state
        rms=float(np.sqrt(np.mean(residual**2)))
        horizon=float(min(32.,max(points[:,0])))
        if not np.all(np.isfinite(state)) or abs(state[2])>.18 or rms>.7 or horizon<3.:
            self.fit=VirtualLane(reason='boundary_fit_rejected',residual_m=rms)
            return self.fit
        # Kalman measurement update, as in lane_fit: measured points correct the
        # motion prediction. Joseph form preserves covariance symmetry/PSD.
        R=np.diag(.08**2/np.maximum(weights,.1))
        K=np.linalg.solve(H@self.P@H.T+R,H@self.P).T
        self.state=predicted+K@(points[:,1]-H@predicted)
        I=np.eye(3)-K@H
        self.P=I@self.P@I.T+K@R@K.T
        self.horizon=horizon
        confidence=min(.95,max(0.,1-rms/.9))
        if confidence>=config.min_confidence:self.last_good=stamp
        self.fit=VirtualLane(confidence>=config.min_confidence,tuple(float(v) for v in self.state),
            horizon,confidence,left,right,rms,self.width,'fresh_boundaries')
        return self.fit
