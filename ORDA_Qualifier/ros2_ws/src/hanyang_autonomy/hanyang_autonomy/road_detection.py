"""Camera-only road evidence. Camera calibration comes from the supplied rulebook."""
from dataclasses import dataclass,asdict
import json,math
import cv2
import numpy as np

ROAD_TOPIC='/autonomy/cone/road_entry_observations'

def ground_points(xs,ys):
    focal=180/math.tan(math.radians(62)/2)
    forward=1.35+1.18*focal/(ys-180)
    left=-(xs-320)*1.18/(ys-180)
    keep=(forward<24)&(abs(left)<18)
    return np.column_stack((forward[keep],left[keep]))

def edge_line(hsv,supported):
    white=((hsv[:,:,1]<65)&(hsv[:,:,2]>150)&supported).astype(np.uint8)
    white[:190]=0
    count,labels,stats,_=cv2.connectedComponentsWithStats(white,8)
    best=None
    for label in range(1,count):
        if stats[label,cv2.CC_STAT_AREA]<25 or max(stats[label,cv2.CC_STAT_WIDTH],stats[label,cv2.CC_STAT_HEIGHT])<50:continue
        ys,xs=np.nonzero(labels==label);pts=ground_points(xs,ys)
        if len(pts)<12:continue
        center=np.mean(pts,axis=0);_,vectors=np.linalg.eigh(np.cov((pts-center).T));tangent=vectors[:,-1]
        normal=np.array([-tangent[1],tangent[0]])
        error=float(np.sqrt(np.mean(((pts-center)@normal)**2)))
        span=float(np.ptp((pts-center)@tangent))
        if span<2. or error>.4:continue
        score=span/(.1+error)
        if tangent[0]<0:tangent=-tangent
        center=center-tangent*float(center@tangent)
        if best is None or score>best[0]:best=(score,center,tangent)
    return None if best is None else best[1:]

def edge_tangent(hsv,supported):
    edge=edge_line(hsv,supported)
    return None if edge is None else edge[1]

@dataclass(frozen=True)
class RoadObservation:
    stamp_ns:int
    valid:bool=False
    confidence:float=0.
    center:tuple=(0.,0.)
    tangent:tuple=(1.,0.)
    near_road_fraction:float=0.
    aligned:bool=False
    reason:str='no_markings'

def detect_road(rgb,stamp_ns):
    if rgb.shape!=(360,640,3) or rgb.dtype!=np.uint8:
        return RoadObservation(stamp_ns,reason='invalid_image')
    hsv=cv2.cvtColor(rgb,cv2.COLOR_RGB2HSV)
    # Asphalt support prevents distant yellow cars/windows from becoming lanes.
    road=(hsv[:,:,1]<75)&(hsv[:,:,2]<105)
    near=float(np.mean(road[300:350,230:410]))
    supported=cv2.dilate(road.astype(np.uint8),np.ones((9,9),np.uint8))>0
    mask=((hsv[:,:,0]>=17)&(hsv[:,:,0]<=40)&(hsv[:,:,1]>130)&(hsv[:,:,2]>120)&supported)
    mask[:190]=False
    ys,xs=np.nonzero(mask)
    if len(xs)<12:return RoadObservation(stamp_ns,near_road_fraction=near)
    pts=ground_points(xs,ys)
    if len(pts)<12:return RoadObservation(stamp_ns,near_road_fraction=near)
    # Equalize the contribution of large nearby dashed markings.
    pts=np.unique(np.round(pts/.12).astype(int),axis=0)*.12
    if len(pts)<8:return RoadObservation(stamp_ns,near_road_fraction=near)
    center=np.mean(pts,axis=0)
    for _ in range(3):
        cov=np.cov((pts-center).T)
        _,vectors=np.linalg.eigh(cov);tangent=vectors[:,-1]
        normal=np.array([-tangent[1],tangent[0]])
        residual=abs((pts-center)@normal)
        selected=residual<max(.35,float(np.quantile(residual,.8)))
        if sum(selected)<8:break
        pts=pts[selected];center=np.mean(pts,axis=0)
    if tangent[0]<0:tangent=-tangent
    span=float(np.ptp((pts-center)@tangent))
    error=float(np.sqrt(np.mean(((pts-center)@normal)**2)))
    reason='road_markings'
    if span<1.5 or error>.8:
        # A clipped dash still anchors the lane position. A separately observed
        # continuous white road edge supplies its direction; no lane is invented
        # from asphalt color or from a past camera frame alone.
        edge=edge_tangent(hsv,supported)
        if edge is None:return RoadObservation(stamp_ns,near_road_fraction=near,reason='inconsistent_markings')
        tangent=edge if edge[0]>=0 else -edge
        normal=np.array([-tangent[1],tangent[0]])
        center=np.mean(pts,axis=0)
        error=float(np.sqrt(np.mean(((pts-center)@normal)**2)))
        if error>.4:return RoadObservation(stamp_ns,near_road_fraction=near,reason='inconsistent_edge_and_marking')
        reason='road_edge_with_marking'
    # Closest point on the fitted center marking, in the current vehicle frame.
    center=center-tangent*float(center@tangent)
    aligned=bool(abs(math.atan2(tangent[1],tangent[0]))<math.radians(20)
                 and np.linalg.norm(center)<3.3 and near>.5)
    confidence=min(.95,max(.5,.9-error*.4))
    return RoadObservation(stamp_ns,True,confidence,tuple(map(float,center)),
                           tuple(map(float,tangent)),near,aligned,reason)

def road_payload(value):
    d=asdict(value);stamp=d.pop('stamp_ns')
    d.update(schema='orda.road_observations',schema_version=1,frame_id='base_link',
             axes='x_forward_y_left',units='m',stamp={'sec':stamp//10**9,'nanosec':stamp%10**9})
    return json.dumps(d,allow_nan=False)

def decode_road(payload):
    if len(payload)>4096:raise ValueError('Oversized road observation')
    try:d=json.loads(payload)
    except (RecursionError,TypeError) as error:raise ValueError('Invalid road JSON') from error
    if not isinstance(d,dict) or type(d.get('schema_version')) is not int:
        raise ValueError('Invalid road schema')
    if (d.get('schema'),d.get('schema_version'),d.get('frame_id'),d.get('axes'),d.get('units'))!=('orda.road_observations',1,'base_link','x_forward_y_left','m'):
        raise ValueError('Wrong road observation frame/schema')
    stamp=d['stamp'];sec,ns=stamp['sec'],stamp['nanosec']
    if type(sec) is not int or type(ns) is not int or not 0<=sec<2**31 or not 0<=ns<10**9:
        raise ValueError('Invalid road stamp')
    for key in ('valid','aligned'):
        if type(d[key]) is not bool:raise ValueError('Invalid road flag')
    for key in ('center','tangent'):
        if not isinstance(d[key],list) or len(d[key])!=2 or any(type(v) not in (int,float) or not math.isfinite(v) for v in d[key]):
            raise ValueError('Invalid road geometry')
    for key in ('confidence','near_road_fraction'):
        if type(d[key]) not in (int,float) or not math.isfinite(d[key]) or not 0<=d[key]<=1:
            raise ValueError('Invalid road evidence')
    if not .98<=math.hypot(*d['tangent'])<=1.02 or math.hypot(*d['center'])>35:
        raise ValueError('Invalid road line')
    return RoadObservation(sec*10**9+ns,d['valid'],d['confidence'],tuple(d['center']),
                           tuple(d['tangent']),d['near_road_fraction'],d['aligned'],d.get('reason',''))

def road_target(road,heading=(1.,0.),offset_m=1.2,ahead_m=4.):
    tx,ty=road.tangent
    if tx*heading[0]+ty*heading[1]<0:tx,ty=-tx,-ty
    x,y=road.center
    return ((x+ty*offset_m+tx*ahead_m,y-tx*offset_m+ty*ahead_m),(tx,ty))

class RoadDetector:
    """Learn a scalar road half-width; every pose/heading still comes from a new image."""
    def __init__(self):self.width_samples=[]

    def detect(self,rgb,stamp_ns):
        value=detect_road(rgb,stamp_ns)
        if rgb.shape!=(360,640,3):return value
        hsv=cv2.cvtColor(rgb,cv2.COLOR_RGB2HSV)
        road=(hsv[:,:,1]<75)&(hsv[:,:,2]<105)
        supported=cv2.dilate(road.astype(np.uint8),np.ones((9,9),np.uint8))>0
        edge=edge_line(hsv,supported)
        if edge is None:return value
        center,tangent=edge;normal=np.array([-tangent[1],tangent[0]])
        if value.valid:
            width=abs(float((np.array(value.center)-center)@normal))
            if 1.8<width<4.5 and abs(float(np.dot(tangent,value.tangent)))>math.cos(math.radians(15)):
                self.width_samples.append(width);self.width_samples=self.width_samples[-25:]
            return value
        if len(self.width_samples)<3:return value
        width=float(np.median(self.width_samples))
        if float(np.median(abs(np.array(self.width_samples)-width)))>.35:return value
        # Choose the inward side from currently visible asphalt, rather than a
        # stored road position or a hard-coded left/right turn.
        focal=180/math.tan(math.radians(62)/2)
        def support(sign):
            pixels=[]
            for along in (-4.,-2.,0.,2.,4.):
                x,y=center+tangent*along+normal*sign*.65
                if x<=1.5:continue
                u=round(320-focal*y/(x-1.35));v=round(180+focal*1.18/(x-1.35))
                if 2<=u<638 and 192<=v<358:pixels.append(float(np.mean(road[v-2:v+3,u-2:u+3])))
            return float(np.mean(pixels)) if pixels else 0.
        positive,negative=support(1.),support(-1.)
        if max(positive,negative)<.6 or abs(positive-negative)<.35:return value
        inward=normal if positive>negative else -normal
        center=center+inward*width
        near=float(np.mean(road[300:350,230:410]))
        aligned=bool(abs(math.atan2(tangent[1],tangent[0]))<math.radians(20)
                     and np.linalg.norm(center)<3.3 and near>.5)
        return RoadObservation(stamp_ns,True,.65,tuple(map(float,center)),tuple(map(float,tangent)),
                               near,aligned,'calibrated_road_edge')
