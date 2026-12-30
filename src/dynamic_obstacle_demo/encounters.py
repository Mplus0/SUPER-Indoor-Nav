"""Simulator reaction models and a finite vertical partition. World coordinates, metres."""
import math
import numpy as np

STRAIGHT=('keep','yield_left','yield_right','backstep','freeze','restart','hesitate','split')
CORNERS=('corner_cross','corner_pause','corner_retreat','corner_block')
REACTIVE=STRAIGHT+CORNERS
WALL_X=-14.75
WALL_END=4.86
WALL_BASE=1.0
WALL_TOP=3.0
DELAY=.35
LAYOUT={k:((-9.5,5.55,.55),) for k in STRAIGHT}
LAYOUT['split']+=((-9.5,4.48,.55),)
LAYOUT.update({k:((-13.35,4.48,0.),) for k in CORNERS})
LAYOUT['corner_block']=tuple((-13.35,y,0.) for y in (4.48,3.40,5.56,6.64))


def partition(points,eye):
    """Clip lidar beams at a thin panel. Keep closer returns, including pedestrians."""
    ray=points-np.asarray(eye)
    scale=np.divide(WALL_X-eye[0],ray[:,0],out=np.zeros(len(ray)),where=abs(ray[:,0])>1.e-8)
    indices=np.flatnonzero((scale>0)&(scale<1))
    q=np.asarray(eye)+ray[indices]*scale[indices,None]
    hit=(q[:,1]>=WALL_BASE)&(q[:,1]<=WALL_END)&(q[:,2]>=0)&(q[:,2]<=WALL_TOP)
    points[indices[hit]]=q[hit]
    return int(hit.sum())


def wall_distance(p):
    return np.linalg.norm(p-np.column_stack((np.full(len(p),WALL_X),
            np.clip(p[:,1],WALL_BASE,WALL_END),np.clip(p[:,2],0,WALL_TOP))),axis=1)


def notice(mode,eye,center):
    """Simulated person's line of sight in the open hall, including the added screen."""
    x,y=center
    if math.dist(eye[:2],center)>4.1:
        return False
    if mode in CORNERS and eye[0]<WALL_X<x:
        crossing=eye[1]+(y-eye[1])*(WALL_X-eye[0])/(x-eye[0])
        return not WALL_BASE<=crossing<=WALL_END
    return True


def positions(mode,t,noticed=None):
    # Only the simulator and the offline scorer know this script.
    u=0. if noticed is None else max(0.,t-noticed-DELAY)
    if mode in CORNERS:
        if mode=='corner_block':
            return [(x,y) for x,y,_ in LAYOUT[mode]]
        if mode=='corner_pause':
            u-=min(2.,max(0.,u-1.2))
        dy=min(2.29,.88*u)
        if mode=='corner_retreat':
            dy=.88*min(u,1.1)-.88*min(2.2,max(0.,u-1.1))
        return [(-13.35,4.48+dy)]
    result=[]
    for i,(x,y,v) in enumerate(LAYOUT[mode]):
        x-=v*(t-u)
        if mode=='backstep' or (mode=='split' and i==1):
            x+=.48*min(u,1.25)
        elif mode=='restart':
            x-=.72*max(0.,u-1.75)
        elif mode!='freeze':
            x-=v*u
        if mode in ('yield_left','yield_right','split') and i==0:
            y+=(1 if mode!='yield_right' else -1)*.62*min(1.5,u)
        if mode=='hesitate':
            y+=.62*(min(.85,u)-min(1.7,max(0.,u-.85)))
        result.append((max(-17.2,x),y))
    return result
