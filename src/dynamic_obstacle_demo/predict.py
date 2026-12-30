"""Predict short-term occupancy for longitudinal walking from point clouds only."""
import numpy as np
from perception import xyz_view

LOOKAHEAD=1.8
RADIUS=.46
GROUP_MARGIN=.79
COAST=.55


def group_shell(tracks,age=0.):
    """Conservative U-shaped guard for a compact, oncoming group in this hall."""
    x,y,v=np.asarray(tracks).T
    # A shared leading face prevents the planner from aiming between staggered
    # walkers. Leave the trailing face open so the vehicle can return behind them.
    # Initially reserve the time needed to cross the group laterally. Reduce
    # lookahead as the turn progresses so the guard does not advance onto the
    # turning vehicle. Bound the effect of a noisy first velocity estimate.
    horizon=max(.95,4.-age)
    movement=np.clip(-v*horizon,0.,2.15)
    projected=x-movement-.34
    rear=x.max()+.22
    low,high=y.min()-GROUP_MARGIN,y.max()+GROUP_MARGIN
    def samples(a,b):
        return np.linspace(a,b,1+int(np.ceil((b-a)/.075)))
    face=samples(low,high)
    offset=np.maximum(np.abs(face[:,None]-y)-.35,0.)
    edge=np.min(projected+.26*offset,axis=1)
    left=samples(edge[0],rear)
    right=samples(edge[-1],rear)
    border=np.column_stack((np.r_[left,right,edge[1:-1]],
                            np.r_[left*0+low,right*0+high,face[1:-1]]))
    z=samples(.12,2.52)
    return np.column_stack((np.repeat(border,len(z),axis=0),np.tile(z,len(border))))


def spatial_clusters(pts):
    """Connected components in a sparse XY grid. No SciPy dependency in ROS."""
    if not len(pts):
        return
    cells=np.floor(pts[:,:2]/.08).astype(np.int32)
    keys,labels=np.unique(cells,axis=0,return_inverse=True)
    remaining={tuple(k):i for i,k in enumerate(keys.tolist())}
    labels=labels.ravel()
    while remaining:
        xy,idx=remaining.popitem()
        stack=[xy]
        member=np.zeros(len(keys),bool)
        member[idx]=True
        while stack:
            x,y=stack.pop()
            for i in range(x-2,x+3):
                for j in range(y-2,y+3):
                    if (i,j) in remaining and (i-x)**2+(j-y)**2<=5:
                        member[remaining.pop((i,j))]=True
                        stack.append((i,j))
        yield pts[member[labels]]


def detections(points,spatial=False,unresolved=None):
    # Single straight hall, walkers staggered in X. No global map or actor poses.
    x,y,z=points.T
    pts=points[(x>-16.8)&(x<-6.15)&(y>4.01)&(y<6.98)&(z>.32)&(z<1.58)]
    groups=[]
    if spatial:
        parts=spatial_clusters(pts)
    else:
        ordered=pts[pts[:,0].argsort()]
        parts=np.split(ordered,np.flatnonzero(np.diff(ordered[:,0])>.24)+1)
    for part in parts:
        if len(part)<12 or np.ptp(part[:,2])<.28:
            continue
        xy=part[:,:2].astype(float)
        origin=xy.mean(0)
        d=xy-origin
        c,_,rank,_=np.linalg.lstsq(np.column_stack([2*d,np.ones(len(d))]),(d*d).sum(1),rcond=None)
        r=np.linalg.norm(d-c[:2],axis=1)
        if rank==3 and .21<np.median(r)<.38 and r.std()<.03:
            groups.append(origin+c[:2])
        elif unresolved is not None and np.ptp(xy[:,1])>.55:
            unresolved.append((xy[:,0].min(),xy[:,1].min(),xy[:,1].max()))
    return groups


class Predictor:
    def __init__(self,spatial=False):
        self.spatial=spatial
        self.unresolved=[]
        self.lateral=[]
        self.history=[]
        self.guards=[]
        self.first_lane=None
        self.last_lane=None
        self.group_since=None
        self.last_group=None

    def planning_points(self,t,observed,policy='group'):
        extra=self._planning(t,observed,policy)
        if not self.spatial:
            return extra
        pieces=[extra]
        if policy=='responsive':
            # Preserve a wider footprint even if the short-term velocity reverses.
            # Temporarily occluded observations can protect space, never become detections.
            # A pause can be followed by an abrupt restart. Keep the near side
            # reserved even when the measured longitudinal speed drops to zero.
            # The speed floor is an uncertainty allowance toward the approach,
            # not an assumption that a stationary pedestrian is moving backward.
            pieces.append(forecast([(x-.26,y,min(vx,-.6)) for x,y,vx in self.guards],radius=.82))
            # Keep both possible escape directions open to an approaching
            # pedestrian. A short sidestep must not immediately free the old lane.
            if len(self.guards)==1:
                x,y,vx=self.guards[0]
                if self.last_lane is None or not 0<=t-self.last_lane<=.65:
                    self.first_lane=(t,y)
                start,lane=self.first_lane
                self.last_lane=t
                lo=min(lane-.76,y-.32)
                hi=max(lane+.76,y+.32)
                pieces.append(group_shell([(x,lo,min(vx,-.55)),(x,hi,min(vx,-.55))],t-start))
            else:
                self.last_lane=None
            for (x,y,vx),vy in zip(observed,self.lateral):
                if abs(vy)>.10:
                    pieces.append(forecast([(x,y-np.sign(vy)*.30,0.)],radius=.55))
        for x,lo,hi in self.unresolved:
            # Anonymous group guard, never count these endpoints as detections.
            pieces.append(group_shell([(x,lo,-.5),(x,hi,-.5)]))
        for (x,y,vx),vy in zip(observed,self.lateral):
            if abs(vy)>.08:
                # Sweep intermediate lane positions instead of teleporting the guard.
                dt=np.linspace(0,1.4,1+int(np.ceil(1.4*abs(vy)/.2)))
                pieces.append(forecast([(x+vx*s,y+vy*s,0.) for s in dt]))
        return np.vstack(pieces)

    def _planning(self,t,observed,policy):
        if policy=='individual':
            return forecast(observed)
        # Coasting applies only to an established group. A single observed
        # person retains the original per-track model and expiry behaviour.
        if self.last_group is not None and not 0<=t-self.last_group<=COAST:
            self.group_since=self.last_group=None
        tracks=self.guards if self.group_since is not None else observed
        if (len(tracks)>=2 and np.ptp([p[0] for p in tracks])<5.
                and max(p[2] for p in tracks)<.15):
            if self.group_since is None:
                self.group_since=t
            self.last_group=t
            return group_shell(tracks,t-self.group_since)
        return forecast(observed)

    def step(self,t,points):
        self.unresolved=[]
        self.lateral=[]
        detections_now=detections(points,self.spatial,self.unresolved if self.spatial else None)
        old=[h for h in self.history if 0<t-h[-1][0]<.65]
        new=[]
        tracks=[]
        for center in detections_now:
            dist=[np.linalg.norm(h[-1][1]-center) for h in old]
            h=old.pop(int(np.argmin(dist))) if dist and min(dist)<.45 else []
            h=h[-3:]+[(t,center)]
            new.append(h)
            vx=0.
            vy=0.
            if len(h)>=2:
                times=np.array([s for s,p in h])
                dt=times-times.mean()
                vx=float(np.clip(dt.dot([p[0] for s,p in h])/max(dt.dot(dt),1e-7),-1.,1.))
                if self.spatial:
                    vy=float(np.clip(dt.dot([p[1] for s,p in h])/max(dt.dot(dt),1e-7),-1.,1.))
            self.lateral.append(vy)
            tracks.append((*center,vx))
        self.history=new+old
        # Propagate briefly occluded tracks for planning only. Never report a
        # propagated track as a current measurement on /corridor/tracks.
        self.guards=list(tracks)
        for h in old:
            elapsed=t-h[-1][0]
            if len(h)>=2 and elapsed<=COAST:
                vx=np.clip((h[-1][1][0]-h[0][1][0])/(h[-1][0]-h[0][0]),-1.,1.)
                self.guards.append((h[-1][1][0]+vx*elapsed,h[-1][1][1],vx))
        return tracks


def forecast(tracks,radius=RADIUS):
    # A sampled swept shell, taller than the person to discourage overflight.
    pieces=[]
    for x,y,v in tracks:
        finish=x+LOOKAHEAD*v
        theta=np.arange(40)*np.pi/20
        dx,dy=radius*np.cos(theta),radius*np.sin(theta)
        edge_x=np.where(dx>0,max(x,finish),min(x,finish))+dx
        line=np.linspace(x,finish,1+int(np.ceil(abs(x-finish)/.075)))
        border=np.column_stack((np.r_[edge_x,line,line],np.r_[y+dy,line*0+y+radius,line*0+y-radius]))
        z=np.linspace(.12,2.26,29)
        pieces.append(np.column_stack((np.repeat(border,len(z),axis=0),np.tile(z,len(border)))))
    return np.vstack(pieces) if pieces else np.empty((0,3))


def main():
    import os
    import rospy
    from sensor_msgs.msg import PointCloud2
    from geometry_msgs.msg import PoseArray,Pose
    from copy import copy
    rospy.init_node('corridor_predict')
    pub=rospy.Publisher('/corridor/planning_cloud',PointCloud2,queue_size=1)
    track_pub=rospy.Publisher('/corridor/tracks',PoseArray,queue_size=1)
    policy=os.getenv('HEADON_PREDICTION','group')
    predictor=Predictor(spatial=policy in ('spatial','responsive'))
    corner=os.getenv('CORRIDOR_GEOMETRY')=='corner'

    departing=[not corner]
    if corner:
        from turn_gate import padded_tip, static_mask
        buffer=padded_tip()
        from std_msgs.msg import String
        phase_sub=rospy.Subscriber('/corridor/phase',String,
            lambda m:departing.__setitem__(0,m.data in ('EXIT','ACTIVE')),queue_size=1)

    def receive(msg):
        pts=xyz_view(msg)
        if corner:
            # Partition returns stay in the planner cloud, not the pedestrian fitter.
            from encounters import WALL_X,WALL_END
            pts=pts[~((abs(pts[:,0]-WALL_X)<.002)&(pts[:,1]<=WALL_END+.002))]
        tracks=predictor.step(msg.header.stamp.to_sec(),pts)
        estimates=PoseArray(header=msg.header)
        for x,y,vx in tracks:
            pose=Pose()
            pose.position.x,pose.position.y=x,y
            pose.orientation.w=1.
            estimates.poses.append(pose)
        track_pub.publish(estimates)
        if corner:
            # No fictitious longitudinal motion while observing a crossing.
            # Retain live obstacle returns throughout the wait. On departure,
            # cover the current footprint and measured velocity of crossing tracks.
            moving=departing[0]
            if not moving and tracks:
                keep=static_mask(xyz_view(msg),tracks)
                if not np.all(keep):
                    # A dynamic crossing vetoes departure in headon.py using the
                    # original cloud. Avoid integrating it as a permanent wall.
                    raw=msg
                    msg=copy(raw)
                    msg.data=np.frombuffer(raw.data,dtype=np.uint8).reshape(-1,raw.point_step)[keep].tobytes()
                    msg.width=int(keep.sum())
                    msg.row_step=len(msg.data)
            extra=np.vstack((buffer,forecast(predictor.guards,radius=.55))) if moving else buffer
        else:
            extra=predictor.planning_points(msg.header.stamp.to_sec(),tracks,policy)
        if not len(extra):
            pub.publish(msg)
            return
        out=copy(msg)
        out.width+=len(extra)
        out.row_step=out.width*msg.point_step
        data=bytearray(len(extra)*msg.point_step)
        for field in msg.fields:
            if field.name in ('x','y','z','intensity'):
                values=np.ndarray(len(extra),'<f4',buffer=data,offset=field.offset,strides=(msg.point_step,))
                values[:]=1. if field.name=='intensity' else extra[:,'xyz'.index(field.name)]
        out.data=msg.data+bytes(data)
        pub.publish(out)

    rospy.Subscriber('/cloud_registered',PointCloud2,receive,queue_size=1,buff_size=8388608)
    rospy.spin()


if __name__=='__main__':
    main()
