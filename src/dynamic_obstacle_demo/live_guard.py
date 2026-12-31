"""First-floor corridor guard. No scenario labels or actor poses."""
import json
import os
import math
from pathlib import Path
import sys
import time
import numpy as np

# The simulator scripts also run directly from this directory.
if __package__:
    sys.path.insert(0, str(Path(__file__).resolve().parent))
else:
    sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from src.duplex_route.stairs import WEST_TURN
from headon import sample_plan, PLAN
from perception import xyz_view
from predict import Predictor
from spatial_guard import check_scan
from hold_service import RETREAT

CLEAR_SECONDS = 1.35
MAX_AGE = .40


class Gate:
    def __init__(self):
        self.owner = None
        self.last = self.clear = None
        self.count = 0

    def decide(self, status, stamp, blocked, valid):
        task, state = status['task_id'], status['state']
        if self.owner != task or state not in ('pausing','paused'):
            self.owner = None
        continuous = self.last is not None and 0 < stamp-self.last <= MAX_AGE
        self.last = stamp
        if not continuous or blocked or not valid or state!='paused' or status['speed_mps']>.08:
            self.clear = None
            self.count = 0
        if state=='flying' and (blocked or not valid):
            return 'pause'
        if self.owner is not None and state=='paused' and valid and not blocked and status['speed_mps']<=.08:
            if self.clear is None:
                self.clear = stamp
            self.count += 1
            if self.count>=6 and stamp-self.clear>=CLEAR_SECONDS:
                return 'resume'

    def accepted(self, action, task, response):
        self.owner = (task if action in ('pause','aside') and response['task_id']==task
                      and response['state']=='pausing' else None)
        self.clear = None
        self.count = 0


def risk(points, position, target, speed, tracks, lateral):
    """Use a swept corridor and a conservative group envelope, including partial returns."""
    x,y,z = points.T
    px,py,_ = position
    dx,dy = target[0]-px,target[1]-py
    length = max(.01, math.hypot(dx,dy))
    ux,uy = dx/length,dy/length
    # Allow for service and planner latency, braking, and an approaching walker.
    horizon = min(length+.4, 4.5 + speed*1.2 + speed**2/4.)
    def conflict(a,b,margin):
        along = (a-px)*ux+(b-py)*uy
        across = (b-py)*ux-(a-px)*uy
        return (along>-.75)&(along<horizon)&(abs(across)<margin)
    # The interior of this hall has no fixed furniture. A partial cluster in
    # the travel lane must block release even if the cylinder fit failed.
    roi = (x>-17.6)&(x<-6.3)&(y>3.0)&(y<6.98)&(z>.29)&(z<1.65)
    # Test returns behind the current cross-section against the body, not
    # an infinite extension of the forward lane. Keep moving tracks longer.
    rx,ry=x[roi]-px,y[roi]-py
    lane = conflict(x[roi],y[roi],.96) & ((rx*ux+ry*uy>=0) | (rx*rx+ry*ry<.82**2))
    # A vertical planar wall can extend above the pedestrian model. Use a
    # separate 0.82 m body-centre clearance for such surfaces, never omit
    # them from the independent swept-volume test or the SUPER input.
    if np.count_nonzero(lane)>=3:
        for column in np.unique(x[roi][lane].round(2))[:20]:
            plane=(abs(x-column)<.006)&(abs(y-py)<2.5)
            if (np.count_nonzero(plane & (z>1.9))>=6 and
                    np.count_nonzero(plane & (z<.9))>=6):
                lane &= (abs(x[roi]-column)>=.006) | (abs(ry*ux-rx*uy)<.82)
    blocked = np.count_nonzero(lane)>=3
    for (a,b,vx),vy in zip(tracks,lateral):
        for dt in (0.,.45,.9,1.35):
            if conflict(a+vx*dt,b+vy*dt,1.21):
                blocked = True
    # Reject empty scans, missing forward coverage and invalid data.
    forward = (x-px)*ux+(y-py)*uy
    cross = (y-py)*ux-(x-px)*uy
    coverage = np.count_nonzero((forward>min(2.,length*.75)) & (abs(cross)<1.2))
    valid = len(points)>=1000 and (coverage>=24 or length<.30) and np.isfinite(points).all()
    return bool(blocked), bool(valid), int(coverage)


def refuge(points, pose, tracks, elapsed):
    """Move outside the observed group only if the stream continues closing."""
    x,y,z=pose
    if not tracks or not any(abs(b-y)<.9 and a>x and v<-.32 for a,b,v in tracks):
        return None
    group=[(a,b,v) for a,b,v in tracks if 0<a-x<6.]
    if not group or any(v>-.35 for a,b,v in group):
        return None
    # Observe the first stop/turn, unless a faster group needs earlier action.
    speed=max(-v for a,b,v in group)
    if elapsed < (2.78 if speed<.61 else .23):
        return None
    low=min(b for a,b,v in group)
    high=max(b for a,b,v in group)
    candidates=[low-1.10,high+1.10]
    for q in sorted(candidates,key=lambda a:abs(a-y)):
        if not (2.90<=q<=6.35 and .3<=abs(q-y)<=2.8):
            continue
        # Require body-height rays beyond the candidate along the lateral corridor.
        px,py,pz=points.T
        dy=py-np.clip(py,min(q,y),max(q,y))
        if np.any((px-x)**2+dy**2+(pz-z)**2 < .83**2):
            continue
        reach=(py-y)*np.sign(q-y)
        visible=(reach>abs(q-y)+.7)&(abs(px-x)<.25*reach)&(abs(pz-z)<.23*reach)
        if np.count_nonzero(visible)<10:
            continue
        return float(q)
    return None


def retreat_needed(pose, tracks, lateral):
    """Time to the longitudinal buffer, assuming locally constant velocity.

    Estimate only while the stream is coming straight on. This is a trigger,
    not a certificate for the path SUPER will actually execute.
    """
    if not tracks or len(lateral)!=len(tracks):
        return False
    x,y,_=pose
    if any(abs(vy)>.10 for vy in lateral):
        return False
    times=[(a-x-1.15)/(-vx) for a,b,vx in tracks
           if 0<a-x<6. and vx<-.35 and abs(b-y)<1.5]
    return bool(times and min(times)<4.2)


def retreat_clear(points, pose, hold_y, back=RETREAT):
    """Check the diagonal, including rear returns outside the frontal ROI."""
    x,y,z=pose
    if x-back<=-17.4:
        return False
    delta=np.array([-back,hold_y-y,0.])
    length=np.linalg.norm(delta)
    near=points[(abs(points[:,0]-x)<back+.84)&
                (abs(points[:,2]-z)<.84)]-pose
    along=near.dot(delta)/length
    off2=(near**2).sum(axis=1)-along**2
    dist2=off2+(along-np.clip(along,0,length))**2
    if np.any(dist2<.83**2):
        return False
    # Test where the beams cross the destination plane, not where they
    # hit a far wall. Keep all returns for this test, even beyond the box.
    rays=points-pose
    reach=rays.dot(delta)/length
    beyond=reach>length+.70
    projected=rays[beyond]*(length/reach[beyond,None])
    return np.count_nonzero(np.linalg.norm(projected-delta,axis=1)<.30)>=10


def return_clear(points, pose, target, lane_y, tracks, lateral):
    """Check both legs back to the original lane when the diagonal is blocked."""
    if not .3 <= abs(pose[1]-lane_y) <= 2.8 or target[0] <= pose[0]:
        return False
    if not retreat_clear(points, pose, lane_y, back=0.):
        return False
    via = (pose[0],lane_y,pose[2])
    for a,b in ((pose,via),(via,target)):
        blocked, valid, _ = risk(points,a,b,0.,tracks,lateral)
        if blocked or not valid:
            return False
    return True


def corner_lane(points, pose, target):
    """After yielding, keep a clear line past a tall transverse screen.

    Only suggest a guide for an eastbound task with room to continue beyond
    the screen. The service checks the chord against the loaded map as well.
    """
    px,py,pz=pose
    if target[0]-px<2.8:
        return None
    x,y,z=points.T
    # Exclude the far longitudinal walls. A few returns at the same X
    # on the opposite wall would otherwise span the entire opening.
    ahead=(x>px+.25)&(x<px+1.75)&(abs(y-py)<2.7)&(y>3.0)&(y<6.98)
    body=ahead & (z>.3)&(z<1.65)
    cols,counts=np.unique(np.round(x[body],2),return_counts=True)
    for col in cols[counts>=16]:
        plane=ahead & (abs(x-col)<.006)
        if np.count_nonzero(plane & (z>1.9))<6:
            continue
        edge=y[body & plane]
        if np.ptp(edge)<.55:
            continue
        lo,hi=edge.min(),edge.max()
        if hi<py and .8<py-hi<1.65:
            guide=np.clip(py,hi+1.08,hi+1.24)
        elif lo>py and .8<lo-py<1.65:
            guide=np.clip(py,lo-1.24,lo-1.08)
        else:
            continue
        if not (3.5<=guide<=6.35 and abs(guide-py)<.65):
            continue
        delta=np.array([1.65,guide-py,0.])
        near=points[(abs(x-px-1.2)<2.2)&(abs(y-py)<1.7)&(abs(z-pz)<.83)]-pose
        u=np.clip(near.dot(delta)/delta.dot(delta),0.,1.)
        if not np.any(np.linalg.norm(near-u[:,None]*delta,axis=1)<.83):
            return float(guide)
    return None


def corridor_target(status, position):
    """Watch the main aisle and hand off the west stair turn to the planner."""
    x,y,z = position
    goal = status['target']
    if (not goal or status['state'] not in ('flying','pausing','paused')
            or not (-17.5<x<-6.3 and 2.8<y<6.95 and .8<z<2.1)):
        return None
    if ('west_up' in status['crossings'] or
            (goal['x']<WEST_TURN[0] and 2.8<goal['y']<4.2 and 1.<=goal['z']<=1.9)):
        if x>WEST_TURN[0]+.25 and y>4.2:
            return WEST_TURN
        return None
    if goal['x'] < x-.30 or ('west_down' in status['crossings'] and y<4.2):
        return None
    if goal['x']>=-6.3:
        return (-6.31,5.5,1.35)
    if 2.8<goal['y']<6.95 and 1.<=goal['z']<=1.9:
        return tuple(goal[k] for k in 'xyz')


def monitor(server=None):
    import rospy
    from std_msgs.msg import String
    from sensor_msgs.msg import PointCloud2
    from quadrotor_msgs.msg import PolynomialTrajectory
    from src.duplex_route.client import Navigator
    if server is None:
        rospy.init_node('corridor_guard')
    latest = {}
    rospy.Subscriber('/cloud_registered',PointCloud2,lambda m:latest.update(cloud=m),
                     queue_size=1,buff_size=2**24)
    rospy.Subscriber(PLAN,PolynomialTrajectory,lambda m:latest.update(plan=sample_plan(m)),queue_size=1)
    phase = rospy.Publisher('/corridor/phase',String,queue_size=1,latch=True)
    report = rospy.Publisher('/corridor/decision',String,queue_size=10,latch=True)
    interlock = rospy.Publisher('/corridor/interlock',String,queue_size=1)
    holds = server is not None or os.getenv('CORRIDOR_HOLD')=='1'
    if server is not None:
        from duplex_route.srv import CorridorHoldRequest

        def get_status():
            with server.lock:
                return server.task.status()
    else:
        rospy.wait_for_service('/duplex_nav/get_status',timeout=55)
        nav = Navigator()
        get_status = nav.get_status
        if holds:
            from duplex_route.srv import CorridorHold
            rospy.wait_for_service('/duplex_nav/corridor_hold',timeout=10)
            service=rospy.ServiceProxy('/duplex_nav/corridor_hold',CorridorHold)
    paused_at=None
    shifted=False
    gate = Gate()
    rejoin = Gate()
    predictor = Predictor(spatial=True)
    previous = None
    while not rospy.is_shutdown():
        time.sleep(.025)
        msg = latest.get('cloud')
        if msg is None:
            continue
        stamp = msg.header.stamp.to_sec()
        fresh = 0<=rospy.get_time()-stamp<=MAX_AGE
        if stamp==previous and fresh:
            continue
        previous = stamp
        s = get_status()
        task,state = s['task_id'],s['state']
        if not s['pose']:
            continue
        p = tuple(s['pose'][k] for k in 'xyz')
        target = corridor_target(s,p)
        if target is None:
            if server is not None:
                server.corridor.phase='standby'
            report.publish(json.dumps(dict(stamp=stamp,task=task,state=state,zone=False)))
            phase.publish(state.upper())
            gate = Gate()
            rejoin = Gate()
            predictor = Predictor(spatial=True)
            paused_at = None
            shifted = False
            continue
        row = dict(stamp=stamp,task=task,state=state)
        try:
            points = xyz_view(msg)
            check_scan(s['stamp'],p,points,latest.get('plan'))
            tracks = predictor.step(stamp,points) if fresh else []
            blocked, valid, hits = risk(points,p,target,s['speed_mps'],tracks,predictor.lateral)
            valid = valid and fresh and abs(s['stamp']-stamp)<=MAX_AGE
            row.update(blocked=blocked,valid=valid,tracks=tracks,hits=hits)
            action = gate.decide(s,stamp,blocked,valid)
            destination=None
            returning = False
            if shifted and rejoin.owner==task and gate.owner==task:
                clear = (state=='paused' and blocked and valid and
                         return_clear(points,p,target,lane_y,tracks,predictor.lateral))
                row['return_clear'] = clear
                if rejoin.decide(s,stamp,not clear,valid)=='resume':
                    action, destination, returning = 'aside', lane_y, True
            fast_closing = (state=='pausing' and len(tracks)>=2 and
                            all(v<-.61 for _,_,v in tracks))
            if (holds and target[0]>p[0] and gate.owner==task and (state=='paused' or fast_closing) and valid and blocked
                    and not shifted and paused_at is not None):
                destination=refuge(points,p,tracks,stamp-paused_at)
                if destination is not None:
                    action='aside'
                    if (state=='paused' and target[0]>p[0] and
                            retreat_needed(p,tracks,predictor.lateral) and
                            retreat_clear(points,p,destination)):
                        row['requested_back_m']=RETREAT
            if holds and action=='resume':
                destination=corner_lane(points,p,target)
                if destination is not None:
                    row['guide_y']=destination
            if action:
                before = get_status()
                if before['task_id']==task and before['state']==state:
                    try:
                        command='aside_back' if 'requested_back_m' in row else action
                        if server is not None:
                            req=CorridorHoldRequest(task,command,destination or 0.,stamp)
                            with server.lock:
                                server.graph()
                                server.corridor.command(server.task,req,rospy.get_time())
                                reply=server.task.status()
                        elif holds:
                            resp=service(task,command,destination or 0.,stamp)
                            reply=json.loads(resp.message)
                            if not resp.success:
                                raise ValueError(reply['rejected'])
                        else:
                            reply = getattr(nav,action)()
                        if action=='pause':
                            paused_at,shifted=stamp,False
                        elif action=='aside':
                            shifted=True
                            if returning:
                                rejoin = Gate()
                                row['return_to_lane'] = True
                            else:
                                lane_y = p[1]
                                rejoin.accepted(action,task,reply)
                            row['hold_y']=destination
                            row['back_m']=row.get('requested_back_m',0.)
                        gate.accepted(action,task,reply)
                        row.update(action=action)
                        print(stamp,action,task,p,flush=True)
                    except (ValueError,RuntimeError) as exc:
                        row.update(rejected=str(exc))
                        print(stamp,action,str(exc),flush=True)
            label = state.upper()
            if state=='pausing' and shifted and gate.owner:
                label='MOVING ASIDE'
            if state=='paused' and gate.owner:
                label = 'WAITING' if blocked or not valid else 'CHECKING CLEARANCE'
            if server is not None and not row.get('action'):
                with server.lock:
                    if server.task.task_id==task and server.task.state==state:
                        if state=='flying':
                            server.corridor.phase='monitoring'
                        elif state=='paused' and server.corridor.owner==task:
                            server.corridor.phase=('stale' if not valid else
                                                   'waiting' if blocked else 'checking')
            phase.publish(label)
        except ValueError as exc:
            row.update(fault=str(exc))
            report.publish(json.dumps(row))
            interlock.publish(str(exc))
            # A regular navigation session has no trial clock to freeze.
            # Relinquish auto-resume and leave the task for manual review.
            if server is not None:
                with server.lock:
                    if server.task.task_id==task:
                        if server.task.state=='flying':
                            server.task.command('pause')
                        server.corridor.owner=None
                        server.corridor.phase='fault'
                gate=Gate()
                rospy.logerr_throttle(2,'Corridor interlock: %s',exc)
                continue
            time.sleep(.25)
            raise
        report.publish(json.dumps(row))


if __name__=='__main__':
    monitor()
