"""First-floor eastbound corridor guard. No scenario labels or actor poses."""
import json
import math
from pathlib import Path
import sys
import time
import numpy as np
from headon import sample_plan, PLAN
from perception import xyz_view
from predict import Predictor
from spatial_guard import check_scan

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
        self.owner = (task if action=='pause' and response['task_id']==task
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
    lane = conflict(x[roi],y[roi],.96)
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


def main():
    sys.path.insert(0,str(Path(__file__).resolve().parents[2]))
    import rospy
    from std_msgs.msg import String
    from sensor_msgs.msg import PointCloud2
    from quadrotor_msgs.msg import PolynomialTrajectory
    from src.duplex_route.client import Navigator
    rospy.init_node('corridor_guard')
    latest = {}
    rospy.Subscriber('/cloud_registered',PointCloud2,lambda m:latest.update(cloud=m),
                     queue_size=1,buff_size=2**24)
    rospy.Subscriber(PLAN,PolynomialTrajectory,lambda m:latest.update(plan=sample_plan(m)),queue_size=1)
    phase = rospy.Publisher('/corridor/phase',String,queue_size=1,latch=True)
    report = rospy.Publisher('/corridor/decision',String,queue_size=10,latch=True)
    interlock = rospy.Publisher('/corridor/interlock',String,queue_size=1)
    rospy.wait_for_service('/duplex_nav/get_status',timeout=55)
    nav = Navigator()
    gate = Gate()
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
        s = nav.get_status()
        task,state = s['task_id'],s['state']
        if not s['pose']:
            continue
        p = tuple(s['pose'][k] for k in 'xyz')
        target = tuple(s['target'][k] for k in 'xyz') if s['target'] else p
        in_zone = (-17.5<p[0]<-6.3 and 2.8<p[1]<6.95 and .8<p[2]<2.1
                   and -17.5<target[0]<-6.3 and 2.8<target[1]<6.95 and 1.<=target[2]<=1.9)
        if not in_zone:
            gate = Gate()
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
            if action:
                before = nav.get_status()
                if before['task_id']==task and before['state']==state:
                    try:
                        reply = getattr(nav,action)()
                        gate.accepted(action,task,reply)
                        row.update(action=action)
                        print(stamp,action,task,p,flush=True)
                    except ValueError as exc:
                        row.update(rejected=str(exc))
            label = state.upper()
            if state=='paused' and gate.owner:
                label = 'WAITING' if blocked or not valid else 'CHECKING CLEARANCE'
            phase.publish(label)
        except ValueError as exc:
            row.update(fault=str(exc))
            report.publish(json.dumps(row))
            interlock.publish(str(exc))
            time.sleep(.25)
            raise
        report.publish(json.dumps(row))


if __name__=='__main__':
    main()
