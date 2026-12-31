"""Fixed-goal indoor simulation. Only the sensor process reads the actor layout."""
import math
import os
import numpy as np
from encounters import LAYOUT, REACTIVE, CORNERS, positions
from spatial_guard import HEIGHT_BAND,check_scan

TRIGGER_X = -14.5
# Initial x, lane y, speed along -X. Third walker starts farther down the same corridor.
WALKERS = ((-9.5,5.55,.55),(-8.25,4.48,.50),(-7.0,5.55,.48))
PARALLEL = ((-9.5,5.55,.55),(-9.5,4.48,.55),(-9.5,6.55,.55))
LAYOUTS = dict(clear=(),one=WALKERS[:1],two=WALKERS[:2],three=WALKERS,
               parallel2=PARALLEL[:2],parallel3=PARALLEL,
               sidestep=PARALLEL[:2],pause=PARALLEL[:2])
LAYOUTS.update(LAYOUT)
LAYOUTS['corner_pair']=((-13.65,3.32,.86),(-12.55,3.32,.86))
LAYOUTS.update(center2=PARALLEL[:2],center3=PARALLEL,surge3=PARALLEL,
               slow3=tuple((x,y,.45) for x,y,_ in PARALLEL),
               brisk2=tuple((x,y,.65) for x,y,_ in PARALLEL[:2]))
YIELD_CASES = ('room3','yield2','yield3','block3','reblock')
for case in YIELD_CASES:
    LAYOUTS[case] = PARALLEL[:2 if case=='yield2' else 3]
MODES = tuple(LAYOUTS)
OCC = '/fsm_node/rog_map/occ'
PLAN = '/planning_cmd/poly_traj'


def people(mode,elapsed,noticed=None):
    if elapsed < 0:
        return []
    if mode=='corner_pair':
        step=max(0.,min(2.62,.86*elapsed,.86*(8.6-elapsed)))
        return [(x,y+step) for x,y,_ in LAYOUTS[mode]]
    if mode in REACTIVE:
        return positions(mode,elapsed,noticed)
    if mode in YIELD_CASES:
        # Independent of the UAV: approach, stop, then step into the wide side
        # of the hall. Spread along X before changing lanes to avoid overlap.
        shift = min(1., max(0., (elapsed-4.)/5.))
        if mode=='block3':
            shift = 0.
        if mode=='reblock':
            shift -= max(0., min(1., (elapsed-8.3)/2., (13.-elapsed)/2.))*.47
        return [(x-speed*min(elapsed,2.5)+dx*min(1.,max(0.,(elapsed-2.5)/1.5)),
                 y+(3.48-y)*shift)
                for (x,y,speed),dx in zip(LAYOUTS[mode],(0.,-.95,.95))]
    result=[(max(-17.2,x-speed*elapsed),y) for x,y,speed in LAYOUTS[mode]]
    if mode=='surge3':
        # The walker nearest the refuge speeds up from .55 to .70 m/s,
        # then slows back down. Only the sensor process knows the timing.
        x,y=result[1]
        extra=.15*min(1.6,max(0.,elapsed-3.4))
        result[1]=(max(-17.2,x-extra),y)
    if mode=='sidestep':
        # Move away from the original lane, towards the other walker.
        x,y=result[0]
        result[0]=(x,y-.32*min(1.,max(0.,elapsed-1.4)))
    if mode=='pause':
        x,y,speed=LAYOUTS[mode][1]
        result[1]=(max(-17.2,x-speed*min(1.5,elapsed)-.72*max(0.,elapsed-2.5)),y)
    return result


def speed_bound(mode,j):
    if mode=='surge3' and j==1:
        return .70
    if mode in YIELD_CASES:
        return 1.40
    if mode in REACTIVE:
        return .90
    if mode=='sidestep' and j==0:
        return math.hypot(.55,.32)
    if mode=='pause' and j==1:
        return .72
    return LAYOUTS[mode][j][2]


def sample_plan(msg):
    """Position polynomials are stored in descending powers for each piece."""
    if not (msg.type & msg.POSITION_TRAJ) or not msg.piece_num_pos:
        return None
    coeff=np.array([msg.coef_pos_x,msg.coef_pos_y,msg.coef_pos_z])
    coeff=coeff.reshape(3,msg.piece_num_pos,msg.order_pos+1)
    samples=[]
    off=msg.start_WT_pos.to_sec()
    for i,duration in enumerate(msg.time_pos):
        t=np.linspace(0,duration,max(2,1+math.ceil(duration/.03)))
        xyz=np.vander(t,msg.order_pos+1) @ coeff[:,i,:].T
        samples.append(np.column_stack((off+t,xyz)))
        off+=duration
    return np.vstack(samples)


class TargetWindow:
    """Remember a blocked target and require successive clear observations."""
    def __init__(self):
        self.blocked=False
        self.clear_since=None
        self.last=-math.inf

    def update(self,stamp,nearest):
        if not math.isfinite(nearest) or nearest<.63 or not 0<stamp-self.last<=.45:
            self.clear_since=None
        if math.isfinite(nearest) and nearest<=.56:
            self.blocked=True
        self.last=stamp
        if math.isfinite(nearest) and nearest>=.63:
            if self.clear_since is None:
                self.clear_since=stamp
            return self.blocked and stamp-self.clear_since>=.35
        return False


class RetryGoal:
    """Refresh the same goal once on approach, or after a near-goal stop."""
    def __init__(self):
        self.since=None
        self.used=False

    def ready(self,t,distance,speed,free_age,reopened=False):
        if (not self.used and reopened and .8<=distance<=2.2
                and speed>.12 and 0<=free_age<=.35):
            self.used=True
            return True
        if self.used or not (.20<distance<=1.6 and speed<.08):
            self.since=None
            return False
        if self.since is None:
            self.since=t
        if t-self.since>=1. and 0<=free_age<=.6:
            self.used=True
            return True
        return False


def fly():
    import csv
    from time import monotonic,sleep,time_ns
    import rospy
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import PointCloud2
    from geometry_msgs.msg import PoseStamped
    from std_msgs.msg import Time, String
    from scenario import SPAWN,TURN,END
    from perception import xyz_view

    rospy.init_node('headon_goals')
    goals=rospy.Publisher('/goal',PoseStamped,queue_size=1)
    trigger=rospy.Publisher('/corridor/start',Time,queue_size=1,latch=True)
    phases=rospy.Publisher('/corridor/phase',String,queue_size=1,latch=True)
    from turn_gate import TurnGate,view_clear,EXIT
    corner=os.getenv('CORRIDOR_GEOMETRY')=='corner'
    gate=TurnGate()
    watch=None
    latest=[]
    spatial=os.environ.get('HEADON_PREDICTION') in ('spatial','responsive')
    scan=[]
    plan=[None]
    checks=checked_points=0
    if spatial:
        from quadrotor_msgs.msg import PolynomialTrajectory
        stop=rospy.Publisher('/corridor/interlock',String,queue_size=1,latch=True)
        def abort(reason):
            stop.publish(String(data=reason))
            sleep(.15)
            raise RuntimeError('simulation interlock: '+reason)
        def update_plan(msg):
            path=sample_plan(msg)
            if path is not None:
                plan[0]=path
        plan_sub=rospy.Subscriber(PLAN,PolynomialTrajectory,update_plan,queue_size=1)
        scan_sub=rospy.Subscriber('/cloud_registered',PointCloud2,
            lambda m:scan.__setitem__(slice(None),[m]),queue_size=1,buff_size=8388608)
    retry=RetryGoal()
    window=TargetWindow()
    free=[(-math.inf,False)]
    def check_target(msg):
        points=xyz_view(msg)
        nearest=(np.linalg.norm(points-END,axis=1).min() if len(points) else math.nan)
        when=msg.header.stamp.to_sec() or rospy.Time.now().to_sec()
        reopened=window.update(when,nearest)
        free[0]=(when if nearest>.35 else -math.inf,reopened)
    occ_sub=rospy.Subscriber(OCC,PointCloud2,check_target,queue_size=1,buff_size=8388608)
    sub=rospy.Subscriber('/lidar_slam/odom',Odometry,lambda m:latest.__setitem__(slice(None),[m]),queue_size=1)
    for topic in ('/cloud_registered',OCC):
        m=rospy.wait_for_message(topic,PointCloud2,timeout=30)
        if m.header.frame_id!='world' or not m.width:
            raise RuntimeError('bad cloud '+topic)
    deadline=monotonic()+15
    while monotonic()<deadline:
        pubs,subs,_=map(dict,rospy.get_master().getSystemState()[2])
        if (latest and goals.get_num_connections()>=2 and trigger.get_num_connections()>=2
            and (not spatial or (scan and stop.get_num_connections()>=1))
            and all('/corridor_recorder' in subs.get(k,[]) for k in (OCC,PLAN,'/goal','/corridor/start'))
            and '/fsm_node' in subs.get('/goal',[]) and '/corridor_scene' in subs.get('/corridor/start',[])):
            break
        sleep(.05)
    else:
        raise RuntimeError('missing subscriber')
    if (pubs['/goal']!=['/headon_goals'] or pubs['/cloud_registered']!=['/corridor_scene']
            or '/corridor_predict' not in subs['/cloud_registered']
            or pubs.get('/corridor/planning_cloud')!=['/corridor_predict']
            or '/fsm_node' not in subs['/corridor/planning_cloud'] or subs.get('/debug/ground_truth')
            or set(subs.get('/corridor/actors',[]))-{'/corridor_recorder','/corridor_display'}):
        raise RuntimeError('unexpected ROS graph')
    path='/ws/corridor/headon-%d.csv'%time_ns()
    print('CSV',path,flush=True)
    first=prev=stable=prev_scan=None
    phase='READY'
    with open(path,'x',newline='') as f:
        log=csv.writer(f)
        log.writerow(['stamp_ns','elapsed_s','phase','x','y','z','speed_m_s','new_goal_x','new_goal_y','new_goal_z'])
        while not rospy.is_shutdown():
            msg=latest[0]
            stamp=msg.header.stamp
            if abs((rospy.Time.now()-stamp).to_sec())>.25 or msg.header.frame_id!='world':
                raise RuntimeError('invalid odometry')
            if stamp==prev:
                sleep(.002)
                continue
            if prev and not 0<(stamp-prev).to_sec()<=.25:
                raise RuntimeError('odom gap')
            prev=stamp
            if first is None:
                first=stamp
            t=(stamp-first).to_sec()
            p=msg.pose.pose.position
            v=msg.twist.twist.linear
            pos=(p.x,p.y,p.z)
            speed=math.sqrt(v.x**2+v.y**2+v.z**2)
            if not all(map(math.isfinite,(*pos,speed))):
                raise ValueError('nonfinite odometry')
            ready=False
            if spatial:
                if corner and phase in ('EXIT','ACTIVE') and pos[0]<-14.6 and pos[1]<5.15:
                    abort('left the observed turn toward the blind side')
                if not HEIGHT_BAND[0]<=pos[2]<=HEIGHT_BAND[1]:
                    abort('height outside simulation envelope: '+str(pos))
                if not scan or abs((stamp-scan[0].header.stamp).to_sec())>.6:
                    abort('missing or stale sensor cloud')
                if prev_scan is not scan[0]:
                    prev_scan=scan[0]
                    try:
                        checked_points+=check_scan(stamp.to_sec(),pos,xyz_view(prev_scan),plan[0])
                        checks+=1
                        if phase=='WATCH':
                            scan_time=prev_scan.header.stamp.to_sec()
                            clear=(speed<.12 and math.dist(pos,TURN)<.15 and
                                   0<=stamp.to_sec()-scan_time<.35 and
                                   view_clear(pos,xyz_view(prev_scan)))
                            ready=gate.ready(scan_time,clear)
                            print('GATE %.3f'%t,clear,gate.frames,flush=True)
                    except ValueError as err:
                        abort(str(err))
            old=phase
            goal=None
            if phase=='READY':
                if math.dist(pos,SPAWN)>.2 or speed>.1:
                    raise RuntimeError('wrong start')
                goal,phase=TURN,'TURN'
            elif corner and phase=='TURN' and p.y>=3.65:
                trigger.publish(Time(data=stamp))
                phase='APPROACH'
            elif phase=='APPROACH' and math.dist(pos,TURN)<.15 and speed<.12:
                phase,watch='WATCH',t
            elif phase=='WATCH':
                if ready:
                    phase,goal='EXIT',EXIT
                elif t-watch>=11.:
                    phase='HELD'
            elif phase=='EXIT' and math.dist(pos,EXIT)<.14 and speed<.12:
                phase,goal='ACTIVE',END
            elif phase=='TURN' and math.dist(pos,TURN)<.15 and speed<.12:
                goal,phase=END,'FLY'
            elif phase=='FLY' and p.x>=TRIGGER_X and v.x>.10:
                trigger.publish(Time(data=stamp))
                phase='ACTIVE'
            elif phase=='ACTIVE':
                observed,reopened=free[0]
                if retry.ready(t,math.dist(pos,END),speed,stamp.to_sec()-observed,reopened):
                    goal=END
                    print('%.3f RETRY original goal'%t,END,'approach' if speed>.12 else 'stop',flush=True)
                if math.dist(pos,END)<=.20 and speed<=.12:
                    if stable is None:
                        stable=t
                    if t-stable>=1:
                        phase='DONE'
                else:
                    stable=None
            if goal:
                target=PoseStamped()
                target.header.frame_id='world'
                target.header.stamp=rospy.Time.now()
                target.pose.position.x,target.pose.position.y,target.pose.position.z=goal
                target.pose.orientation.w=1.
                goals.publish(target)
            log.writerow([stamp.to_nsec(),t,phase,*pos,speed,*(goal or ('','',''))])
            if old!=phase:
                print('%.3f'%t,phase,pos,speed,flush=True)
                phases.publish(phase)
                f.flush()
            if phase in ('DONE','HELD'):
                if spatial:
                    print('GUARD scans',checks,'future samples',checked_points,flush=True)
                    if not checked_points:
                        abort('no trajectory samples')
                sleep(.3)
                return
            if t>(40 if corner else 30):
                raise RuntimeError('arrival timeout')
        raise RuntimeError('simulation stopped')


if __name__=='__main__':
    fly()
