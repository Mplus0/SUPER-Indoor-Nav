"""RViz markers generated solely from ROS observations, including during playback."""
import math
import json
import os
import rospy
import numpy as np
from geometry_msgs.msg import Point, PoseArray
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray
from perception import xyz_view
from scenario import END,HOLD
from headon import MODES, OCC, PLAN, sample_plan

rospy.init_node('corridor_display')
pub = rospy.Publisher('/corridor/display',MarkerArray,queue_size=1)
visible = rospy.Publisher('/corridor/visible',PointCloud2,queue_size=1)
state = {'phase':'READY','person':None,'drone':None}
headon=os.getenv('CORRIDOR_CASE') in MODES
trail = []
blue = (.13,.83,1.)
orange = (1.,.59,.14)
green = (.33,1.,.64)
white = (.93,.97,1.)


def cloud(msg):
    points=xyz_view(msg)
    x,y,z=points.T
    part=points[(x>-18)&(x<-6)&(y>(1.6 if headon else 2.9))&(y<8.3)&(z>.28)&(z<1.95)]
    out=PointCloud2(header=msg.header,height=1,width=len(part),point_step=12,
                    row_step=12*len(part),is_dense=True,data=part.tobytes())
    out.fields=[PointField(k,i*4,PointField.FLOAT32,1) for i,k in enumerate('xyz')]
    visible.publish(out)


def odom(msg):
    p=msg.pose.pose.position
    state['drone']=p
    if not trail or math.hypot(p.x-trail[-1].x,p.y-trail[-1].y)>.035:
        trail.append(p)


def plan(msg):
    samples=sample_plan(msg)
    if samples is not None:
        state['plan']=samples


def occupied(msg):
    a=xyz_view(msg)
    x,y,z=a.T
    subset=a[(x>-17.8)&(x<-6.3)&(y>1.6)&(y<6.98)&(z>.28)&(z<1.85)]
    # Project occupied voxels onto the floor to keep the aircraft and tracks visible.
    state['occ']=[Point(x,y,.045) for x,y in np.unique(subset[:,:2],axis=0)] if len(subset) else []


def draw(event):
    p=state['drone']
    if not p:
        return
    scene=MarkerArray()
    def add(kind,pos,scale,color,text='',alpha=1.):
        m=Marker()
        m.header.frame_id='world'
        m.id=len(scene.markers)
        m.type=kind
        m.pose.orientation.w=1.
        m.pose.position=Point(*pos)
        m.scale.x,m.scale.y,m.scale.z=scale
        m.color.r,m.color.g,m.color.b=color
        m.color.a=alpha
        m.text=text
        m.lifetime=rospy.Duration(.45)
        scene.markers.append(m)
        return m
    def label(pos,text,color,size=.22):
        add(Marker.TEXT_VIEW_FACING,pos,(size,)*3,color,text)
    def rod(a,b,r,color):
        m=add(Marker.LINE_LIST,(0,0,0),(r,)*3,color)
        m.points=[Point(*a),Point(*b)]
    targets=[] if os.getenv('CORRIDOR_CASE')=='room3' else [(END,'GOAL',green)]
    if not headon:
        targets.append((HOLD,'HOLD',blue))
    for point,name,color in targets:
        a,b,_=point
        add(Marker.CYLINDER,(a,b,.015),(.58,.58,.03),color,alpha=.55)
        label((a,b-.52,.05),name,color)
    if len(trail)>1:
        m=add(Marker.LINE_STRIP,(0,0,0),(.045,)*3,blue)
        m.points=trail.copy()
    a,b,h=p.x,p.y,p.z
    add(Marker.CUBE,(a,b,h),(.32,.22,.15),blue)
    for i in (-1,1):
        rod((a-.22,b-.22*i,h),(a+.22,b+.22*i,h),.045,white)
        for j in (-1,1):
            add(Marker.CYLINDER,(a+i*.22,b+j*.22,h+.03),(.25,.25,.04),blue)
    label((a,b,h+.55),'UAV',blue)
    person=state['person']
    phase=state['phase']
    persons=[]
    if headon:
        samples=state.get('plan')
        if samples is not None:
            future=samples[samples[:,0]>=rospy.Time.now().to_sec()]
            if len(future)>1:
                m=add(Marker.LINE_STRIP,(0,0,0),(.055,)*3,green)
                m.points=[Point(*q[1:]) for q in future]
        cells=state.get('occ')
        if cells:
            m=add(Marker.CUBE_LIST,(0,0,0),(.080,.080,.025),(1.,.29,.38),alpha=.68)
            m.points=cells
        persons=state.get('actors',[])
        info=state.get('guard')
        if info:
            color={'WAITING':(1.,.35,.27),'PAUSING':orange,'CHECKING CLEARANCE':orange,
                   'ARRIVED':green,'FLYING':blue}.get(phase,white)
            label((-12.,8.65,2.62),'CORRIDOR    /    '+phase,color,.33)
            label((-12.,8.,2.40),'TASK %02d    |    LiDAR TRACKS  %d    |    %s' %
                  (info['task'],len(info.get('tracks',[])),
                   'NO VIEW' if not info.get('valid') else 'BLOCKED' if info.get('blocked') else 'CLEAR'),white,.25)
            for tx,ty,vx in info.get('tracks',[]):
                ring=add(Marker.LINE_STRIP,(0,0,0),(.032,)*3,orange,alpha=.85)
                ring.points=[Point(tx+.50*math.cos(t),ty+.50*math.sin(t),.09)
                             for t in np.linspace(0,2*math.pi,36)]
        else:
            label((-12.,8.,2.35),('BLIND TURN' if os.getenv('CORRIDOR_CASE','').startswith('corner_') else 'HEAD-ON')+'    /    '+phase,green,.30)
    else:
        label((-12.,8.,2.35),'CORRIDOR    /    '+phase,orange if phase=='YIELD' else green,.32)
    if person and abs((rospy.Time.now()-person.header.stamp).to_sec())<.65:
        persons=[person.pose.position]
    for num,q in enumerate(persons,1):
        a,b=q.x,q.y
        add(Marker.CYLINDER,(a,b,.85),(.60,.60,1.70),orange,alpha=.22)
        add(Marker.SPHERE,(a,b,1.52),(.33,.33,.34),orange)
        add(Marker.CYLINDER,(a,b,1.),(.4,.32,.70),orange)
        for i in (-1,1):
            rod((a+i*.10,b,.68),(a+i*.11,b,.06),.13,orange)
            rod((a+i*.18,b,1.28),(a+i*.25,b,.82),.09,orange)
        label((a,b,2.06),'SIM '+str(num) if headon else 'LiDAR TRACK',orange)
    pub.publish(scene)


rospy.Subscriber('/cloud_registered',PointCloud2,cloud,queue_size=1,buff_size=8388608)
rospy.Subscriber('/lidar_slam/odom',Odometry,odom,queue_size=1)
rospy.Subscriber('/corridor/person',Marker,lambda m: state.update(person=m),queue_size=1)
rospy.Subscriber('/corridor/phase',String,lambda m: state.update(phase=m.data),queue_size=1)
if headon:
    rospy.Subscriber('/corridor/decision',String,lambda m:state.update(guard=json.loads(m.data)),queue_size=1)
    from quadrotor_msgs.msg import PolynomialTrajectory
    rospy.Subscriber(PLAN,PolynomialTrajectory,plan,queue_size=10)
    rospy.Subscriber(OCC,PointCloud2,occupied,queue_size=1,buff_size=8388608)
    rospy.Subscriber('/corridor/actors',PoseArray,
                     lambda m:state.update(actors=[p.position for p in m.poses]),queue_size=1)
rospy.Timer(rospy.Duration(.08),draw)
rospy.spin()
