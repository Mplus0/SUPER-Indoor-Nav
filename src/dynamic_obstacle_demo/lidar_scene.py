"""Simulation side only: intersect MARSIM return rays with a moving cylinder."""
import numpy as np
from perception import xyz_view
from scenario import actor, PERSON_RADIUS


def intersect(points, eye, center, rng):
    # Only replace a return if the finite cylinder is nearer than that return.
    # Each ray ends at the first hit, keeping intensity and the PCL layout.
    origin = np.asarray(eye,dtype=np.float32)
    d = points-origin
    a = d[:,0]**2+d[:,1]**2
    off = origin[:2]-center[:2]
    b = d[:,0]*off[0] + d[:,1]*off[1]
    disc = b*b-a*(off.dot(off)-PERSON_RADIUS**2)
    idx = np.flatnonzero((disc>=0)&(a>1.e-8)&(b<0))
    if not len(idx):
        return 0
    root = np.sqrt(disc[idx])
    enter = (-b[idx]-root)/a[idx]
    leave = (-b[idx]+root)/a[idx]
    dz = d[idx,2]
    # Also handle downward returns onto the cap if SUPER climbs above 1.70 m.
    moving = abs(dz)>1.e-9
    z0 = -origin[2]/np.where(moving,dz,1.)
    z1 = (1.70-origin[2])/np.where(moving,dz,1.)
    enter=np.maximum(enter,np.where(moving,np.minimum(z0,z1),-np.inf))
    leave=np.minimum(leave,np.where(moving,np.maximum(z0,z1),np.inf))
    keep = ((enter>0)&(enter<1)&(leave>=enter)&
            (moving|((origin[2]>=0)&(origin[2]<=1.70))))
    idx = idx[keep]
    delta = d[idx]*enter[keep,None]
    noise = rng.normal(0,.005,len(idx))/np.maximum(.01,np.linalg.norm(delta,axis=1))
    points[idx] = origin+delta*(1+noise[:,None])
    return len(idx)


def main():
    import os
    from headon import people, MODES
    from encounters import REACTIVE,CORNERS,partition,notice
    from geometry_msgs.msg import PoseArray, Pose
    import sys
    import rospy
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import PointCloud2
    from std_msgs.msg import Time
    mode = sys.argv[1]
    rospy.init_node('corridor_scene')
    pub = rospy.Publisher('/cloud_registered', PointCloud2, queue_size=1)
    truth = rospy.Publisher('/corridor/actors',PoseArray,queue_size=1) if mode in MODES else None
    rng = np.random.default_rng(int(os.getenv('HEADON_NOISE_SEED','37')) if mode in MODES else 37)
    reaction=rospy.Publisher('/corridor/reaction',Time,queue_size=1,latch=True)
    state = {'eye':None, 'start':None, 'noticed':None}

    def odom(msg):
        p = msg.pose.pose.position
        state['eye'] = (msg.header.stamp.to_sec(),(p.x,p.y,p.z))

    def trigger(msg):
        state['start'] = msg.data.to_sec()

    def render(msg):
        eye, start = state['eye'], state['start']
        t = msg.header.stamp.to_sec()
        if not eye or abs(eye[0]-t)>.25:
            return
        if mode in CORNERS or mode=='corner_pair':
            data=bytearray(msg.data)
            partition(xyz_view(msg,data),eye[1])
            msg.data=bytes(data)
        if start is not None and t>=start:
            if mode in MODES:
                if mode in REACTIVE and state['noticed'] is None and notice(mode,eye[1],people(mode,t-start)[0]):
                    state['noticed']=t-start
                    reaction.publish(Time(data=msg.header.stamp))
                targets = people(mode,t-start,state['noticed'])
                poses=PoseArray(header=msg.header)
                for x,y in targets:
                    pose=Pose()
                    pose.position.x,pose.position.y=x,y
                    pose.orientation.w=1.
                    poses.poses.append(pose)
                truth.publish(poses)
            else:
                targets=[] if mode=='empty' else [actor(mode,t-start)]
            if targets:
                data = bytearray(msg.data)
                for target in targets:
                    intersect(xyz_view(msg,data),eye[1],target,rng)
                msg.data = bytes(data)
        pub.publish(msg)

    rospy.Subscriber('/lidar_slam/odom',Odometry,odom,queue_size=1)
    rospy.Subscriber('/corridor/start',Time,trigger,queue_size=1)
    rospy.Subscriber('/corridor/raw',PointCloud2,render,queue_size=1,buff_size=8388608)
    rospy.spin()


if __name__=='__main__':
    main()
