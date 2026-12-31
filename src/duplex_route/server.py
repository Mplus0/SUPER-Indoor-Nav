"""ROS 1 navigation for an already running duplex simulation."""
import argparse
import json
import math
import os
import time
from pathlib import Path
from threading import Lock

import numpy as np
import rosgraph
import rospy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
from sensor_msgs.point_cloud2 import read_points
from std_srvs.srv import Trigger
from duplex_route.srv import Navigate, SetMap

from src.nav_targets import Pose
from src.nav_targets.ros1 import FRAME, GOAL, ODOM, check_graph, goal_message, read_odom
from .planner import ROOT, LiveGrid
from .task import Task, FINISHED

MAPS = {name: ROOT/'maps'/('duplex_'+name)/'grid.npz' for name in ('manual','guided')}


class Server:
    def __init__(self, grid, stall, retries, corridor_hold=False):
        self.lock = Lock()
        self.master = rosgraph.Master(rospy.get_name())
        self.graph()
        self.publisher = rospy.Publisher(GOAL,PoseStamped,queue_size=1)
        self.cloud = None
        self.task = Task(grid,self.send,self.obstacles,stall,retries)
        self.corridor = None
        if corridor_hold:
            from src.dynamic_obstacle_demo.hold_service import install
            self.corridor = install(self)
        self.odom = rospy.Subscriber(ODOM,Odometry,self.update,queue_size=10)
        self.local = rospy.Subscriber('/fsm_node/rog_map/inf_occ',PointCloud2,
                                      self.observe,queue_size=1,buff_size=2**24)
        self.watch = rospy.Timer(rospy.Duration(.2),self.watchdog)
        services = {'navigate': Navigate, 'change_goal': Navigate, 'set_map': SetMap,
                    'pause': Trigger, 'resume': Trigger, 'cancel': Trigger, 'get_status': Trigger}
        for action,kind in services.items():
            rospy.Service('/duplex_nav/'+action,kind,lambda req, op=action: self.handle(op,req))
        rospy.loginfo('Navigation ready, map %s, mode %s, corridor hold %s',
                      grid.path,grid.mode,corridor_hold)

    def graph(self):
        state = self.master.getSystemState()
        if set(dict(state[0]).get('/planning/pos_cmd',[]))!={'/fsm_node'}:
            raise RuntimeError('SUPER must be the only position command source')
        if dict(state[1]).get('/debug/ground_truth'):
            raise RuntimeError('ground truth subscriber present')
        return check_graph(state,rospy.get_name())

    def send(self, pose):
        if self.publisher.get_num_connections() < self.graph():
            raise RuntimeError('waiting for SUPER goal connection')
        msg = goal_message(PoseStamped(),pose,rospy.Time.now())
        self.publisher.publish(msg)
        rospy.loginfo('task %d %s goal %s',self.task.task_id,self.task.state,pose)

    def observe(self, msg):
        if msg.header.frame_id==FRAME:
            self.cloud = msg

    def obstacles(self):
        cloud = self.cloud
        if cloud is None or abs((rospy.Time.now()-cloud.header.stamp).to_sec())>2:
            return None
        return np.array(list(read_points(cloud,('x','y','z'),skip_nans=True)))

    def update(self, msg):
        v = msg.twist.twist.linear
        speed = math.hypot(v.x,v.y,v.z)
        with self.lock:
            try:
                if not math.isfinite(speed) or abs((rospy.Time.now()-msg.header.stamp).to_sec())>.5:
                    return
                self.task.tick(msg.header.stamp.to_sec(),read_odom(msg),speed,v.z)
            except RuntimeError as exc:
                self.task.finish('failed',str(exc))
                rospy.logerr_throttle(2,str(exc))

    def watchdog(self, event):
        with self.lock:
            if self.task.state not in FINISHED and rospy.get_time()-self.task.stamp>.5:
                self.task.finish('failed','odometry timeout, hover unconfirmed')

    def handle(self, action, req):
        with self.lock:
            task = self.task
            try:
                if action=='get_status':
                    status = task.status()
                    status['avoidance'] = self.corridor.phase if self.corridor else 'off'
                    return True,json.dumps(status)
                if action=='set_map':
                    if task.state not in FINISHED:
                        raise ValueError('finish or cancel the task before switching maps')
                    task.grid = LiveGrid(MAPS.get(req.path,req.path), mode=task.grid.mode,
                                         avoidance=task.grid.avoidance)
                    task.finish('idle')
                    task.target = None
                    task.index = task.replans = 0
                    task.path, task.crossings = [], []
                else:
                    self.graph()
                    if task.pose is None or abs(rospy.get_time()-task.stamp)>.5:
                        raise RuntimeError('no fresh odometry')
                    target = Pose(req.x,req.y,req.z,req.yaw) if action in ('navigate','change_goal') else None
                    task.command(action,target)
                if self.corridor:
                    self.corridor.owner = None
                    self.corridor.phase = 'standby'
                rospy.loginfo('%s task %d -> %s',action,task.task_id,task.state)
                return True,json.dumps(task.status())
            except (ValueError,RuntimeError,OSError,KeyError) as exc:
                return False,json.dumps(dict(task.status(),rejected=str(exc)))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--map',default='manual',help='manual, guided, or a v2 grid.npz path')
    parser.add_argument('--mode', choices=('stairs','fast'), default='stairs',
                        help='follow the indoor stairs (default) or use unrestricted 3D search')
    parser.add_argument('--stall',type=float,default=8.)
    parser.add_argument('--retries',type=int,default=2)
    guard = parser.add_mutually_exclusive_group()
    guard.add_argument('--avoidance',action='store_true',help='monitor first-floor corridor and yield to pedestrians')
    guard.add_argument('--corridor-hold',action='store_true',help='provide the service for an external guard only')
    args = parser.parse_args(rospy.myargv()[1:])
    if not 0<args.stall<=25 or not 0<=args.retries<=5:
        parser.error('expected 0 < stall <= 25 and 0 <= retries <= 5')
    if os.getenv('SCENE')!='duplex':
        parser.error('expected the duplex simulator')
    deadline = time.monotonic()+30
    while not rosgraph.is_master_online():
        if time.monotonic() >= deadline:
            parser.error('start the duplex simulator first')
        time.sleep(.2)
    rospy.init_node('duplex_nav',anonymous=True)
    rospy.wait_for_message(ODOM,Odometry,timeout=30)
    if Path('/ws/run/duplex/source.sha256').read_text().strip() != (ROOT/'docker/maps.sha256').read_text().split()[0]:
        parser.error('scene digest mismatch')
    grid = LiveGrid(MAPS.get(args.map,args.map), mode=args.mode,
                    avoidance=args.avoidance or args.corridor_hold)
    if args.avoidance:
        rospy.wait_for_message('/cloud_registered',PointCloud2,timeout=30)
    server = Server(grid,args.stall,args.retries,grid.avoidance)
    if args.avoidance:
        from src.dynamic_obstacle_demo.live_guard import monitor
        monitor(server)
    else:
        rospy.spin()


if __name__=='__main__':
    main()
