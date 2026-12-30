#!/usr/bin/env python3
import json
import math
from collections import deque
from pathlib import Path

import numpy as np
import rospy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from std_srvs.srv import Trigger

from zhiyi_mapping.frontier import LEVELS, Planner, reachable, subgoal
from zhiyi_mapping.grid import HOVER_Z, ORIGIN, R, SHAPE, SIZE, cells, centres
from zhiyi_mapping.guide import Survey, duplex_guide
from zhiyi_mapping.srv import Snapshot


def xyz(msg):
    return np.array([msg.x, msg.y, msg.z])


class Explorer:
    def __init__(self):
        self.folder = Path(rospy.get_param('~output'))
        self.folder.mkdir(parents=True, exist_ok=True)
        self.events = (self.folder/'events.jsonl').open('w', buffering=1)
        self.timeout = rospy.get_param('~timeout')
        self.stall = rospy.get_param('~stall')
        self.clearance = rospy.get_param('~clearance')
        if not .2 <= self.clearance <= .8:
            raise ValueError('Invalid clearance')
        self.planner = Planner(rospy.get_param('~gain_weight'), rospy.get_param('~cooldown'))
        self.guide = deque(duplex_guide()) if rospy.get_param('~guided') else None
        self.retries = 0
        self.rolling = False
        self.odom = self.goal = self.begin = self.still = None
        self.last_scan = self.empty = 0
        self.state = None
        self.pub = rospy.Publisher('/goal', PoseStamped, queue_size=1)
        self.sub = rospy.Subscriber('/lidar_slam/odom', Odometry, self.update, queue_size=1)
        self.snapshot = rospy.ServiceProxy('/zhiyi_map/snapshot', Snapshot)
        self.save = rospy.ServiceProxy('/zhiyi_map/save', Trigger)
        self.snapshot.wait_for_service(timeout=60)

    def update(self, msg):
        pose, vel = xyz(msg.pose.pose.position), xyz(msg.twist.twist.linear)
        if msg.header.frame_id == 'world' and np.isfinite([pose,vel]).all():
            self.odom = (msg.header.stamp.to_sec(), pose, np.linalg.norm(vel))

    def log(self, event, **fields):
        record = json.dumps(dict(time=rospy.get_time(), event=event, **fields))
        self.events.write(record+'\n')
        rospy.loginfo(record)

    def dispatch(self, goal, pose, **details):
        self.goal = goal
        msg = PoseStamped()
        msg.header.frame_id, msg.header.stamp = 'world', rospy.Time.now()
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = self.goal
        yaw = math.atan2(self.goal[1]-pose[1],self.goal[0]-pose[0])
        msg.pose.orientation.z, msg.pose.orientation.w = math.sin(yaw/2), math.cos(yaw/2)
        self.pub.publish(msg)
        self.best = np.linalg.norm(self.goal-pose)
        self.sent = self.progress = rospy.get_time()
        self.still = None
        self.log('goal', xyz=self.goal.tolist(), **details)

    def guided_step(self, grid, pose):
        self.rolling = False
        while self.guide:
            item = self.guide[0]
            if isinstance(item, Survey):
                goal = item.select(grid,pose)
                if goal is None:
                    self.log('survey_end', region=item.name, views=len(item.visited))
                    self.guide.popleft()
                    continue
                self.dispatch(goal,pose,region=item.name,view=len(item.visited))
                return
            delta = np.asarray(item)-pose
            distance = np.linalg.norm(delta)
            if distance < .24:
                self.guide.popleft()
                continue
            # Long corridor legs exceed SUPER's local search box.
            self.rolling = distance > 11.5
            goal = pose+delta*(8./distance) if self.rolling else np.asarray(item)
            self.dispatch(goal,pose,anchor=item)
            return
        return 'guide_complete'

    def tick(self):
        now = rospy.get_time()
        odom = self.odom
        if not odom or abs(now-odom[0]) >= 1 or not self.pub.get_num_connections():
            self.still = None
            self.empty = 0
            return
        _, pose, speed = odom
        if self.begin is None:
            self.level = int(np.argmin(np.abs(np.asarray(HOVER_Z)-pose[2])))
            if abs(pose[2]-HOVER_Z[self.level]) > .3:
                raise RuntimeError('Start exploration at a duplex floor hover height')
            if self.guide is not None and np.linalg.norm(pose-[-16.,3.48,1.35]) > .3:
                raise RuntimeError('Guided exploration starts in the 1F lobby')
            self.begin = now
            self.log('start', xyz=pose.tolist(), floor=self.level+1, guided=self.guide is not None)
        if now-self.begin >= self.timeout:
            return 'timeout'
        if self.goal is not None:
            distance = np.linalg.norm(self.goal-pose)
            if distance < (1.4 if self.rolling else .22):
                self.log('advance' if self.rolling else 'arrived')
                self.retries = 0
            elif distance < self.best-.12 and now-self.sent < 25:
                self.progress, self.best = now, distance
                return
            elif now-self.progress < self.stall and now-self.sent < 25:
                return
            else:
                self.log('stalled', xyz=self.goal.tolist(), remaining_m=float(distance),
                         cause='segment_timeout' if now-self.sent>=25 else 'no_progress')
                if self.guide is None:
                    self.planner.fail(now,self.step)
                elif not isinstance(self.guide[0], Survey):
                    self.retries += 1
                    if self.retries > 1:
                        return 'anchor_blocked'
            self.goal = None
            self.still = None
            self.empty = 0
        # Guided legs can hand off on approach. Use a fresh observation, without
        # requiring a stop between collinear corridor subgoals.
        if self.guide is None or not self.last_scan:
            if speed > .08:
                self.still = None
                self.empty = 0
                return
            if self.still is None:
                self.still = now
                return
            if now-self.still < .15:
                return
        snap = self.snapshot()
        stamp = snap.stamp.to_sec()
        if stamp <= max(self.last_scan,self.still or 0.) or now-stamp > 3:
            return
        self.last_scan = stamp
        if (snap.frame!='world' or snap.resolution!=R or not np.array_equal(snap.origin, ORIGIN)
                or not np.array_equal(snap.size_xyz,SIZE)):
            raise RuntimeError('Map geometry mismatch')
        grid = np.frombuffer(snap.cells,np.uint8).reshape(SHAPE)
        index = cells(pose)
        if not np.all((index>=0)&(index<SIZE)):
            return 'outside_grid'
        if self.guide is not None:
            return self.guided_step(grid,pose)
        start = (int(index[1]),int(index[0]))
        mask = reachable(grid,start,self.clearance,LEVELS[self.level])
        if mask is None:
            self.empty = 0
            rospy.logwarn_throttle(5,'Current cell lacks observed clearance')
            if now-self.still >= self.stall:
                self.log('stalled', xyz=pose.tolist(), cause='no_clearance')
                return 'no_clearance'
            return
        status, route = self.planner.choose(grid,mask,start,now,LEVELS[self.level])
        current = self.odom
        finished = rospy.get_time()
        if finished-self.begin>=self.timeout:
            return 'timeout'
        if (finished-stamp > 3 or finished-current[0] > 1 or current[2]>.08
                or np.linalg.norm(current[1]-pose)>.1 or not self.pub.get_num_connections()):
            self.empty = 0
            self.still = None
            return
        if status!=self.state:
            self.log('planning', state=status, reachable_cells=int(mask.sum()))
            self.state = status
        self.empty = self.empty+1 if status=='empty' else 0
        if route:
            cost, path = route
            self.step = subgoal(path)
            goal = centres([self.step[1],self.step[0],LEVELS[self.level]])
            goal[2] = HOVER_Z[self.level]
            self.dispatch(goal,current[1],path_m=cost,target_yx=self.planner.target)
        elif self.empty>=3 and now-self.still>=2:
            return 'no_frontier'

    def run(self):
        deadline = rospy.get_time()+60
        rate = rospy.Rate(5)
        while not rospy.is_shutdown():
            now = rospy.get_time()
            if self.begin is None and now>=deadline:
                raise RuntimeError('Missing odometry or SUPER goal subscriber')
            reason = 'timeout' if self.begin is not None and now-self.begin>=self.timeout else self.tick()
            if reason:
                self.log('stop', reason=reason)
                result = self.save()
                self.log('save', success=result.success, message=result.message)
                if not result.success:
                    raise RuntimeError(result.message)
                # Keep mapper available. SUPER maintains its last settled pose.
                rospy.spin()
                return
            rate.sleep()


if __name__ == '__main__':
    rospy.init_node('zhiyi_explore')
    Explorer().run()
