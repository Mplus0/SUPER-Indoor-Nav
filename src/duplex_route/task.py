"""One live navigation task. All times and positions come from world odometry."""
from concurrent.futures import ThreadPoolExecutor
import math
from time import perf_counter

from src.nav_targets import Pose
from .planner import NoRoute
from .stairs import FLOOR, stair_at

FINISHED = ('idle', 'arrived', 'cancelled', 'failed')
STOPPING = ('pausing', 'cancelling', 'changing', 'recovering')


def xyz(p):
    return (p.x, p.y, p.z)


class Task:
    def __init__(self, grid, publish, obstacles, stall=8., retries=2):
        self.grid = grid
        self.publish = publish
        self.obstacles = obstacles
        self.stall, self.retries = stall, retries
        self.worker = ThreadPoolExecutor(max_workers=1)
        self.job = None
        self.state, self.reason = 'idle', ''
        self.task_id = self.replans = self.index = 0
        self.path = []
        self.rolling = False
        self.pose = self.target = self.leg = None
        self.stamp = self.speed = None
        self.stable = None
        self.crossings = []
        self.planning_ms = []

    def status(self):
        return dict(task_id=self.task_id, state=self.state, reason=self.reason,
                    pose=vars(self.pose) if self.pose else None, stamp=self.stamp,
                    speed_mps=self.speed, target=vars(self.target) if self.target else None,
                    error_m=math.dist(xyz(self.pose),xyz(self.target)) if self.target and self.pose else None,
                    waypoint=self.leg, waypoint_index=self.index, waypoint_count=len(self.path),
                    replans=self.replans, crossings=self.crossings, mode=self.grid.mode,
                    planning_ms=list(self.planning_ms),
                    grid=str(self.grid.path),
                    grid_sha256=self.grid.digest)

    def finish(self, state, reason=''):
        if self.job:
            self.job.cancel()
            self.job = None
        self.state, self.reason = state, reason
        self.leg = self.stable = None

    def plan(self):
        blocked = self.obstacles() if self.replans else None
        self.submit_plan(self.grid.plan, xyz(self.pose), xyz(self.target), blocked)

    def submit_plan(self, planner, *args):
        def search():
            before = perf_counter()
            path = planner(*args)
            return path, (perf_counter() - before) * 1000

        self.state = 'planning'
        self.job = self.worker.submit(search)

    def send(self, point, yaw):
        self.leg = tuple(float(x) for x in point)
        self.best = math.dist(self.leg, xyz(self.pose))
        self.sent = self.progress = self.stamp
        self.stable = None
        self.publish(Pose(*self.leg,yaw))

    def stop(self, state):
        # SUPER ignores a goal within 10 cm. Ask for a nearby hover along the
        # current leg, then confirm the stop from odometry before changing tasks.
        if self.state in STOPPING:
            self.state = state
            return
        if self.job:
            self.job.cancel()
            self.job = None
        self.state = state
        self.sent = self.stamp
        self.stable = None
        if self.leg is None:
            return
        pos = xyz(self.pose)
        remaining = math.dist(pos,self.leg)
        if remaining <= .25:
            return
        advance = min(remaining, max(.22, self.speed**2/4 + .10))
        hold = [a+(b-a)*advance/remaining for a,b in zip(pos,self.leg)]
        self.send(hold,self.pose.yaw)

    def command(self, action, target=None):
        if action in ('navigate','change_goal'):
            if action=='navigate' and self.state not in FINISHED:
                raise ValueError('task active, use change_goal')
            if action=='change_goal' and self.state in FINISHED:
                raise ValueError('no active task to replace')
            self.grid.endpoint(xyz(target))
            self.task_id += 1
            self.planning_ms.clear()
            self.target = target
            self.path, self.crossings = [], []
            self.index = self.replans = 0
            self.reason = ''
            if self.state in FINISHED:
                self.plan()
            elif self.state != 'paused':
                self.stop('changing')
        elif action=='pause' and self.state in ('planning','flying','changing','recovering'):
            self.stop('pausing')
        elif action=='resume' and self.state=='paused':
            self.plan()
        elif action=='cancel' and self.state not in FINISHED:
            self.stop('cancelling')
        else:
            raise ValueError(f'cannot {action} while {self.state}')

    def tick(self, stamp, pose, speed, vz=0.):
        if self.stamp is not None:
            if stamp <= self.stamp:
                return
            if stamp-self.stamp > .5:
                self.stable = None
        self.stamp, self.pose, self.speed = stamp, pose, speed
        if self.state in STOPPING:
            if speed>.08 or (self.leg is not None and math.dist(xyz(pose),self.leg)>.25):
                self.stable = None
                if stamp-self.sent>8:
                    self.finish('failed','hover not confirmed')
                return
            if self.stable is None:
                self.stable = stamp
            if stamp-self.stable < .5:
                return
            self.leg = None
            if self.state=='pausing':
                self.finish('paused')
            elif self.state=='cancelling':
                self.finish('cancelled')
            elif self.state=='recovering' and self.replans>=self.retries:
                self.finish('failed','no progress after retries')
            else:
                if self.state=='recovering':
                    self.replans += 1
                self.plan()
            return
        if self.state=='planning':
            if not self.job.done():
                return
            try:
                route, elapsed = self.job.result()
                self.planning_ms.append(elapsed)
            except NoRoute as exc:
                self.finish('failed',str(exc))
                return
            self.job = None
            self.path = route[1:].tolist()
            self.index = 0
            self.crossings = []
            # A recovery path can include a temporary obstacle overlay. Follow
            # its checked segments exactly instead of cutting across a corner.
            self.rolling = (self.grid.mode == 'stairs' and not self.replans
                            and any(stair_at(p) for p in route))
            for a,b in zip(route,route[1:]):
                if (a[2] < FLOOR) != (b[2] < FLOOR):
                    x = a[0]+(b[0]-a[0])*(FLOOR-a[2])/(b[2]-a[2])
                    stairs = 'west' if x<0 else 'east' if x<34 else 'exterior'
                    self.crossings.append(stairs+('_up' if b[2]>a[2] else '_down'))
            self.state = 'flying'
            self.reason = ''
            self.next_leg()
            return
        if self.state!='flying':
            return
        distance = math.dist(xyz(pose),self.leg)
        if distance < self.best-.08:
            self.best, self.progress = distance,stamp
        final = self.index==len(self.path)
        if (self.rolling and not final and distance < .85 and speed >= .1
                and abs(vz) < .8 and self.grid.can_roll(xyz(pose),self.leg,self.path[self.index])):
            self.next_leg()
            return
        if distance <= (.30 if final else .22) and speed<=.08:
            if self.stable is None:
                self.stable = stamp
            if not final:
                self.next_leg()
            elif stamp-self.stable>=1.:
                self.finish('arrived')
            return
        self.stable = None
        if stamp-self.progress>=self.stall or stamp-self.sent>=25:
            self.reason = 'segment timed out' if stamp-self.sent>=25 else 'no progress'
            self.stop('recovering')

    def next_leg(self):
        pos = xyz(self.pose)
        while self.index < len(self.path)-1 and math.dist(pos,self.path[self.index])<.22:
            self.index += 1
        goal = self.path[self.index]
        self.index += 1
        yaw = self.target.yaw if self.index==len(self.path) else math.atan2(goal[1]-pos[1],goal[0]-pos[0])
        self.send(goal,yaw)
