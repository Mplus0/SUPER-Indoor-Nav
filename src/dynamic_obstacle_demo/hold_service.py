"""Optional navigation-side adapter. All commands run under the normal server lock."""
import json
import math
import numpy as np


RETREAT = .50


def validate_line(task, y, back=False):
    x, old, z = task.pose.x, task.pose.y, task.pose.z
    if not (-17.4<x<-6.4 and 2.85<old<6.95 and 2.85<y<6.95 and
            1.0<=z<=1.9 and .3<=abs(y-old)<=2.8):
        raise ValueError('outside lateral workspace')
    start=(x,old,z)
    end=(x-RETREAT if back else x,y,z)
    if end[0]<=-17.4:
        raise ValueError('outside rear workspace')
    for q in np.linspace(start,end,1+math.ceil(math.dist(start,end)/.04)):
        index = task.grid.endpoint(tuple(q))
        if task.grid.clearance[tuple(index)]<.59:
            raise ValueError('unknown or narrow lateral segment')
    return end


def resume_past_screen(task, y):
    """Validate a single leading guide before the ordinary route to the target."""
    start=(task.pose.x,task.pose.y,task.pose.z)
    end=(task.target.x,task.target.y,task.target.z)
    via=(start[0]+1.65,y,start[2])
    if not (-17.5<start[0] and via[0]<-6.3 and end[0]>via[0]+.3
            and 3.5<=y<=6.35 and abs(y-start[1])<.65 and 1.<=start[2]<=1.9):
        raise ValueError('outside screen approach')
    grid=task.grid
    for q in np.linspace(start,via,130):
        if grid.clearance[tuple(grid.endpoint(q))]<.59:
            raise ValueError('unsafe guide segment')
    blocked=task.obstacles() if task.replans else None
    def route():
        return np.vstack((start,grid.plan(via,end,blocked)))
    task.job=task.worker.submit(route)
    task.state='planning'


class Holds:
    def __init__(self):
        self.owner = None
        self.phase = 'standby'

    def command(self, task, request, now):
        if (task.task_id!=request.task_id or task.stamp is None or
                not 0<=now-task.stamp<=.5):
            raise ValueError('task changed or odometry stale')
        action=request.action
        if action=='pause' and task.state=='flying':
            task.command('pause')
            self.owner = task.task_id
            self.phase = 'braking'
            return
        # During braking, redirect the hover request only. Resume still requires
        # a fully confirmed stop, same owner and a fresh scan.
        braking=action=='aside' and task.state=='pausing' and task.speed<=1.05
        stopped=task.state=='paused' and task.speed<=.08
        if (self.owner!=task.task_id or not (stopped or braking) or
                not 0<=now-request.scan_stamp<=.40):
            raise ValueError('not a current guarded hover')
        if action=='resume':
            if request.hold_y:
                resume_past_screen(task,request.hold_y)
            else:
                task.command('resume')
            self.owner=None
            self.phase='resuming'
        elif action in ('aside','aside_back'):
            point=validate_line(task,request.hold_y,back=action=='aside_back')
            task.send(point,task.pose.yaw)
            task.state='pausing'
            self.phase=action
        else:
            raise ValueError('unknown guard command')


def install(server):
    import rospy
    from duplex_route.srv import CorridorHold
    control=Holds()

    def callback(req):
        with server.lock:
            task=server.task
            try:
                server.graph()
                control.command(task,req,rospy.get_time())
                return True,json.dumps(task.status())
            except (ValueError,RuntimeError) as exc:
                return False,json.dumps(dict(task.status(),rejected=str(exc)))

    control.service=rospy.Service('/duplex_nav/corridor_hold',CorridorHold,callback)
    return control
