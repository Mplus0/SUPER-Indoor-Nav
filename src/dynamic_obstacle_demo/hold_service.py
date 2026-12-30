"""Optional navigation-side adapter. All commands run under the normal server lock."""
import json
import math
import numpy as np


def validate_line(task, y):
    x, old, z = task.pose.x, task.pose.y, task.pose.z
    if not (-17.4<x<-6.4 and 2.85<old<6.95 and 2.85<y<6.95 and
            1.0<=z<=1.9 and .3<=abs(y-old)<=2.8):
        raise ValueError('outside lateral workspace')
    for q in np.linspace(old,y,1+math.ceil(abs(y-old)/.04)):
        index = task.grid.endpoint((x,q,z))
        if task.grid.clearance[tuple(index)]<.59:
            raise ValueError('unknown or narrow lateral segment')
    return (x,y,z)


class Holds:
    def __init__(self):
        self.owner = None

    def command(self, task, request, now):
        if (task.task_id!=request.task_id or task.stamp is None or
                not 0<=now-task.stamp<=.5):
            raise ValueError('task changed or odometry stale')
        action=request.action
        if action=='pause' and task.state=='flying':
            task.command('pause')
            self.owner = task.task_id
            return
        # During braking, redirect the hover request only. Resume still requires
        # a fully confirmed stop, same owner and a fresh scan.
        braking=action=='aside' and task.state=='pausing' and task.speed<=1.05
        stopped=task.state=='paused' and task.speed<=.08
        if (self.owner!=task.task_id or not (stopped or braking) or
                not 0<=now-request.scan_stamp<=.40):
            raise ValueError('not a current guarded hover')
        if action=='resume':
            task.command('resume')
            self.owner=None
        elif action=='aside':
            point=validate_line(task,request.hold_y)
            task.send(point,task.pose.yaw)
            task.state='pausing'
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
