"""Commands for the persistent /duplex_nav server. No client publishes /goal."""
import argparse
import json
import time
import rospy
from std_srvs.srv import Trigger
from duplex_route.srv import Navigate, SetMap

from src.nav_targets import resolve_target
from src.nav_targets.targets import ROOMS
from .task import FINISHED


class Navigator:
    def __init__(self):
        if not rospy.core.is_initialized():
            rospy.init_node('duplex_nav_client',anonymous=True,disable_signals=True)
        rospy.wait_for_service('/duplex_nav/get_status',timeout=10)

    def _call(self, action, service, *args):
        response = rospy.ServiceProxy('/duplex_nav/'+action,service)(*args)
        result = json.loads(response.message)
        if not response.success:
            raise ValueError(result['rejected'])
        return result

    def navigate(self, x, y, z, yaw=0.):
        return self._call('navigate',Navigate,x,y,z,yaw)

    def change_goal(self, x, y, z, yaw=0.):
        return self._call('change_goal',Navigate,x,y,z,yaw)

    def pause(self):
        return self._call('pause',Trigger)

    def resume(self):
        return self._call('resume',Trigger)

    def cancel(self):
        return self._call('cancel',Trigger)

    def get_status(self):
        return self._call('get_status',Trigger)

    def set_map(self, path):
        return self._call('set_map',SetMap,str(path))

    def wait(self, task_id, timeout=180., states=FINISHED):
        deadline = time.monotonic()+timeout
        while time.monotonic()<deadline:
            result = self.get_status()
            if result['task_id']!=task_id:
                raise RuntimeError('task replaced')
            if result['state'] in states or result['state'] in FINISHED:
                return result
            time.sleep(.1)
        raise TimeoutError('client wait timed out, use get_status or cancel')


def main():
    parser = argparse.ArgumentParser()
    commands = parser.add_subparsers(dest='action',required=True)
    for action in ('navigate','change_goal','pause','resume','cancel','get_status','set_map'):
        cmd = commands.add_parser(action)
        if action in ('navigate','change_goal'):
            target = cmd.add_mutually_exclusive_group(required=True)
            target.add_argument('--coord',nargs=4,type=float,metavar=('X','Y','Z','YAW'))
            target.add_argument('--name')
        if action=='set_map':
            cmd.add_argument('path')
        if action not in ('get_status','set_map'):
            cmd.add_argument('--wait',action='store_true')
            cmd.add_argument('--timeout',type=float,default=180.)
    args = parser.parse_args(rospy.myargv()[1:])
    try:
        nav = Navigator()
        operation = getattr(nav,args.action)
        if args.action in ('navigate','change_goal'):
            if args.name is not None:
                room = resolve_target({'kind':'name','name':args.name},json.loads(ROOMS.read_text()))
                args.coord = [room.pose.x,room.pose.y,room.pose.z,room.pose.yaw]
            result = operation(*args.coord)
        elif args.action=='set_map':
            result = nav.set_map(args.path)
        else:
            result = operation()
        if getattr(args,'wait',False):
            expected = {'pause':'paused','cancel':'cancelled'}.get(args.action,'arrived')
            result = nav.wait(result['task_id'],args.timeout,(expected,))
            if result['state']!=expected:
                print(json.dumps(result,ensure_ascii=False))
                return 1
        print(json.dumps(result,ensure_ascii=False))
        return 0
    except (ValueError,RuntimeError,TimeoutError,rospy.ROSException,rospy.ServiceException) as exc:
        print(json.dumps({'error':str(exc)},ensure_ascii=False))
        return 2


if __name__=='__main__':
    raise SystemExit(main())
