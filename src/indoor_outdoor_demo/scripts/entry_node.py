#!/usr/bin/env python3
"""ROS 1 adapter for the duplex simulation. Never sends position commands."""
import json
import math
import os
from pathlib import Path
from queue import SimpleQueue
import time
from xmlrpc.client import ServerProxy

import rosgraph
import rospy
import yaml
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import String

from indoor_outdoor_demo.mission import Mission, check_graph, point


def xyz(v):
    return point((v.x, v.y, v.z))


def profile(cfg):
    if os.environ.get('SCENE') != 'duplex':
        raise RuntimeError('SCENE must be duplex')
    folder = Path('/ws/run/duplex')
    sim = yaml.safe_load((folder/'sim.yaml').read_text())
    planner = yaml.safe_load((folder/'super.yaml').read_text())
    start = point([sim['init_position'][k] for k in 'xyz'])
    if (math.dist(start, cfg['spawn']) > .02
            or not abs(math.remainder(sim['init_yaw']-cfg['yaw'], 2*math.pi)) <= .02
            or planner['fsm']['click_goal_topic'] != '/goal'
            or not planner['fsm']['click_height'] <= -5
            or planner['rog_map']['inflation_step'] != 3
            or not 0 < planner['traj_opt']['boundary']['max_vel'] <= 1.0):
        raise RuntimeError('Expected the plaza configuration from docs/handover.md')
    return {'spawn': start, 'yaw_rad': sim['init_yaw'], 'scene': 'duplex',
            'max_vel': planner['traj_opt']['boundary']['max_vel'],
            'map_sha256': (folder/'source.sha256').read_text().strip()}


def goal_connected():
    """Master registration can precede the actual TCPROS handshake."""
    with ServerProxy(rospy.get_node_uri()) as node:
        code, message, rows = node.getBusInfo(rospy.get_name())
    if code != 1:
        raise RuntimeError('Unable to inspect subscribers: ' + message)
    return {r[1] for r in rows if r[2] == 'o' and r[4] == '/goal' and r[5]}


def ready_for_goal(peers, subscribers):
    # Wait for the planner even if rosbag connected first, and vice versa.
    return '/fsm_node' in peers and all(
        name in peers for name in subscribers if name.startswith('/record_'))


def send(publisher, target, yaw):
    msg = PoseStamped()
    msg.header.stamp = rospy.Time.now()
    msg.header.frame_id = 'world'
    msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = target
    msg.pose.orientation.z = math.sin(yaw/2)
    msg.pose.orientation.w = math.cos(yaw/2)
    publisher.publish(msg)


def run(cfg, log):
    mission = Mission(cfg)
    master = rosgraph.Master(rospy.get_name())
    me = rospy.get_name()
    explorer = cfg['explorer']
    if me == explorer or rospy.resolve_name('/goal') != '/goal':
        raise RuntimeError('Unexpected node name or goal remap')
    execute = cfg['execute']
    if type(execute) is not bool:
        raise ValueError('Use a Boolean execute parameter')
    log('configuration', profile=profile(cfg), config=cfg, route=mission.goals)

    def graph(allowed=(), required=None):
        pubs, subs, _ = map(dict, master.getSystemState())
        check_graph(pubs, subs, allowed, required)
        return subs['/goal']

    def sample(msg):
        if msg.header.frame_id != 'world':
            raise RuntimeError('Odometry must use world')
        return (msg.header.stamp.to_sec(), xyz(msg.pose.pose.position),
                math.hypot(*xyz(msg.twist.twist.linear)))

    graph()
    first = rospy.wait_for_message('/lidar_slam/odom', Odometry, timeout=10)
    stamp, start, speed = sample(first)
    # A separate instance verifies the spawn before advertising any publisher.
    Mission(cfg).tick(rospy.get_time(), stamp, start, speed)
    graph()
    log('preflight_ok', xyz=start, odom_stamp=stamp, execute=execute)
    if not execute:
        return

    latest = [None]
    events = SimpleQueue()
    odom_sub = rospy.Subscriber('/lidar_slam/odom', Odometry,
                                lambda msg: latest.__setitem__(0, msg), queue_size=1)
    watch = None
    publisher = rospy.Publisher('/goal', PoseStamped, queue_size=1, latch=False)
    try:
        deadline = time.monotonic()+10
        while not rospy.is_shutdown():
            subscribers = graph([me], me)
            if latest[0] and publisher.get_num_connections() > 0:
                peers = goal_connected()
                if ready_for_goal(peers, subscribers):
                    log('goal_connected', peers=sorted(peers))
                    break
            if time.monotonic() > deadline:
                raise RuntimeError('Missing odometry or goal connection')
            time.sleep(.05)

        last_graph = 0
        while not rospy.is_shutdown():
            if time.monotonic()-last_graph >= .2:
                graph([me], me) if publisher else graph([explorer])
                last_graph = time.monotonic()
            while not events.empty():
                msg = events.get()
                source = msg._connection_header.get('callerid')
                target = xyz(msg.pose.position)
                mission.observe_goal(source, msg.header.frame_id, msg.header.stamp.to_sec(), target)
                log('exploration_goal', source=source, goal=target, goal_stamp=msg.header.stamp.to_sec())
            stamp, pos, speed = sample(latest[0])
            action = mission.tick(rospy.get_time(), stamp, pos, speed)
            if action:
                name, fields = action
                if name == 'send':
                    subscribers = graph([me], me)
                    if not ready_for_goal(goal_connected(), subscribers):
                        raise RuntimeError('Planner or recording connection lost')
                    send(publisher, fields['goal'], cfg['yaw'])
                elif name == 'release':
                    graph([me], me)
                    publisher.unregister()
                    publisher = None
                    # Subscribe only after releasing, to avoid observing our own goals.
                    watch = rospy.Subscriber('/goal', PoseStamped, events.put, queue_size=10)
                    graph()
                    name = 'handover_ready'
                elif name == 'response_observed':
                    graph([explorer], explorer)
                log(name, xyz=pos, speed_mps=speed, odom_stamp=stamp, **fields)
                if name == 'response_observed':
                    return
            time.sleep(.05)
    finally:
        if publisher is not None:
            publisher.unregister()
        if watch is not None:
            watch.unregister()
        odom_sub.unregister()


def main():
    rospy.init_node('plaza_entry', anonymous=False)
    cfg = rospy.get_param('~')
    folder = Path(cfg['output'])
    folder.mkdir(parents=True, exist_ok=True)
    status = rospy.Publisher('~status', String, queue_size=20, latch=True)
    path = folder/('entry-%d.jsonl' % time.time_ns())
    rospy.loginfo('Event log: %s', path)
    with path.open('x', encoding='utf-8', buffering=1) as stream:
        def log(event, **data):
            line = json.dumps(dict(event=event, time=rospy.get_time(), **data), allow_nan=False)
            stream.write(line+'\n')
            rospy.loginfo(line)
            if not rospy.is_shutdown():
                status.publish(String(data=line))
        try:
            run(cfg, log)
        except Exception as exc:
            log('aborted', reason=str(exc))
            raise
        if rospy.is_shutdown():
            log('interrupted')


if __name__ == '__main__':
    main()
