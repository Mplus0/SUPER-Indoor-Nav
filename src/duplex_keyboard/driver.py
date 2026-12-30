"""ROS 1 manual-only position source. Run separately from the input panel."""
import json
import math
import os
from pathlib import Path
from threading import Lock
import time

import numpy as np
import rosgraph
import rospy
from nav_msgs.msg import Odometry
from quadrotor_msgs.msg import PositionCommand
from sensor_msgs.msg import Joy
from std_msgs.msg import String

from src.duplex_route.planner import Grid, ROOT
from src.nav_targets.ros1 import ODOM, read_odom
from .control import CMD, KEYS, STATUS, TIMEOUT, Control, Input, check_graph


class Inbox:
    def __init__(self):
        self.lock = Lock()
        self.odom = self.keys = None
        self.stop = False

    def receive_odom(self, msg):
        with self.lock:
            self.odom = (time.monotonic(), msg)

    def receive_input(self, msg):
        with self.lock:
            try:
                value = Input.decode(msg.axes, msg.buttons)
            except ValueError:
                self.keys = None
                return
            self.stop |= value.stop
            self.keys = (time.monotonic(), msg.header.stamp.to_sec(), value)

    def sample(self):
        with self.lock:
            now, stamp = time.monotonic(), rospy.get_time()
            keys, odom = None, None
            if self.keys and now-self.keys[0] < TIMEOUT and -.05 <= stamp-self.keys[1] < TIMEOUT:
                keys = self.keys[2]
            if self.stop:
                keys, self.stop = Input(stop=True), False
            if self.odom and now-self.odom[0] < TIMEOUT:
                msg = self.odom[1]
                if -.05 <= stamp-msg.header.stamp.to_sec() < TIMEOUT:
                    odom = msg
            return keys, odom


def command(control, velocity, rate):
    m = PositionCommand()
    m.header.stamp = rospy.Time.now()
    m.header.frame_id = 'world'
    m.position.x, m.position.y, m.position.z = control.xyz
    m.velocity.x, m.velocity.y, m.velocity.z = velocity
    m.yaw, m.yaw_dot = control.yaw, rate
    m.trajectory_flag = m.TRAJECTORY_STATUS_READY
    return m


def main():
    if os.getenv('SCENE') != 'duplex':
        raise RuntimeError('Expected SCENE=duplex')
    deadline = time.monotonic()+60
    while not rosgraph.is_master_online():
        if time.monotonic() >= deadline:
            raise RuntimeError('Start the simulator first')
        time.sleep(.2)
    rospy.init_node('duplex_keyboard', anonymous=True)
    me = rospy.get_name()
    master = rosgraph.Master(me)

    def verify(own=None):
        check_graph(master.getSystemState(),
                    rospy.get_param('/perfect_drone/planner_enabled', None), own)

    for topic in (CMD, ODOM, KEYS, STATUS):
        if rospy.resolve_name(topic) != topic:
            raise RuntimeError('Topic remapping is disabled in manual mode')
    rospy.wait_for_message(ODOM, Odometry, timeout=60)
    verify()
    digest = Path('/ws/run/duplex/source.sha256').read_text().strip()
    if digest != (ROOT/'docker/maps.sha256').read_text().split()[0]:
        raise RuntimeError('Unexpected simulation scene')
    grid = Grid()
    inbox = Inbox()
    rospy.Subscriber(ODOM, Odometry, inbox.receive_odom, queue_size=1, tcp_nodelay=True)
    rospy.Subscriber(KEYS, Joy, inbox.receive_input, queue_size=10, tcp_nodelay=True)
    status = rospy.Publisher(STATUS, String, queue_size=1)
    start = read_odom(rospy.wait_for_message(ODOM, Odometry, timeout=5))
    control = Control((start.x, start.y, start.z), start.yaw, grid)
    verify()
    pub = rospy.Publisher(CMD, PositionCommand, queue_size=1, tcp_nodelay=True)
    verify(me)
    rospy.loginfo('Manual ready. Release movement keys before flying.')
    previous = time.monotonic()
    next_graph = next_status = 0.
    last_state = None
    try:
        while not rospy.is_shutdown():
            if time.monotonic() >= next_graph:
                verify(me)
                next_graph = time.monotonic()+.15
            now = time.monotonic()
            keys, odom = inbox.sample()
            speed = None
            if odom is not None:
                pose = read_odom(odom)
                if math.dist(control.xyz, (pose.x, pose.y, pose.z)) > .20:
                    raise RuntimeError('Position discontinuity. Restart the simulation.')
                v = odom.twist.twist.linear
                speed = math.hypot(v.x, v.y, v.z)
            dt = now-previous
            previous = now
            state, velocity, rate = control.tick(dt, keys, odom is not None)
            pub.publish(command(control, velocity, rate))
            if state != last_state or now >= next_status:
                record = dict(state=state, locked=control.locked, speed=speed,
                              xyz=[pose.x, pose.y, pose.z] if odom else control.xyz.tolist(),
                              yaw=pose.yaw if odom else control.yaw)
                status.publish(String(data=json.dumps(record, allow_nan=False)))
                if state != last_state:
                    rospy.loginfo('Keyboard: %s', state)
                last_state, next_status = state, now+.08
            time.sleep(max(.001, .02-(time.monotonic()-now)))
    finally:
        # Never send a final command into a graph that another publisher owns.
        if not rospy.is_shutdown():
            verify(me)
            pub.publish(command(control, np.zeros(3), 0.))
            time.sleep(.04)
        pub.unregister()


if __name__ == '__main__':
    main()
