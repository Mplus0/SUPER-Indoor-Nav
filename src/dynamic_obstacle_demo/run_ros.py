"""Opt-in ROS 1 single-intersection trial. No direct position commands."""
import argparse
import csv
from math import sqrt
import os
from pathlib import Path
from time import monotonic, sleep, time_ns

import rospy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Time, String
from visualization_msgs.msg import Marker
from perception import Tracker, xyz_view

from scenario import Trial, PERSON_RADIUS


def run(mode, require_recorder=False):
    if os.getenv('SCENE') != 'duplex':
        raise RuntimeError('requires SCENE=duplex')
    rospy.init_node('corridor_trial')
    goals = rospy.Publisher('/goal', PoseStamped, queue_size=1)
    markers = rospy.Publisher('/corridor/person', Marker, queue_size=1)
    phase_pub = rospy.Publisher('/corridor/phase', String, queue_size=1, latch=True)
    trigger = rospy.Publisher('/corridor/start', Time, queue_size=1, latch=True)
    tracker = Tracker()
    scans = []
    armed = None

    def scan(cloud):
        if armed is None or cloud.header.stamp <= armed:
            return
        scans[:] = [tracker.scan(cloud.header.stamp.to_sec(),xyz_view(cloud))]

    if mode == 'lidar':
        listener = rospy.Subscriber('/cloud_registered',PointCloud2,scan,queue_size=1,
                                    buff_size=8388608)
    latest = []

    def receive(msg):
        latest[:] = [msg]

    sub = rospy.Subscriber('/lidar_slam/odom', Odometry, receive, queue_size=1)
    for topic in ('/cloud_registered', '/fsm_node/rog_map/occ'):
        cloud = rospy.wait_for_message(topic, PointCloud2, timeout=60)
        if cloud.header.frame_id != 'world' or not cloud.width * cloud.height:
            raise RuntimeError('bad cloud ' + topic)
    deadline = monotonic() + 15
    # Recording starts before the goal topic exists. Allow rosbag's topic
    # discovery and the TCP handshake to finish before issuing the first goal.
    while not (goals.get_num_connections() >= (2 if require_recorder else 1) and latest):
        if monotonic() > deadline or rospy.is_shutdown():
            raise RuntimeError('missing goal subscriber, recorder or odometry')
        sleep(.05)
    publishers, subscribers, _ = rospy.get_master().getSystemState()[2]
    if mode == 'lidar' and (not trigger.get_num_connections() or
            dict(publishers).get('/cloud_registered') != ['/corridor_scene']):
        raise RuntimeError('missing dynamic scene or competing cloud source')
    if require_recorder and '/corridor_recorder' not in dict(subscribers).get('/goal', []):
        raise RuntimeError('rosbag not subscribed to /goal')
    if (set(dict(publishers).get('/goal', [])) != {rospy.get_name()} or
            '/fsm_node' not in dict(subscribers).get('/goal', [])):
        raise RuntimeError('requires exclusive /goal publication to /fsm_node')

    trial = Trial(mode)
    output = Path('/ws/corridor')
    output.mkdir(exist_ok=True)
    path = output / ('%s-%d.csv' % (mode, time_ns()))
    print('CSV', path, flush=True)
    first = prev = None
    with path.open('x', newline='') as log:
        writer = csv.writer(log)
        writer.writerow(['stamp_ns','elapsed_s','mode','phase','x','y','z','speed_m_s',
                         'person_x','person_y','min_gap_m','new_goal_x','new_goal_y','new_goal_z',
                         'scan_s','scan_state','vy_est'])
        while not rospy.is_shutdown():
            msg = latest[0]
            stamp = msg.header.stamp
            if msg.header.frame_id != 'world' or abs((rospy.Time.now() - stamp).to_sec()) > .25:
                raise RuntimeError('stale odometry or wrong frame')
            if stamp == prev:
                sleep(.005)
                continue
            prev = stamp
            if first is None:
                first = stamp
            t = (stamp - first).to_sec()
            p, v = msg.pose.pose.position, msg.twist.twist.linear
            speed = sqrt(v.x**2 + v.y**2 + v.z**2)
            before = trial.phase
            observation = None
            if scans:
                when,state,track = scans[0]
                observation = (when-first.to_sec(),state,track)
            goal, person = trial.step(t, (p.x, p.y, p.z), speed, observation)
            if mode=='lidar' and armed is None and trial.started is not None:
                armed = stamp
                trigger.publish(Time(data=stamp))
            if goal:
                target = PoseStamped()
                target.header.frame_id, target.header.stamp = 'world', rospy.Time.now()
                target.pose.position.x, target.pose.position.y, target.pose.position.z = goal
                target.pose.orientation.w = 1.
                goals.publish(target)
            if person:
                m = Marker()
                m.header.frame_id, m.header.stamp = 'world', stamp
                m.ns, m.type = 'pedestrian', Marker.CYLINDER
                m.pose.position.x, m.pose.position.y, m.pose.position.z = *person[:2], .85
                m.pose.orientation.w = 1.
                m.scale.x = m.scale.y = 2 * PERSON_RADIUS
                m.scale.z = 1.70
                m.color.r, m.color.g, m.color.a = 1., .45, .95
                m.lifetime = rospy.Duration(.5)
                markers.publish(m)
            writer.writerow([stamp.to_nsec(), t, mode, trial.phase, p.x, p.y, p.z, speed,
                             *(person[:2] if person else ('','')), trial.min_gap if person else '',
                             *(goal or ('','','')),*(observation[:2] if observation else ('','')),
                             person[2] if person else ''])
            if before != trial.phase:
                phase_pub.publish(trial.phase)
                print('%.2f s' % t, trial.phase, flush=True)
                log.flush()
            if trial.phase == 'DONE':
                return
        raise RuntimeError('ROS stopped before arrival')


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('mode', choices=['empty', 'cross', 'blocked', 'lidar'])
    parser.add_argument('--require-recorder', action='store_true')
    args = parser.parse_args()
    run(args.mode, args.require_recorder)
