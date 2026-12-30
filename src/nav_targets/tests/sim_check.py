"""Run ONE indoor goal against a freshly started MARSIM + SUPER container."""

import argparse
import json
import math
import os
import signal
import subprocess
import sys
import time
from pathlib import Path

import rosbag
import rosgraph
import rospy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from quadrotor_msgs.msg import PositionCommand
from sensor_msgs.msg import PointCloud2


def check(mode, launch):
    deadline = time.monotonic() + 120
    while not rosgraph.is_master_online():
        if launch.poll() is not None or time.monotonic() > deadline:
            raise RuntimeError("roslaunch failed to start")
        time.sleep(0.2)
    rospy.init_node("nav_targets_check", disable_signals=True)
    goals, commands, occupied, odometry = [], [], [], []

    def on_occupancy(msg):
        if msg.width * msg.height and msg.header.frame_id == "world":
            occupied.append(msg.header.stamp.to_sec())

    subscriptions = [
        rospy.Subscriber("/goal", PoseStamped, goals.append),
        rospy.Subscriber("/planning/pos_cmd", PositionCommand, commands.append),
        rospy.Subscriber("/lidar_slam/odom", Odometry, odometry.append),
        rospy.Subscriber("/fsm_node/rog_map/occ", PointCloud2, on_occupancy, queue_size=1),
    ]
    while len(occupied) < 3:
        if launch.poll() is not None or time.monotonic() > deadline:
            raise RuntimeError("no fresh local occupancy from SUPER")
        time.sleep(0.1)
    start = rospy.wait_for_message("/lidar_slam/odom", Odometry, timeout=5).pose.pose.position
    if math.dist((start.x, start.y, start.z), (-16, 3.48, 1.35)) > 0.02:
        raise RuntimeError("unexpected initial position")
    inputs = {
        "coord": ["--coord", "-16", "4.68", "1.35", "1.5707963"],
        "name": ["--name", "门厅短航段测试点", "--table", "src/nav_targets/examples/indoor_check.json"],
    }
    command = [sys.executable, "-B", "-m", "src.nav_targets", "--ros", *inputs[mode],
               "--radius", "0.30", "--hold", "1", "--timeout", "30", "--max-gap", "0.5"]
    proc = subprocess.run(command, cwd="/project", stdout=subprocess.PIPE, timeout=55)
    for sub in subscriptions:
        sub.unregister()
    with rosbag.Bag(f"/ws/nav-check-{mode}.bag", "w") as bag:
        for topic, messages in [("/goal", goals), ("/planning/pos_cmd", commands),
                                ("/lidar_slam/odom", odometry)]:
            for msg in messages:
                bag.write(topic, msg, msg.header.stamp)
    result = json.loads(proc.stdout)
    result.update(observed_goals=len(goals), observed_commands=len(commands),
                  occupancy_frames=len(occupied), odometry_frames=len(odometry), check_mode=mode)
    print(json.dumps(result, ensure_ascii=False), flush=True)
    if proc.returncode or result["status"] != "arrived":
        raise RuntimeError("arrival not confirmed")
    if len(goals) != 1 or not any(c.header.stamp >= goals[0].header.stamp for c in commands):
        raise RuntimeError("expected exactly one goal and subsequent planner commands")
    p = goals[0].pose.position
    if goals[0].header.frame_id != "world" or (p.x, p.y, p.z) != (-16, 4.68, 1.35):
        raise RuntimeError("unexpected goal on the wire")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("mode", choices=["coord", "name"])
    args = parser.parse_args()
    if os.environ.get("SCENE") != "indoor" or rosgraph.is_master_online():
        sys.exit("Use a fresh indoor container without an existing ROS master")
    logfile = Path("/ws") / ("nav-check-" + args.mode + ".log")
    with logfile.open("w") as stream:
        launch = subprocess.Popen(["bash", "/project/docker/nav.sh", "sim"],
                                  stdout=stream, stderr=subprocess.STDOUT, start_new_session=True)
        try:
            check(args.mode, launch)
        except Exception:
            print(logfile.read_text(errors="replace")[-3000:], file=sys.stderr)
            raise
        finally:
            rospy.signal_shutdown("check complete")
            if launch.poll() is None:
                os.killpg(launch.pid, signal.SIGINT)
                try:
                    launch.wait(timeout=15)
                except subprocess.TimeoutExpired:
                    os.killpg(launch.pid, signal.SIGKILL)
                    launch.wait()
