"""Loopback ROS 1 integration test. Run only inside a disposable --network none container."""

import json
import math
import os
import subprocess
import sys
import time
from pathlib import Path

import rosgraph
import rospy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
from sensor_msgs.point_cloud2 import create_cloud_xyz32
from std_msgs.msg import Empty, Header

GOAL = "/goal"
ODOM = "/lidar_slam/odom"
CMD = "/planning/pos_cmd"
TABLE = Path("src/nav_targets/examples/duplex_check.json")


def fixture_fsm():
    # Stand-in only. No planning or control happens here.
    rospy.init_node("fsm_node")
    marker = rospy.Publisher(CMD, Empty, queue_size=1)
    obstacles = rospy.Publisher("/fsm_node/rog_map/inf_occ", PointCloud2, queue_size=1, latch=True)
    obstacles.publish(create_cloud_xyz32(Header(frame_id="world"), [(-12.05, 7.35, 1.35)]))
    echo = rospy.Publisher("/test/received", PoseStamped, queue_size=1)
    sub = rospy.Subscriber(GOAL, PoseStamped, echo.publish)
    rospy.spin()


def test_transport():
    rospy.init_node("perfect_drone")
    received = []
    goals = rospy.Subscriber("/test/received", PoseStamped, received.append)
    commands = rospy.Subscriber(CMD, Empty, lambda _: None)
    odom = rospy.Publisher(ODOM, Odometry, queue_size=1)
    deadline = time.monotonic() + 10
    while not goals.get_num_connections() or not commands.get_num_connections():
        if time.monotonic() > deadline:
            raise RuntimeError("fixture failed to start")
        time.sleep(0.02)

    for mode, args in [
        ("coord", ["--coord", "-16", "4.68", "1.35", "1.5707963"]),
        ("name", ["--name", "门厅短航段测试点", "--table", str(TABLE)]),
        ("timeout", ["--coord", "-16", "4.68", "1.35", "1.5707963"]),
    ]:
        received.clear()
        msg = Odometry()
        msg.header.frame_id = "world"
        msg.pose.pose.orientation.w = 1
        p = msg.pose.pose.position
        p.x, p.y, p.z = -16, 3.48, 1.35
        proc = subprocess.Popen([sys.executable, "-B", "-m", "src.nav_targets", "--ros",
                                 "--radius", "0.2", "--hold", "0.25", "--timeout", "2",
                                 "--max-gap", "0.25", *args], stdout=subprocess.PIPE)
        deadline = time.monotonic() + 22
        while proc.poll() is None:
            if time.monotonic() > deadline:
                proc.kill()
                raise RuntimeError("CLI did not terminate")
            if received and mode != "timeout":
                p.y = 4.68
            msg.header.stamp = rospy.Time.now()
            odom.publish(msg)
            time.sleep(0.02)
        result = json.loads(proc.communicate()[0])
        print(mode, json.dumps(result, ensure_ascii=False), flush=True)
        assert proc.returncode == int(mode == "timeout")
        assert result["published"] and result["finished"] and len(received) == 1
        sent = received[0]
        assert sent.header.frame_id == "world" and sent.header.stamp.to_sec() > 0
        v, q = sent.pose.position, sent.pose.orientation
        assert (v.x, v.y, v.z) == (-16, 4.68, 1.35)
        assert math.isclose(2 * math.atan2(q.z, q.w), 1.5707963)
        if mode != "timeout":
            assert result["status"] == "arrived" and result["held_s"] >= 0.25
        else:
            assert result["status"] == "not_arrived" and result["reason"] == "超时"
            assert math.isclose(result["error_m"], 1.2)


if __name__ == "__main__":
    if os.environ.get("NAV_TEST_ISOLATED") != "1" or not Path("/.dockerenv").exists():
        sys.exit("Only run in the isolated test container")
    os.environ.update(ROS_IP="127.0.0.1", ROS_MASTER_URI="http://127.0.0.1:11429",
                      SCENE="duplex")
    if sys.argv[1:] == ["fixture"]:
        fixture_fsm()
        sys.exit(0)
    if rosgraph.is_master_online():
        sys.exit("Test port in use")
    runtime = Path("/ws/run/duplex")
    runtime.mkdir(parents=True)
    (runtime / "source.sha256").write_text(json.loads(TABLE.read_text())["map_version"])
    core = subprocess.Popen(["roscore", "-p", "11429"], stdout=subprocess.DEVNULL)
    deadline = time.monotonic() + 10
    while not rosgraph.is_master_online():
        if time.monotonic() > deadline:
            sys.exit("roscore timeout")
        time.sleep(0.1)
    fsm = subprocess.Popen([sys.executable, __file__, "fixture"])
    try:
        test_transport()
    finally:
        fsm.terminate()
        core.terminate()
        fsm.wait(timeout=10)
        core.wait(timeout=10)
