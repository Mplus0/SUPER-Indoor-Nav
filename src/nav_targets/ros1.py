"""One-shot goal publisher for a single supported simulator / SUPER graph."""

import math
import os
import re
import time
from dataclasses import asdict
from pathlib import Path
from queue import Empty, SimpleQueue

from . import ArrivalMonitor, Pose

GOAL = "/goal"
ODOM = "/lidar_slam/odom"
FRAME = "world"


def check_target(target, scene, digest):
    if scene != "duplex" or not re.fullmatch("[0-9a-f]{64}", digest):
        raise RuntimeError("未识别运行场景或地图 SHA-256")
    if target.name is not None:
        if target.coordinate_frame != FRAME or target.map_version != digest:
            raise ValueError("名称点表必须使用 world 和当前场景的地图 SHA-256")


def goal_message(message, pose, stamp):
    message.header.frame_id = FRAME
    message.header.stamp = stamp
    p, q = message.pose.position, message.pose.orientation
    p.x, p.y, p.z = pose.x, pose.y, pose.z
    q.x = q.y = 0.0
    q.z, q.w = math.sin(pose.yaw / 2), math.cos(pose.yaw / 2)
    return message


def read_odom(message):
    if message.header.frame_id != FRAME:
        raise RuntimeError("里程计坐标系不是 world")
    p, q = message.pose.pose.position, message.pose.pose.orientation
    norm = math.hypot(q.x, q.y, q.z, q.w)
    if not math.isfinite(norm) or norm < 1e-8:
        raise RuntimeError("里程计四元数无效")
    x, y, z, w = (a / norm for a in (q.x, q.y, q.z, q.w))
    yaw = math.atan2(2 * (w*z + x*y), 1 - 2 * (y*y + z*z))
    try:
        return Pose(p.x, p.y, p.z, yaw)
    except ValueError as exc:
        raise RuntimeError(f"里程计无效，{exc}") from exc


def check_graph(state, own_name):
    publishers, subscribers, _ = map(dict, state)
    sources = set(publishers.get(ODOM, []))
    drones = set(subscribers.get("/planning/pos_cmd", [])) & {"/perfect_drone", "/lio_sensors"}
    if drones == {"/perfect_drone"}:
        valid = sources == drones
    else:
        valid = (drones == {"/lio_sensors"} and sources in ({"/lio_world"}, {"/gps_handoff/localizer"})
                 and set(publishers.get("/cloud_registered", [])) == sources)
    if (not valid or "/fsm_node" not in subscribers.get(GOAL, [])
            or set(publishers.get("/planning/pos_cmd", [])) != {"/fsm_node"}):
        raise RuntimeError("定位源、仿真器与 SUPER 链路不匹配或存在重复发布者")
    if set(publishers.get(GOAL, [])) - {own_name}:
        raise RuntimeError("已有其他目标发布者，拒绝抢占")
    return len(subscribers[GOAL])


def goal_blocked(pose, points):
    """The duplex inflated cloud contains the centres of 0.10 m cells."""
    return any(abs(x-pose.x) <= .050001 and abs(y-pose.y) <= .050001
               and abs(z-pose.z) <= .050001 for x,y,z in points)


def execute(ros, master, pose_type, odom_type, monitor, output):
    """Subscribe before sending. Measure hold with sensor stamps and timeout with wall time."""
    # Preserve intermediate excursions outside the arrival radius even if a
    # burst of odometry arrives during a single scheduling interval.
    inbox = SimpleQueue()
    sub = ros.Subscriber(ODOM, odom_type, inbox.put)
    pub = ros.Publisher(GOAL, pose_type, queue_size=1, latch=False)
    try:
        deadline = time.monotonic() + 15
        # A recorder can connect before the planner does. Wait for all registered
        # goal subscribers so it cannot be the only recipient of this one-shot goal.
        expected = check_graph(master.getSystemState(), ros.get_name())
        while not ros.is_shutdown() and time.monotonic() < deadline:
            try:
                sample = inbox.get(timeout=0.05)
            except Empty:
                continue
            age = (ros.Time.now() - sample.header.stamp).to_sec()
            if pub.get_num_connections() >= expected and 0 <= age <= monitor.max_gap:
                initial = read_odom(sample)
                break
        else:
            raise RuntimeError("等待目标订阅者或新鲜里程计超时，未下发")

        expected = check_graph(master.getSystemState(), ros.get_name())
        if pub.get_num_connections() < expected:
            raise RuntimeError("目标订阅连接发生变化，未下发")
        if not 0 <= (ros.Time.now() - sample.header.stamp).to_sec() <= monitor.max_gap:
            raise RuntimeError("下发前里程计已过期")
        output["start_pose"] = asdict(initial)
        stamp = ros.Time.now()
        started = time.monotonic()
        pub.publish(goal_message(pose_type(), monitor.target.pose, stamp))
        output["published"] = True
        previous = 0.0
        while not ros.is_shutdown():
            remaining = monitor.timeout - (time.monotonic() - started)
            if remaining <= 0:
                output.update(monitor.update(monitor.timeout))
                return
            try:
                sample = inbox.get(timeout=min(0.05, remaining))
            except Empty:
                continue
            t = (sample.header.stamp - stamp).to_sec()
            age = (ros.Time.now() - sample.header.stamp).to_sec()
            if t <= previous or age < 0:
                continue
            previous = t
            pose = read_odom(sample) if age <= monitor.max_gap else None
            output.update(monitor.update(t, pose))
            if output["finished"]:
                return
        raise RuntimeError("ROS 已关闭")
    finally:
        pub.unregister()
        sub.unregister()


def run_goal(target, settings, output):
    monitor = ArrivalMonitor(target, **settings)
    scene = os.environ.get("SCENE")
    if scene != "duplex":
        raise RuntimeError("请在运行中的 nav 容器内执行，缺少有效 SCENE")
    try:
        digest = (Path("/ws/run") / scene / "source.sha256").read_text().strip()
    except OSError as exc:
        raise RuntimeError("仿真尚未准备好，无法读取地图标识") from exc
    check_target(target, scene, digest)
    output.update(scene=scene, map_version=digest, coordinate_frame=FRAME)
    try:
        import rosgraph
        import rospy
        from geometry_msgs.msg import PoseStamped
        from nav_msgs.msg import Odometry
        from sensor_msgs.msg import PointCloud2
        from sensor_msgs.point_cloud2 import read_points
    except ImportError as exc:
        raise RuntimeError("请先加载 ROS 1 Noetic 环境") from exc
    if not rosgraph.is_master_online():
        raise RuntimeError("ROS Master 未启动")
    try:
        rospy.init_node("nav_targets", anonymous=True, argv=["nav_targets"])
        master = rosgraph.Master(rospy.get_name())
        cloud = rospy.wait_for_message("/fsm_node/rog_map/inf_occ", PointCloud2, timeout=6)
        if cloud.header.frame_id != FRAME or not cloud.width:
            raise RuntimeError("局部膨胀地图尚未就绪，未发布目标")
        if goal_blocked(target.pose, read_points(cloud, ("x", "y", "z"), skip_nans=True)):
            output.update(status="not_arrived", finished=True, blocked=True,
                          reason="目标落在局部膨胀障碍内，未发布目标")
            return
        execute(rospy, master, PoseStamped, Odometry, monitor, output)
    except (rospy.ROSException, rosgraph.MasterError, OSError, RuntimeError) as exc:
        if not output["published"]:
            raise RuntimeError(str(exc)) from exc
        output.update(status="not_arrived", finished=True, reason=str(exc))
