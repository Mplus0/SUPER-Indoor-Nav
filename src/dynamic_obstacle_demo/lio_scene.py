"""Simulation only. Insert three pedestrians into body-frame rays before FAST-LIO2."""

import sys

import message_filters
import numpy as np
import rospy
from geometry_msgs.msg import PoseArray, Pose
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Time
from tf.transformations import quaternion_matrix

from headon import people
from lidar_scene import intersect


def main():
    rospy.init_node("lio_scene")
    output = rospy.Publisher("/quad0_pcl_render_node/sensor_cloud", PointCloud2, queue_size=2)
    actors = rospy.Publisher("/corridor/actors", PoseArray, queue_size=2)
    rng = np.random.default_rng(37)
    start = None

    def trigger(msg):
        nonlocal start
        start = msg.data.to_sec()

    def render(msg, ref):
        t = msg.header.stamp.to_sec()
        if start is None or t < start:
            output.publish(msg)
            return
        elapsed = t - start
        if sys.argv[1:] == ["rejoin"]:
            # Faster initial approach (0.77 m/s), same stopping points and lateral motion.
            elapsed = min(1.4 * elapsed, max(2.5, elapsed))
        targets = people("room3", elapsed)
        poses = PoseArray(header=ref.header)
        for x, y in targets:
            pose = Pose()
            pose.position.x, pose.position.y = x, y
            pose.orientation.w = 1.0
            poses.poses.append(pose)
        actors.publish(poses)
        p, q = ref.pose.pose.position, ref.pose.pose.orientation
        eye = np.array([p.x, p.y, p.z], dtype=np.float32)
        rot = quaternion_matrix((q.x, q.y, q.z, q.w))[:3, :3].astype(np.float32)
        data = bytearray(msg.data)
        body = np.ndarray((msg.width * msg.height, 3), "<f4", buffer=data, strides=(msg.point_step, 4))
        world = body @ rot.T + eye
        original = world.copy()
        for center in targets:
            intersect(world, eye, center, rng)
        hit = np.any(world != original, axis=1)
        body[hit] = (world[hit] - eye) @ rot
        msg.data = bytes(data)
        output.publish(msg)

    rospy.Subscriber("/corridor/start", Time, trigger, queue_size=1)
    scan = message_filters.Subscriber("/corridor/raw", PointCloud2, queue_size=3, buff_size=2**24)
    reference = message_filters.Subscriber("/evaluation/truth", Odometry, queue_size=100)
    sync = message_filters.TimeSynchronizer([scan, reference], 100)
    sync.registerCallback(render)
    rospy.spin()


if __name__ == "__main__":
    main()
