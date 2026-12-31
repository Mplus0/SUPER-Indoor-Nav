#!/usr/bin/env python3
"""Align the local estimator with a known, stationary, level launch pose."""
import math
from pathlib import Path
import os

import numpy as np
import rospy
import tf2_ros
import yaml
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2, PointField
from tf.transformations import quaternion_about_axis, quaternion_multiply


class World:
    def __init__(self):
        config = yaml.safe_load((Path(os.environ['NAV_RUN'])/'sim.yaml').read_text())
        self.origin = np.array([config['init_position'][k] for k in 'xyz'])
        yaw = config['init_yaw']
        c, s = math.cos(yaw), math.sin(yaw)
        self.rotation = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
        self.q = quaternion_about_axis(yaw, (0, 0, 1))
        self.prev = None
        tf = TransformStamped()
        tf.header.stamp = rospy.Time.now()
        tf.header.frame_id, tf.child_frame_id = 'world', 'camera_init'
        p, q = tf.transform.translation, tf.transform.rotation
        p.x, p.y, p.z = self.origin
        q.x, q.y, q.z, q.w = self.q
        self.broadcaster = tf2_ros.StaticTransformBroadcaster()
        self.broadcaster.sendTransform(tf)
        self.odom = rospy.Publisher('/lidar_slam/odom', Odometry, queue_size=5)
        self.cloud = rospy.Publisher('/cloud_registered', PointCloud2, queue_size=2)
        self.pose_sub = rospy.Subscriber('/fastlio/odom', Odometry, self.on_pose, queue_size=5)
        self.cloud_sub = rospy.Subscriber('/fastlio/cloud_init', PointCloud2, self.on_cloud,
                                          queue_size=2, buff_size=2**24)

    def on_pose(self, msg):
        if msg.header.frame_id != 'camera_init':
            return
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        pos = self.rotation @ [p.x, p.y, p.z] + self.origin
        rot = quaternion_multiply(self.q, [q.x, q.y, q.z, q.w])
        if not np.isfinite(pos).all() or not np.isfinite(rot).all():
            return
        stamp = msg.header.stamp
        # This FAST-LIO revision publishes only pose. SUPER expects world velocity.
        if self.prev is not None:
            dt = (stamp-self.prev[0]).to_sec()
            if dt <= 0:
                return
            if dt <= .3:
                v = msg.twist.twist.linear
                v.x, v.y, v.z = (pos-self.prev[1])/dt
        self.prev = (stamp, pos)
        p.x, p.y, p.z = pos
        q.x, q.y, q.z, q.w = rot
        basis = np.kron(np.eye(2), self.rotation)
        cov = np.asarray(msg.pose.covariance).reshape(6, 6)
        msg.pose.covariance = (basis @ cov @ basis.T).ravel().tolist()
        msg.header.frame_id = 'world'
        self.odom.publish(msg)

    def on_cloud(self, msg):
        if msg.header.frame_id != 'camera_init' or not msg.width:
            return
        offsets = {f.name: f.offset for f in msg.fields if f.datatype == PointField.FLOAT32}
        names = ['x', 'y', 'z', 'intensity']
        if not all(k in offsets for k in names):
            rospy.logerr_throttle(5, 'FAST-LIO registered cloud missing XYZI')
            return
        # FAST-LIO emits PointXYZINormal. Repack only XYZI, without stale normals.
        points = np.empty((msg.height * msg.width, 4), dtype='<f4')
        for i, k in enumerate(names):
            points[:, i] = np.ndarray((msg.height, msg.width), '>f4' if msg.is_bigendian else '<f4',
                                      msg.data, offsets[k], (msg.row_step, msg.point_step)).ravel()
        points[:, :3] = points[:, :3] @ self.rotation.T + self.origin
        msg.header.frame_id = 'world'
        msg.fields = [PointField(k, 4*i, PointField.FLOAT32, 1) for i, k in enumerate(names)]
        msg.is_bigendian = False
        msg.point_step, msg.row_step = 16, 16*msg.width
        msg.data = points.tobytes()
        self.cloud.publish(msg)


if __name__ == '__main__':
    rospy.init_node('lio_world')
    bridge = World()
    rospy.spin()
