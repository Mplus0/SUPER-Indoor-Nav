#!/usr/bin/env python3
"""ROS adapter for FAST-LIO2, spatial GPS and localization on a saved grid."""

import hashlib
import json
import math
import os
import time
from collections import deque
from pathlib import Path

import message_filters
import numpy as np
import rospy
import tf2_ros
import yaml
from geometry_msgs.msg import TransformStamped
from gps_handoff.geo import LocalFrame
from gps_handoff.localization import Tracker
from gps_handoff.registration import Registration
from nav_msgs.msg import Odometry
from sensor_msgs.msg import NavSatFix, PointCloud2, PointField
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf.transformations import quaternion_from_matrix, quaternion_multiply


def main():
    rospy.init_node("localizer")
    name = rospy.get_param("~map")
    mode = rospy.get_param("~init")
    if name not in ("manual", "guided") or mode not in ("known", "global"):
        raise ValueError("Expected manual/guided map and known/global initialization")
    root = Path("/project/maps") / ("duplex_" + name)
    run = Path(os.environ["NAV_RUN"])
    path = root / "grid.npz"
    digest = hashlib.sha256(path.read_bytes()).hexdigest()
    if (root / "source.sha256").read_text().strip() != (
        run / "source.sha256"
    ).read_text().strip() or digest + "  ./grid.npz" not in (
        root / "SHA256SUMS"
    ).read_text().splitlines():
        raise ValueError("Localization map or scene checksum mismatch")
    initial = None
    if mode == "known":
        config = yaml.safe_load((run / "sim.yaml").read_text())
        initial = [config["init_position"][k] for k in "xyz"] + [config["init_yaw"]]
    tracker = Tracker(Registration(path), initial, rospy.get_param("fusion"))
    frame = LocalFrame(**rospy.get_param("anchor"))
    odom = rospy.Publisher("/lidar_slam/odom", Odometry, queue_size=5)
    points = rospy.Publisher("/cloud_registered", PointCloud2, queue_size=2)
    status = rospy.Publisher("status", String, queue_size=5, latch=True)
    broadcaster = tf2_ros.TransformBroadcaster()
    fixes = deque(maxlen=32)
    recent = deque(maxlen=tracker.gps.required)
    pairs = deque(maxlen=1)
    rospy.Subscriber("/gps/fix", NavSatFix, fixes.append, queue_size=10)
    poses = message_filters.Subscriber("/fastlio/odom", Odometry, queue_size=4)
    clouds = message_filters.Subscriber(
        "/fastlio/cloud_init", PointCloud2, queue_size=4, buff_size=2**24
    )
    sync = message_filters.TimeSynchronizer([poses, clouds], 8)
    sync.registerCallback(lambda pose, cloud: pairs.append((pose, cloud)))
    requested = deque(maxlen=1)

    def relocate(_):
        if np.linalg.norm(tracker.velocity) > 0.08:
            return False, "Stop at hover before requesting global localization"
        requested.append(True)
        return True, "Searching saved map on next scan"

    _service = rospy.Service("relocalize", Trigger, relocate)
    last_stamp = None
    last_report = 0.0
    rospy.loginfo("Localization ready: %s, %s", name, mode)
    while not rospy.is_shutdown():
        now = rospy.get_time()
        if requested:
            requested.pop()
            tracker.state = "SEARCHING"
            tracker.next_match = 0.0
        if now - last_report >= 0.1 or tracker.state == "SEARCHING" and pairs:
            state, reason = tracker.gps.status(now)
            valid = (
                tracker.state not in ("SEARCHING", "VERIFYING")
                and last_stamp is not None
                and 0 <= now - last_stamp <= tracker.gps.lio_timeout
            )
            status.publish(
                json.dumps(
                    {
                        "stamp": now,
                        "state": state,
                        "reason": reason,
                        "valid": valid,
                        "tracking": tracker.state,
                        "score": tracker.score,
                        "map": name,
                        "grid_sha256": digest,
                        "updates": tracker.updates,
                        "relocations": tracker.relocations,
                        "offset_xy": tracker.gps.offset.tolist(),
                        "translation": tracker.translation.tolist(),
                        "yaw": math.atan2(tracker.matrix[1, 0], tracker.matrix[0, 0]),
                    },
                    allow_nan=False,
                )
            )
            last_report = now
        if not pairs:
            time.sleep(0.005)
            continue
        msg, cloud = pairs.pop()
        stamp = msg.header.stamp
        t = stamp.to_sec()
        if (
            msg.header.frame_id != "camera_init"
            or cloud.header.frame_id != "camera_init"
            or not cloud.width
        ):
            continue
        pose = msg.pose.pose
        p, q = pose.position, pose.orientation
        raw = np.array([p.x, p.y, p.z])
        if not np.isfinite(raw).all() or not 0.99 <= math.hypot(q.x, q.y, q.z, q.w) <= 1.01:
            continue
        offsets = {f.name: f.offset for f in cloud.fields if f.datatype == PointField.FLOAT32}
        if not all(k in offsets for k in ("x", "y", "z", "intensity")):
            continue
        scan = np.empty((cloud.width * cloud.height, 4), "<f4")
        for i, k in enumerate(("x", "y", "z", "intensity")):
            scan[:, i] = np.ndarray(
                (cloud.height, cloud.width),
                ">f4" if cloud.is_bigendian else "<f4",
                cloud.data,
                offsets[k],
                (cloud.row_step, cloud.point_step),
            ).ravel()
        if not np.isfinite(scan[:, :3]).all():
            continue
        while fixes:
            fix = fixes.popleft()
            observation = tracker.gps.observation(frame, fix, now)
            if observation is None:
                recent.clear()
            else:
                recent.append(observation)
        seed = None
        if len(recent) == recent.maxlen and 0 <= now - recent[0][0] <= tracker.gps.gps_timeout:
            seed = np.median([f[1] for f in recent], axis=0)
        pos = tracker.update(t, raw, scan[:, :3], now, seed)
        if pos is None or rospy.get_time() - t > tracker.gps.lio_timeout:
            continue
        rot = tracker.matrix
        offset = tracker.translation
        basis4 = np.eye(4)
        basis4[:3, :3] = rot
        quat = quaternion_from_matrix(basis4)
        p.x, p.y, p.z = pos
        q.x, q.y, q.z, q.w = quaternion_multiply(quat, [q.x, q.y, q.z, q.w])
        v = msg.twist.twist.linear
        v.x, v.y, v.z = rot @ tracker.velocity
        basis = np.kron(np.eye(2), rot)
        cov = np.array(msg.pose.covariance).reshape(6, 6)
        msg.pose.covariance = (basis @ cov @ basis.T).ravel().tolist()
        msg.header.frame_id = "world"
        scan[:, :3] = scan[:, :3] @ rot.T + offset
        cloud.header.frame_id = "world"
        cloud.fields = [
            PointField(k, 4 * i, PointField.FLOAT32, 1)
            for i, k in enumerate(("x", "y", "z", "intensity"))
        ]
        cloud.is_bigendian = False
        cloud.point_step, cloud.row_step = 16, 16 * cloud.width
        cloud.data = scan.tobytes()
        tf = TransformStamped()
        tf.header.stamp = stamp
        tf.header.frame_id, tf.child_frame_id = "world", "camera_init"
        a, b = tf.transform.translation, tf.transform.rotation
        a.x, a.y, a.z = offset
        b.x, b.y, b.z, b.w = quat
        broadcaster.sendTransform(tf)
        odom.publish(msg)
        points.publish(cloud)
        last_stamp = t


if __name__ == "__main__":
    main()
