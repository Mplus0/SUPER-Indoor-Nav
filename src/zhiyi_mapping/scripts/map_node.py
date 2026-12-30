#!/usr/bin/env python3
from collections import deque
import json
from pathlib import Path
from threading import Lock

import numpy as np
import rospy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2, PointField
from std_srvs.srv import Trigger, TriggerResponse

from zhiyi_mapping.grid import Kernels, OCCUPIED, ORIGIN, R, SHAPE, SIZE, load_grid, save_grid
from zhiyi_mapping.srv import Snapshot, SnapshotResponse


def unpack(msg):
    offsets = {f.name: f.offset for f in msg.fields if f.datatype == PointField.FLOAT32}
    dtype = '>f4' if msg.is_bigendian else '<f4'
    shape = (msg.height, msg.width)
    return np.column_stack([
        np.ndarray(shape, dtype, msg.data, offsets[key],
                   strides=(msg.row_step, msg.point_step)).ravel() for key in 'xyz'])


class Mapper:
    def __init__(self):
        self.folder = Path(rospy.get_param('~output'))
        self.lock, self.disk, self.history = Lock(), Lock(), Lock()
        self.grid = np.zeros(SHAPE, np.uint8)
        self.stamp = rospy.Time()
        self.frames = 0
        self.first_stamp = None
        self.kernel = Kernels()
        self.poses = deque(maxlen=1000)
        self.services = [rospy.Service('/zhiyi_map/'+name, kind, callback)
                         for name, kind, callback in [('snapshot', Snapshot, self.snapshot),
                                                      ('save', Trigger, self.save),
                                                      ('load', Trigger, self.load)]]
        if rospy.get_param('~live', True):
            self.odom_sub = rospy.Subscriber('/lidar_slam/odom', Odometry, self.odom, queue_size=100)
            self.cloud_sub = rospy.Subscriber('/cloud_registered', PointCloud2, self.cloud,
                                              queue_size=1, buff_size=2**24)

    def odom(self, msg):
        p = msg.pose.pose.position
        if msg.header.frame_id == 'world':
            with self.history:
                self.poses.append((msg.header.stamp.to_sec(), np.array([p.x,p.y,p.z])))

    def cloud(self, msg):
        if msg.header.frame_id != 'world' or not msg.width or not msg.height:
            return
        t = msg.header.stamp.to_sec()
        with self.history:
            if not self.poses:
                return
            stamp, eye = min(self.poses, key=lambda item: abs(item[0]-t))
        if abs(stamp-t) > .15:
            rospy.logwarn_throttle(5, 'Dropping cloud with odometry skew >150 ms')
            return
        try:
            points = unpack(msg)
        except (KeyError, ValueError, TypeError) as error:
            rospy.logerr_throttle(5, str(error))
            return
        with self.lock:
            if msg.header.stamp > self.stamp and self.kernel.integrate(self.grid, eye, points):
                self.stamp = msg.header.stamp
                if not self.frames:
                    self.first_stamp = t
                self.frames += 1

    def snapshot(self, _):
        with self.lock:
            return SnapshotResponse(self.stamp, 'world', R, ORIGIN.tolist(),
                                    SIZE.tolist(), self.grid.tobytes())

    def save(self, _):
        try:
            with self.disk:
                with self.lock:
                    grid, stamp = self.grid.copy(), self.stamp.to_sec()
                    frames, start = self.frames, self.first_stamp
                if not grid.any():
                    return TriggerResponse(False, 'Empty map')
                save_grid(self.folder, grid, stamp)
                stats = dict(integrated_frames=frames, first_stamp=start, last_stamp=stamp,
                             integrated_hz=(frames-1)/(stamp-start) if frames>1 else None)
                (self.folder/'observations.json').write_text(json.dumps(stats,indent=2)+'\n')
            return TriggerResponse(True, str(self.folder/'grid.npz'))
        except Exception as error:
            return TriggerResponse(False, str(error))

    def load(self, _):
        try:
            with self.disk:
                grid = load_grid(self.folder/'grid.npz')
                with self.lock:
                    self.grid, self.stamp = grid, rospy.Time()
                    # v2 stores no evidence counts. Preserve pre-existing obstacles.
                    self.frames, self.first_stamp = 0, None
                    self.kernel.hits[:] = (grid == OCCUPIED) * np.uint8(3)
                    self.kernel.passes.fill(0)
            return TriggerResponse(True, 'Loaded grid, observation clock reset')
        except Exception as error:
            return TriggerResponse(False, str(error))


if __name__ == '__main__':
    rospy.init_node('zhiyi_map')
    mapper = Mapper()
    rospy.spin()
