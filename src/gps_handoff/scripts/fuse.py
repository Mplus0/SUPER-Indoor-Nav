#!/usr/bin/env python3
"""ROS 1 shadow mode. No TF, simulator truth, /goal or /planning/pos_cmd."""
from collections import OrderedDict
import json
import math
from threading import RLock

import rospy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import NavSatFix, PointCloud2
from std_msgs.msg import String

from gps_handoff.cloud import translate
from gps_handoff.fusion import Handoff
from gps_handoff.geo import LocalFrame


class Bridge:
    def __init__(self):
        self.frame = LocalFrame(**rospy.get_param('anchor'))
        self.filter = Handoff(**rospy.get_param('fusion'))
        self.lock = RLock()
        self.offsets = OrderedDict()
        self.clouds = OrderedDict()
        self.odom = rospy.Publisher('odom', Odometry, queue_size=5)
        self.points = rospy.Publisher('cloud_registered', PointCloud2, queue_size=2)
        self.status = rospy.Publisher('status', String, queue_size=10, latch=True)
        rospy.Subscriber('fix', NavSatFix, self.on_fix, queue_size=10)
        rospy.Subscriber('lio', Odometry, self.on_lio, queue_size=10)
        rospy.Subscriber('cloud', PointCloud2, self.on_cloud, queue_size=2, buff_size=2**24)
        self.timer = rospy.Timer(rospy.Duration(.1), self.report)

    def report(self, event=None):
        with self.lock:
            now = rospy.get_time()
            state, reason = self.filter.status(now)
            self.status.publish(String(data=json.dumps(dict(
                stamp=now, state=state, reason=reason, offset_xy=self.filter.offset.tolist(),
                valid=state not in ('WAIT_LIO', 'DEGRADED')), allow_nan=False)))

    def on_fix(self, msg):
        t = msg.header.stamp.to_sec()
        if t <= 0 or t > rospy.get_time()+.01:
            return
        xy, sigma = None, math.inf
        if msg.status.status >= 0:
            try:
                xy = self.frame.world(msg.latitude, msg.longitude, msg.altitude)[:2]
            except ValueError:
                xy = (math.nan, math.nan)
            c = msg.position_covariance
            if (msg.position_covariance_type != NavSatFix.COVARIANCE_TYPE_UNKNOWN
                    and 0 < c[0] < math.inf and 0 < c[4] < math.inf):
                sigma = math.sqrt(max(c[0], c[4]))
        with self.lock:
            self.filter.fix(t, xy, sigma)

    def on_lio(self, msg):
        t = msg.header.stamp.to_sec()
        pose = msg.pose.pose
        p, q, v = pose.position, pose.orientation, msg.twist.twist.linear
        if (t <= 0 or msg.header.frame_id != 'world'
                or not .99 <= math.hypot(q.x,q.y,q.z,q.w) <= 1.01
                or not all(map(math.isfinite, (v.x,v.y,v.z)))):
            return
        with self.lock:
            corrected = self.filter.odom(t, [p.x,p.y,p.z], rospy.get_time())
            if corrected is None:
                return
            p.x, p.y, p.z = corrected
            self.odom.publish(msg)
            self.pair(msg.header.stamp.to_nsec(), self.offsets, self.filter.offset.copy())
            self.report()

    def on_cloud(self, msg):
        age = rospy.get_time()-msg.header.stamp.to_sec()
        if msg.header.frame_id != 'world' or not 0 <= age <= self.filter.lio_timeout:
            return
        with self.lock:
            self.pair(msg.header.stamp.to_nsec(), self.clouds, msg)

    def pair(self, stamp, cache, value):
        # FAST-LIO callbacks may arrive in either order. Never use a later pose.
        cache[stamp] = value
        if stamp in self.offsets and stamp in self.clouds:
            msg, offset = self.clouds.pop(stamp), self.offsets.pop(stamp)
            try:
                translate(msg, offset)
            except ValueError as exc:
                rospy.logwarn_throttle(5, str(exc))
                return
            self.points.publish(msg)
        while len(cache) > 8:
            cache.popitem(last=False)


if __name__ == '__main__':
    rospy.init_node('fusion')
    bridge = Bridge()
    rospy.spin()
