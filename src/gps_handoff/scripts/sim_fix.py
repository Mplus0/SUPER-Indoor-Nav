#!/usr/bin/env python3
"""Optional simulated antenna. Only this process sees the test reference."""
import math
import rospy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import NavSatFix, NavSatStatus
from gps_handoff.geo import LocalFrame
from gps_handoff.model import GpsModel


def main():
    rospy.init_node('sim_fix')
    model = GpsModel(LocalFrame(**rospy.get_param('anchor')), **rospy.get_param('simulation'))
    pub = rospy.Publisher('fix', NavSatFix, queue_size=10)

    def reference(msg):
        p = msg.pose.pose.position
        xyz = p.x, p.y, p.z
        if msg.header.frame_id != 'world' or not all(map(math.isfinite, xyz)):
            return
        sample = model.sample(msg.header.stamp.to_sec(), xyz)
        if sample is None:
            return
        valid, location, sigma = sample
        fix = NavSatFix()
        fix.header.frame_id = 'gps'
        fix.header.stamp = msg.header.stamp
        fix.status.service = NavSatStatus.SERVICE_GPS
        fix.status.status = NavSatStatus.STATUS_FIX if valid else NavSatStatus.STATUS_NO_FIX
        fix.latitude, fix.longitude, fix.altitude = location
        if valid:
            fix.position_covariance = [sigma**2,0,0, 0,sigma**2,0, 0,0,4*sigma**2]
            fix.position_covariance_type = NavSatFix.COVARIANCE_TYPE_DIAGONAL_KNOWN
        pub.publish(fix)

    rospy.Subscriber('reference', Odometry, reference, queue_size=50)
    rospy.spin()


if __name__ == '__main__':
    main()
