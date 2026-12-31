"""Exercise actual ROS transports with synthetic world odometry, never SUPER."""
import json
import math
import time

import rospy
import rosgraph
from nav_msgs.msg import Odometry
from sensor_msgs.msg import NavSatFix, PointCloud2
from sensor_msgs import point_cloud2
from std_msgs.msg import String


def main():
    deadline = time.monotonic()+12
    while not rosgraph.is_master_online():
        if time.monotonic() >= deadline:
            raise RuntimeError('master timeout')
        time.sleep(.1)
    rospy.init_node('handoff_trial')
    prefix = '/gps_handoff/'
    states, output, points, fixes = [], {}, {}, []
    rospy.Subscriber(prefix+'status', String, lambda m: states.append(json.loads(m.data)))
    rospy.Subscriber(prefix+'odom', Odometry, lambda m: output.update({m.header.stamp.to_nsec(): m}))
    rospy.Subscriber(prefix+'cloud_registered', PointCloud2,
                     lambda m: points.update({m.header.stamp.to_nsec(): m}))
    rospy.Subscriber(prefix+'in/fix', NavSatFix, fixes.append)
    lio = rospy.Publisher(prefix+'in/lio_odom', Odometry, queue_size=10)
    cloud = rospy.Publisher(prefix+'in/lio_cloud', PointCloud2, queue_size=10)
    ref = rospy.Publisher(prefix+'test/reference', Odometry, queue_size=10)
    while not (states and ref.get_num_connections() and lio.get_num_connections()
               and cloud.get_num_connections()):
        if time.monotonic() >= deadline:
            raise RuntimeError('missing sensor or fusion subscriber')
        time.sleep(.05)
    pubs, subs, _ = map(dict, rosgraph.Master(rospy.get_name()).getSystemState())
    for topic in ('/goal', '/planning/pos_cmd', '/lidar_slam/odom', '/cloud_registered'):
        assert topic not in pubs, topic
    assert set(subs[prefix+'test/reference']) == {'/gps_handoff/sim_fix'}
    assert states[-1]['state'] == 'WAIT_LIO'
    rate = rospy.Rate(10)
    start = rospy.get_time()
    raw = {}
    for i in range(120):
        m = Odometry()
        m.header.stamp = rospy.Time.now()
        m.header.frame_id = 'world'
        t = m.header.stamp.to_sec()-start
        m.pose.pose.orientation.w = 1.
        p = m.pose.pose.position
        p.x, p.y, p.z = -16., -32.6+t, 1.63
        ref.publish(m)
        p.x += .4  # known simulated horizontal bias
        m.twist.twist.linear.y = 1.
        raw[m.header.stamp.to_nsec()] = (p.x,p.y,p.z)
        pc = point_cloud2.create_cloud_xyz32(m.header, [(p.x+1,p.y,p.z)])
        if i%2:
            cloud.publish(pc)
        lio.publish(m)
        if not i%2:
            cloud.publish(pc)
        rate.sleep()
    time.sleep(.6)
    assert len(output) >= 110 and len(points) >= 105
    assert any(m.status.status == -1 for m in fixes)
    assert all(not 6.1 < m.header.stamp.to_sec()-start < 7.9 for m in fixes)
    transitions = []
    for s in states:
        item = [s['state'],s['reason']]
        if not transitions or transitions[-1] != item:
            transitions.append(item)
    print('Observed transitions:', transitions, flush=True)
    assert transitions.count(['FUSED','accepted']) >= 2
    for reason in ('poor_quality','no_fix','gps_timeout','outlier'):
        assert ['LIO_ONLY',reason] in transitions
    assert states[-1]['state'] == 'DEGRADED' and not states[-1]['valid']
    corrections = []
    for stamp, msg in sorted(output.items()):
        p = msg.pose.pose.position
        x,y,z = raw[stamp]
        assert msg.header.frame_id == 'world' and p.z == z and msg.twist.twist.linear.y == 1.
        corrections.append((stamp*1e-9, p.x-x, p.y-y))
    assert min(v[1] for v in corrections) < -.03
    rates = [math.hypot(x1-x,y1-y)/(t1-t) for (t,x,y),(t1,x1,y1)
             in zip(corrections,corrections[1:])]
    assert max(rates) < .08001
    frozen = [(x,y) for t,x,y in corrections if 3.6 < t-start < 9.]
    assert len(frozen)>45 and len(set((round(x,8),round(y,8)) for x,y in frozen)) == 1
    for stamp, pc in points.items():
        p = output[stamp].pose.pose.position
        pt = next(point_cloud2.read_points(pc))
        assert pc.header.frame_id == 'world' and math.dist(pt,(p.x+1,p.y,p.z)) < 1e-5
    print(json.dumps(dict(result='PASS', synthetic=True, fixes=len(fixes), odom=len(output),
                          clouds=len(points), max_correction_mps=max(rates),
                          frozen_frames=len(frozen), transitions=transitions)), flush=True)


if __name__ == '__main__':
    main()
