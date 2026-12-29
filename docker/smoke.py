"""Start an isolated ROS graph, check live streams without sending any goal."""
import os
import signal
import subprocess
import time
from pathlib import Path
import rosgraph
import rospy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
from sensor_msgs.point_cloud2 import read_points
import math

def check():
    deadline = time.monotonic() + 120
    master = rosgraph.Master('/zhiyi_check')
    while not rosgraph.is_master_online():
        if launch.poll() is not None or time.monotonic() > deadline:
            raise RuntimeError('ROS master did not start')
        time.sleep(.2)
    rospy.init_node('zhiyi_check', disable_signals=True)
    streams = {'odom':0, 'lidar':0, 'occupied':0}
    last = {}
    stamps = []

    def receive(msg, key):
        if msg.header.frame_id != 'world':
            return
        if key == 'odom':
            v = msg.pose.pose.position
            if not all(abs(a-b) < .02 for a,b in zip((v.x,v.y,v.z),(-16,3.48,1.35))):
                return
        else:
            if msg.width * msg.height == 0:
                return
            xyz = next(read_points(msg, field_names=('x','y','z'), skip_nans=True),None)
            if not xyz or not all(math.isfinite(x) for x in xyz):
                return
            last[key] = msg.width*msg.height
            if key == 'lidar':
                stamps.append(msg.header.stamp.to_sec())
        streams[key] += 1

    subscriptions = [
        rospy.Subscriber('/lidar_slam/odom',Odometry,receive,'odom',queue_size=1),
        rospy.Subscriber('/cloud_registered',PointCloud2,receive,'lidar',queue_size=1),
        rospy.Subscriber('/fsm_node/rog_map/occ',PointCloud2,receive,'occupied',queue_size=1)]
    while time.monotonic() < deadline and launch.poll() is None:
        if streams['odom'] >= 10 and streams['lidar'] >= 5 and streams['occupied'] >= 2:
            pubs, subs, _ = map(dict,master.getSystemState())
            if subs.get('/debug/ground_truth'):
                raise RuntimeError('Unexpected ground truth subscriber')
            if ('/fsm_node' in pubs.get('/planning/pos_cmd',[]) and
                    '/perfect_drone' in subs.get('/planning/pos_cmd',[]) and
                    '/fsm_node' in subs.get('/goal',[]) and
                    '/fsm_node' in subs.get('/cloud_registered',[])):
                rate = (len(stamps)-1)/(stamps[-1]-stamps[0])
                print(f'Observed lidar: {rate:.2f} Hz over {len(stamps)} messages')
                print('PASS',os.environ['SCENE'],'messages',streams,'last cloud sizes',last)
                return
        time.sleep(.2)
    raise RuntimeError(f'No healthy graph: {streams}, {last}, roslaunch={launch.poll()}')

if __name__ == '__main__':
    log = Path(os.environ['NAV_RUN'])/'smoke.log'
    with log.open('w') as output:
        launch = subprocess.Popen(['roslaunch','--screen','/project/docker/zhiyi.launch'],
                                  stdout=output,stderr=subprocess.STDOUT,start_new_session=True)
        try:
            check()
        except BaseException:
            print(log.read_text(errors='replace')[-4000:])
            raise
        finally:
            rospy.signal_shutdown('check finished')
            if launch.poll() is None:
                launch.send_signal(signal.SIGINT)
                try:
                    launch.wait(timeout=20)
                except subprocess.TimeoutExpired:
                    os.killpg(launch.pid,signal.SIGKILL)
                    launch.wait()
