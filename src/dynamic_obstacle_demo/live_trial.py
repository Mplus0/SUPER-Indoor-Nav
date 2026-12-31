"""Isolated duplex regression. No competing publishers of /goal."""
import argparse
import csv
import json
import os
from pathlib import Path
import signal
import subprocess as sp
import sys
import time

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path.insert(0, str(ROOT))
from scenario import END


def exercise(case, folder, record):
    import rospy
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import PointCloud2
    from std_msgs.msg import String, Time
    from geometry_msgs.msg import PoseArray
    from src.duplex_route.client import Navigator
    rospy.init_node('corridor_trial', disable_signals=True)
    rospy.wait_for_service('/duplex_nav/get_status', timeout=60)
    nav = Navigator()
    trigger = rospy.Publisher('/corridor/start', Time, queue_size=1, latch=True)
    odom, actors, signals = [], [], []

    def sample(msg):
        p = msg.pose.pose.position
        odom.append((msg.header.stamp.to_sec(), p.x, p.y, p.z))

    def trace(msg):
        actors.append([msg.header.stamp.to_sec(), *[(p.position.x,p.position.y) for p in msg.poses]])

    rospy.Subscriber('/lidar_slam/odom', Odometry, sample, queue_size=100)
    rospy.Subscriber('/corridor/actors', PoseArray, trace, queue_size=20)
    rospy.Subscriber('/corridor/decision', String, lambda m: signals.append(json.loads(m.data)))
    rospy.wait_for_message('/cloud_registered', PointCloud2, timeout=15)
    deadline = time.monotonic()+55
    while not (odom and trigger.get_num_connections() and nav.get_status()['pose']
               and (case=='control' or signals)
               and (not record or (folder/(case+'-rviz.ready')).exists())):
        if time.monotonic()>deadline:
            raise RuntimeError('not ready: check guard, recorder and sensor')
        time.sleep(.1)
    time.sleep(1.)
    start = rospy.get_time()
    start_mono = time.monotonic()
    goal=END
    if case=='room3':
        from src.nav_targets import resolve_target
        from src.nav_targets.targets import ROOMS
        room=resolve_target(dict(kind='name',name='P101'), json.loads(ROOMS.read_text()))
        goal=(room.pose.x,room.pose.y,room.pose.z,room.pose.yaw)
    task = nav.navigate(*goal)
    previous = None
    activated = held = None
    history = []
    deadline = time.monotonic()+220
    try:
        while time.monotonic()<deadline:
            status = nav.get_status()
            history.append(status)
            state = status['state']
            t = status['stamp']
            if state != previous:
                print(round(t-start,2), state, status['pose'], status['reason'], flush=True)
                previous = state
            if task['task_id'] != status['task_id']:
                raise RuntimeError('task replaced')
            if state in ('arrived','failed','cancelled'):
                break
            if state=='flying' and activated is None and status['pose']['x']>=(
                    -15.99 if case=='corner_pair' else -15.60 if case.startswith('parallel') else -14.55):
                activated = t
                trigger.publish(Time(data=rospy.Time.from_sec(t)))
                if case=='control':
                    nav.pause()
            if state=='paused':
                if held is None:
                    held = t
                if case=='control' and t-held>1.5:
                    nav.resume()
                if case=='block3' and t-held>=8:
                    break
            if signals and signals[-1].get('fault'):
                raise RuntimeError(signals[-1]['fault'])
            if case!='control' and t-signals[-1]['stamp']>.65:
                raise RuntimeError('lost guard heartbeat')
            if t-start>(85 if case=='room3' else 50):
                raise TimeoutError('simulation deadline')
            time.sleep(.055)
        else:
            raise TimeoutError('wall timeout')
        time.sleep(.8)
    finally:
        with (folder/'odom.csv').open('w',newline='') as out:
            csv.writer(out).writerows(odom)
        (folder/'trial.json').write_text(json.dumps(dict(case=case, start=start, trigger=activated,
            start_mono=start_mono,task=task, status=history, decisions=signals, actors=actors)))
    if state != ('paused' if case=='block3' else 'arrived'):
        raise RuntimeError('unexpected final state '+state)


def main():
    import rosgraph
    parser = argparse.ArgumentParser()
    parser.add_argument('case', choices=['control','clear','room3','corner_pair','center2','center3','surge3','slow3','brisk2','parallel2','parallel3','yield2','yield3','block3','reblock'])
    parser.add_argument('--record', action='store_true')
    parser.add_argument('--slow-clock', action='store_true')
    args = parser.parse_args()
    case = args.case
    folder = Path('/evidence')
    if os.environ.get('SCENE')!='duplex' or rosgraph.is_master_online():
        raise RuntimeError('requires isolated duplex simulation')
    children = []

    def launch(name, *cmd):
        with (folder/(name+'.log')).open('w') as log:
            children.append(sp.Popen(cmd, cwd=ROOT, stdout=log, stderr=sp.STDOUT, start_new_session=True))

    def node(name, script, *params):
        launch(name, 'python3','-Bu',str(HERE/script),*params)

    try:
        os.environ.update(INIT_Y='6.15' if case=='corner_pair' else '3.0' if case.startswith('parallel') else '5.5',
                          INIT_YAW='0', MAX_VEL='1.0', INFLATION_STEP='3')
        launch('sim','bash','/project/docker/nav.sh','sim','sensor_cloud:=/corridor/raw','sim_clock:=true')
        deadline = time.monotonic()+40
        while not rosgraph.is_master_online() or not rosgraph.Master('/trial').hasParam('/use_sim_time'):
            if time.monotonic()>deadline:
                raise RuntimeError('ROS master missing')
            time.sleep(.2)
        node('clock','sim_clock.py', *(['--slow-clock'] if args.slow_clock else []))
        node('scene','lidar_scene.py','clear' if case=='control' else case)
        launch('server','python3','-Bu','-m','src.duplex_route.server','--map','manual',
               *([] if case=='control' else ['--avoidance']))
        if args.record:
            launch('recorder','rosbag','record','--lz4','-O',str(folder/'corridor.bag'),
                   '/clock','/goal','/lidar_slam/odom','/cloud_registered','/planning_cmd/poly_traj',
                   '/corridor/actors','/corridor/start','/corridor/decision','/corridor/phase',
                   '/fsm_node/rog_map/occ','/planning/pos_cmd')
            recorder=children[-1]
        exercise(case,folder,args.record)
        if args.record:
            os.killpg(recorder.pid,signal.SIGINT)
            recorder.wait(timeout=15)
            if not (folder/'corridor.bag').is_file():
                raise RuntimeError('missing finalized bag')
    finally:
        for proc in reversed(children):
            if proc.poll() is None:
                os.killpg(proc.pid,signal.SIGINT)
        for proc in children:
            try:
                proc.wait(timeout=3)
            except sp.TimeoutExpired:
                os.killpg(proc.pid,signal.SIGKILL)


if __name__=='__main__':
    main()
