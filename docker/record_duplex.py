"""Run inside an already started nav service, with a fresh results directory."""
import argparse
import json
import os
from pathlib import Path
import shutil
import signal
import subprocess
import time

import rosgraph
import rospy
from nav_msgs.msg import Odometry
from std_srvs.srv import Trigger

from zhiyi_mapping.srv import Snapshot
from zhiyi_mapping.grid import load_grid


def graph(wait_for_fsm=False):
    pubs, subs, _ = map(dict, rosgraph.Master('/zhiyi_record').getSystemState())
    if subs.get('/debug/ground_truth'):
        raise RuntimeError('Unexpected ground truth subscriber')
    commands = set(pubs.get('/planning/pos_cmd',[]))
    if commands-{'/fsm_node'}:
        raise RuntimeError('Unexpected command publisher')
    if set(pubs.get('/goal',[]))-{'/zhiyi_explore'}:
        raise RuntimeError('Competing goal source')
    if not commands or '/fsm_node' not in subs.get('/goal',[]):
        if wait_for_fsm:
            return None
        raise RuntimeError('SUPER command publisher or goal subscription is missing')
    return pubs, subs


def await_simulator():
    deadline = time.monotonic()+120
    while not rosgraph.is_master_online():
        if time.monotonic()>=deadline:
            raise RuntimeError('ROS master not ready')
        time.sleep(.5)
    rospy.init_node('zhiyi_record',disable_signals=True)
    rospy.wait_for_message('/lidar_slam/odom',Odometry,timeout=120)
    while time.monotonic()<deadline:
        state = graph(wait_for_fsm=True)
        if state:
            pubs,subs = state
            if pubs.get('/goal') or '/zhiyi_map' in subs.get('/cloud_registered',[]):
                raise RuntimeError('Use a fresh graph')
            return
        time.sleep(.5)
    raise RuntimeError('SUPER not ready')


def terminate(process):
    if process.poll() is None:
        process.send_signal(signal.SIGINT)
        try:
            process.wait(timeout=45)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid,signal.SIGKILL)
            process.wait()
            raise RuntimeError('Timed out closing '+str(process.args))


def launch(folder, live, timeout=900, guided=False):
    with (folder/('launch.log' if live else 'reload.log')).open('w') as log:
        return subprocess.Popen(['roslaunch','--screen','zhiyi_mapping','duplex.launch',
                                 'output:='+str(folder),'live:='+str(live).lower(),f'timeout:={timeout}.0',
                                 'guided:='+str(guided).lower()],
                                stdout=log,stderr=subprocess.STDOUT,start_new_session=True)


def record(folder, clouds, timeout, guided):
    topics = ['/lidar_slam/odom','/goal','/planning/pos_cmd']
    if clouds:
        topics.append('/cloud_registered')
    existing = set(graph()[1].get('/lidar_slam/odom',[]))
    cmd = ['rosbag','record','-O',str(folder/'flight.bag'),*topics]
    with (folder/'record.log').open('w') as log:
        bag = subprocess.Popen(cmd,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
    try:
        deadline = time.monotonic()+30
        while True:
            subs = graph()[1]
            listeners = set.intersection(*(set(subs.get(t,[])) for t in topics))
            if listeners-existing:
                break
            if bag.poll() is not None or time.monotonic()>deadline:
                raise RuntimeError('Recorder not ready')
            time.sleep(.2)
        time.sleep(1)
        process = launch(folder,True,timeout,guided)
        try:
            events = folder/'events.jsonl'
            deadline = time.monotonic()+timeout+120
            captured = False
            while time.monotonic()<deadline:
                if process.poll() is not None or bag.poll() is not None:
                    raise RuntimeError('Launch or recorder exited, inspect logs')
                state = graph()
                if events.exists():
                    if not captured:
                        (folder/'graph.json').write_text(json.dumps(state,indent=2))
                        subprocess.run(['rosparam','dump',str(folder/'params.yaml')],check=True)
                        captured = True
                    for line in events.read_text().splitlines(keepends=True):
                        if line.endswith('\n'):
                            event = json.loads(line)
                            if event['event']=='save':
                                if not event['success']:
                                    raise RuntimeError(event['message'])
                                time.sleep(1)
                                return
                time.sleep(1)
            raise RuntimeError('Exploration watchdog timeout')
        finally:
            terminate(process)
    finally:
        terminate(bag)


def reload_check(folder):
    process = launch(folder,False)
    try:
        for service in ('load','snapshot'):
            rospy.wait_for_service('/zhiyi_map/'+service,timeout=30)
        result = rospy.ServiceProxy('/zhiyi_map/load',Trigger)()
        if not result.success:
            raise RuntimeError(result.message)
        snapshot = rospy.ServiceProxy('/zhiyi_map/snapshot',Snapshot)()
        if snapshot.cells!=load_grid(folder/'grid.npz').tobytes():
            raise RuntimeError('Reload mismatch')
        (folder/'reload.json').write_text(json.dumps(dict(equal=True,bytes=len(snapshot.cells))))
    finally:
        terminate(process)


if __name__=='__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('folder',type=Path)
    parser.add_argument('--clouds',action='store_true')
    parser.add_argument('--guided',action='store_true',help='Use duplex area, doorway and stair priors')
    parser.add_argument('--timeout',type=int,default=900,help='Exploration time limit in seconds')
    args = parser.parse_args()
    if os.environ['SCENE']!='duplex':
        parser.error('Expected duplex simulation')
    if args.timeout <= 0:
        parser.error('Exploration time limit must be positive')
    args.folder.mkdir(parents=True,exist_ok=False)
    await_simulator()
    for name in ('source.sha256','sim.yaml','super.yaml'):
        shutil.copyfile(Path('/ws/run/duplex')/name,args.folder/name)
    record(args.folder,args.clouds,args.timeout,args.guided)
    reload_check(args.folder)
