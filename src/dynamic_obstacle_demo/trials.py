"""Run isolated ROS trials on a built Docker Compose workspace."""
import argparse
from encounters import REACTIVE,CORNERS
import csv
import json
import os
from hashlib import sha256
from datetime import datetime
from pathlib import Path
import subprocess as sp
import sys
from time import monotonic, sleep

ROOT = Path(__file__).resolve().parents[2]
NAV = ['bash', '/project/docker/nav.sh', 'exec']
SPATIAL_MODES=('parallel2','parallel3','sidestep','pause',*REACTIVE)


def docker(*args, **options):
    if args[0]=='compose':
        args=('compose','-p',os.environ.get('COMPOSE_PROJECT_NAME','duplex-avoidance'),*args[1:])
    return sp.run(['docker', *args], cwd=ROOT, **options)


def wait_for(container, *command, timeout=65):
    end = monotonic() + timeout
    while monotonic() < end:
        try:
            result = docker('exec', container, *command, capture_output=True, timeout=15)
        except sp.TimeoutExpired:
            if monotonic() >= end:
                raise
            continue
        if not result.returncode:
            return
        if result.returncode in (125, 126, 127) or b'is not running' in result.stderr:
            break
        sleep(.5)
    raise RuntimeError('Readiness failed: ' + result.stderr.decode(errors='replace')[-500:])


def run(mode, folder, lidar=False, rviz=False, sim_clock=False, headon=False,
        decay='fast', prediction='group', noise_seed=37):
    print('Starting', mode, flush=True)
    if mode in SPATIAL_MODES:
        prediction='responsive' if mode in REACTIVE else 'spatial'
    if headon:
        sources={p:sha256(Path(__file__).with_name(p).read_bytes()).hexdigest()
                 for p in ('predict.py','headon.py','lidar_scene.py','scenario.py',
                           'spatial_guard.py','sim_clock.py','encounters.py','turn_gate.py','headon_sim.py','display.py')}
        revision='source-archive'
        if (ROOT / '.git').exists():
            revision=sp.check_output(['git','rev-parse','HEAD'],cwd=ROOT,text=True).strip()
        config=dict(scene='duplex',baseline=revision,mode=mode,decay=decay,prediction=prediction,noise_seed=noise_seed,
                    rviz=rviz,sim_clock=sim_clock,sources=sources)
        (folder/(mode+'.inputs.json')).write_text(json.dumps(config,indent=2)+'\n')
    cid = docker('compose', 'run', '--rm', '-d', '--no-deps', '-e', 'SCENE=duplex',
                 *(['-e','HEADON_DECAY='+decay,'-e','CORRIDOR_GEOMETRY='+('corner' if mode in CORNERS else 'hall'),'-e','HEADON_PREDICTION='+prediction,
                    '-e','HEADON_NOISE_SEED='+str(noise_seed)] if headon else []),
                 'nav', 'headon' if headon else 'sim',
                 *(['sensor_cloud:=/corridor/raw'] if lidar else []),
                 *(['sim_clock:=true'] if sim_clock else []),
                 stdout=sp.PIPE, check=True, text=True).stdout.strip()
    recording = '/ws/corridor/' + folder.name + '-' + mode + '.bag'
    started = False
    viewer = None
    try:
        if sim_clock:
            wait_for(cid,*NAV,'rosparam','get','/use_sim_time')
            docker('exec','-d',cid,*NAV,'bash','-c',
                   'exec python3 -Bu /project/src/dynamic_obstacle_demo/sim_clock.py > /ws/run/duplex/clock.log 2>&1',
                   check=True)
        wait_for(cid, *NAV, 'timeout', '5', 'rostopic', 'echo', '-n', '1', '/lidar_slam/odom')
        docker('exec', cid, 'mkdir', '-p', '/ws/corridor', check=True)
        if lidar:
            if headon:
                docker('exec','-d',cid,*NAV,'bash','-c',
                       'exec python3 -Bu /project/src/dynamic_obstacle_demo/predict.py > /ws/corridor/predict.log 2>&1',
                       check=True)
            docker('exec', '-d', cid, *NAV, 'bash', '-c',
                   'exec python3 -Bu /project/src/dynamic_obstacle_demo/lidar_scene.py "$1" > /ws/corridor/scene.log 2>&1',
                   'scene', mode, check=True)
            wait_for(cid, *NAV, 'timeout', '5', 'rostopic', 'echo', '-n', '1', '/cloud_registered/header')
        docker('exec', '-d', cid, *NAV, 'rosbag', 'record', '-O', recording,
               '/lidar_slam/odom', '/planning/pos_cmd', '/goal', '/corridor/person',
               *(['/corridor/reaction','/corridor/actors','/corridor/tracks','/corridor/planning_cloud',
                  '/fsm_node/rog_map/occ','/planning_cmd/poly_traj'] if headon else []),
               '/cloud_registered', '/tf', '/corridor/phase', '/corridor/start',
               '__name:=corridor_recorder', check=True)
        started = True
        wait_for(cid, 'test', '-f', recording + '.active', timeout=15)
        if rviz:
            with (folder/(mode+'-viewer.log')).open('wb') as log:
                viewer=sp.Popen([sys.executable,'-B',str(Path(__file__).with_name('viewer.py')),
                                 cid,str(folder),mode,rviz],stdout=log,stderr=sp.STDOUT)
            limit=monotonic()+40
            while not (folder/(mode+'-rviz.ready')).exists():
                if viewer.poll() is not None or monotonic()>limit:
                    raise RuntimeError('RViz failed to initialize. Check viewer and RViz logs.')
                sleep(.2)
        sleep(1)
        command = (['/project/src/dynamic_obstacle_demo/headon.py'] if headon else
                   ['/project/src/dynamic_obstacle_demo/run_ros.py', 'lidar' if lidar else mode, '--require-recorder'])
        result = docker('exec', cid, *NAV, 'python3', '-B', *command,
                        stdout=sp.PIPE, stderr=sp.STDOUT, timeout=235)
        (folder / (mode + '.log')).write_bytes(result.stdout)
        log = result.stdout.decode(errors='replace')
        print(log, flush=True)
        name = next((line[4:] for line in log.splitlines() if line.startswith('CSV /ws/corridor/')),None)
        if not name:
            raise RuntimeError('trial did not initialize')
        dest = folder / (mode + '.csv')
        docker('cp', cid + ':' + name, str(dest), check=True)
        with dest.open(newline='') as f:
            rows = list(csv.DictReader(f))
        goals = [float(r['new_goal_x']) for r in rows if r['new_goal_x']]
        phases = list(dict.fromkeys(r['phase'] for r in rows))
        if headon:
            expected=['TURN','FLY','ACTIVE','DONE']
            if mode in CORNERS:
                expected=['TURN','APPROACH','WATCH','EXIT','ACTIVE','DONE']
            if mode=='corner_block' and not result.returncode and phases==['TURN','APPROACH','WATCH','HELD'] and goals==[-16.]:
                print('HELD (requires offline checks)',mode,flush=True)
                return
            from turn_gate import EXIT
            route=[-16.,EXIT[0],-8.] if mode in CORNERS else [-16.,-8.]
            if result.returncode or phases!=expected or goals not in (route,route+[-8.]):
                raise RuntimeError('flight incomplete: '+str((mode,phases,goals)))
            print('ARRIVED (requires offline checks)', mode, flush=True)
            return
        expected = ['TURN', 'APPROACH']
        if lidar:
            expected.append('CHECK')
        if mode != 'empty':
            expected.append('YIELD')
        if mode == 'blocked':
            ok = (result.returncode != 0 and 'crossing remains blocked' in log
                  and goals == [-16., -13.5])
        else:
            expected += ['PASS', 'DONE']
            ok = result.returncode == 0 and goals == [-16., -13.5, -8.]
        if not ok or phases != expected:
            raise RuntimeError('Unexpected outcome: ' + str((mode, phases, goals)))
    finally:
        try:
            if started:
                docker('exec', cid, *NAV, 'rosnode', 'kill', '/corridor_recorder', timeout=15)
                wait_for(cid, 'test', '-s', recording, timeout=25)
                docker('cp', cid + ':' + recording, str(folder / (mode + '.bag')), check=True)
        finally:
            if headon:
                docker('cp',cid+':/ws/corridor/predict.log',str(folder/(mode+'-predict.log')))
                docker('cp',cid+':/ws/run/duplex/headon/super.yaml',str(folder/(mode+'-super.yaml')))
            if sim_clock:
                docker('cp',cid+':/ws/run/duplex/clock.log',str(folder/(mode+'-clock.log')))
            if viewer:
                for name in ('markers','rviz'):
                    docker('cp',cid+':/ws/corridor/view-'+folder.name+'-'+mode+'/'+name+'.log',
                           str(folder/(mode+'-'+name+'.log')))
            if lidar:
                docker('cp', cid + ':/ws/corridor/scene.log', str(folder / (mode + '-scene.log')))
            with (folder / (mode + '-sim.log')).open('wb') as f:
                docker('logs', '--tail', '200', cid, stdout=f, stderr=sp.STDOUT)
            docker('stop', '--timeout', '15', cid, check=True)
            if viewer and viewer.wait(timeout=30) != 0:
                raise RuntimeError('RViz capture failed')
    print('PASS', mode, flush=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--lidar', action='store_true')
    parser.add_argument('--sim-clock', action='store_true')
    parser.add_argument('--headon', action='store_true')
    parser.add_argument('--decay', choices=['baseline','fast'], default='fast')
    parser.add_argument('--prediction', choices=['group','individual','spatial'], default='group')
    parser.add_argument('--noise-seed',type=int,default=37,help='head-on simulated range noise')
    parser.add_argument('--rviz', choices=['record','live'])
    parser.add_argument('modes', nargs='*')
    args = parser.parse_args()
    if args.noise_seed<0:
        parser.error('Noise seed must be non-negative')
    choices=['clear','one','two','three',*SPATIAL_MODES] if args.headon else ['empty','cross','blocked']
    modes = args.modes or (choices[:2] if args.headon else choices)
    if args.headon and (args.prediction=='spatial' or any(m in SPATIAL_MODES for m in modes)) and not args.sim_clock:
        parser.error('The simulation interlock needs --sim-clock')
    if len(set(modes)) != len(modes) or set(modes) - set(choices):
        parser.error('Specify each mode at most once: '+str(choices))
    if docker('compose', 'ps', '--all', '--status', 'running', '-q',
              stdout=sp.PIPE, check=True).stdout.strip():
        raise SystemExit('Stop the running project before starting isolated trials.')
    dest = ROOT / 'outputs' / ('headon' if args.headon else 'lidar' if args.lidar else 'corridor') / datetime.now().strftime('%Y%m%d-%H%M%S')
    dest.mkdir(parents=True)
    print(dest, flush=True)
    multi=[]
    for mode in modes:
        result=None
        try:
            run(mode, dest, args.lidar or args.headon, args.rviz, args.sim_clock, args.headon,
                args.decay, args.prediction, args.noise_seed)
        finally:
            path=dest/(mode+'.csv')
            if args.headon and path.exists() and path.with_suffix('.bag').exists():
                result=sp.run([sys.executable,'-B',str(Path(__file__).with_name('evaluate_headon.py')),str(path)])
            if args.headon and mode in ('two','three',*SPATIAL_MODES):
                multi.append(str(path))
                report=sp.run([sys.executable,'-B',str(Path(__file__).with_name('stability.py')),
                               '--out',str(dest/'stability.csv'),*multi])
        if args.headon and (result is None or result.returncode):
            raise SystemExit('Offline checks failed. See '+str(dest))
        if args.headon and (mode in SPATIAL_MODES or args.prediction=='spatial'):
            sp.run([sys.executable,'-B',str(Path(__file__).with_name('spatial_report.py')),
                    '--out',str(dest/(mode+'.spatial.csv')),str(path)],check=True)
    if multi and report.returncode:
        raise SystemExit('Check local clearance reference in '+str(dest/'stability.csv'))
