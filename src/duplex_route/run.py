"""Offline by default. --fly uses only the team's isolated Noetic simulator."""
import argparse
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

from .planner import Grid, CASES, route


def fly(plan,folder):
    import rosgraph
    from src.nav_targets.tests import flight_suite
    if os.getenv('SCENE')!='duplex' or rosgraph.is_master_online():
        raise RuntimeError('a fresh duplex simulator container is required')
    name='auto_'+plan['case']
    spawn=(*plan['start'],plan['waypoints'][0][3])
    flight_suite.CASES[name]=(spawn,plan['waypoints'])
    os.environ.update(dict(zip(('INIT_X','INIT_Y','INIT_Z','INIT_YAW'),map(str,spawn))))
    os.environ.update(MAX_VEL='1.0',INFLATION_STEP='3')
    with (folder/'sim.log').open('w') as log:
        proc=subprocess.Popen(['bash','/project/docker/nav.sh','sim'],stdout=log,
                              stderr=subprocess.STDOUT,start_new_session=True)
        try:
            flight_suite.run(name,folder,proc)
        finally:
            if proc.poll() is None:
                proc.send_signal(signal.SIGINT)
                try:
                    proc.wait(timeout=25)
                except subprocess.TimeoutExpired:
                    os.killpg(proc.pid,signal.SIGKILL)
                    proc.wait()
            if proc.returncode:
                raise RuntimeError('unclean simulation exit')


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('case',choices=CASES)
    parser.add_argument('--fly',action='store_true')
    parser.add_argument('--out',type=Path,default=Path('outputs/route'))
    args=parser.parse_args()
    if args.fly and not os.getenv('DISPLAY'):
        os.execvp('xvfb-run',['xvfb-run','-a',sys.executable,'-B','-m',
                               'src.duplex_route.run',*sys.argv[1:]])
    folder=args.out/(args.case+'-'+str(time.time_ns()))
    folder.mkdir(parents=True)
    plan=route(Grid(),args.case)
    (folder/'plan.json').write_text(json.dumps(plan,indent=2))
    print(folder,plan['status'],len(plan['waypoints']),flush=True)
    if plan['status']!='planned':
        print(plan['reason'])
        return 2
    if args.fly:
        fly(plan,folder)
        subprocess.run([sys.executable,'-B','scripts/evaluate_duplex.py',str(folder),'--flight'],check=True)
    return 0


if __name__=='__main__':
    sys.exit(main())
