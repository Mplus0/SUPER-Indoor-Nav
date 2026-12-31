"""Host command. Each case owns one ROS master, one navigation service and one evidence directory."""
import argparse
from pathlib import Path
import subprocess as sp
import sys
import time

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]


def trial(case, record):
    name = 'multi-'+str(time.time_ns())
    folder = ROOT/'outputs'/'live'/(case+'-'+name[6:])
    folder.mkdir(parents=True)
    print(folder, flush=True)
    cmd = ['docker','compose','-p','multi-nav','run','--rm','-T','--name',name,
           '-v',folder.as_posix()+':/evidence','nav','exec','python3','-Bu',
           '/project/src/dynamic_obstacle_demo/live_trial.py',case]
    viewer = None
    with sp.Popen(cmd+(['--record'] if record else []), cwd=ROOT) as proc:
        try:
            if record:
                deadline=time.monotonic()+60
                while not (folder/'server.log').exists():
                    if time.monotonic()>deadline or proc.poll() is not None:
                        raise RuntimeError('server did not start')
                    time.sleep(.3)
                viewer=sp.Popen([sys.executable,'-B',str(HERE/'viewer.py'),name,str(folder),case,'record'])
            if proc.wait(timeout=280):
                raise RuntimeError('trial failed: '+str(folder))
        finally:
            if proc.poll() is None:
                sp.run(['docker','stop',name],timeout=25)
            if viewer and viewer.wait(timeout=30):
                raise RuntimeError('recorder failed')


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('cases',nargs='+',choices=('control','clear','room3','corner_pair','center2','center3','surge3','slow3','brisk2','parallel2','parallel3',
                                                  'yield2','yield3','block3','reblock'))
    parser.add_argument('--record',action='store_true')
    args=parser.parse_args()
    for case in args.cases:
        trial(case,args.record)
