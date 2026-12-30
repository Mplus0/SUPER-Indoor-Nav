"""Stress only the turn release decision on recorded scans. No new flight."""
import argparse
import csv
from pathlib import Path
import numpy as np
from bag_input import messages,header,xyz
from lidar_scene import intersect
from turn_gate import TurnGate,view_clear


def verify(path):
    with path.open(newline='') as f:
        rows=list(csv.DictReader(f))
    stamps=np.array([int(r['stamp_ns'])/1e9 for r in rows])
    start=next(t for t,r in zip(stamps,rows) if r['phase']=='WATCH')
    end=next(t for t,r in zip(stamps,rows) if r['phase'] in ('EXIT','HELD'))
    inputs=[]
    for topic,b,_ in messages(path.with_suffix('.bag')):
        if topic!='/cloud_registered':
            continue
        t,i=header(b)
        if start<=t<=end:
            row=rows[np.argmin(abs(stamps-t))]
            inputs.append((t,np.array([float(row[k]) for k in 'xyz']),xyz(b,i).copy()))
    if len(inputs)<4:
        raise ValueError('insufficient watch samples')
    for scenario in ('recorded','missing_beams','late_crossing','lost_frame','time_gap'):
        gate=TurnGate()
        for index,(t,eye,scan) in enumerate(inputs):
            if index==len(inputs)-1:
                if scenario=='late_crossing':
                    scan=scan.copy()
                    if not intersect(scan,eye,(-13.35,5.50),np.random.default_rng(211)):
                        raise ValueError('no injected returns')
                elif scenario=='missing_beams':
                    scan=scan[scan[:,0]<-12.30]
                elif scenario=='lost_frame':
                    scan=scan[:0]
                elif scenario=='time_gap':
                    t+=.65
            allow=gate.ready(t,view_clear(eye,scan))
        expected=path.stem!='corner_block' and scenario=='recorded'
        yield [path.parent.name,path.stem,len(inputs),scenario,allow,expected,allow==expected]


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('files',nargs='+',type=Path)
    parser.add_argument('--out',type=Path,required=True)
    args=parser.parse_args()
    if args.out.resolve() in [p.resolve() for p in args.files]:
        parser.error('select separate output')
    results=[row for path in args.files for row in verify(path)]
    with args.out.open('w',newline='') as f:
        writer=csv.writer(f)
        writer.writerow(['trial','case','watch_frames','replay','release','expected','match'])
        writer.writerows(results)
    print(sum(r[-1] for r in results),'/',len(results),'decisions matched')
    raise SystemExit(int(any(not r[-1] for r in results)))
