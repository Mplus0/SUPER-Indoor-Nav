"""Fixed-flight timing sensitivity for the straight three-person encounter.

Shift the pedestrians forward along their script, never the measured odometry.
Not a closed-loop trial: do not include these rows in pass-rate statistics.
"""
import argparse
import json
from pathlib import Path

import numpy as np

from headon import people, speed_bound
from scenario import PERSON_RADIUS, UAV_RADIUS


def bounds(folder, leads=(0., .1, .2, .3, .4)):
    trial=json.loads((folder/'trial.json').read_text())
    case=trial['case']
    if case not in ('center3','surge3') or trial['status'][-1]['state']!='arrived':
        raise ValueError('requires a completed center3 or surge3 flight')
    data=np.loadtxt(folder/'odom.csv', delimiter=',', ndmin=2)
    data=data[np.r_[True,np.any(np.diff(data,axis=0)!=0,axis=1)]]
    data=data[data[:,0]>=trial['trigger']]
    t=data[:,0]-trial['trigger']
    dt=np.diff(t)
    if len(t)<2 or not np.isfinite(data).all() or dt.min()<=0 or dt.max()>.1:
        raise ValueError('invalid odometry')
    travel=np.linalg.norm(np.diff(data[:,1:4],axis=0),axis=1)
    result=[]
    for lead in leads:
        if not np.isfinite(lead) or lead<0:
            raise ValueError('invalid time offset')
        centers=np.asarray([people(case,q+lead) for q in t])
        gaps=np.linalg.norm(data[:,None,1:3]-centers,axis=2)-PERSON_RADIUS-UAV_RADIUS
        vmax=np.array([speed_bound(case,j) for j in range(centers.shape[1])])
        slack=.5*(travel[:,None]+dt[:,None]*vmax)
        lower=np.minimum(gaps[:-1],gaps[1:])-slack
        result.append(dict(lead_s=lead,lower_m=round(float(lower.min()),6)))
    return result


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folders',nargs='+',type=Path)
    for folder in parser.parse_args().folders:
        print(json.dumps(dict(trial=folder.name,bounds=bounds(folder))))
