"""Offline evaluation of a recorded sensor-only trial. Never imported by the decision node."""
import argparse
import csv
import math
import json
from pathlib import Path
from scenario import actor, END, CROSS_X, PERSON_RADIUS, UAV_RADIUS


def evaluate(path):
    with path.open() as f:
        rows=list(csv.DictReader(f))
    mode=path.stem
    assert rows and all(r['mode']=='lidar' for r in rows)
    def t(r):
        return float(r['elapsed_s'])
    events={}
    for row in rows:
        events.setdefault(row['phase'],t(row))
    start=events['CHECK']
    minimum=float('inf')
    errors={}
    crossing=None
    moving=[]
    for row in rows:
        if t(row)<start:
            continue
        x,y=float(row['x']),float(row['y'])
        if crossing is None and x>=CROSS_X:
            crossing=t(row)
        truth=actor(mode,t(row)-start)
        if truth is None:
            assert not row['person_x']
            continue
        minimum=min(minimum,math.hypot(x-truth[0],y-truth[1])-PERSON_RADIUS-UAV_RADIUS)
        if row['scan_state']=='track' and row['person_x']:
            ts=float(row['scan_s'])
            if ts in errors:
                continue
            a,b,vy=actor(mode,ts-start)
            errors[ts]=math.hypot(float(row['person_x'])-a,float(row['person_y'])-b)
            if vy and ts-start>1:
                moving.append(float(row['vy_est']))
    goals=[float(r['new_goal_x']) for r in rows if r['new_goal_x']]
    if mode=='blocked':
        assert 'crossing remains blocked' in path.with_suffix('.log').read_text()
        assert goals==[-16.,-13.5] and not crossing and 'PASS' not in events
        assert t(rows[-1])-events['CHECK']>11.75
    else:
        assert crossing and goals==[-16.,-13.5,-8.] and 'DONE' in events
    assert ('YIELD' in events)==(mode!='empty')
    assert mode=='empty' or (errors and minimum>=.50)
    result=dict(mode=mode,events=events,goals_x=goals,crossed_s=crossing,
                max_odom_interval_s=max(t(r)-t(l) for l,r in zip(rows,rows[1:])),
                estimated_min_gap_m=float(rows[-1]['min_gap_m']) if errors else None,
                model_min_gap_m=minimum if errors else None,
                detected_scans=len(errors),
                measured_vy_m_s=sum(moving)/len(moving) if moving else None,
                position_rmse_m=math.sqrt(sum(x*x for x in errors.values())/len(errors)) if errors else None,
                end_error_m=math.dist([float(rows[-1][k]) for k in 'xyz'],END) if crossing else None)
    return result


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('files',nargs='+',type=Path)
    for path in parser.parse_args().files:
        data=json.dumps(evaluate(path),indent=2)
        path.with_suffix('.metrics.json').write_text(data+'\n')
        print(path, data)
