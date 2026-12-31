"""Offline verification only. Use odometry, actor replay and the original scene PCD."""
import csv
import json
from pathlib import Path
import numpy as np
from check_clearance import read_map, summarize
from headon import people, speed_bound
from scenario import END, MARGIN, PERSON_RADIUS, UAV_RADIUS

ROOT = Path(__file__).resolve().parents[2]


def continuous_actors(rows, start, end):
    """Require coverage from triggering to termination, not just the final pose."""
    return bool(len(rows)>=2 and 0<=rows[0][0]-start<=.4 and rows[-1][0]>=end-.4
                and all(0<b[0]-a[0]<=.4 for a,b in zip(rows,rows[1:])))


def evaluate(folder, tree, digest):
    data = json.loads((folder/'trial.json').read_text())
    case, start, trigger = data['case'], data['start'], data['trigger']
    a = np.loadtxt(folder/'odom.csv',delimiter=',',ndmin=2)
    # A repeated timestamp is safe to collapse only for identical XYZ.
    a = a[np.r_[True,np.any(np.diff(a,axis=0)!=0,axis=1)]]
    t, p = a[:,0],a[:,1:]
    dt = np.diff(t)
    travel = np.linalg.norm(np.diff(p,axis=0),axis=1)
    static = summarize(t-start,tree.query(p)[0]-UAV_RADIUS,travel)
    if case=='corner_pair':
        from encounters import wall_distance
        wall=summarize(t-start,wall_distance(p)-UAV_RADIUS,travel)
        static=min((static,wall),key=lambda x:x['linear_segment_lower_bound_m'])
    states = data['status']
    last = states[-1]
    goal=tuple(data['task']['target'][k] for k in 'xyz')
    changes = []
    for s in states:
        if not changes or changes[-1][1]!=s['state']:
            changes.append([round(s['stamp']-start,3),s['state']])
    held = [s for s in states if s['state']=='paused']
    wait = sum(b['stamp']-a['stamp'] for a,b in zip(states,states[1:])
               if a['state']==b['state']=='paused')
    checks = dict(timeline=bool(dt.min()>0 and dt.max()<=.10 and t[-1]>=last['stamp']-.05),
                  same_task=all(s['task_id']==data['task']['task_id'] and s['target']==data['task']['target'] for s in states),
                  static=static['linear_segment_lower_bound_m']>=MARGIN,
                  height=bool(p[:,2].min()>=1. and p[:,2].max()<=1.9),
                  result=bool(last['state']=='arrived' and np.linalg.norm(p[-1]-goal)<=.30),
                  triggered=trigger is not None)
    if case=='room3':
        # Apply the corridor margin within the monitored segment. The door
        # beyond the corridor uses the navigation team's no-contact criterion.
        corridor=(p[:,0]<-6.3)
        checks['static']=static['linear_segment_lower_bound_m']>0
        checks['corridor']=bool((tree.query(p[corridor])[0]-UAV_RADIUS).min()-
                                  .5*travel.max()>=MARGIN)
        checks['room']=bool(np.linalg.norm(np.array(goal)-[1.07,8.8,1.35])<.1)
    actors = []
    decisions = data['decisions']
    actions = [s['action'] for s in decisions if 'action' in s]
    releases = []
    release_frames=[]
    frames=0
    clear_start = None
    for signal in decisions:
        if signal.get('valid') and not signal['blocked'] and signal['state']=='paused':
            frames+=1
            if clear_start is None:
                clear_start = signal['stamp']
        else:
            frames=0
            clear_start = None
        if signal.get('action')=='resume':
            release_frames.append(frames)
            releases.append(round(signal['stamp']-clear_start,3) if clear_start is not None else 0.)
    if case!='control':
        checks['guard']=bool(decisions and not any(s.get('fault') for s in decisions)
            and decisions[0]['stamp']<=start+.4 and decisions[-1]['stamp']>=last['stamp']-.4
            and all(b['stamp']>a['stamp'] for a,b in zip(decisions,decisions[1:]))
            and max(np.diff([s['stamp'] for s in decisions]),default=1.)<=.40)
    if case=='clear':
        checks['uninterrupted']=not actions and not held
    else:
        checks['hover']=bool(held and wait>=1. and max(s['speed_mps'] for s in held)<=.08)
    if case not in ('control','clear') and trigger is not None:
        stamps = t[t>=trigger]
        q = p[t>=trigger]
        centers = np.asarray([people(case,s-trigger) for s in stamps])
        observed = data['actors']
        checks['replay']=bool(continuous_actors(observed,trigger,last['stamp'])
            and all(np.allclose(row[1:],people(case,row[0]-trigger),atol=.001) for row in observed))
        for j in range(centers.shape[1]):
            gap = np.linalg.norm(q[:,:2]-centers[:,j,:],axis=1)-UAV_RADIUS-PERSON_RADIUS
            motion = np.linalg.norm(np.diff(q,axis=0),axis=1)+speed_bound(case,j)*np.diff(stamps)
            actors.append(summarize(stamps-start,gap,motion))
        checks['pedestrian']=min(a['linear_segment_lower_bound_m'] for a in actors)>=MARGIN
        checks['detected']=any(len(d.get('tracks',[]))>=centers.shape[1] for d in decisions)
        checks['release']=all(length>=1.35 for length in releases) and all(n>=6 for n in release_frames)
        checks['actions']=actions==(['pause'] if case=='block3' else ['pause','resume'])
        if case in ('center2','center3','surge3','slow3','brisk2'):
            checks['actions']=actions==['pause','aside','resume']
            checks['lateral']=bool(abs(p[0,1]-5.5)<.1 and any(
                abs(s['pose']['y']-5.5)>1.2 for s in held))
        if case=='reblock':
            # A release after the first short opening would miss the return.
            samples=[s for s in decisions if s['state']=='paused' and s.get('valid')]
            edges=[s['blocked'] for i,s in enumerate(samples)
                   if not i or s['blocked']!=samples[i-1]['blocked']]
            checks['reblocked']=edges[-4:]==[True,False,True,False]
        if case=='block3':
            checks['result']=last['state']=='paused' and wait>=8.
    retreats=[s for s in decisions if s.get('action')=='aside' and s.get('back_m')]
    extra={}
    if retreats:
        start_shift=retreats[0]['stamp']
        anchor=min(states,key=lambda s:abs(s['stamp']-start_shift))
        end_shift=next((s['stamp'] for s in decisions if s.get('action')=='resume'
                        and s['stamp']>start_shift),float('inf'))
        offsets=[anchor['pose']['x']-s['pose']['x'] for s in held
                 if start_shift<s['stamp']<end_shift and
                 abs(s['pose']['y']-retreats[0]['hold_y'])<=.25]
        measured=max(offsets,default=0.)
        checks['retreat']=bool(len(retreats)==1 and retreats[0]['state']=='paused'
                               and abs(measured-retreats[0]['back_m'])<=.20)
        extra=dict(requested_back_m=retreats[0]['back_m'],measured_back_m=round(measured,4))
    return dict(case=case,map_sha256=digest,passed=all(checks.values()),checks=checks,**extra,
                events=changes,actions=actions,wait_s=round(wait,3),final_state=last['state'],
                clear_before_resume_s=releases, clear_frames=release_frames, task_id=last['task_id'],target=last['target'],
                grid_sha256=last['grid_sha256'], peak_tracks=max((len(d.get('tracks',[])) for d in decisions),default=0),
                initial_xyz=p[0].tolist(), final_xyz=p[-1].tolist(),
                error_m=round(last['error_m'],4),static=static,actors=actors)


if __name__=='__main__':
    tree,digest=read_map(ROOT)
    rows=[]
    for folder in sorted((ROOT/'outputs/live').glob('*-[0-9]*')):
        if not folder.is_dir():
            continue
        path=folder/'trial.json'
        if not path.exists():
            rows.append([folder.name,False,'incomplete','','','','','missing trial.json'])
            continue
        try:
            r=evaluate(path.parent,tree,digest)
            (path.parent/'metrics.json').write_text(json.dumps(r,indent=2))
            person=min((x['min_sample_m'] for x in r['actors']),default=None)
            row=[path.parent.name,r['passed'],r['final_state'],r['wait_s'],r['error_m'],
                 round(r['static']['min_sample_m'],4),round(person,4) if person is not None else '',
                 ' '.join(k for k,v in r['checks'].items() if not v)]
        except (ValueError,IndexError,TypeError,FileNotFoundError) as exc:
            row=[path.parent.name,False,'incomplete','','','','',str(exc)]
        rows.append(row)
        print(*row)
    with (ROOT/'outputs/live/index.csv').open('w',newline='',encoding='utf-8-sig') as f:
        writer=csv.writer(f)
        writer.writerow(['trial','passed','state','wait_s','error_m','static_m','person_m','issues'])
        writer.writerows(rows)
