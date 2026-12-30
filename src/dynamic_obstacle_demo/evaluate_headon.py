"""Cross-check measured motion, scan returns, occupied cells and SUPER commitments."""
import csv
import argparse
import json
from pathlib import Path
import numpy as np
from bag_input import messages, polynomial, timestamp, header, xyz
from headon import LAYOUTS, OCC, PLAN, WALKERS, people, speed_bound
from encounters import REACTIVE,CORNERS,notice,wall_distance
from scenario import PERSON_RADIUS, UAV_RADIUS, END
from check_clearance import read_map, summarize


def clearance(p,centers):
    radial=np.linalg.norm(p[:,:2]-centers,axis=1)-PERSON_RADIUS
    vertical=np.maximum(-p[:,2],p[:,2]-1.70)
    return (np.hypot(np.maximum(radial,0),np.maximum(vertical,0))
            +np.minimum(np.maximum(radial,vertical),0)-UAV_RADIUS)


def elapsed(stamp,origin):
    # ROS stamps have nanosecond resolution. Subtract integer ticks so an
    # observation exactly at activation cannot become a pre-trigger sample.
    return (round(stamp*1.e9)-origin)/1.e9


def screen(r):
    issues=[]
    if r.get('case') in CORNERS:
        if not r['positive_clearance_bound'] or r['sample_contacts']:
            issues.append('contact or unresolved clearance')
        if not r['scan_pairs'] or not r['tracking_messages'] or not r['position_plans']:
            issues.append('missing ROS data')
        if not (r['lidar'][0]['frames'] and r['occ'][0]['frames'] and r['hidden_frames']):
            issues.append('missing occlusion or emergence evidence')
        if not r['wait_s']>=1. or r['watch_drift_m']>.18 or r['watch_max_speed']>.13:
            issues.append('turn not held')
        if r['case']=='corner_block':
            if not r['held'] or len(r['goals'])!=1 or r['wait_s']<10.99:
                issues.append('did not hold blocked turn')
        elif (not r['arrived'] or r['error_m']>.20 or not r['gate_verified']
              or any(a['pass_s'] is None for a in r['actors'])):
            issues.append('unverified departure or arrival')
        return issues
    if not r['arrived'] or r['error_m']>.20:
        issues.append('arrival')
    if r['sample_contacts'] or not r['positive_clearance_bound']:
        issues.append('contact or unresolved clearance')
    if not r['scan_pairs'] or not r['tracking_messages'] or not r['position_plans']:
        issues.append('missing ROS data')
    if r['actors']:
        if any(a['pass_s'] is None for a in r['actors']):
            issues.append('incomplete pass')
        if (not r['augmented_frames'] or not all(r['frames_matched_by_actor'])
                or any(a['pre_max']>=5 or not a['frames'] for a in r['lidar']+r['occ'])):
            issues.append('missing observation change')
        if ('replan' not in r or r['replan']['change_m']<.20
                or r['replan']['actual_vs_post_m']>.20):
            issues.append('check replanning evidence')
    elif r['frames_with_detections'] or r['augmented_frames'] or any(a['frames'] for a in r['lidar']+r['occ']):
        issues.append('unexpected obstacle in control')
    return issues


def analyze(path,tree,digest):
    mode=path.stem
    layout=LAYOUTS[mode]
    count=len(layout)
    with path.open(newline='') as f:
        rows=list(csv.DictReader(f))
    origin_ns=int(rows[0]['stamp_ns'])
    origin=origin_ns/1.e9
    corner=mode in CORNERS
    trigger=next(float(r['elapsed_s']) for r in rows if r['phase']==('APPROACH' if corner else 'ACTIVE'))
    times=np.array([float(r['elapsed_s']) for r in rows])
    p=np.array([[float(r[k]) for k in 'xyz'] for r in rows])
    speeds=np.array([float(r['speed_m_s']) for r in rows])
    if (not all(np.isfinite(x).all() for x in (times,p,speeds))
            or np.any(np.diff(times)<=0) or np.diff(times).max()>.25):
        raise ValueError('incomplete odometry')
    travel=np.linalg.norm(np.diff(p,axis=0),axis=1)
    first=np.searchsorted(times,trigger)
    result=dict(case=mode,map_sha256=digest,trigger_s=trigger,initial_speed_m_s=speeds[first],
                duration_s=times[-1],arrived=rows[-1]['phase']=='DONE',
                error_m=np.linalg.norm(p[-1]-END),max_dt_s=np.diff(times).max(),
                static=summarize(times,tree.query(p)[0]-UAV_RADIUS,travel),actors=[])
    if corner:
        wall=wall_distance(p)-UAV_RADIUS
        result['partition']=summarize(times,wall,travel)
        result['static']=summarize(times,np.minimum(tree.query(p)[0]-UAV_RADIUS,wall),travel)
        watch=np.array([r['phase']=='WATCH' for r in rows])
        staged=any(r['phase']=='EXIT' for r in rows)
        release=next((float(r['elapsed_s']) for r in rows if r['phase'] in ('EXIT','ACTIVE','HELD')),times[-1])
        result['staged']=staged
        watch_start=times[np.flatnonzero(watch)[0]]
        result.update(held=rows[-1]['phase']=='HELD',wait_s=release-watch_start,
            watch_max_speed=float(speeds[watch].max()),
            watch_drift_m=float(np.linalg.norm(p[watch]-[-16.,5.5,1.35],axis=1).max()),
            gate_verified=False,hidden_frames=0)
        from turn_gate import TurnGate, view_clear, EXIT
        gate=TurnGate()
    noticed=None
    if mode in REACTIVE:
        events=[elapsed(timestamp(b,0),origin_ns) for topic,b,_ in messages(path.with_suffix('.bag'))
                if topic=='/corridor/reaction']
        if len(events)!=1 or events[0]<trigger or events[0]>times[-1]:
            raise ValueError('missing or invalid reaction time')
        noticed=events[0]-trigger
        result['noticed_s']=noticed
        result['notice_range_m']=float(np.linalg.norm(p[np.argmin(abs(times-events[0])),:2]-people(mode,noticed)[0]))
        if result['notice_range_m']>4.45:
            raise ValueError('reaction beyond configured range and sensor timing allowance')
    active=times[first:]
    for j in range(count):
        centers=np.asarray([people(mode,t-trigger,noticed)[j] for t in active])
        speed=speed_bound(mode,j)
        gaps=clearance(p[first:],centers)
        record=summarize(active,gaps,travel[first:]+speed*np.diff(active))
        idx=np.flatnonzero(p[first:,0]>=centers[:,0])
        record['pass_s']=float(active[idx[0]]) if len(idx) else None
        result['actors'].append(record)

    plans=[]
    scans=[]
    goals=[]
    starts=[]
    labels=0
    predicted=0
    track_frames=0
    counts=[0]*count
    complete_tracks=visible_frames=0
    track_errors=[[] for _ in range(count)]
    widths={}
    for topic,b,recv in messages(path.with_suffix('.bag')):
        if topic=='/corridor/start':
            starts.append(elapsed(timestamp(b,0),origin_ns))
        if topic not in (PLAN,OCC,'/goal','/cloud_registered','/corridor/actors',
                         '/corridor/tracks','/corridor/planning_cloud'):
            continue
        ts,i=header(b)
        ts=elapsed(ts or recv,origin_ns)
        if topic=='/goal':
            goals.append([ts,*np.frombuffer(b,'<f8',3,i).tolist()])
        elif topic=='/corridor/planning_cloud':
            n=int.from_bytes(b[i+4:i+8],'little')
            widths.setdefault(ts,{})['planning']=n
        elif topic=='/corridor/tracks':
            n=int.from_bytes(b[i:i+4],'little')
            coords=np.frombuffer(b,'<f8',n*7,i+4).reshape(n,7)[:,:2]
            track_frames+=1
            if count and trigger<=ts<=trigger+2:
                visible_frames+=1
                if n==count:
                    nearest=np.linalg.norm(np.array(people(mode,ts-trigger,noticed))[:,None,:]-coords,axis=2)
                    complete_tracks+=int(np.all(nearest.min(1)<.2) and len(set(nearest.argmin(1)))==count)
            if n:
                predicted+=1
                for j,c in enumerate(people(mode,ts-trigger,noticed)):
                    error=np.linalg.norm(coords-c,axis=1).min()
                    if error<.20:
                        counts[j]+=1
                        track_errors[j].append(float(error))
        elif topic=='/corridor/actors':
            expected=people(mode,max(0,ts-trigger),noticed)
            n=int.from_bytes(b[i:i+4],'little')
            coords=np.frombuffer(b,'<f8',n*7,i+4).reshape(n,7)[:,:2]
            if n!=count or (n and not np.allclose(coords,expected,atol=1.e-5)):
                raise ValueError('recorded pedestrian poses differ from configuration')
            labels+=1
        elif topic==PLAN:
            plan=polynomial(b,i)
            if plan is not None:
                plan[:,0]-=origin
                plans.append((ts,plan))
        else:
            a=xyz(b,i)
            if topic=='/cloud_registered':
                widths.setdefault(ts,{})['raw']=len(a)
                if corner and watch_start<=ts<=release:
                    eye=p[np.argmin(abs(times-ts))]
                    result['gate_verified']=gate.ready(ts,view_clear(eye,a)) and release-ts<.55
            a=a[(a[:,2]>.30)&(a[:,2]<1.60)]
            # Compare counts in the same moving region before and after activation.
            hits=[]
            for cx,y in people(mode if count else 'one',max(0,ts-trigger),noticed):
                hits.append(int(np.count_nonzero((a[:,0]-cx)**2+(a[:,1]-y)**2<=.42**2)))
            scans.append([ts,'occ' if topic==OCC else 'lidar',*hits])
    if corner:
        result['hidden_frames']=sum(1 for t,k,h,*rest in scans if k=='lidar' and trigger<=t<trigger+noticed and h==0)
        wrong_goals=(len(goals)!=1 if mode=='corner_block' else
                     (len(goals) not in ((3,4) if staged else (2,3)) or abs(goals[1][0]-release)>.15))
    else:
        wrong_goals=len(goals) not in (2,3) or goals[1][0]>=trigger or (len(goals)==3 and goals[2][0]<=trigger)
    if len(starts)!=1 or abs(starts[0]-trigger)>.002 or wrong_goals:
        raise ValueError('unexpected goal or trigger sequence')
    route=[[-16.,5.5,1.35]]
    if corner and staged:
        route.append(EXIT)
    if not np.allclose([x[1:] for x in goals],route+[END]*(len(goals)-len(route))) or labels<2:
        raise ValueError('incomplete actor or goal record')
    result.update(goals=goals,actor_messages=labels,position_plans=len(plans),
                  first_two_s_frames=visible_frames,first_two_s_complete=complete_tracks,
                  scan_pairs=sum(len(w)==2 for w in widths.values()),
                  augmented_frames=sum(len(w)==2 and w['planning']>w['raw'] for w in widths.values()),
                  tracking_messages=track_frames,frames_with_detections=predicted,
                  frames_matched_by_actor=counts,
                  matched_rmse_m=[float(np.sqrt(np.mean(np.square(e)))) if e else None for e in track_errors])
    for kind in ['lidar','occ']:
        rows_k=[r for r in scans if r[1]==kind]
        before=[r for r in rows_k if trigger-1.2<=r[0]<trigger]
        after=[r for r in rows_k if r[0]>=trigger]
        result[kind]=[]
        for j in range(max(1,count)):
            hits=[r for r in after if r[2+j]>=5]
            result[kind].append(dict(pre_max=max(r[2+j] for r in before),
                               first_s=hits[0][0] if hits else None,frames=len(hits),
                               peak=max(r[2+j] for r in after)))
    with path.with_suffix('.observations.csv').open('w',newline='') as out:
        writer=csv.writer(out)
        writer.writerow(['elapsed_s','kind']+['hits_'+str(i+1) for i in range(max(1,count))])
        writer.writerows(scans)
    # Compare commitments at an identical X-plane, not at different execution times.
    # For the empty run use the same first pedestrian's hypothetical encounter.
    lead=people('one',0)[0]
    dx=p[first:,0]-(lead[0]-WALKERS[0][2]*(active-trigger))
    if mode in REACTIVE:
        dx=p[first:,0]-np.array([people(mode,t-trigger,noticed)[0][0] for t in active])
    if not corner and dx.max()>=0:
        index=first+np.flatnonzero(dx>=0)[0]
        encounter=times[index]
        gate=p[index,0]
        result.update(encounter_s=encounter,actual_xyz=p[index].tolist(),speed_m_s=speeds[index])
        occ_time=result['occ'][0]['first_s'] or trigger
        sample=[]
        for ts,plan in plans:
            if ts>encounter or ts<goals[1][0]:
                continue
            # When SUPER stops exactly on the encounter plane, its terminal
            # point is the commitment. A strict crossing would pick an older plan.
            if (speeds[index]<.01 and abs(plan[-1,1]-gate)<1.e-6
                    and plan[-1,0]<=encounter and ts>occ_time):
                sample.append([ts,*plan[-1].tolist()])
                continue
            k=np.flatnonzero((plan[:-1,1]<=gate)&(plan[1:,1]>gate))
            if not len(k):
                continue
            a,b=plan[k[0]],plan[k[0]+1]
            q=a+(b-a)*(gate-a[1])/(b[1]-a[1])
            sample.append([ts,*q.tolist()])
        with path.with_suffix('.plans.csv').open('w',newline='') as out:
            writer=csv.writer(out)
            writer.writerow(['published_s','expected_pass_s','gate_x','planned_y','planned_z'])
            writer.writerows(sample)
        pre=[r for r in sample if r[0]<trigger-1.e-6]
        post=[r for r in sample if r[0]>occ_time]
        if pre and post:
            a,b=pre[-1],post[-1]
            result['replan']=dict(pre=a,post=b,post_count=len(post),
                                  change_m=float(np.linalg.norm(np.subtract(b[3:],a[3:]))),
                                  actual_vs_post_m=float(np.linalg.norm(p[index,1:]-b[3:])))
    gaps=[result['static']]+result['actors']
    result['sample_contacts']=sum(g['sample_contact_episodes'] for g in gaps)
    result['positive_clearance_bound']=all(g['linear_segment_lower_bound_m']>0 for g in gaps)
    result['screen_issues']=screen(result)
    result['below_reference_0_50m']=[name for name,g in zip(
        ['static']+['actor_'+str(i+1) for i in range(count)],gaps) if g['min_sample_m']<.5]
    path.with_suffix('.metrics.json').write_text(json.dumps(result,indent=2)+'\n')
    return result


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('files',nargs='+',type=Path)
    tree,digest=read_map(Path(__file__).resolve().parents[2])
    failed=False
    for path in parser.parse_args().files:
        r=analyze(path,tree,digest)
        failed |= bool(r['screen_issues'])
        print(path, 'REVIEW' if r['screen_issues'] else 'SCREEN OK',r['screen_issues'],
              'below 0.50m reference',r['below_reference_0_50m'],
              'contacts',r['sample_contacts'],'static',round(r['static']['min_sample_m'],3),
              'pedestrians',[round(a['min_sample_m'],3) for a in r['actors']],
              'arrival',r['arrived'])
    raise SystemExit(int(failed))
