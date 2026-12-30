"""Read the indoor PCD only after flight. Distances in world axes, in metres."""
import argparse
import csv
import json
from pathlib import Path
import numpy as np
from scipy.spatial import cKDTree
from check_clearance import read_map,summarize
from headon import LAYOUTS,people,speed_bound
from scenario import MARGIN,UAV_RADIUS,PERSON_RADIUS
from spatial_guard import HEIGHT_BAND
from encounters import CORNERS,wall_distance


def sectors(tree,positions):
    # Auxiliary diagnostics for the specific hall. All points still contribute
    # to the independent all-static distance, including furniture and beams.
    a=tree.data
    outside=np.any((a<positions.min(0)-4.)|(a>positions.max(0)+4.),axis=1)
    a=a[~outside]
    x,y,z=a.T
    walls=(z>.05)&(z<2.30)
    result={}
    for name,mask in [('upper',z>=2.30),('floor',z<=.05),
                      ('side_pos_y',walls&(y>=6.98)),('side_neg_y',walls&(y<=2.50))]:
        if not np.any(mask):
            raise ValueError('no point cloud data for '+name)
        result[name]=cKDTree(a[mask]).query(positions)[0]-UAV_RADIUS
    result['all_static']=tree.query(positions)[0]-UAV_RADIUS
    return result


def inspect(path,tree,digest):
    with path.open(newline='') as stream:
        rows=list(csv.DictReader(stream))
    m=json.loads(path.with_suffix('.metrics.json').read_text())
    if m['case']!=path.stem or m['map_sha256']!=digest:
        raise ValueError('map or case mismatch')
    p=np.array([[float(r[k]) for k in 'xyz'] for r in rows])
    t=np.array([float(r['elapsed_s']) for r in rows])
    travel=np.linalg.norm(np.diff(p,axis=0),axis=1)
    distances=sectors(tree,p)
    if path.stem in CORNERS:
        distances['panel']=wall_distance(p)-UAV_RADIUS
        distances['all_static']=np.minimum(distances['all_static'],distances['panel'])
    # Both reference planes and the current height band are checked separately.
    lower,upper=HEIGHT_BAND
    z=p[:,2]
    start=np.searchsorted(t,m['trigger_s'])
    layout=LAYOUTS[path.stem]
    summary={k:summarize(t,v,travel) for k,v in distances.items()}
    if not np.isclose(summary['all_static']['min_sample_m'],m['static']['min_sample_m']):
        raise ValueError('static clearance disagreement')
    for j in range(len(layout)):
        speed=speed_bound(path.stem,j)
        xy=np.asarray([people(path.stem,s-m['trigger_s'],m.get('noticed_s'))[j] for s in t[start:]])
        gap=np.linalg.norm(p[start:,:2]-xy,axis=1)-PERSON_RADIUS-UAV_RADIUS
        summary['horizontal_'+str(j+1)]=summarize(t[start:],gap,travel[start:]+speed*np.diff(t[start:]))
    bound=min(s['linear_segment_lower_bound_m'] for s in summary.values())
    issues=list(m['screen_issues'])
    if not (lower<=z.min() and z.max()<=upper):
        issues.append('height')
    if not bound>=MARGIN:
        issues.append('horizontal or static margin')
    if path.stem.startswith('parallel') and (m['first_two_s_frames']<2 or
            m['first_two_s_complete']<.8*m['first_two_s_frames']):
        issues.append('incomplete early group detection')
    report=dict(z_min=float(z.min()),z_max=float(z.max()),distances=summary,
                minimum_bound=bound,issues=issues)
    path.with_suffix('.spatial.json').write_text(json.dumps(report,indent=2)+'\n')
    output=dict(trial=path.parent.name,case=path.stem,arrived=m['arrived'],
                complete=m['first_two_s_complete'],frames=m['first_two_s_frames'],
                contacts=m['sample_contacts'],duration=m['duration_s'],error=round(m['error_m'],4),
                min_z=round(z.min(),4),max_z=round(z.max(),4))
    output.update({k:round(summary[k]['min_sample_m'],4) for k in distances})
    output['people_xy']=min((round(v['min_sample_m'],4) for k,v in summary.items()
                             if k.startswith('horizontal')),default='')
    output.update(lower_bound=round(bound,4),status=' / '.join(issues) or ('HELD' if m.get('held') else 'OK'))
    return output


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('files',type=Path,nargs='+')
    parser.add_argument('--out',required=True,type=Path)
    args=parser.parse_args()
    tree,digest=read_map(Path(__file__).resolve().parents[2])
    records=[inspect(path,tree,digest) for path in args.files]
    if args.out.resolve() in [p.resolve() for p in args.files]:
        parser.error('select a separate output file')
    with args.out.open('w',encoding='utf-8-sig',newline='') as stream:
        writer=csv.DictWriter(stream,fieldnames=list(dict.fromkeys(k for row in records for k in row)))
        writer.writeheader()
        writer.writerows(records)
    for r in records:
        print(r['trial'],r['case'],r['status'],r['lower_bound'])
    raise SystemExit(int(any(r['status'] not in ('OK','HELD') for r in records)))
