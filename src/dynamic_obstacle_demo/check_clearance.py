"""Offline check of the original transverse-crossing trials only, never used by ROS."""
import argparse
import csv
import hashlib
import json
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree
from scenario import actor, UAV_RADIUS, PERSON_RADIUS


def read_map(root):
    path = root / 'scenes/zhiyi_duplex.pcd'
    expected = next(line.split()[0] for line in (root/'docker/maps.sha256').read_text().splitlines()
                    if line.endswith(path.name))
    digest = hashlib.sha256(path.read_bytes()).hexdigest()
    if digest != expected:
        raise ValueError('Indoor map checksum mismatch')
    with path.open('rb') as f:
        for _ in range(32):
            if f.readline().strip() == b'DATA binary':
                break
        else:
            raise ValueError('Expected binary PCD')
        points = np.fromfile(f, '<f4').reshape(-1, 3)
    if points.shape != (15889462, 3) or not np.isfinite(points).all():
        raise ValueError('Invalid indoor XYZ data')
    # The duplex cloud has millions of coplanar samples. Use the same
    # sliding-midpoint splits as evaluate_duplex.py for exact nearest neighbours.
    return cKDTree(points, balanced_tree=False, leafsize=48), digest


def summarize(t, gaps, travel):
    # For linear path segments, each point lies within half a segment's length
    # of an endpoint. The bound is relative to the sampled PCD / cylinder only.
    i = int(np.argmin(gaps))
    contact = gaps <= 0
    bound = np.minimum(gaps[1:], gaps[:-1]) - travel*.5
    return dict(min_sample_m=float(gaps[i]), at_s=float(t[i]),
                sample_contact_episodes=int(np.count_nonzero(contact & ~np.r_[False,contact[:-1]])),
                linear_segment_lower_bound_m=float(bound.min()))


def measure(tree, path):
    with path.open(newline='') as f:
        rows = list(csv.DictReader(f))
    t = np.array([float(r['elapsed_s']) for r in rows])
    p = np.array([[float(r[k]) for k in 'xyz'] for r in rows])
    if (not np.isfinite(p).all() or not np.isfinite(t).all() or
            not np.all((np.diff(t)>0) & (np.diff(t)<=.25))):
        raise ValueError('Missing or invalid samples')
    travel = np.linalg.norm(np.diff(p,axis=0),axis=1)
    result = dict(samples=len(rows), z_range_m=[float(p[:,2].min()),float(p[:,2].max())],
                  static=summarize(t,tree.query(p)[0]-UAV_RADIUS,travel),
                  pedestrian=None)
    if path.stem != 'empty':
        first = next(i for i,r in enumerate(rows) if r['phase']=='CHECK')
        q = p[first:]
        # The original actor moves at 0.55 m/s until reaching its stopping point.
        centers = np.array([actor(path.stem,s-t[first])[:2] for s in t[first:]])
        radial = np.linalg.norm(q[:,:2]-centers,axis=1)-PERSON_RADIUS
        vertical = np.maximum(-q[:,2],q[:,2]-1.70)
        # Signed distance to the closed cylinder, including the top rim.
        dynamic = (np.hypot(np.maximum(radial,0),np.maximum(vertical,0)) +
                   np.minimum(np.maximum(radial,vertical),0) - UAV_RADIUS)
        result['min_horizontal_m'] = float(radial.min()-UAV_RADIUS)
        result['pedestrian'] = summarize(t[first:],dynamic,travel[first:]+.55*np.diff(t[first:]))
    return result


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('folder',type=Path)
    folder=parser.parse_args().folder
    tree,digest=read_map(Path(__file__).resolve().parents[2])
    data=dict(map_sha256=digest,uav_sphere_radius_m=UAV_RADIUS,actor_radius_m=PERSON_RADIUS,
              results={m:measure(tree,folder/(m+'.csv')) for m in ('empty','cross','blocked')})
    text=json.dumps(data,indent=2)
    (folder/'clearance.json').write_text(text+'\n',encoding='utf8')
    print(text)
