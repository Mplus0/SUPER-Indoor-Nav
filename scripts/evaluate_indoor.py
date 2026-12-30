"""Offline only. No ROS master, subscriptions or goal publishers."""
import argparse
import json
from pathlib import Path

import numpy as np
from scipy import ndimage as nd
from scipy.spatial import cKDTree

from indoor_truth import rooms, truth
from zhiyi_mapping.grid import START, FREE, R, SIZE, SHAPE, ORIGIN, cells, load_grid


def coverage(points, grid, radius):
    occupied = np.zeros(SHAPE, bool)
    for block in np.array_split(points,20):
        ijk = cells(block)
        valid = ((ijk>=0)&(ijk<SIZE)).all(axis=1)
        occupied[tuple(ijk[valid,::-1].T)] = True
    n = int(np.ceil(radius/R))
    offsets = np.arange(-n,n+1)**2
    ball = (offsets[:,None,None]+offsets[None,:,None]+offsets)*R**2 <= radius**2+1e-9
    safe = ~nd.binary_dilation(occupied,structure=ball)
    x,y,z = [u+(np.arange(s)+.5)*R for u,s in zip(ORIGIN,SIZE)]

    def rectangle(a,b,c,d):
        return ((x>=a)&(x<b)) & ((y>=c)&(y<d))[:,None]

    # Teaching floor footprints from the ceiling slabs in zhiyi_indoor.py.
    area = (rectangle(-36.836,-4.636,-10.42,21.62)
            | rectangle(-.42,32.74,-16.74,18.02)
            | rectangle(-4.67,-.37,3.6,7.4))
    safe &= area
    safe &= ((z>=radius)&(z<=2.94-radius))[:,None,None]
    seed = tuple(cells(START)[::-1])
    if not safe[seed]:
        raise ValueError('Start not reachable in truth')
    # Keep only the 6-connected component containing the spawn.
    labels,_ = nd.label(safe)
    reachable = labels==labels[seed]
    observed = reachable & (grid==FREE)

    def stats(mask):
        total = int((reachable & mask).sum())
        found = int((observed & mask).sum())
        if not total:
            raise ValueError('Empty reference region')
        return dict(reachable=total, correct_free=found, fraction=found/total)
    return dict(overall=stats(area), rooms={code:stats(rectangle(*room['bounds']))
                                           for code,room in rooms('indoor')})


def trajectory(path, begin, end):
    import rosbag
    rows = []
    with rosbag.Bag(str(path)) as bag:
        for _,msg,_ in bag.read_messages(topics=['/lidar_slam/odom']):
            if msg.header.frame_id!='world':
                raise ValueError('Non-world odometry')
            p = msg.pose.pose.position
            rows.append((msg.header.stamp.to_sec(),p.x,p.y,p.z))
    if len(rows)<2:
        raise ValueError('Missing odometry')
    t,*coords = np.asarray(rows).T
    if (not np.isfinite(rows).all() or np.any(np.diff(t)<0) or not t[0]<=begin<end<=t[-1]):
        raise ValueError('Invalid or incomplete odometry window')
    window = np.r_[begin,t[(t>begin)&(t<end)],end]
    return window, np.column_stack([np.interp(window,t,axis) for axis in coords])


def clearance(points, poses, radius):
    tree = cKDTree(points)
    delta = np.diff(poses,axis=0)
    lengths = np.linalg.norm(delta,axis=1)
    count = np.maximum(1,np.ceil(lengths/.02).astype(int))
    indices = np.repeat(np.arange(len(delta)),count)
    fraction = (np.arange(len(indices))-np.repeat(count.cumsum()-count,count))/count[indices]
    samples = np.vstack((poses[indices]+delta[indices]*fraction[:,None],poses[-1]))
    distances = tree.query(samples)[0]-radius
    hit = distances<=0
    return dict(distance_m=float(lengths.sum()), min_clearance_m=float(distances.min()),
                collision_episodes=int(np.count_nonzero(hit & ~np.r_[False,hit[:-1]])))


def evaluate(folder, radius):
    events = [json.loads(line) for line in (folder/'events.jsonl').read_text().splitlines()]
    start, = [e for e in events if e['event']=='start']
    stop, = [e for e in events if e['event']=='stop']
    if not any(e['event']=='save' and e['success'] for e in events):
        raise ValueError('No successful save in event log')
    grid = load_grid(folder/'grid.npz')
    with np.load(folder/'grid.npz') as archive:
        stamp = float(archive['stamp'])
    if not start['time']-5 <= stamp <= stop['time']+2:
        raise ValueError('Map timestamp outside run')
    t, poses = trajectory(folder/'flight.bag',start['time'],stop['time'])
    if np.linalg.norm(poses[0]-START)>.3:
        raise ValueError('Unexpected spawn')
    points,digest = truth('indoor')
    return dict(scene_sha256=digest, radius_m=radius, resolution_m=R,
                elapsed_s=float(t[-1]-t[0]), max_odom_gap_s=float(np.diff(t).max()),
                stop_reason=stop['reason'], map_stamp=stamp,
                stalls=sum(e['event']=='stalled' for e in events),
                coverage=coverage(points,grid,radius), **clearance(points,poses,radius))


if __name__=='__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('folder',type=Path)
    parser.add_argument('--radius',type=float,default=.2)
    args = parser.parse_args()
    if not 0<args.radius<=.5:
        parser.error('radius must be in (0,0.5]')
    report = json.dumps(evaluate(args.folder,args.radius), indent=2,allow_nan=False)
    (args.folder/'metrics.json').write_text(report+'\n')
    print(report)
