"""Offline only. No ROS master, subscriptions or goal publishers."""
import argparse
import json
import sys
from pathlib import Path

import numpy as np
from scipy import ndimage as nd
from scipy.spatial import cKDTree

from duplex_truth import rooms, truth
from zhiyi_mapping.grid import FREE, R, SIZE, SHAPE, ORIGIN, cells, load_grid


def coverage(points, grid, radius, spawn):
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

    # The two connectors have different footprints. Include the stairwells
    # when finding connectivity, then report only the two teaching floors.
    wings = (rectangle(-36.836,-4.636,-10.42,21.62)
             | rectangle(-.42,32.74,-16.74,18.02))
    lower = wings | rectangle(-4.67,-.37,3.6,7.4)
    upper = wings | rectangle(-5.2,.18,-.51,3.09)
    stairs = rectangle(-13.88,-11.08,-6.45,2.65) | rectangle(29.76,32.44,-14.34,-5.24)
    low_z = (z>=radius) & (z<=2.94-radius)
    high_z = (z>=3.744+radius) & (z<=7.044-radius)
    for i,height in enumerate(z):
        if low_z[i]:
            safe[i] &= lower
        elif high_z[i]:
            safe[i] &= upper
        elif 2.94-radius < height < 3.744+radius:
            safe[i] &= stairs
        else:
            safe[i] = False
    seed = tuple(cells(spawn)[::-1])
    if not safe[seed]:
        raise ValueError('Start not reachable in truth')
    labels,_ = nd.label(safe)
    reachable = labels==labels[seed]
    observed = reachable & (grid==FREE)

    # Upper teaching rooms, from the walls in duplex.py (offline only).
    upper_bounds = {
        'A201': (-36.8,-20.7,3.24,21.6), 'A202': (-20.7,-4.66,3.24,21.6),
        'D201': (-.38,16.16,4.93,18), 'D202': (16.16,32.72,4.93,18),
        'S201': (-.4,23.34,-16.74,-.78),
    }

    def stats(total, found):
        return dict(reachable=int(total), correct_free=int(found),
                    fraction=float(found/total) if total else None)

    floors, by_room = {}, {}
    entries = list(rooms())
    for number, band in [(1,low_z),(2,high_z)]:
        total = reachable[band].sum(axis=0)
        found = observed[band].sum(axis=0)
        floors[number] = stats(total.sum(),found.sum())
        for code,room in entries:
            if room['floor']==number:
                mask = rectangle(*(room['bounds'] if number==1 else upper_bounds[code]))
                by_room[code] = stats(total[mask].sum(),found[mask].sum())
    overall = stats(sum(f['reachable'] for f in floors.values()),
                    sum(f['correct_free'] for f in floors.values()))
    return dict(overall=overall, floors=floors, rooms=by_room)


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
    return path_clearance(cKDTree(points, balanced_tree=False, leafsize=48), poses, radius)


def path_clearance(tree, poses, radius):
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
    if np.linalg.norm(poses[0]-start['xyz'])>.3:
        raise ValueError('Unexpected spawn')
    points,digest = truth()
    if (folder/'source.sha256').read_text().strip() != digest:
        raise ValueError('The recorded scene and duplex reference have different SHA-256 values')
    return dict(scene="duplex", start_floor=start["floor"], guided=start.get('guided',False),
                scene_sha256=digest, radius_m=radius, resolution_m=R,
                elapsed_s=float(t[-1]-t[0]), max_odom_gap_s=float(np.diff(t).max()),
                stop_reason=stop['reason'], map_stamp=stamp,
                stalls=sum(e['event']=='stalled' for e in events),
                coverage=coverage(points,grid,radius,poses[0]), **clearance(points,poses,radius))


if __name__=='__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('folder',type=Path)
    parser.add_argument('--radius',type=float,default=.2)
    parser.add_argument('--flight', action='store_true',
                        help='Check one completed nav_targets flight_suite trace')
    args = parser.parse_args()
    if not 0<args.radius<=.5:
        parser.error('radius must be in (0,0.5]')
    if args.flight:
        run = json.loads((args.folder/'result.json').read_text())
        trace = np.asarray(run['trace'], dtype=float)
        if (run['scene']!='duplex' or trace.ndim!=2 or trace.shape[1]!=4 or len(trace)<2
                or not np.isfinite(trace).all() or np.any(np.diff(trace[:,0])<0)):
            parser.error('Expected a timestamped duplex flight trace')
        points, digest = truth()
        if any(s['map_version']!=digest for s in run['segments']):
            parser.error('Recorded map differs from the duplex point cloud')
        data = clearance(points,trace[:,1:],args.radius)
        data.update(case=run['case'], scene_sha256=digest, radius_m=args.radius,
                    expectation_met=run['expectation_met'], verified=run['verified'])
    else:
        data = evaluate(args.folder,args.radius)
    report = json.dumps(data, indent=2,allow_nan=False)
    (args.folder/'metrics.json').write_text(report+'\n')
    print(report)
    if args.flight and (not data['expectation_met'] or data['collision_episodes']):
        sys.exit(1)
