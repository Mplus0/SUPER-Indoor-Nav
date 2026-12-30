"""Offline after recording only. Reuse the team's odometry and clearance metrics."""
import argparse
import json
from pathlib import Path
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[3]
sys.path[:0] = [str(ROOT/'scripts'), str(ROOT/'src/zhiyi_mapping/src')]
from evaluate_indoor import clearance, trajectory
from indoor_truth import truth


def assess(events, bag, radius):
    def one(name):
        matches = [e for e in events if e['event'] == name]
        if len(matches) != 1:
            raise ValueError('Expected exactly one '+name)
        return matches[0]

    config = one('configuration')
    ready = one('handover_ready')
    start = next(e for e in events if e['event']=='send')
    lo, hi = start['odom_stamp'], ready['odom_stamp']
    t, poses = trajectory(bag, lo, hi)
    dt = np.diff(t)
    if (np.max(dt) > config['config']['odom_timeout_s'] or
            np.any(np.linalg.norm(np.diff(poses, axis=0), axis=1) > .25+2*dt)):
        raise ValueError('Odometry gap or position jump')
    for event, p in ((start, poses[0]), (ready, poses[-1])):
        if np.linalg.norm(p-event['xyz']) > .05:
            raise ValueError('Bag does not match entry log')
    points, digest = truth('duplex')
    if digest != config['profile']['map_sha256']:
        raise ValueError('Scene mismatch')
    # Exact for nearest distances below 4 m. Avoid a full-building KD-tree.
    low, high = poses.min(0)-4, poses.max(0)+4
    crop = points[np.all((points >= low) & (points <= high), axis=1)]
    if not len(crop):
        raise ValueError('No nearby samples')
    result = clearance(crop, poses, radius)
    if result['min_clearance_m']+radius >= 4:
        raise ValueError('No nearby samples within crop margin')
    return dict(window='first entry goal to release only', map_sha256=digest,
                radius_m=radius, elapsed_s=float(hi-lo), max_odom_gap_s=float(dt.max()),
                handover_xyz=ready['xyz'], handover_stamp=hi, error_m=ready['error_m'],
                exploration_motion_observed=any(e['event']=='response_observed' for e in events),
                **result)


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('log', type=Path)
    parser.add_argument('bag', type=Path)
    parser.add_argument('--radius', type=float, default=.20)
    args = parser.parse_args()
    if not 0 < args.radius <= .5:
        parser.error('Use a radius in (0, 0.5] m')
    data = [json.loads(line) for line in args.log.read_text().splitlines()]
    print(json.dumps(assess(data, args.bag, args.radius), indent=2, allow_nan=False))
