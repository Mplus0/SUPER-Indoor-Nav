"""Offline only. Compare a candidate centerline with the pinned duplex XYZ samples."""
import json
import math
from pathlib import Path
import sys

import numpy as np
import yaml

PKG = Path(__file__).resolve().parents[1]
ROOT = PKG.parents[1]
sys.path.insert(0, str(PKG/'src'))
sys.path.insert(0, str(ROOT/'scripts'))
from indoor_truth import truth
from indoor_outdoor_demo.mission import Mission


def inspect():
    cfg = yaml.safe_load((PKG/'config/entry.yaml').read_text())
    path = np.asarray([cfg['spawn']] + Mission(cfg).goals)
    points, expected = truth('duplex')
    # Distances beyond this search radius are deliberately not reported.
    radius = 3.0
    nearest = []
    for a, b in zip(path, path[1:]):
        delta = b-a
        lo, hi = np.minimum(a,b)-radius, np.maximum(a,b)+radius
        best = radius
        for start in range(0, len(points), 500000):
            block = points[start:start+500000]
            x, y, z = block.T
            mask = ((x >= lo[0]) & (x <= hi[0]) & (y >= lo[1]) &
                    (y <= hi[1]) & (z >= lo[2]) & (z <= hi[2]))
            q = block[mask] - a
            if len(q):
                t = np.clip(np.sum(q*delta, axis=1) / np.dot(delta,delta), 0, 1)
                best = min(best, float(np.linalg.norm(q-t[:,None]*delta, axis=1).min()))
        nearest.append(best if best < radius else None)
    minimum = min((v for v in nearest if v is not None), default=radius)
    return dict(kind='static_centerline_only', sha256=expected, points=len(points),
                length_m=sum(math.dist(a,b) for a,b in zip(path, path[1:])),
                xyz=path.tolist(), segment_nearest_sample_m=nearest,
                minimum_m=minimum, search_cap_m=radius, check_radius_m=.45, clear=minimum > .45)


if __name__ == '__main__':
    report = inspect()
    print(json.dumps(report, indent=2))
    sys.exit(0 if report['clear'] else 1)
