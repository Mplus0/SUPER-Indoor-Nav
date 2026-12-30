"""Check a static map's connected free space. Requires NumPy and SciPy, no ROS."""
import csv
from pathlib import Path

import numpy as np
from scipy import ndimage

base = Path(__file__).resolve().parent
with np.load(base / 'grid.npz', allow_pickle=False) as data:
    origin = data['origin']
    resolution = float(data['resolution'])
    free = data['cells'] == 1
with (base / 'checkpoints.csv').open(encoding='utf-8-sig') as stream:
    points = list(csv.DictReader(stream))
xyz = np.array([[float(p[k]) for k in ('x_m', 'y_m', 'z_m')] for p in points])
zyx = np.floor((xyz - origin) / resolution).astype(int)[:, ::-1]
lobby = next(i for i, p in enumerate(points) if p['id'] == 'LOBBY')
for radius in (.2, .3):
    axis = (np.arange(-3, 4) * resolution) ** 2
    ball = (axis[:, None, None] + axis[None, :, None] + axis) <= radius**2 + 1e-9
    safe = ndimage.binary_erosion(free, structure=ball)
    labels, _ = ndimage.label(safe)
    group = labels[tuple(zyx.T)]
    missed = [p['id'] for p, n in zip(points, group) if n == 0 or n != group[lobby]]
    print(f'{radius:.2f} m   {len(points) - len(missed)}/{len(points)} connected')
    if missed:
        raise SystemExit('Disconnected: ' + ', '.join(missed))
    del safe, labels
