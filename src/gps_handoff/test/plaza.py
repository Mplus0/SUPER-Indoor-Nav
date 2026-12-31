"""Offline synthetic sensors along the entry anchors; no dynamics or map."""
import csv
import json
import math
from pathlib import Path
import sys

import numpy as np
import yaml
from gps_handoff.fusion import Handoff
from gps_handoff.geo import LocalFrame
from gps_handoff.model import GpsModel


def run():
    root = Path(__file__).resolve().parents[1]
    entry = yaml.safe_load((root.parent/'indoor_outdoor_demo/config/entry.yaml').read_text())
    config = yaml.safe_load((root/'config/trial.yaml').read_text())
    frame = LocalFrame(**config['anchor'])
    gps = GpsModel(frame, profile=[
        [0,'fix',.30,0], [24,'fix',.8,0], [26,'no_fix',2,0],
        [28,'silent',2,0], [86,'fix',.3,9], [88,'fix',.3,0]], seed=42)
    f = Handoff(**config['fusion'])
    plaza = entry['spawn']
    approach, lobby = entry['anchors']
    route = np.array([plaza, approach, lobby, lobby, approach, plaza])
    epochs = [0, 27, 37, 75, 85, 112]
    rows = []
    for step in range(1121):
        t = step/10
        truth = np.array([np.interp(t, epochs, axis) for axis in route.T])
        # Smooth simulated bias. No truth path, route or phase is passed to Handoff.
        lio = truth + [.40+.002*t, -.15, .015*math.sin(t/8)]
        fix = gps.sample(t, truth)
        if fix is not None:
            valid, geo, sigma = fix
            f.fix(t, frame.world(*geo)[:2] if valid else None, sigma)
        result = f.odom(t, lio, t)
        state, reason = f.status(t)
        rows.append(dict(t_s=t, y_m=truth[1], state=state, reason=reason,
                         dx_m=f.offset[0], dy_m=f.offset[1],
                         lio_error_m=math.dist(lio, truth), fused_error_m=math.dist(result, truth)))
    return rows


def verify(rows):
    assert rows[230]['state'] == 'FUSED' and rows[-1]['state'] == 'FUSED'
    held = rows[240:884]
    assert all(r['state']=='LIO_ONLY' or r['state']=='RECOVERING' for r in held)
    assert len({(r['dx_m'],r['dy_m']) for r in held}) == 1
    assert rows[870]['reason'] == 'outlier'
    valid = [r for r in rows if r['state']=='FUSED' and r['t_s']>80]
    assert valid[0]['t_s'] == 88.4
    max_step = max(math.hypot(a['dx_m']-b['dx_m'], a['dy_m']-b['dy_m'])
                   for a,b in zip(rows,rows[1:]))
    assert max_step <= .00800001
    return dict(result='PASS', synthetic=True, samples=len(rows),
                correction_frozen_s=64.4, recovery_s=valid[0]['t_s'],
                max_correction_step_m=max_step, lobby_error_m=rows[370]['fused_error_m'],
                end_error_m=rows[-1]['fused_error_m'])


if __name__ == '__main__':
    rows = run()
    print(json.dumps(verify(rows)))
    if len(sys.argv) == 2:
        with open(sys.argv[1], 'w', newline='') as fp:
            writer = csv.DictWriter(fp, fieldnames=list(rows[0]))
            writer.writeheader()
            writer.writerows(rows)
