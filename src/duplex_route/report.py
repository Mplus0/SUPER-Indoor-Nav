"""Build a reproducible flight index from all offline verification records."""
import csv
import json
from pathlib import Path
import numpy as np
from .planner import ROOT


def records():
    for f in sorted((ROOT/'outputs/flights').glob('*/plan.json')):
        folder=f.parent
        p=json.loads(f.read_text())
        row=dict(trial=folder.name,case=p['case'],goals=len(p['waypoints']),status='INCOMPLETE')
        if (folder/'result.json').exists():
            r=json.loads((folder/'result.json').read_text(encoding='utf8'))
            t=np.array(r['trace'])
            row.update(arrived=sum(s['status']=='arrived' for s in r['segments']),
                       duration_s=round(t[-1,0]-t[0,0],3),
                       error_m=round(float(np.linalg.norm(t[-1,1:]-p['goal'])),4))
            if (folder/'metrics.json').exists():
                m=json.loads((folder/'metrics.json').read_text())
                ok=(m['verified'] and m['expectation_met'] and not m['collision_episodes']
                    and r['requests']==p['waypoints'] and row['arrived']==row['goals']
                    and row['error_m']<=.30)
                row.update(distance_m=round(m['distance_m'],3),
                           min_clearance_m=round(m['min_clearance_m'],4),
                           collisions=m['collision_episodes'],status='OK' if ok else 'REVIEW')
        yield row


if __name__=='__main__':
    data=list(records())
    with (ROOT/'outputs/flights/index.csv').open('w',newline='',encoding='utf-8-sig') as stream:
        writer=csv.DictWriter(stream,fieldnames=list(dict.fromkeys(k for r in data for k in r)))
        writer.writeheader()
        writer.writerows(data)
    for row in data:
        print(row['trial'],row['status'])
