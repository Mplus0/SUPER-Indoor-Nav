"""Online simulation interlock. No map files, actor messages or scenario data."""
import numpy as np
from scenario import UAV_RADIUS, MARGIN

HEIGHT_BAND=(1.,1.9)
HORIZON=.35


def check_scan(stamp,position,points,plan):
    """Check body centre and the next segment of the most recent position plan."""
    if not len(points) or not np.isfinite(points).all():
        raise ValueError('invalid lidar')
    path=np.asarray(position,dtype=float).reshape(1,3)
    if plan is not None:
        future=plan[(plan[:,0]>stamp)&(plan[:,0]<=stamp+HORIZON),1:]
        path=np.vstack((path,future))
    if not np.isfinite(path).all() or path[:,2].min()<HEIGHT_BAND[0] or path[:,2].max()>HEIGHT_BAND[1]:
        raise ValueError('height envelope')
    # Outside this box no point can intersect the tested swept sphere.
    radius=UAV_RADIUS+MARGIN
    steps=np.linalg.norm(np.diff(path,axis=0),axis=1)
    slack=steps.max()/2 if len(steps) else 0.
    nearby=points[np.all((points>=path.min(0)-radius-slack)&
                         (points<=path.max(0)+radius+slack),axis=1)]
    if len(nearby):
        for p in path:
            if np.min(np.sum((nearby-p)**2,axis=1)) < (radius+slack)**2:
                raise ValueError('scan intersects swept clearance envelope')
    return len(path)-1
