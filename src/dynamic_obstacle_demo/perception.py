"""Single pedestrian-sized obstacle, in the designated indoor crossing zone."""
from collections import deque
import numpy as np


def xyz_view(msg, buffer=None):
    fields = {f.name: f for f in msg.fields}
    if msg.header.frame_id != 'world' or msg.is_bigendian or msg.height != 1:
        raise ValueError('expected an unorganized little-endian world cloud')
    if any(fields[k].offset != 4*i or fields[k].datatype != 7 for i,k in enumerate('xyz')):
        raise ValueError('unexpected PCL XYZ layout')
    return np.ndarray((msg.width,3), '<f4', buffer=msg.data if buffer is None else buffer,
                      strides=(msg.point_step,4))


def fit_person(points):
    """Fit the side arc of an upright cylinder. No simulator pose, map or labels."""
    x,y,z = points.T
    region = (x>-13.1)&(x<-8.15)&(y>4.0)&(y<6.98)&(z>.18)&(z<1.60)
    p = points[region]
    if not len(p):
        return 'empty', None
    if len(p)<18 or np.ptp(p[:,2])<.60:
        return 'uncertain', None
    # Center before the least squares fit to avoid cancellation in world coordinates.
    xy = p[:,:2].astype(float)
    origin = xy.mean(axis=0)
    v = xy-origin
    a = np.column_stack((2*v,np.ones(len(v))))
    coeff, _, rank, _ = np.linalg.lstsq(a,(v*v).sum(axis=1),rcond=None)
    radii = np.linalg.norm(v-coeff[:2],axis=1)
    if rank!=3 or not .20 < np.median(radii) < .40 or radii.std()>.035:
        return 'uncertain', None
    return 'track', origin + coeff[:2]


class Tracker:
    def __init__(self):
        self.history = deque(maxlen=5)

    def scan(self, stamp, points):
        if len(points)<1000 or not np.isfinite(points).all():
            return stamp, 'uncertain', None
        # Confirm that there are returns beyond the crossing, not just a
        # nonempty cloud in another direction.
        x,y,z = points.T
        if np.count_nonzero((x>-10)&(y>3.4)&(y<7.6)&(z>-.2)&(z<3.2)) < 30:
            return stamp, 'uncertain', None
        state, center = fit_person(points)
        if center is None:
            if self.history:
                state = 'lost'
            return stamp, state, None
        if self.history and stamp <= self.history[-1][0]:
            return stamp, 'uncertain', None
        if self.history and stamp-self.history[-1][0] > .65:
            self.history.clear()
        self.history.append((stamp, *center))
        if len(self.history)<2:
            return stamp, 'acquiring', (center[0],center[1],0.)
        times,_,positions = np.asarray(self.history).T
        dt = times-times.mean()
        vy = dt.dot(positions-positions.mean()) / max(dt.dot(dt),1e-8)
        return stamp, state, (center[0],center[1],float(vy))
