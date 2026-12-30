"""Opt-in Zhiyi priors: door approaches and stairs, with online room surveys."""
from dataclasses import dataclass, field

import numpy as np
from scipy import ndimage as nd

from .grid import FREE, UNKNOWN, R, cells, centres


@dataclass
class Survey:
    name: str
    bounds: tuple  # approximate area of interest, world metres
    budget: int
    visited: list = field(default_factory=list)

    def select(self, grid, pose):
        """Move towards large unobserved volumes using only measured free viewpoints."""
        x0,x1,y0,y1 = self.bounds
        floor = 3.744 if pose[2] > 4 else 0.
        x,y,bottom = cells([x0,y0,floor+.3])
        right,top,high = cells([x1,y1,floor+(3.0 if floor else 2.64)])
        z = cells([0,0,floor+1.7])[2]
        local = grid[:,y:top,x:right]
        unknown = (local[bottom:high] == UNKNOWN).mean(axis=0)
        # Stop spending time on small occlusion shadows behind furniture.
        if unknown.mean() < .045 or len(self.visited) >= self.budget:
            return None
        clear = (local[z-3:z+4] == FREE).all(axis=0)
        clearance = nd.distance_transform_edt(clear)
        yy,xx = np.indices(clear.shape)
        distance = np.hypot(xx+x-cells(pose)[0], yy+y-cells(pose)[1])*R
        safe = (clearance >= 6) & (distance > 2.) & (distance < 11.)
        safe &= (xx >= 8) & (yy >= 8) & (xx < right-x-8) & (yy < top-y-8)
        for v,u in self.visited:
            safe &= (xx-u)**2 + (yy-v)**2 > 35**2
        if not safe.any():
            return None
        # Integrate information gain over 6 m, favour well-cleared, diverse views.
        gain = nd.uniform_filter(unknown, size=61, mode='constant')
        score = gain + .003*np.minimum(clearance, 16) - .004*distance
        v,u = np.unravel_index(np.argmax(np.where(safe,score,-np.inf)),safe.shape)
        self.visited.append((v,u))
        return centres([x+u,y+v,z])


def duplex_guide():
    """Keep each door crossing straight. Revisit the entry only to leave a room."""
    for name,x,bounds in [
        ('A103',-14.08,(-15.3,-4.7,7.4,21.4)),
        ('A102',-24.78,(-26.,-15.5,7.4,21.4)),
        ('A101',-35.5,(-36.7,-26.2,7.4,21.4)),
        ('A104',-35.5,(-36.7,-23.9,-10.3,3.6)),
    ]:
        entry = (x,2.2 if name=='A104' else 8.8,1.35)
        yield (x,5.5,1.35)
        yield entry
        yield Survey(name,bounds,1)
        yield entry
        yield (x,5.5,1.35)
    yield (-16.,5.5,1.35)
    yield (-16.,-5.,1.35)
    yield (-16.,5.5,1.35)
    for i,(piano,vocal) in enumerate([(1.07,3.26),(9.37,10.58),(17.63,21.74),(25.89,29.06)],1):
        yield (piano,5.5,1.35)
        yield (piano,8.8,1.35)
        yield Survey(f'P10{i}',(piano-1.3,piano+6.6,7.5,17.8),1)
        yield (piano,8.8,1.35)
        yield (piano,5.5,1.35)
        yield (vocal,5.5,1.35)
        yield (vocal,2.2,1.35)
        yield Survey(f'V10{i}',(vocal-3.4,vocal+3.4,-4.,3.5),1)
        yield (vocal,2.2,1.35)
        yield (vocal,5.5,1.35)
    yield (16.16,5.5,1.35)
    yield (16.16,-5.7,1.35)
    yield Survey('M101',(-.2,28.9,-16.5,-4.4),4)
    yield (16.16,-5.7,1.35)
    # East stair. Stay on the centre line until clear of the upper landing.
    yield (27.9,-5.7,1.35)
    yield (31.1,-4.85,1.35)
    yield (31.1,-9.84,3.222)
    yield (31.1,-15.52,5.094)
    yield (27.8,-15.52,5.094)
    yield (27.8,1.29,5.094)
    for name,x,inside,bounds,budget in [
        ('D202',27.8,6.43,(16.3,32.5,5.1,17.8),2),
        ('S201',20.28,-2.28,(-.2,23.1,-16.5,-1.),5),
        ('D201',3.62,6.43,(-.2,16.,5.1,17.8),2),
        ('A202',-7.44,4.74,(-20.5,-4.9,3.4,21.4),3),
        ('A201',-23.2,4.74,(-36.6,-20.9,3.4,21.4),5),
    ]:
        yield (x,1.29,5.094)
        yield (x,inside,5.094)
        yield Survey(name,bounds,budget)
        yield (x,inside,5.094)
        yield (x,1.29,5.094)
    yield (-35.45,1.29,5.094)
    yield (-35.45,-8.85,5.094)
    yield Survey('gallery',(-36.6,-14.1,-10.2,1.2),3)
