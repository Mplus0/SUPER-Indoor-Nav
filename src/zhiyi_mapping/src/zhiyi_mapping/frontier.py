"""Plan on the active storey of the duplex 3-D grid. All planner indices are (y,x)."""
import math

import numpy as np
from scipy import ndimage as nd

from .grid import FREE, UNKNOWN, OCCUPIED, HOVER_Z, R, cells, Kernels

LEVELS = tuple(cells([0,0,h])[2] for h in HOVER_Z)
MAX_STEPS = 50


def subgoal(path):
    # Do not schedule another stop for a short tail on the same route.
    return tuple(path[-1] if len(path) <= MAX_STEPS+10 else path[MAX_STEPS])


def reachable(grid, start, clearance, z):
    # Require observed free space around the body and inflate obstacles in
    # the whole vertical flight band. Keep diagonals inside one 4-component.
    h = int(math.ceil(clearance/R))
    blocked = (grid[z-h:z+h+1]==OCCUPIED).any(axis=0)
    known = (grid[z-2:z+3]==FREE).all(axis=0)
    free = nd.minimum_filter(known, size=5, mode='constant', cval=0)
    # Both storeys have ceiling returns 1.3–2.1 m above the flight band.
    # Avoid selecting no-return space outside the building.
    ceiling = (grid[z+13:z+22]==OCCUPIED).any(axis=0)
    inside = nd.uniform_filter(ceiling.astype(np.float32), size=13, mode='constant') >= .20
    distance = nd.distance_transform_edt(~blocked)*R
    safe = free & inside & (distance > clearance+1e-6)
    # A later scan can put the hovering cell exactly on the clearance
    # boundary. Allow departure from there, never use it as a destination.
    if free[start] and inside[start] and distance[start] >= clearance-1e-6:
        safe[start] = True
    if not safe[start]:
        return None
    labels, _ = nd.label(safe)
    return labels==labels[start]


def viewpoints(grid, mask, z):
    # 6-neighbour frontier, 26-neighbour clustering. Subdivide long clusters
    # into 2 m patches so corridors offer multiple observation positions.
    band = grid[z-6:z+7]
    unknown = band==UNKNOWN
    front = (band==FREE) & nd.binary_dilation(unknown)
    labels, count = nd.label(front[1:-1], structure=np.ones((3,3,3), bool))
    if not count:
        return []
    z,y,x = np.nonzero(labels)
    keys = (labels[z,y,x].astype(np.int64)*100+y//20)*100+x//20
    _, inverse, sizes = np.unique(keys, return_inverse=True, return_counts=True)
    cy, cx = [np.rint(np.bincount(inverse, weights=a)/sizes).astype(int) for a in (y,x)]
    # Leave two more cells for settling at viewpoints. The route may still
    # use narrow passages that meet the normal flight clearance.
    stops = nd.minimum_filter(mask, size=5, mode='constant', cval=0)
    if not stops.any():
        return []
    distance, nearest = nd.distance_transform_edt(~stops, return_indices=True)
    # Count only unknown space visible along rays from the proposed stop.
    # A square sum also rewards cells behind walls, revisiting mapped rooms.
    angle = np.arange(72)*np.pi/36
    radii = np.arange(1,61)
    dy,dx = np.rint(np.array([np.sin(angle),np.cos(angle)])[:,:,None]*radii).astype(int)
    slices = np.pad(band[3:10:3], ((0,0),(60,60),(60,60)), constant_values=OCCUPIED)
    views = {}
    for i in np.flatnonzero((sizes>=10) & (distance[cy,cx]<=10)):
        v,u = nearest[:,cy[i],cx[i]]
        rays = slices[:,v+60+dy,u+60+dx]
        visible = ~np.maximum.accumulate(rays==OCCUPIED,axis=2)
        gain = int(np.count_nonzero((rays==UNKNOWN) & visible))
        if gain >= 100:
            views[(int(v),int(u))] = gain
    return list(views.items())


def near(a,b,metres):
    return math.hypot(a[0]-b[0],a[1]-b[1])*R < metres


class Planner:
    def __init__(self, weight, cooldown):
        self.kernel = Kernels()
        self.weight, self.cooldown = weight, cooldown
        self.failed = []
        self.visited = []
        self.target = None

    def fail(self, now, step):
        self.failed.append((self.target, now+self.cooldown))
        self.failed.append((step, now+self.cooldown))
        self.target = None

    def choose(self, grid, mask, start, now, z):
        self.failed = [(p,t) for p,t in self.failed if t>now]
        # Remember intermediate observation stops too, including the initial scan.
        if not self.visited or not near(self.visited[-1],start,.4):
            self.visited.append(start)
        if self.target is not None:
            if not near(self.target,start,.4) and mask[self.target]:
                result = self.kernel.astar(mask,start,self.target)
                if result:
                    return 'track', result
            elif not mask[self.target]:
                self.failed.append((self.target,now+self.cooldown))
            self.target = None

        candidates = []
        waiting = False
        for goal, gain in viewpoints(grid,mask,z):
            if any(near(goal,p,1.5) for p in self.visited):
                continue
            if any(near(goal,p,1.) for p,_ in self.failed):
                waiting = True
                continue
            reward = self.weight*math.log1p(gain/100.)
            bound = reward-math.dist(start,goal)*R
            candidates.append((bound,reward,goal))
        best, route = -math.inf, None
        for bound,reward,goal in sorted(candidates,reverse=True):
            if bound <= best:
                break
            result = self.kernel.astar(mask,start,goal)
            if result and any(near(subgoal(result[1]),p,.6)
                              for p,_ in self.failed):
                waiting = True
                continue
            if result and reward-result[0] > best:
                best = reward-result[0]
                route, self.target = result, goal
        if route:
            return 'selected', route
        return ('cooldown' if waiting else 'empty'), None
