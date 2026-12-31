"""Known-map planning only. All geometry is in world metres, grids are ZYX."""
import csv
import ctypes as ct
import hashlib
import heapq
import math
from pathlib import Path

import numpy as np
from scipy.ndimage import distance_transform_edt
from src.zhiyi_mapping.src.zhiyi_mapping.grid import ORIGIN, R, load_grid
from .stairs import FLOOR, HEIGHT, LENGTH, STAIRS, TOLERANCE, WEST_TURN, profile, stair_at

ROOT = Path(__file__).resolve().parents[2]
MAP = ROOT / 'maps/duplex_manual'
CASES = {'rooms': ('A103','A102'), 'west': ('west-low','west-high'),
         'east': ('east-high','east-low'), 'terrace': ('east-high','TERRACE'),
         'hall': ('LOBBY','A103'), 'blocked': ('LOBBY',(-12.,7.3,1.35))}


def points():
    with (MAP/'checkpoints.csv').open(encoding='utf-8-sig') as stream:
        return {r['id']: tuple(float(r[k]) for k in ('x_m','y_m','z_m'))
                for r in csv.DictReader(stream)}


class NoRoute(ValueError):
    pass


class Grid:
    def __init__(self, path=MAP/'grid.npz'):
        self.path = path = Path(path).resolve()
        self.digest = hashlib.sha256(path.read_bytes()).hexdigest()
        manifest = path.parent/'SHA256SUMS'
        if manifest.exists():
            expected = next((s.split()[0] for s in manifest.read_text().splitlines()
                             if s.endswith(' ./'+path.name)), None)
            if expected != self.digest:
                raise ValueError('grid checksum mismatch')
        source = path.parent/'source.sha256'
        if source.exists() and source.read_text().strip() != (ROOT/'docker/maps.sha256').read_text().split()[0]:
            raise ValueError('grid belongs to a different scene')
        self.origin, self.step = ORIGIN, R
        self.cells = load_grid(path)

    def index(self, p):
        p = np.asarray(p, dtype=float)
        if p.shape != (3,) or not np.isfinite(p).all():
            raise NoRoute('invalid coordinate')
        i = np.floor((p-self.origin)/self.step).astype(int)[::-1]
        if np.any(i<0) or np.any(i>=self.cells.shape):
            raise NoRoute('outside map')
        if self.cells[tuple(i)] != 1:
            raise NoRoute('unknown or occupied')
        return i

    def plan(self, start, end):
        a,b = self.index(start),self.index(end)
        # Bound memory and search effort. Never interpret a crop edge as free.
        for margin in (30,70):
            lo = np.maximum(0,np.minimum(a,b)-[17,margin,margin])
            hi = np.minimum(self.cells.shape,np.maximum(a,b)+[19,margin,margin])
            if np.prod(hi-lo)>16000000:
                raise NoRoute('search region too large')
            crop = self.cells[tuple(slice(i,j) for i,j in zip(lo,hi))]
            free = np.pad(crop==1,1)
            distance = distance_transform_edt(free)[1:-1,1:-1,1:-1]*self.step
            result = search(distance,tuple(a-lo),tuple(b-lo))
            if result is not None:
                path = self.origin + (np.asarray(result)[:,::-1]+lo[::-1]+.5)*self.step
                path = np.vstack((start,path,end))
                return simplify(path,distance,self.origin+lo[::-1]*self.step,self.step)
        raise NoRoute('no safe route in bounded search')


def search(distance,start,end):
    # Six-connected weighted A*. Penalize low clearance and unnecessary climbs.
    if min(distance[start],distance[end])<=.300001:
        raise NoRoute('endpoint lacks clearance')
    cost = {start:0.}
    parent = {start:None}
    todo = [(0.,0.,start)]
    while todo:
        _,g,p = heapq.heappop(todo)
        if g!=cost[p]:
            continue
        if p==end:
            route=[]
            while p is not None:
                route.append(p)
                p=parent[p]
            return route[::-1]
        if len(cost)>650000:
            raise NoRoute('search budget exceeded')
        z,y,x=p
        for q in ((z,y,x+1),(z,y,x-1),(z,y+1,x),(z,y-1,x),(z+1,y,x),(z-1,y,x)):
            # Padded crop boundary is forbidden, so expanded voxels have all neighbours.
            d=distance[q]
            if d<=.300001:
                continue
            new=g+1.+max(0.,.7-d)*4.+.35*(q[0]!=z)
            if new<cost.get(q,math.inf):
                parent[q]=p
                cost[q]=new
                h=sum(abs(i-j) for i,j in zip(q,end))
                heapq.heappush(todo,(new+1.25*h,new,q))
    return None


def simplify(path,dist,origin,step):
    # Validate the whole chord, not just the two endpoints. No shortcuts through
    # unobserved cells. Preserve the exact requested final coordinate.
    out=[path[0]]
    i=0
    while i<len(path)-1:
        for j in range(min(len(path)-1,i+70),i,-1):
            length=math.dist(path[i],path[j])
            if length>2.8:
                continue
            sample=np.linspace(path[i],path[j],max(2,1+math.ceil(length/.02)))
            ijk=np.floor((sample-origin)/step).astype(int)
            clear=dist[tuple(ijk[:,::-1].T)]
            if clear.min()>.300001 and (j==i+1 or clear.min()>=min(.50,clear[0],clear[-1])-.000001):
                out.append(path[j])
                i=j
                break
        else:
            raise NoRoute('unsafe segment')
    return np.asarray(out)


def route(grid,case):
    table=points()
    src,dst=CASES[case]
    a=table[src]
    b=table[dst] if isinstance(dst,str) else dst
    result=dict(case=case,source=src,destination=dst,start=a,goal=b,
                grid_sha256=grid.digest,frame='world',scene='duplex',waypoints=[])
    try:
        path=grid.plan(a,b)
    except NoRoute as err:
        return dict(result,status='rejected',reason=str(err))
    for p,q in zip(path,path[1:]):
        yaw=math.atan2(q[1]-p[1],q[0]-p[0])
        result['waypoints'].append([*map(float,q),yaw])
    return dict(result,status='planned',length_m=float(np.linalg.norm(np.diff(path,axis=0),axis=1).sum()))


class LiveGrid(Grid):
    """Cache clearance once. Search both storeys, including stairs outside a local crop."""
    def __init__(self, path, mode='stairs', avoidance=False):
        super().__init__(path)
        self.mode = mode
        self.avoidance = avoidance
        lib = ct.CDLL('libduplex_search.so')
        self.search = lib.duplex_search
        self.search.argtypes = [np.ctypeslib.ndpointer(np.float32,flags='C_CONTIGUOUS'),
                                *([ct.c_int]*5), np.ctypeslib.ndpointer(np.uint8,flags='C_CONTIGUOUS')]
        self.search.restype = ct.c_bool
        # Truncated squared Euclidean distance in cells. Costs saturate at 70 cm.
        # A separable minimum keeps the intermediate fields at one byte per cell.
        d = np.pad((self.cells == 1).astype(np.uint8)*49, 1)
        for axis in range(3):
            old = d.swapaxes(0,axis)
            updated = old.copy()
            for i in range(1,7):
                np.minimum(updated[i:],old[:-i]+i*i,out=updated[i:])
                np.minimum(updated[:-i],old[i:]+i*i,out=updated[:-i])
            d = updated.swapaxes(0,axis)
        self.clearance = (np.sqrt(np.arange(50,dtype=np.float32))*R)[d[1:-1,1:-1,1:-1]]
        self.clearance = np.ascontiguousarray(self.clearance)

    def endpoint(self, xyz):
        idx = self.index(xyz)
        if self.clearance[tuple(idx)] <= .300001:
            raise NoRoute('endpoint lacks clearance')
        if self.mode == 'stairs':
            stair = stair_at(xyz)
            if stair and abs(xyz[2] - profile(stair.y-xyz[1])) > TOLERANCE:
                raise NoRoute('outside stair height band')
        return idx

    def plan(self, start, end, blocked=None):
        a, b = self.endpoint(start), self.endpoint(end)
        field = self.clearance
        if blocked is not None and len(blocked):
            field = field.copy()
            indices = np.floor((blocked-self.origin)/R).astype(int)[:,::-1]
            inside = ((indices>=0)&(indices<field.shape)).all(axis=1)
            field[tuple(indices[inside].T)] = 0.
            if not field[tuple(a)] or not field[tuple(b)]:
                raise NoRoute('local obstacle at endpoint')
        if self.mode == 'fast':
            return self._search(field, self.origin, start, end)

        first, last = stair_at(start), stair_at(end)
        if first and first == last:
            return self._flight(field, first, start, end)

        # Floor paths cannot use a shaft as a shortcut. A stair endpoint can
        # reach either floor via the remaining part of the same staircase.
        from_upper = start[2] >= FLOOR
        to_upper = end[2] >= FLOOR
        candidates = []
        if first or last:
            for upper in (False, True):
                if (not first and upper != from_upper) or (not last and upper != to_upper):
                    continue
                p = first.approach_point(upper) if first else start
                q = last.approach_point(upper) if last else end
                try:
                    path = self._floor(field, p, q)
                    if first:
                        path = np.vstack((self._flight(field, first, start, p)[:-1], path))
                    if last:
                        path = np.vstack((path, self._flight(field, last, q, end)[1:]))
                    candidates.append(path)
                except NoRoute:
                    continue
        elif from_upper == to_upper:
            # A westbound lobby return crosses the same waiting strip as the
            # west stair approach. Stay in the aisle until past the strip.
            turn = (self.avoidance and not from_upper and start[0] > -6.3
                    and end[0] < WEST_TURN[0] and 2.8 < end[1] < 4.2)
            return self._floor(field, start, end, via=WEST_TURN if turn else None)
        else:
            for stair in STAIRS:
                p, q = stair.approach_point(from_upper), stair.approach_point(to_upper)
                try:
                    # Do not cut through the pedestrian waiting strip when
                    # connecting the east side of the hall to the west stair.
                    lower = end if from_upper else start
                    turn = (self.avoidance and stair == STAIRS[0] and
                            lower[0] > stair.x + stair.width/2)
                    if turn:
                        foot = (WEST_TURN[0], stair.y+stair.approach, HEIGHT)
                        if from_upper:
                            q = foot
                        else:
                            p = foot
                    steps = self._flight(field, stair, p, q)
                    approach = self._floor(field, start, p, via=WEST_TURN if turn and to_upper else None)
                    departure = self._floor(field, q, end, via=WEST_TURN if turn and from_upper else None)
                    candidates.append(np.vstack((approach, steps[1:-1], departure)))
                except NoRoute:
                    continue
            # The outdoor stairs and forecourt extend south of the indoor wings.
            if min(start[1], end[1]) < -20:
                try:
                    candidates.append(self._floor(field, start, end, exterior=True))
                except NoRoute:
                    pass
        if not candidates:
            raise NoRoute('no connected stair route')
        return min(candidates, key=lambda path: np.linalg.norm(np.diff(path,axis=0),axis=1).sum())

    def _floor(self, field, start, end, exterior=False, via=None):
        # Only copy the relevant Z band, padded by one blocked cell for the
        # six-neighbour search. Respect explicitly supplied endpoint altitudes.
        if exterior:
            slab = field.copy()
            origin = self.origin
        else:
            z = HEIGHT + (FLOOR if start[2] >= FLOOR else 0.)
            lo = int((min(z-TOLERANCE, start[2], end[2])-self.origin[2])/R)
            hi = int((max(z+TOLERANCE, start[2], end[2])-self.origin[2])/R)+1
            slab = np.pad(field[lo:hi], ((1,1),(0,0),(0,0)))
            origin = self.origin + [0,0,(lo-1)*R]
        # Keep the upper approach clear of the railing around the opening.
        upper = start[2] >= FLOOR and not exterior
        pad = .5 if upper else 0.
        for stair in STAIRS:
            xmin = int((stair.x - stair.width/2 - pad - origin[0])/R)
            xmax = int((stair.x + stair.width/2 + pad - origin[0])/R)+1
            ymin = int((stair.y - LENGTH - pad - origin[1])/R)
            ymax = int((stair.y + (pad+.1 if upper else 0.) - origin[1])/R)+1
            slab[:,ymin:ymax,xmin:xmax] = 0
            if not upper and not exterior:
                # Leave an extra voxel around the exposed ends of the handrails.
                margin = round(.6/R)
                entrance = slab[:, ymax:ymax+round(.9/R), xmin-margin:xmax+margin]
                entrance[entrance < .40-1e-6] = 0
        if via is not None:
            before = self._search(slab, origin, start, via)
            after = self._search(slab, origin, via, end)
            return np.vstack((before[:-1], after))
        return self._search(slab, origin, start, end)

    def _flight(self, field, stair, start, end):
        path = stair.centerline(start,end)
        for p,q in zip(path,path[1:]):
            if not self._clear(field, p, q, .300001):
                raise NoRoute('blocked stair')
        return path

    def can_roll(self, pos, leg, ahead):
        # Allow earlier handoff on straight runs than at the landing. Keep
        # sharp turns stop-to-stop and check the new chord from actual odometry.
        u = np.subtract(leg, pos)
        v = np.subtract(ahead, leg)
        distance = np.linalg.norm(u)
        length = np.linalg.norm(v)
        if distance < .18 or length < .22:
            return False
        cosine = np.dot(u,v)/(distance*length)
        if cosine < .80 or (cosine < .98 and distance > .45):
            return False
        return self._clear(self.clearance, pos, ahead, .50-1e-6)

    def _clear(self, field, start, end, clearance):
        sample = np.linspace(start,end,1+max(1,math.ceil(math.dist(start,end)/.02)))
        ijk = np.floor((sample-self.origin)/R).astype(int)
        if field[tuple(ijk[:,::-1].T)].min() <= clearance:
            return False
        x,y,z = sample.T
        for stair in STAIRS:
            s = stair.y-y
            inside = (abs(x-stair.x)<=stair.width/2) & (s>=0) & (s<=LENGTH)
            if inside.any() and np.any(abs(z[inside] - profile(s[inside])) > TOLERANCE):
                return False
        return True

    def _search(self, field, origin, start, end):
        a,b = np.floor((np.array([start,end])-origin)/R).astype(int)[:,::-1]
        if min(field[tuple(a)],field[tuple(b)]) <= .300001:
            raise NoRoute('blocked floor connection')
        nz,ny,nx = field.shape
        first,last = map(int,np.ravel_multi_index(np.array([a,b]).T, field.shape))
        parent = np.empty(field.size,np.uint8)
        if not self.search(field,nx,ny,nz,first,last,parent):
            raise NoRoute('no connected free path')
        delta = (1,-1,nx,-nx,nx*ny,-nx*ny)
        path = [last]
        while path[-1] != first:
            path.append(path[-1]-delta[parent[path[-1]]])
        xyz = np.column_stack(np.unravel_index(path[::-1],field.shape))[:,::-1]
        path = np.vstack((start, origin+(xyz+.5)*R, end))
        return simplify(path,field,origin,R)
