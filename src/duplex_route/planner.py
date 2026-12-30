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
    def __init__(self, path):
        super().__init__(path)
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
        path = np.vstack((start, self.origin+(xyz+.5)*R, end))
        return simplify(path,field,self.origin,R)
