"""OpenGL view of the simulated building, completely separate from the driver."""
import ctypes as ct
from pathlib import Path
import math
import time
from threading import Event, Thread

import numpy as np
from scipy.ndimage import gaussian_filter

WIDTH, HEIGHT = 832, 512
CHASE, FPV, ORBIT, MAP = 1, 2, 3, 4


def craft():
    """A small X-frame quadrotor. Local +X is the nose."""
    parts = []
    black, grey, white = (.065, .11, .16), (.28, .36, .43), (.97, .98, 1.)
    orange, green = (1., .46, .055), (.10, 1., .72)

    def shape(center, size, color, yaw=0., kind=10, sides=8, bevel=.74):
        # Bevelled elliptical shells, motors and arms.
        a = np.arange(sides) * 2*math.pi/sides
        ring = np.column_stack((np.cos(a), np.sin(a), np.ones(sides)))
        c, s = math.cos(yaw), math.sin(yaw)
        matrix = np.diag(size) @ np.array([[c,s,0],[-s,c,0],[0,0,1]])
        layers = [(0,-1), (bevel,-1), (1,-.42), (1,.45), (bevel,1), (0,1)]
        prev = None
        for r, z in layers:
            cur = center + (ring*[r,r,z]) @ matrix
            if prev is not None:
                left, right = np.roll(prev, -1, axis=0), np.roll(cur, -1, axis=0)
                for tri in ((prev,left,cur), (cur,left,right)):
                    parts.append(np.column_stack((*tri, np.tile([*color,kind], (sides,1)))))
            prev = cur

    shape([0,0,0], [.146,.083,.044], black)
    shape([-.003,0,.044], [.148,.077,.038], orange)
    shape([-.016,0,.080], [.088,.047,.008], grey)
    shape([-.013,0,.088], [.046,.012,.002], white, kind=11)
    shape([.132,0,-.027], [.043,.041,.036], black)
    shape([.164,0,-.024], [.014,.027,.024], (.18,.55,.78))
    shape([-.14,0,.008], [.009,.051,.009], green, kind=11)
    for i in (-1,1):
        for j in (-1,1):
            x, y = .136*i, .145*j
            shape([x/2,y/2,0], [.106,.021,.016], grey, math.atan2(y,x))
            shape([x,y,0], [.031,.031,.041], black, sides=16)
            shape([x,y,-.021], [.032,.032,.009], green if i<0 else orange, kind=11)
            shape([x,y,.05], [.022,.022,.012], white)
            shape([x,y,.048], [.106,.013,.003], black, math.pi*i*j/5, kind=12)
            # Thin rotor guard.
            a = np.linspace(0, 2*math.pi, 41)
            def rim(radius):
                return np.column_stack((x+radius*np.cos(a), y+radius*np.sin(a), a*0+.047))
            u,v = rim(.112), rim(.106)
            for tri in ((u[:-1],u[1:],v[1:]), (v[:-1],u[:-1],v[1:])):
                parts.append(np.column_stack((*tri, np.tile([*grey,10],(40,1)))))
    return np.vstack(parts).astype('f')


def geometry():
    with np.load(Path(__file__).with_name('duplex_view.npz'), allow_pickle=False) as data:
        wall = np.column_stack((data['xyz'].astype('f')*.001,
                                data['rgb'].astype('f')/255, data['kind']))
    triangles = np.vstack((wall, craft()))
    points = triangles[:,:9].reshape(-1,3,3)
    n = np.cross(points[:,1]-points[:,0], points[:,2]-points[:,0])
    length = np.linalg.norm(n, axis=1)
    keep = length > 1e-10
    count = int(keep[:len(wall)].sum())*3
    attrs = np.column_stack((n[keep]/length[keep,None], triangles[keep,9:]))
    vertices = np.column_stack((points[keep].reshape(-1,3), np.repeat(attrs,3,axis=0)))
    return np.ascontiguousarray(vertices, dtype='f'), count


def camera_distance(grid, pos, offset):
    """Retract before the first obstruction. Use the known map only for visibility."""
    length = np.linalg.norm(offset)
    ts = np.linspace(0., 1., int(math.ceil(length/.04))+1)
    ray = pos + ts[:,None]*offset
    samples = np.floor((ray-grid.origin)/grid.step).astype(int)
    # Include a margin for the near plane and diagonal doorway edges.
    free = np.ones(len(ray), dtype=bool)
    for margin in ((0,0,0),(1,0,0),(-1,0,0),(0,1,0),(0,-1,0),(0,0,1),(0,0,-1)):
        x,y,z = (samples+margin).T
        nz,ny,nx = grid.cells.shape
        free &= (x>=0)&(x<nx)&(y>=0)&(y<ny)&(z>=0)&(z<nz)
        free &= grid.cells[z.clip(0,nz-1),y.clip(0,ny-1),x.clip(0,nx-1)] == 1
    hit = np.flatnonzero(~free)
    return max(.09, length*ts[hit[0]]-.085) if len(hit) else length


class Camera:
    def __init__(self):
        self.range = None
        self.last = None

    def pose(self, grid, xyz, yaw, mode, orbit):
        pos = np.asarray(xyz)
        forward = np.array([math.cos(yaw), math.sin(yaw), 0.])
        now = time.monotonic()
        elapsed = min(.12, now-self.last) if self.last else 0.
        self.last = now
        if mode == FPV:
            eye, aim, lens = pos+.07*forward, forward-[0,0,.045], .92
            self.range = None
        else:
            if mode == ORBIT:
                angle, tilt, distance = orbit
                offset = distance*np.array([-math.cos(angle)*math.cos(tilt),
                                            -math.sin(angle)*math.cos(tilt), math.sin(tilt)])
            else:
                offset = -1.62*forward+[0,0,.54]
            limit = camera_distance(grid, pos, offset)
            # Pull in immediately; ease out when a wall clears.
            self.range = limit if self.range is None else min(limit, self.range+elapsed*2.1)
            eye = pos + offset * (self.range/np.linalg.norm(offset))
            aim = pos-eye
            if mode == CHASE:
                aim[2] += .188*self.range
            lens = 1.03 if mode == CHASE else 1.0
            # Avoid showing the inside of the model against a nearby wall.
            if self.range < .43:
                mode = FPV
                eye, aim, lens = pos+.07*forward, forward-[0,0,.045], .92
        f = aim/np.linalg.norm(aim)
        side = np.cross(f,[0,0,1])
        side /= np.linalg.norm(side)
        up = np.cross(side, f)
        return np.asarray([*eye,*side,*up,*f,*pos,yaw,lens,now%100.], dtype='f'), mode


class Renderer:
    def __init__(self, grid):
        self.grid = grid
        self.camera = Camera()
        self.frame = None
        self.request = None
        self.error = None
        self.stop = Event()
        self.thread = Thread(target=self.run, name='duplex-view', daemon=True)
        self.thread.start()

    def close(self):
        self.stop.set()
        self.thread.join(timeout=2.)

    def run(self):
        handle = None
        try:
            lib = ct.CDLL('libduplex_view.so')
            floats = np.ctypeslib.ndpointer(np.float32, flags='C_CONTIGUOUS')
            pixels = np.ctypeslib.ndpointer(np.uint8, flags='C_CONTIGUOUS')
            lib.view_open.argtypes = [ct.c_int, ct.c_int, floats, ct.c_int, pixels]
            lib.view_open.restype = ct.c_void_p
            lib.view_error.restype = ct.c_char_p
            lib.view_draw.argtypes = [ct.c_void_p, floats, ct.c_int, pixels]
            lib.view_close.argtypes = [ct.c_void_p]
            lib.view_close.restype = None
            vertices, building = geometry()
            # Downsample a copy for shading. The control grid stays unchanged.
            occ = (self.grid.cells == 2).reshape(50,2,350,2,500,2).max((1,3,5))
            density = gaussian_filter(occ.astype('u1')*255, .95)
            handle = lib.view_open(WIDTH, HEIGHT, vertices, len(vertices), density)
            if not handle:
                raise RuntimeError(lib.view_error().decode())
            del density, occ
            while not self.stop.is_set():
                req = self.request
                if req is None or req[2] == MAP:
                    self.stop.wait(.05)
                    continue
                t = time.monotonic()
                params, mode = self.camera.pose(self.grid, *req)
                buf = np.empty((HEIGHT,WIDTH,4), np.uint8)
                if lib.view_draw(handle, params, building if mode == FPV else len(vertices), buf):
                    raise RuntimeError('OpenGL frame failed')
                self.frame = (buf, mode, t)
                self.stop.wait(max(.001, .04-(time.monotonic()-t)))
        except Exception as exc:
            self.error = str(exc)
            print('3D view unavailable:', exc, flush=True)
        finally:
            if handle:
                lib.view_close(handle)
