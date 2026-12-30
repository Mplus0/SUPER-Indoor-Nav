import ctypes as ct
import os
from pathlib import Path

import numpy as np

UNKNOWN, FREE, OCCUPIED = range(3)
R = .10
ORIGIN = np.array([-50., -40., -2.5])
SIZE = np.array([1000, 700, 100], dtype=np.int32)
SHAPE = tuple(SIZE[::-1])
HOVER_Z = (1.35, 5.094)


def cells(xyz):
    return np.floor((np.asarray(xyz)-ORIGIN)/R).astype(int)


def centres(indices):
    return ORIGIN + (np.asarray(indices)+.5)*R


def load_grid(path):
    with np.load(path, allow_pickle=False) as archive:
        grid = archive['cells']
        if not (archive['version']==2 and archive['scene']=='duplex' and archive['frame']=='world'
                and archive['resolution']==R and np.array_equal(archive['origin'], ORIGIN)
                and np.array_equal(archive['size_xyz'], SIZE)
                and grid.shape==SHAPE and grid.dtype==np.uint8 and grid.max()<=OCCUPIED):
            raise ValueError('Incompatible map geometry, schema or cell values')
        return np.ascontiguousarray(grid)


def save_grid(folder, grid, stamp):
    folder = Path(folder)
    folder.mkdir(exist_ok=True, parents=True)
    points = centres(np.argwhere(grid==OCCUPIED)[:, ::-1]).astype('<f4')
    header = ('VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n'
              f'WIDTH {len(points)}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\n'
              f'POINTS {len(points)}\nDATA binary\n')
    with (folder/'occupied.tmp').open('wb') as stream:
        stream.write(header.encode('ascii'))
        points.tofile(stream)
    np.savez_compressed(folder/'grid.tmp.npz', version=2, scene='duplex', frame='world', resolution=R,
                        origin=ORIGIN, size_xyz=SIZE, stamp=stamp, cells=grid)
    os.replace(folder/'occupied.tmp', folder/'occupied.pcd')
    os.replace(folder/'grid.tmp.npz', folder/'grid.npz')


class Kernels:
    def __init__(self):
        lib = ct.CDLL('libzhiyi_kernels.so')
        def array(dtype):
            return np.ctypeslib.ndpointer(dtype=dtype, flags='C_CONTIGUOUS')
        byte, integer, real = map(array, (np.uint8, np.int32, np.float64))
        self.trace = lib.integrate
        self.trace.argtypes = [byte, integer, real, real, ct.c_int, byte, byte]
        self.hits = np.zeros(SHAPE, np.uint8)
        self.passes = np.zeros(SHAPE, np.uint8)
        self.search = lib.search_grid
        self.search.argtypes = [byte, ct.c_int, ct.c_int, ct.c_int, ct.c_int, integer, real]

    def integrate(self, grid, position, xyz):
        # Validate the actual storage before handing raw pointers to C++.
        if grid.shape!=SHAPE or not grid.flags.writeable or xyz.ndim!=2 or xyz.shape[1]!=3:
            raise ValueError('Expected a writable ZYX grid and Nx3 world points')
        eye = np.ascontiguousarray((position-ORIGIN)/R, np.float64)
        if eye.shape!=(3,):
            raise ValueError('Expected a single world position')
        if not np.all((eye>=0) & (eye<SIZE)):
            return 0
        with np.errstate(invalid='ignore'):
            good = np.all(np.abs(xyz)<1e4, axis=1)
        ends = np.ascontiguousarray((xyz[good]-ORIGIN)/R)
        return self.trace(grid, SIZE, eye, ends, len(ends), self.hits, self.passes)

    def astar(self, mask, start, target):
        h, w = mask.shape
        path = np.empty(mask.size, np.int32)
        cost = np.zeros(1)
        a, b = [int(np.ravel_multi_index(p, mask.shape)) for p in (start, target)]
        n = self.search(np.ascontiguousarray(mask, np.uint8), w, h, a, b, path, cost)
        if n:
            return cost[0]*R, np.column_stack(np.unravel_index(path[:n][::-1], mask.shape))
