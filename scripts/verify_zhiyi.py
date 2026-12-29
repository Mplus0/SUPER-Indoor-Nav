"""Read the generated assets independently. Run with Python 3 and NumPy."""
from collections import Counter
from pathlib import Path
import numpy as np

root = Path(__file__).resolve().parents[1] / "scenes"
textures = set()


def report(name, count, lo, hi):
    print(name, count, "min", lo, "max", hi, "size", hi - lo, flush=True)


def mesh(name):
    mats = set()
    for line in (root / (name + ".mtl")).read_text().splitlines():
        if line.startswith("newmtl "):
            mats.add(line.split()[1])
        if line.startswith("map_Kd "):
            png = root / line.split()[1]
            assert png.read_bytes()[:8] == b"\x89PNG\r\n\x1a\n"
            textures.add(png)
    data = {"v": [], "vt": [], "vn": []}
    counts = Counter()
    faces = []
    with (root / (name + ".obj")).open() as obj:
        for line in obj:
            tag, *args = line.split()
            if tag in data:
                data[tag].append(tuple(map(float, args)))
            elif tag == "o":
                group = args[0]
            elif tag == "usemtl":
                assert args[0] in mats
            elif tag == "f":
                assert len(args) == 3
                faces.append([tuple(map(int, a.split("/"))) for a in args])
                counts[group] += 1
    print(counts)
    indices = np.array(faces)
    for k, rows in enumerate(data.values()):
        assert np.isfinite(rows).all()
        assert indices[:, :, k].min() >= 1 and indices[:, :, k].max() <= len(rows)
    assert np.allclose(np.linalg.norm(data["vn"], axis=1), 1, atol=1e-4)
    tris = np.array(data["v"], dtype=np.float32)[indices[:, :, 0]-1]
    report(name, len(tris), tris.min((0, 1)), tris.max((0, 1)))
    if name == "zhiyi_building":
        assert set(counts) == {"zhiyi_"+s for s in ("structure","ground","glass","foliage")}
        # Ordered object batches, without any foliage samples.
        solid = np.concatenate([part for key, part in zip(counts, np.split(
            tris, np.cumsum(list(counts.values()))[:-1])) if key != "zhiyi_foliage"])
        floor = solid[(solid[:, :, 2] == 0).all(1) & (solid[:, :, 0] < 0).all(1)]
        areas = np.linalg.norm(np.cross(floor[:,1]-floor[:,0], floor[:,2]-floor[:,0]), axis=1)/2
        assert np.isclose(areas, 10.35*10.30*3.2**2/2).sum() == 2
        return solid.min((0,1)), solid.max((0,1)), solid.astype(float).mean(1)
    assert len(counts) == 15
    # Background may extend under the building only as submerged cliff rock.
    low, high = tris.min(1), tris.max(1)
    overlap = ((low[:,0] < 54.3999) & (high[:,0] > -38.7199) &
               (low[:,1] < 29.1199) & (high[:,1] > -50.8799) & (high[:,2] >= -1.79))
    print("background triangles crossing reserved surface", overlap.sum())
    assert not overlap.any()


def cloud(bounds):
    path = root / "zhiyi_building.pcd"
    with path.open("rb") as f:
        header = {}
        while "DATA" not in header:
            key, value = f.readline().decode().strip().split(" ", 1)
            header[key] = value
        offset = f.tell()
    n = int(header["POINTS"])
    for k,v in dict(VERSION="0.7", FIELDS="x y z", SIZE="4 4 4", TYPE="F F F",
                    COUNT="1 1 1", WIDTH=str(n), HEIGHT="1", DATA="binary").items():
        assert header[k] == v
    assert path.stat().st_size == offset + 12*n
    p = np.memmap(path, "<f4", "r", offset=offset, shape=(n,3))
    lo, hi = p.min(0), p.max(0)
    report(path.name, n, lo, hi)
    assert np.all(lo >= bounds[0]-1e-4) and np.all(hi <= bounds[1]+1e-4)
    keys = np.empty(n, dtype=np.uint32)
    start, end = [np.floor(x.astype(float)*20).astype(int) for x in (lo, hi)]
    dims = end-start+1
    assert np.prod(dims) < 2**32
    # Interior of west slab, excluding its perimeter (5 cm grid).
    floor = np.zeros((660,656), dtype=bool)
    for i in range(0,n,500000):
        part = p[i:i+500000]
        assert np.isfinite(part).all()
        q = np.floor(part.astype(float)*20).astype(int)
        keys[i:i+len(q)] = np.ravel_multi_index((q-start).T, dims)
        x,y = q[part[:,2] == 0,:2].T
        valid = (x >= -744) & (x < -84) & (y >= -216) & (y < 440)
        floor[x[valid]+744,y[valid]+216] = True
    keys.sort()
    # Every solid face centroid must have a sample within one neighboring
    # voxel along each axis, including narrow window returns and stairs.
    centers = np.floor(bounds[2]*20).astype(int)-start
    missing = centers
    for delta in np.ndindex(3,3,3):
        q = missing + np.array(delta)-1
        idx = np.ravel_multi_index(q.T, dims, mode="clip")
        missing = missing[keys[np.minimum(keys.searchsorted(idx), n-1)] != idx]
        if not len(missing):
            break
    print("solid face centroids without nearby samples", len(missing), "/", len(centers))
    assert not len(missing)
    print("duplicate voxels", (keys[1:] == keys[:-1]).sum(),
          "west floor covered", floor.sum(), "/", floor.size)
    assert (keys[1:] != keys[:-1]).all() and floor.all()


if __name__ == "__main__":
    bounds = mesh("zhiyi_building")
    mesh("campus_bg_lowpoly")
    print(len(textures), "PNG", sum(p.stat().st_size for p in textures), "bytes")
    cloud(bounds)
