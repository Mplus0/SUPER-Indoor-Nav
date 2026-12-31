"""Gravity-aligned scan matching against the saved three-state map only."""

import math
from dataclasses import dataclass

import numpy as np
from scipy.ndimage import gaussian_filter
from scipy.spatial import cKDTree
from zhiyi_mapping.grid import FREE, OCCUPIED, ORIGIN, R, centres, load_grid


def rotation(yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


@dataclass
class Match:
    position: np.ndarray
    matrix: np.ndarray
    score: float

    @property
    def yaw(self):
        return math.atan2(self.matrix[1, 0], self.matrix[0, 0])


class Registration:
    def __init__(self, path):
        self.grid = load_grid(path)
        self.tree = cKDTree(
            centres(np.argwhere(self.grid == OCCUPIED)[:, ::-1]), balanced_tree=False, leafsize=32
        )
        self.slices = None

    def refine(self, points, position, matrix, iterations=10, radius=0.40):
        """Trim distant pairs, then fit a 3D rigid motion about the sensor."""
        pos = np.array(position, dtype=float)
        for _ in range(iterations):
            scan = points @ matrix.T
            dist, idx = self.tree.query(scan + pos, distance_upper_bound=radius)
            mask = np.isfinite(dist)
            if mask.sum() < max(60, 0.28 * len(points)):
                return None
            a, b = scan[mask], self.tree.data[idx[mask]] - pos
            weights = np.minimum(1.0, 0.10 / np.maximum(dist[mask], 1e-6))
            weights /= weights.sum()
            u, v = weights @ a, weights @ b
            cov = ((a - u) * weights[:, None]).T @ (b - v)
            left, _, right = np.linalg.svd(cov)
            if np.linalg.det(right.T @ left.T) < 0:
                right[-1] *= -1
            step = right.T @ left.T
            dp = v - step @ u
            matrix = step @ matrix
            pos += dp
            if np.linalg.norm(dp) < 0.001 and np.linalg.norm(step - np.eye(3)) < 0.0003:
                break
        cell = np.floor((pos - ORIGIN) / R).astype(int)[::-1]
        if np.any(cell < 0) or np.any(cell >= self.grid.shape) or self.grid[tuple(cell)] != FREE:
            return None
        scan = points @ matrix.T
        dist = self.tree.query(scan + pos, distance_upper_bound=0.35)[0]
        support = np.exp(-0.5 * (dist / 0.13) ** 2)
        # Floor and ceiling alone can agree even several metres away.
        sides = abs(scan[:, 2]) < 1.0
        score = support.mean()
        if sides.sum() < 80:
            # On the sloping plaza most rays see only ground. Use the
            # raised facade returns to distinguish positions and headings.
            sides = scan[:, 2] > -0.8
        if sides.sum() >= 25:
            score = 0.45 * score + 0.55 * support[sides].mean()
        else:
            score = min(score, 0.5)
        return Match(pos, matrix, float(score))

    def global_candidates(self, points):
        """Correlate occupied height slices at both floors over the full yaw range."""
        # Ground is the dominant horizontal return below a hovering vehicle.
        below = points[(points[:, 2] < -0.65) & (points[:, 2] > -2.35), 2]
        if len(below) < 50:
            return []
        hist, edges = np.histogram(-below, bins=34, range=(0.65, 2.35))
        h = edges[hist.argmax()] + 0.025
        floors = (0.0, 3.744)
        bands = np.array([0.25, 0.95, 1.55, 2.60])
        step = 4 * R
        ny, nx = np.array(self.grid.shape[1:]) // 4
        # Zero padding prevents the 16 m registration window from wrapping.
        shape = (ny + 82, nx + 82)
        if self.slices is None:
            planes = []
            for z in floors:
                for low, high in zip(bands, bands[1:]):
                    a, b = np.rint((z + np.array([low, high]) - ORIGIN[2]) / R).astype(int)
                    occ = (self.grid[a:b] == OCCUPIED).any(axis=0)
                    plane = occ.reshape(ny, 4, nx, 4).mean(axis=(1, 3))
                    planes.append(gaussian_filter(np.minimum(plane * 3.0, 1.0), 0.65))
            self.slices = np.fft.rfft2(np.array(planes).reshape(2, 3, ny, nx), s=shape)
        layers = np.searchsorted(bands, points[:, 2] + h) - 1
        ok = (layers >= 0) & (layers < 3) & (np.linalg.norm(points[:, :2], axis=1) < 16.0)
        if ok.sum() < 80:
            return []
        xy = points[ok, :2]
        valid = (
            self.grid[np.floor((np.asarray(floors) + h - ORIGIN[2]) / R).astype(int), 2::4, 2::4]
            == FREE
        )
        candidates = []
        for deg in range(-180, 180, 4):
            yaw = math.radians(deg)
            u, v = np.rint(xy @ rotation(yaw)[:2, :2].T / step).astype(int).T
            pattern = np.zeros((3, *shape))
            pattern[layers[ok], v, u] = 1
            corr = np.fft.irfft2((self.slices * np.fft.rfft2(pattern).conj()).sum(axis=1), s=shape)
            score = np.where(valid, corr[:, :ny, :nx] / pattern.sum(), -1)
            for layer in range(2):
                for _ in range(3):
                    j, i = np.unravel_index(score[layer].argmax(), (ny, nx))
                    candidates.append((score[layer, j, i], yaw, i, j, floors[layer] + h))
                    score[layer, max(0, j - 3) : j + 4, max(0, i - 3) : i + 4] = -1
        subset = points[:: max(1, len(points) // 850)]
        matches = []
        for _, yaw, i, j, z in sorted(candidates, reverse=True)[:24]:
            pos = np.array([ORIGIN[0] + (i + 0.5) * step, ORIGIN[1] + (j + 0.5) * step, z])
            match = self.refine(subset, pos, rotation(yaw), iterations=24, radius=0.65)
            if match is None:
                continue
            if any(
                np.linalg.norm(match.position - m.position) < 0.6
                and abs(math.remainder(match.yaw - m.yaw, math.tau)) < 0.15
                for m in matches
            ):
                continue
            matches.append(match)
        return sorted(matches, key=lambda m: -m.score)

    def locate(self, points, fix=None):
        """Resolve a cold start. A good outdoor fix limits the search, never sets yaw."""
        if len(points) < 120:
            return None
        if fix is None:
            matches = self.global_candidates(points)
        else:
            # A GPS fix alone cannot distinguish headings. Score the actual
            # scan under every heading, then refine the best distinct basins.
            raised = points[points[:, 2] > -0.8]
            sparse = raised[:: max(1, len(raised) // 240)]
            if len(sparse) < 25:
                return None
            trials = []
            for deg in range(-180, 180, 5):
                yaw = math.radians(deg)
                d = self.tree.query(sparse @ rotation(yaw).T + fix, distance_upper_bound=0.75)[0]
                trials.append((np.mean(np.exp(-0.5 * (d / 0.30) ** 2)), yaw))
            matches = []
            for _, yaw in sorted(trials, reverse=True)[:12]:
                fit = self.refine(points, fix, rotation(yaw), iterations=16, radius=0.65)
                if fit and np.linalg.norm(fit.position - fix) < 0.8:
                    matches.append(fit)
            matches.sort(key=lambda m: -m.score)
        # GPS-constrained poses also have an independent position prior.
        if not matches or matches[0].score < (0.62 if fix is not None else 0.74):
            return None
        best = matches[0]
        for other in matches[1:]:
            if best.score - other.score >= 0.035:
                break
            if (
                np.linalg.norm(best.position - other.position) > 0.6
                or abs(math.remainder(best.yaw - other.yaw, math.tau)) > 0.15
            ):
                return None
        return self.refine(points, best.position, best.matrix, iterations=28, radius=0.35)


def features(relative):
    """Keep a spatially distributed subset, limiting the dominance of floor returns."""
    points = relative[np.isfinite(relative).all(axis=1)]
    points = points[np.linalg.norm(points, axis=1) < 16.0]
    _, idx = np.unique(np.floor(points / 0.2).astype(int), axis=0, return_index=True)
    return points[idx[:: max(1, math.ceil(len(idx) / 2200))]]
