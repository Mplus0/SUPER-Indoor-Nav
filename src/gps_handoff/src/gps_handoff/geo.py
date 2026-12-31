"""WGS84 geodetic <-> ECEF <-> local ENU <-> building world, metres."""
import math
import numpy as np

A = 6378137.
F = 1 / 298.257223563
E2 = F * (2 - F)


def ecef(lat, lon, h):
    if not (-90 <= lat <= 90 and -180 <= lon <= 180 and math.isfinite(h)):
        raise ValueError("invalid geodetic point")
    b, l = map(math.radians, (lat, lon))
    n = A / math.sqrt(1 - E2 * math.sin(b)**2)
    r = (n + h) * math.cos(b)
    return np.array([r * math.cos(l), r * math.sin(l), (n*(1-E2)+h)*math.sin(b)])


class LocalFrame:
    def __init__(self, latitude, longitude, altitude, yaw_deg=0.):
        # Virtual geodetic anchor of world (0,0,0). Yaw from east to +X.
        self.origin = ecef(latitude, longitude, altitude)
        if abs(latitude) > 89 or not math.isfinite(yaw_deg):
            raise ValueError("expected a nonpolar building anchor and finite yaw")
        b, l, y = map(math.radians, (latitude, longitude, yaw_deg))
        sb, cb = math.sin(b), math.cos(b)
        sl, cl = math.sin(l), math.cos(l)
        sy, cy = math.sin(y), math.cos(y)
        enu = np.array([[-sl, cl, 0], [-sb*cl, -sb*sl, cb], [cb*cl, cb*sl, sb]])
        self.axes = np.array([[cy, sy, 0], [-sy, cy, 0], [0, 0, 1]]) @ enu

    def world(self, lat, lon, h):
        return self.axes @ (ecef(lat, lon, h) - self.origin)

    def geodetic(self, xyz):
        x, y, z = self.origin + self.axes.T @ xyz
        r = math.hypot(x, y)
        b = math.atan2(z, r*(1-E2))
        for _ in range(6):
            n = A / math.sqrt(1 - E2*math.sin(b)**2)
            b = math.atan2(z + E2*n*math.sin(b), r)
        return math.degrees(b), math.degrees(math.atan2(y, x)), r/math.cos(b)-n
