"""Reproducible GPS fault injection, driven by measurement time only."""
import math
import random


class GpsModel:
    def __init__(self, frame, profile, seed=42, rate_hz=5.):
        self.rng = random.Random(seed)
        self.frame = frame
        self.profile = profile
        if not profile or profile[0][0] != 0 or not 0 < rate_hz <= 100:
            raise ValueError("expected profile from t=0 and valid sample rate")
        last = -1
        for t, mode, sigma, bias in profile:
            if (not last < t or mode not in ('fix', 'no_fix', 'silent')
                    or not 0 < sigma < 100 or not math.isfinite(bias)):
                raise ValueError("bad GPS simulation phase")
            last = t
        self.start = None
        self.period = 1. / rate_hz

    def sample(self, stamp, xyz):
        if self.start is None:
            self.start = self.next = stamp
        if stamp + 1e-7 < self.next:
            return None
        # Preserve the nominal rate on jittery reference streams, without bursts.
        self.next += max(1, math.floor((stamp-self.next+1e-7)/self.period)+1)*self.period
        _, mode, sigma, bias = next(row for row in reversed(self.profile)
                                    if stamp - self.start + 1e-7 >= row[0])
        if mode == 'silent':
            return None
        if mode == 'no_fix':
            return False, (math.nan,)*3, sigma
        pos = [v + self.rng.gauss(0, s) for v,s in zip(xyz, (sigma, sigma, 2*sigma))]
        pos[0] += bias
        return True, self.frame.geodetic(pos), sigma
