"""Simulated antenna with either timed faults or spatial roof shadows."""

import math
import random


class GpsModel:
    def __init__(
        self, frame, profile=None, seed=42, rate_hz=5.0, roofs=None, sigma_m=0.12, transition_m=2.0
    ):
        self.rng = random.Random(seed)
        self.frame = frame
        self.profile = profile
        self.roofs = roofs
        self.sigma = sigma_m
        self.transition = transition_m
        if bool(profile) == bool(roofs) or (profile and profile[0][0] != 0) or not 0 < rate_hz <= 100:
            raise ValueError("select one GPS simulation model and a valid sample rate")
        last = -1
        if roofs and (not 0 < sigma_m < 1 or not 0 < transition_m < 100):
            raise ValueError("invalid spatial GPS noise or transition")
        for t, mode, sigma, bias in profile or []:
            if (
                not last < t
                or mode not in ("fix", "no_fix", "silent")
                or not 0 < sigma < 100
                or not math.isfinite(bias)
            ):
                raise ValueError("bad GPS simulation phase")
            last = t
        self.start = None
        self.period = 1.0 / rate_hz

    def sample(self, stamp, xyz):
        if self.start is None:
            self.start = self.next = stamp
        if stamp + 1e-7 < self.next:
            return None
        # Preserve the nominal rate on jittery reference streams, without bursts.
        self.next += max(1, math.floor((stamp - self.next + 1e-7) / self.period) + 1) * self.period
        if self.roofs:
            x, y, _ = xyz
            distance = min(
                math.hypot(max(a - x, 0.0, x - b), max(c - y, 0.0, y - d)) for a, b, c, d in self.roofs
            )
            mode = "fix" if distance > 0 else "no_fix"
            sigma = self.sigma + (1.0 - self.sigma) * max(0.0, 1.0 - distance / self.transition)
            bias = 0.0
        else:
            _, mode, sigma, bias = next(
                row for row in reversed(self.profile) if stamp - self.start + 1e-7 >= row[0]
            )
        if mode == "silent":
            return None
        if mode == "no_fix":
            return False, (math.nan,) * 3, sigma
        pos = [v + self.rng.gauss(0, s) for v, s in zip(xyz, (sigma, sigma, 2 * sigma))]
        pos[0] += bias
        return True, self.frame.geodetic(pos), sigma
