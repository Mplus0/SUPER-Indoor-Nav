"""Planar position correction on continuous world-aligned lidar odometry.

All timestamps are acquisition times in ROS seconds. A GPS callback alone
never creates odometry. No access to truth, building geometry or commands.
"""

import math
from collections import deque

import numpy as np

EPS = 1e-6  # Float conversion of epoch seconds can differ by sub-microseconds.


class Handoff:
    def __init__(
        self,
        max_sigma=0.6,
        max_residual=2.0,
        correction_rate=0.08,
        good_fixes=3,
        gps_timeout=0.65,
        lio_timeout=0.35,
    ):
        limits = (max_sigma, max_residual, correction_rate, gps_timeout, lio_timeout)
        if (
            any(not math.isfinite(x) or x <= 0 for x in limits)
            or type(good_fixes) is not int
            or good_fixes < 1
        ):
            raise ValueError("invalid fusion settings")
        self.max_sigma, self.max_residual = max_sigma, max_residual
        self.rate, self.required = correction_rate, good_fixes
        self.gps_timeout, self.lio_timeout = gps_timeout, lio_timeout
        self.history = deque(maxlen=256)
        self.pending = deque(maxlen=64)
        self.offset = np.zeros(2)
        self.target = self.offset.copy()
        self.last_fix = self.processed = self.last_good = None
        self.count = 0
        self.reason = "waiting_gps"

    def observation(self, frame, msg, now):
        """Convert one ROS NavSatFix to local metres at the sensor boundary."""
        stamp = msg.header.stamp.to_sec()
        if stamp <= 0 or stamp > now + 0.01:
            return
        xyz, sigma = None, math.inf
        if msg.status.status >= 0:
            xyz = np.full(3, math.nan)
            if (
                -90 <= msg.latitude <= 90
                and -180 <= msg.longitude <= 180
                and math.isfinite(msg.altitude)
            ):
                xyz = frame.world(msg.latitude, msg.longitude, msg.altitude)
            c = msg.position_covariance
            if (
                msg.position_covariance_type != msg.COVARIANCE_TYPE_UNKNOWN
                and 0 < c[0] < math.inf
                and 0 < c[4] < math.inf
            ):
                sigma = math.sqrt(max(c[0], c[4]))
        queued = self.fix(stamp, xyz[:2] if xyz is not None else None, sigma)
        if queued and sigma <= self.max_sigma and np.isfinite(xyz).all():
            return stamp, xyz

    def fix(self, stamp, xy, sigma):
        """Queue one fix or an explicit no-fix (xy=None). Ignore duplicates."""
        if not math.isfinite(stamp) or (self.last_fix is not None and stamp <= self.last_fix):
            return
        self.last_fix = stamp
        self.pending.append((stamp, xy, sigma))
        return True

    def drop(self, reason):
        self.count = 0
        self.reason = reason
        self.target = self.offset.copy()

    def _correct(self, stamp, xy, sigma):
        if xy is None:
            self.drop("no_fix")
            return
        if not 0 < sigma <= self.max_sigma or not np.isfinite(xy).all():
            self.drop("poor_quality")
            return
        if stamp < self.history[0][0]:
            self.drop("unmatched_time")
            return
        # Interpolate lidar position at the GPS epoch, not callback arrival.
        t0, p0 = self.history[0]
        pos = p0
        for t1, p1 in list(self.history)[1:]:
            if t1 >= stamp:
                pos = p0 + (p1 - p0) * ((stamp - t0) / (t1 - t0))
                break
            t0, p0 = t1, p1
        residual = np.asarray(xy) - pos - self.offset
        if np.linalg.norm(residual) > self.max_residual:
            self.drop("outlier")
            return
        if self.last_good is None or stamp - self.last_good > self.gps_timeout:
            self.drop("gps_timeout")
        self.last_good = stamp
        self.count = min(self.count + 1, self.required)
        self.reason = "confirming"
        if self.count == self.required:
            gain = 0.25 / (1 + (sigma / self.max_sigma) ** 2)
            self.target = self.offset + gain * residual
            self.reason = "accepted"

    def status(self, now):
        age = now - self.history[-1][0] if self.history else None
        if age is None:
            return "WAIT_LIO", "waiting_lio"
        if not -EPS <= age <= self.lio_timeout:
            return "DEGRADED", "lio_timeout"
        if (self.count and now - self.last_good > self.gps_timeout) or (
            self.processed is not None and now - self.processed > self.gps_timeout
        ):
            return "LIO_ONLY", "gps_timeout"
        if self.count == self.required:
            return "FUSED", self.reason
        return ("RECOVERING" if self.count else "LIO_ONLY"), self.reason

    def odom(self, stamp, xyz, now):
        if not math.isfinite(stamp) or not -EPS <= now - stamp <= self.lio_timeout:
            return None
        pos = np.asarray(xyz, dtype=float)
        if pos.shape != (3,) or not np.isfinite(pos).all():
            return None
        dt = stamp - self.history[-1][0] if self.history else 0.0
        if self.history and dt <= 0:
            return None
        if dt > self.lio_timeout:
            self.history.clear()
            self.drop("lio_gap")
            dt = 0.0
        self.history.append((stamp, pos[:2].copy()))
        while self.pending and self.pending[0][0] <= stamp:
            sample = self.pending.popleft()
            self.processed = sample[0]
            if now - sample[0] <= self.gps_timeout:
                self._correct(*sample)
            else:
                self.drop("gps_timeout")
        if self.count and now - self.last_good > self.gps_timeout:
            self.drop("gps_timeout")
        step = self.target - self.offset
        self.offset += step * min(1.0, self.rate * dt / max(np.linalg.norm(step), 1e-12))
        result = pos.copy()
        result[:2] += self.offset
        return result
