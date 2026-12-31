"""One gravity-aligned camera_init -> world estimate shared by odometry, TF and scans."""

import cv2
import numpy as np

from .fusion import Handoff
from .registration import features, rotation


class Tracker:
    def __init__(self, building, initial, options):
        self.building = building
        self.options = options
        self.gps = Handoff(**options)
        self.shift = np.zeros(3)
        self.matrix = np.eye(3)
        if initial is not None:
            self.shift[:] = initial[:3]
            self.matrix = rotation(initial[3])
        self.state = "SEARCHING" if initial is None else "TRACKING"
        self.score = None
        self.failures = self.relocations = self.updates = 0
        self.next_match = 0.0
        self.delta = np.zeros(3)
        self.turn = np.zeros(3)
        self.last = None
        self.velocity = np.zeros(3)

    @property
    def translation(self):
        return self.shift + np.r_[self.gps.offset, 0.0]

    def update(self, t, raw, scan, now, fix=None):
        """Input is a synchronized FAST-LIO scan and sensor position in camera_init."""
        dt = t - self.last[0] if self.last else 0.0
        if now - t > self.gps.lio_timeout or (self.last and dt <= 0):
            return None
        gap = dt > self.gps.lio_timeout
        displacement = raw - self.last[1] if self.last else np.zeros(3)
        if self.state != "SEARCHING" and (gap or np.linalg.norm(displacement) > 0.5 + 3.0 * dt):
            self.state = "SEARCHING"
            self.next_match = 0.0
        self.velocity = displacement / dt if dt and not gap else np.zeros(3)
        self.last = t, raw.copy()
        if self.state == "SEARCHING":
            if t < self.next_match:
                return None
            self.next_match = t + 3.0
            fit = self.building.locate(features(scan - raw), fix)
            if fit is None:
                return None
            self.score = fit.score
            self.matrix = fit.matrix
            self.shift = fit.position - self.matrix @ raw
            self.gps = Handoff(**self.options)
            self.delta[:] = 0.0
            self.turn = np.zeros(3)
            self.failures = 0
            self.relocations += 1
            self.state = "VERIFYING"
            self.last = None
            self.next_match = 0.0
            # The search takes longer than a scan. Confirm with a fresh pair.
            return None

        predicted = self.matrix @ raw + self.shift
        pos = self.gps.odom(t, predicted, now)
        if pos is None:
            return None
        aided = self.gps.status(now)[0] == "FUSED"
        if t >= self.next_match:
            self.next_match = t + 0.5
            points = features(scan - raw)
            fit = self.building.refine(points, pos, self.matrix) if len(points) >= 120 else None
            self.score = fit.score if fit else 0.0
            threshold = 0.43 if aided else (0.60 if fix is not None else 0.69)
            if fit and fit.score >= threshold and np.linalg.norm(fit.position - pos) < 0.4:
                self.failures = 0
                self.state = "TRACKING"
                self.updates += 1
                self.delta = fit.position - pos
                self.turn = cv2.Rodrigues(fit.matrix @ self.matrix.T)[0].ravel()
                if aided:
                    self.delta[:2] = 0.0
                # Reject unobservable lateral updates on a flat open apron.
                if np.count_nonzero(abs(points[:, 2]) < 1.0) < 80:
                    self.delta[:2] = 0.0
                    self.turn[2] = 0.0
            else:
                self.failures += 1
                self.delta[:] = 0.0
                self.turn = np.zeros(3)
                if self.state == "VERIFYING" or (self.failures >= 3 and not aided):
                    self.state = "SEARCHING"
                    self.next_match = 0.0
                    return None
                self.state = "GPS_AIDED" if aided else "WEAK"
        # Apply only a bounded relative change, rotating about the current
        # sensor position. Large corrections require a new localization lock.
        change = self.delta * min(0.25, 0.08 * dt / max(1e-9, np.linalg.norm(self.delta)))
        angle = self.turn * min(0.25, 0.025 * dt / max(1e-9, np.linalg.norm(self.turn)))
        self.turn -= angle
        self.delta -= change
        self.matrix = cv2.Rodrigues(angle)[0] @ self.matrix
        self.shift = predicted + change - self.matrix @ raw
        return pos + change
