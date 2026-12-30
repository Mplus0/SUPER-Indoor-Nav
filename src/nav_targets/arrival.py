"""Evaluate timestamped observations against the final target only."""

import math
from dataclasses import asdict

from .targets import Pose, Target, label, number


class ArrivalMonitor:
    """Times are seconds since the start of this target, in increasing order."""

    def __init__(self, target: Target, *, radius, hold, timeout, max_gap):
        self.target = target
        self.radius = number(radius, "radius")
        self.hold = number(hold, "hold")
        self.timeout = number(timeout, "timeout")
        self.max_gap = number(max_gap, "max_gap")
        if min(self.radius, self.hold, self.timeout, self.max_gap) <= 0:
            raise ValueError("误差半径、保持时长、超时和最大采样间隔必须大于 0")
        if self.hold > self.timeout:
            raise ValueError("保持时长不能超过超时")
        self._last_t = None
        self._since = None
        self._last_pose = None
        self._last_pose_t = None
        self._error = None
        self._finished = False

    def update(self, t, pose: Pose = None, failure=None):
        """A missing pose breaks the hold. A terminal result closes this task."""
        if self._finished:
            raise ValueError("本次判定已结束")
        t = number(t, "t")
        if t < 0 or (self._last_t is not None and t <= self._last_t):
            raise ValueError("时间 t 必须非负且严格递增")
        if failure is not None:
            failure = label(failure, "failure")
        if pose is not None and not isinstance(pose, Pose):
            raise ValueError("pose 必须是 Pose 或空值")

        error = None
        if pose is not None:
            goal = self.target.pose
            error = math.dist((pose.x, pose.y, pose.z), (goal.x, goal.y, goal.z))
            if not math.isfinite(error):
                raise ValueError("位置误差超出数值范围")
            self._last_pose, self._last_pose_t, self._error = pose, t, error

        if (self._last_t is not None and t - self._last_t > self.max_gap
                and not math.isclose(t - self._last_t, self.max_gap)):
            self._since = None
        self._last_t = t
        if error is None or (error > self.radius and not math.isclose(error, self.radius)):
            self._since = None
        elif self._since is None:
            self._since = t
        held = 0.0 if self._since is None else t - self._since
        arrived = False
        if failure is not None:
            reason = failure
        elif t <= self.timeout and (held >= self.hold or math.isclose(held, self.hold)):
            arrived, reason = True, "位置误差连续满足要求"
        elif t >= self.timeout:
            reason = "超时"
        else:
            reason = "缺少当前位姿" if pose is None else "尚未满足到达条件"
        self._finished = arrived or failure is not None or t >= self.timeout
        return {
            "status": "arrived" if arrived else "not_arrived",
            "finished": self._finished,
            "reason": reason,
            "elapsed_s": t,
            "last_pose": asdict(self._last_pose) if self._last_pose else None,
            "last_pose_t": self._last_pose_t,
            "error_m": self._error,
            "held_s": held,
        }
