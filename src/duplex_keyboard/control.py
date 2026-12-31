"""Manual control for Perfect Drone only. No ROS, GUI or wall clock here."""
from dataclasses import dataclass
import math

import numpy as np
from src.duplex_route.planner import NoRoute

CMD = '/planning/pos_cmd'
KEYS = '/duplex_keyboard/input'
STATUS = '/duplex_keyboard/status'
MAX_SPEED, CLIMB, ROTATION = 1.0, .45, math.pi / 3
LOW, HIGH = .50, 6.40
TIMEOUT = .25
DEAD_ZONE = .10


def stick_axes(dx, dy):
    """Screen displacement in pad radii -> forward, left in body axes."""
    radius = math.hypot(dx, dy)
    if radius <= DEAD_ZONE:
        return 0., 0.
    strength = (min(radius, 1.) - DEAD_ZONE) / (1. - DEAD_ZONE)
    return -dy / radius * strength, -dx / radius * strength


def check_graph(state, planner_enabled, own=None):
    pub, sub, services = map(dict, state)
    if planner_enabled is not False:
        raise RuntimeError('Keyboard requires a separate planner:=false simulation')
    if (set(pub.get('/lidar_slam/odom', [])) != {'/perfect_drone'}
            or '/perfect_drone' not in sub.get(CMD, [])):
        raise RuntimeError('Expected a single Perfect Drone simulator')
    if (set(pub.get(CMD, [])) != ({own} if own else set())
            or pub.get('/goal') or '/fsm_node' in sub.get('/goal', [])
            or any(k.startswith('/duplex_nav/') for k in services)):
        raise RuntimeError('Manual control refused: another command source or navigation service')
    if len(pub.get(KEYS, [])) > 1:
        raise RuntimeError('Multiple keyboard panels')


@dataclass(frozen=True)
class Input:
    forward: float = 0.
    left: float = 0.
    up: int = 0
    turn: int = 0
    fine: bool = False
    stop: bool = False
    reset: bool = False

    @property
    def neutral(self):
        return not (self.forward or self.left or self.up or self.turn)

    @classmethod
    def decode(cls, axes, buttons):
        if (len(axes) != 4 or len(buttons) != 3
                or any(not -1 <= v <= 1 for v in axes[:2])
                or any(v not in (-1, 0, 1) for v in axes[2:])
                or any(v not in (0, 1) for v in buttons)):
            raise ValueError('Malformed keyboard sample')
        return cls(*axes, *map(bool, buttons))


def clear(grid, xyz):
    """Same 0.30 m discrete keep-out radius as duplex_route, including unknown."""
    try:
        z, y, x = grid.index(xyz)
    except NoRoute:
        return False
    if min(x, y, z) < 3:
        return False
    box = grid.cells[z-3:z+4, y-3:y+4, x-3:x+4]
    return box.shape == (7, 7, 7) and bool(np.all(box[BALL] == 1))


BALL = (np.indices((7, 7, 7)) - 3).astype(int)
BALL = (BALL**2).sum(axis=0) <= 9


class Control:
    def __init__(self, xyz, yaw, grid):
        self.grid = grid
        self.xyz = np.array(xyz, dtype=float)
        self.yaw = yaw
        if not LOW <= self.xyz[2] <= HIGH or not math.isfinite(yaw) or not clear(grid, xyz):
            raise ValueError('Invalid spawn height, yaw or clearance')
        self.locked = False
        self.armed = False
        self.can_reset = False

    def tick(self, dt, keys, fresh_odom=True):
        # After any interruption, require a new neutral frame before motion.
        if keys and keys.stop:
            self.locked = True
            self.can_reset = False
        if not fresh_odom or keys is None or not 0 < dt <= .1:
            self.armed = False
            self.can_reset = False
            reason = 'odom' if not fresh_odom else 'timeout'
            return reason, np.zeros(3), 0.
        if self.locked:
            self.armed = False
            if self.can_reset and keys.reset and keys.neutral and not keys.stop:
                self.locked = False
            self.can_reset = keys.neutral and not keys.reset and not keys.stop
            return 'estop' if self.locked else 'reset', np.zeros(3), 0.
        if not self.armed or keys.reset:
            self.armed = keys.neutral and not keys.reset
            return 'hover' if self.armed else 'neutral', np.zeros(3), 0.

        dt = min(dt, .04)
        scale = .30 if keys.fine else 1.
        rate = ROTATION * keys.turn * scale
        self.yaw = math.remainder(self.yaw + rate*dt, 2*math.pi)
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        v = np.array([c*keys.forward - s*keys.left, s*keys.forward + c*keys.left,
                      CLIMB*keys.up])
        v *= scale * min(1., MAX_SPEED / max(np.linalg.norm(v), 1e-9))
        target = self.xyz + dt*v
        if not LOW <= target[2] <= HIGH:
            return 'height', np.zeros(3), rate
        # The maximum integration step is 4 cm, sample every 2 cm or less.
        if np.any(v) and not all(clear(self.grid, self.xyz + t*dt*v) for t in (.5, 1.)):
            return 'blocked', np.zeros(3), rate
        self.xyz = target
        return 'hover' if keys.neutral else 'flying', v, rate
