"""Single crossing in the indoor simulation. Coordinates are in world metres."""
from math import dist, hypot, isfinite

SPAWN = (-16., 3.48, 1.35)
TURN = (-16., 5.5, 1.35)
HOLD = (-13.5, 5.5, 1.35)
END = (-8., 5.5, 1.35)
CROSS_X = -11.7
PERSON_RADIUS = .30
UAV_RADIUS = .20
MARGIN = .50
RELEASE = PERSON_RADIUS + UAV_RADIUS + MARGIN


def actor(mode, elapsed):
    """Ideal pedestrian track (x, y, vy). Does not come from MARSIM."""
    if mode == 'empty':
        return None
    if mode not in ('cross', 'blocked'):
        raise ValueError(mode)
    finish = 6.80 if mode == 'cross' else 5.50
    y = min(finish, 4.20 + .55 * elapsed)
    return (CROSS_X, y, .55 if y < finish else 0.)


def conflict(track):
    """Check the pedestrian's swept interval against the next straight leg."""
    if track is None:
        return False
    x, y, vy = track
    if not all(map(isfinite, track)):
        return True
    if x < HOLD[0] - RELEASE or x > END[0] + RELEASE:
        return False
    a, b = sorted((y, y + 4.0 * vy))
    return a <= HOLD[1] + RELEASE and b >= HOLD[1] - RELEASE


class Trial:
    def __init__(self, mode):
        self.mode = mode
        self.phase = 'READY'
        self.started = self.clear_since = self.arrived = None
        self.min_gap = float('inf')
        self.last = None
        self.last_scan = None
        self.clear_count = 0
        self.seen = False

    def assess(self, t, observation):
        """Use distinct fresh scans, never the control-loop iteration count."""
        stamp, state, track = observation or (-10., 'missing', None)
        if stamp <= self.started or not -.05 <= t-stamp <= .60:
            self.clear_since = None
            self.clear_count = 0
            return
        if state == 'track' and track is not None:
            self.seen = True
        if state == 'track' and track is not None and conflict(track):
            self.phase = 'YIELD'
            self.clear_since = None
            self.clear_count = 0
        elif ((state == 'empty' and not self.seen and track is None)
              or (state == 'track' and track is not None)):
            if self.last_scan is None or stamp > self.last_scan:
                if self.clear_since is None or stamp-self.last_scan > .60:
                    self.clear_since, self.clear_count = stamp, 0
                self.clear_count += 1
                if self.clear_count >= 3 and stamp-self.clear_since >= .50:
                    self.phase = 'PASS'
        else:
            self.clear_since = None
            self.clear_count = 0
        self.last_scan = stamp

    def step(self, t, position, speed, observation=None):
        """Return a new goal only on transitions. Terminal failures raise."""
        if not all(map(isfinite, (t, *position, speed))):
            raise ValueError('invalid odometry')
        if self.last is not None and not 0 < t - self.last <= .25:
            raise ValueError('odometry gap or clock reset: dt=%.6f s' % (t - self.last))
        self.last = t
        if t > 90:
            raise RuntimeError('trial timed out')
        if self.phase == 'READY':
            if dist(position, SPAWN) > .20 or speed > .10:
                raise RuntimeError('expected a fresh indoor simulation at spawn')
            self.phase = 'TURN'
            return TURN, None
        if self.phase == 'TURN' and dist(position, TURN) <= .15 and speed <= .12:
            self.phase = 'APPROACH'
            return HOLD, None
        if self.phase == 'APPROACH' and dist(position, HOLD) <= .15 and speed <= .12:
            self.started = t
            self.phase = 'CHECK'
        if self.started is None:
            return None, None

        sensed = self.mode == 'lidar'
        if sensed:
            person = observation[2] if observation and -.05 <= t-observation[0] <= .60 else None
        else:
            person = actor(self.mode, t - self.started)
        if person is not None:
            gap = hypot(position[0] - person[0], position[1] - person[1]) - UAV_RADIUS - PERSON_RADIUS
            self.min_gap = min(self.min_gap, gap)
            if gap < MARGIN:
                raise RuntimeError('sampled horizontal clearance below experimental margin')
        if self.phase in ('CHECK', 'YIELD'):
            if dist(position, HOLD) > .30:
                raise RuntimeError('drift while holding')
            if sensed:
                self.assess(t, observation)
                if t-self.started > 12:
                    if (observation and observation[1]=='track' and person is not None
                            and conflict(person) and self.phase=='YIELD'):
                        raise RuntimeError('crossing remains blocked')
                    raise RuntimeError('no sustained clear observation')
                if self.phase == 'PASS':
                    return END, person
            elif conflict(person):
                self.phase = 'YIELD'
                self.clear_since = None
                if t - self.started > 12:
                    raise RuntimeError('crossing remains blocked')
            else:
                if self.clear_since is None:
                    self.clear_since = t
                if self.mode == 'empty' or t - self.clear_since >= .5:
                    self.phase = 'PASS'
                    return END, person
        elif self.phase == 'PASS':
            if dist(position, END) <= .20 and speed <= .12:
                if self.arrived is None:
                    self.arrived = t
                if t - self.arrived >= 1.:
                    self.phase = 'DONE'
            else:
                self.arrived = None
        return None, person
