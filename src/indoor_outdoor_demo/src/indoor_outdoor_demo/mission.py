"""Deterministic logic independent of ROS. Times use the odometry clock."""
import math


def point(value):
    if len(value) != 3 or not all(type(x) in (float, int) and math.isfinite(x) for x in value):
        raise ValueError('Expected three finite coordinates')
    return tuple(value)


def check_graph(pubs, subs, allowed, required=None):
    sources = set(pubs.get('/goal', []))
    if sources - set(allowed) or (required and required not in sources):
        raise RuntimeError('Unexpected /goal publishers: ' + str(sorted(sources)))
    drones = set(subs.get('/planning/pos_cmd', [])) & {'/perfect_drone', '/lio_sensors'}
    if drones == {'/lio_sensors'}:
        odom = set(pubs.get('/lidar_slam/odom', []))
        if odom not in ({'/lio_world'}, {'/gps_handoff/localizer'}) or set(pubs.get('/cloud_registered', [])) != odom:
            raise RuntimeError('Inconsistent LIO source')
    if (set(pubs.get('/planning/pos_cmd', [])) != {'/fsm_node'}
            or '/fsm_node' not in subs.get('/goal', [])
            or len(drones) != 1):
        raise RuntimeError('SUPER / simulator graph mismatch')
    if subs.get('/debug/ground_truth'):
        raise RuntimeError('Ground truth must have no subscribers')
    return sources


def route(config):
    start = point(config['spawn'])
    points = []
    for anchor in config['anchors']:
        end = point(anchor)
        distance = math.dist(start, end)
        if not 0.85 <= distance <= 60:
            raise ValueError('Invalid route segment')
        count = math.ceil(distance / config['step_m'])
        for i in range(1, count + 1):
            points.append(tuple(a + (b-a)*i/count for a, b in zip(start, end)))
        points[-1] = end
        start = end
    if not points or math.dist(points[-1], (-16, 3.48, 1.35)) > 1e-6:
        raise ValueError('Module B requires the lobby START')
    return points


class Mission:
    def __init__(self, config):
        limits = {'step_m': (1.5, 6), 'via_tol_m': (.05, .5),
                  'arrival_m': (.01, .30), 'settle_mps': (0, .08),
                  'settle_s': (.6, 10), 'odom_timeout_s': (.05, 1),
                  'leg_timeout_s': (1, 300), 'handover_timeout_s': (1, 900),
                  'spawn_tol_m': (.01, .3), 'yaw': (-math.pi, math.pi)}
        for key, (low, high) in limits.items():
            if type(config[key]) not in (int, float) or not low <= config[key] <= high:
                raise ValueError('Invalid parameter ' + key)
        if not config['explorer'].startswith('/') or config['explorer'] == '/plaza_entry':
            raise ValueError('Invalid explorer name')
        self.cfg = config
        self.goals = route(config)
        self.index = -1
        self.previous = self.since = self.settled = None
        self.state = 'waiting'
        self.first = None

    def tick(self, now, stamp, pos, speed):
        """Return (action, data) only on a transition. Exceptions terminate the run."""
        if self.state == 'observed':
            return None
        c = self.cfg
        pos = point(pos)
        if not all(math.isfinite(v) for v in (now, stamp, speed)) or speed < 0:
            raise ValueError('Invalid telemetry')
        if not -.05 <= now-stamp <= c['odom_timeout_s']:
            raise RuntimeError('Stale or future odometry')
        if self.previous:
            last, old = self.previous
            dt = stamp - last
            if dt < 0 or dt > c['odom_timeout_s']:
                raise RuntimeError('Odometry clock discontinuity')
            if dt == 0:
                return None
            # Conservative jump detector for the team's 1 m/s simulation profile.
            if math.dist(old, pos) > .25 + 2.0*dt:
                raise RuntimeError('Odometry position jump')
        self.previous = stamp, pos
        if self.state == 'waiting':
            if math.dist(pos, c['spawn']) > c['spawn_tol_m'] or speed > c['settle_mps']:
                raise RuntimeError('Not stationary at duplex plaza spawn')
            self.state = 'entry'
            return self.advance(stamp)
        if self.state == 'monitor':
            if stamp-self.since > c['handover_timeout_s']:
                raise RuntimeError('No confirmed exploration response before timeout')
            if self.first:
                when, start, target = self.first
                progress = math.dist(start, target) - math.dist(pos, target)
                if stamp > when and progress >= .10:
                    self.state = 'observed'
                    return 'response_observed', {'progress_m': progress, 'goal': target}
            elif math.dist(pos, self.goals[-1]) > .30:
                raise RuntimeError('Moved out of lobby before exploration goal')
            return None
        if stamp-self.since > c['leg_timeout_s']:
            raise RuntimeError('Timed out on subgoal %d' % (self.index+1))
        error = math.dist(self.goals[self.index], pos)
        if self.index < len(self.goals)-1:
            if error <= c['via_tol_m']:
                return self.advance(stamp)
            return None
        if error > c['arrival_m'] or speed > c['settle_mps']:
            self.settled = None
        elif self.settled is None:
            self.settled = stamp
        elif stamp-self.settled >= c['settle_s']:
            self.state = 'monitor'
            self.since = stamp
            return 'release', {'error_m': error, 'stable_s': stamp-self.settled}
        return None

    def advance(self, stamp):
        self.since = stamp
        self.index += 1
        return 'send', {'index': self.index+1, 'goal': self.goals[self.index]}

    def observe_goal(self, source, frame, stamp, target):
        if self.state != 'monitor' or source != self.cfg['explorer'] or frame != 'world':
            raise RuntimeError('Unexpected goal source, state or frame')
        if not math.isfinite(stamp) or stamp <= self.since:
            raise RuntimeError('Old exploration goal')
        target = point(target)
        if self.first is not None:
            raise RuntimeError('First exploration goal superseded before observed progress')
        self.first = stamp, self.previous[1], target
