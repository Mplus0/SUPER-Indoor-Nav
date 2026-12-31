"""Run from any directory with Python 3.8+ and PyYAML. No ROS required."""
import importlib.util
import math
from pathlib import Path
import sys
from types import SimpleNamespace as Obj
import unittest
from unittest.mock import patch

import yaml

PKG = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PKG/'src'))
from indoor_outdoor_demo.mission import Mission, check_graph

CFG = yaml.safe_load((PKG/'config/entry.yaml').read_text())
LOBBY = (-16., 3.48, 1.35)
START = CFG['spawn']
PUB = {'/planning/pos_cmd': ['/fsm_node']}
SUB = {'/goal': ['/fsm_node'], '/planning/pos_cmd': ['/perfect_drone']}


class TestEntry(unittest.TestCase):
    def setUp(self):
        self.m = Mission(CFG)
        self.time = 100.

    def step(self, pos, speed=0., dt=.1):
        self.time += dt
        return self.m.tick(self.time, self.time, pos, speed)

    def arrive(self):
        action = self.step(START)
        pos = START
        for n, target in enumerate(self.m.goals, 1):
            self.assertEqual(action, ('send', {'index': n, 'goal': target}))
            for i in range(1, 21):
                p = [a+(b-a)*i/20 for a,b in zip(pos, target)]
                result = self.step(p, 1., .2)
                if result:
                    action = result
            pos = target
        self.assertEqual(self.m.state, 'entry')

    def release(self):
        self.arrive()
        actions = [self.step(LOBBY) for _ in range(13)]
        self.assertEqual([a[0] for a in actions if a], ['release'])

    def test_handoff(self):
        self.release()
        self.m.observe_goal('/zhiyi_explore','world',self.time+.01,(-16.,5.,1.35))
        self.assertIsNone(self.step(LOBBY))
        self.assertIsNone(self.step((-16.,3.34,1.35)))
        self.assertEqual(self.step((-16.,3.63,1.35))[0], 'response_observed')
        self.assertIsNone(self.step(LOBBY))

    def test_stability_resets_on_motion_or_position_error(self):
        self.arrive()
        for pos, speed in [(LOBBY,.09), ((-16.,3.73,1.35),0.)]:
            for _ in range(7):
                self.assertIsNone(self.step(LOBBY))
            self.assertIsNone(self.step(pos, speed))
        self.assertEqual(self.m.state, 'entry')

    def test_duplicate_samples_do_not_advance(self):
        self.arrive()
        self.step(LOBBY)
        for _ in range(20):
            self.assertIsNone(self.step(LOBBY, dt=0.))

    def test_wrong_spawn(self):
        with self.assertRaises(RuntimeError):
            self.step(LOBBY)

    def test_odometry_jump(self):
        self.step(START)
        with self.assertRaises(RuntimeError):
            self.step(LOBBY)

    def test_bad_timestamps(self):
        self.step(START)
        for now, stamp in [(101.,100.), (100.,102.), (100.,100.), (101.,101.)]:
            with self.assertRaises(RuntimeError):
                self.m.tick(now, stamp, START, 0.)

    def test_leg_timeout(self):
        self.step(START)
        with self.assertRaisesRegex(RuntimeError, 'Timed out'):
            for _ in range(60):
                self.step(START, dt=.5)

    def test_no_explorer(self):
        self.release()
        with self.assertRaisesRegex(RuntimeError, 'No confirmed'):
            for _ in range(245):
                self.step(LOBBY, dt=.5)

    def test_other_sources_or_old_events(self):
        self.release()
        for source, frame, stamp in [('/rviz','world',self.time+.1),
                                     ('/zhiyi_explore','map',self.time+.1),
                                     ('/zhiyi_explore','world',100)]:
            with self.assertRaises(RuntimeError):
                self.m.observe_goal(source, frame, stamp, LOBBY)
        self.assertIsNone(self.m.first)

    def test_invalid_settings(self):
        for key, bad in [('arrival_m',.31),('settle_s',.3),('step_m',0),
                         ('spawn',[1,2,math.nan]),('anchors',[[1,2,3]])]:
            with self.assertRaises(ValueError):
                Mission(dict(CFG, **{key:bad}))

    def test_fused_entry(self):
        subs = {**SUB, '/planning/pos_cmd': ['/lio_sensors']}
        pubs = {**PUB, '/lidar_slam/odom': ['/gps_handoff/localizer'],
                '/cloud_registered': ['/gps_handoff/localizer']}
        self.assertEqual(check_graph(pubs, subs, []), set())
        pubs['/lidar_slam/odom'].append('/perfect_drone')
        with self.assertRaises(RuntimeError):
            check_graph(pubs, subs, [])

    def test_graph_conflicts(self):
        check_graph(PUB, SUB, [])
        for pubs, subs in [({**PUB, '/goal':['/other']}, SUB),
                           ({'/planning/pos_cmd':['/fsm_node','/other']},SUB),
                           (PUB,{}), (PUB,{**SUB,'/debug/ground_truth':['/reader']})]:
            with self.assertRaises(RuntimeError):
                check_graph(pubs, subs, [])


def pose():
    return Obj(header=Obj(), pose=Obj(position=Obj(), orientation=Obj()))


class TestAdapter(unittest.TestCase):
    """Exercise the actual ROS adapter against a fake master and synthetic odometry."""
    def simulate(self, execute, recorder_first=False):
        events, goals, subs = [], [], {}
        publishers = dict(PUB)
        clock = [123.]
        here = list(START)
        origin = Obj(x=0.,y=0.,z=0.)

        def stamp():
            t = clock[0]
            return Obj(to_sec=lambda:t)

        def odom():
            position = Obj(x=here[0],y=here[1],z=here[2])
            return Obj(header=Obj(stamp=stamp(), frame_id='world'),
                       pose=Obj(pose=Obj(position=position)),
                       twist=Obj(twist=Obj(linear=origin)))

        def subscribe(topic, _, callback, **kwargs):
            subs[topic] = callback
            if topic.endswith('odom'):
                callback(odom())
            return Obj(unregister=lambda:subs.pop(topic))

        def advertise(topic, *args, **kwargs):
            publishers[topic] = ['/plaza_entry']
            return Obj(unregister=lambda:publishers.pop(topic), publish=goals.append,
                       get_num_connections=lambda:1)

        def sleep(dt):
            clock[0] += dt
            if clock[0] > 200:
                raise AssertionError('Unexpected loop')
            if '/goal' in subs and '/goal' not in publishers:
                publishers['/goal'] = ['/zhiyi_explore']
                msg = pose()
                msg.header.frame_id, msg.header.stamp = 'world', stamp()
                msg._connection_header = {'callerid':'/zhiyi_explore'}
                msg.pose.position = Obj(x=-16.,y=5.,z=1.35)
                subs['/goal'](msg)
                goals.append(msg)
            if goals:
                t = goals[-1].pose.position
                for i, v in enumerate((t.x,t.y,t.z)):
                    here[i] += max(-dt,min(dt,v-here[i]))
            subs['/lidar_slam/odom'](odom())

        ros = Obj(get_name=lambda:'/plaza_entry', resolve_name=lambda n:n,
                  get_time=lambda:clock[0], Time=Obj(now=stamp), is_shutdown=lambda:False,
                  wait_for_message=lambda *a,**k:odom(), Publisher=advertise, Subscriber=subscribe)
        modules = {'rospy':ros, 'rosgraph':Obj(Master=lambda n:Obj(
            getSystemState=lambda:(publishers,SUB,{}))), 'geometry_msgs.msg':Obj(PoseStamped=pose),
            'nav_msgs.msg':Obj(Odometry=object), 'std_msgs.msg':Obj(String=str)}
        with patch.dict(sys.modules, modules):
            spec = importlib.util.spec_from_file_location('entry_node', PKG/'scripts/entry_node.py')
            node = importlib.util.module_from_spec(spec)
            spec.loader.exec_module(node)
        node.time = Obj(monotonic=lambda:clock[0],sleep=sleep)
        node.profile = lambda cfg:{}
        def peers():
            if recorder_first and clock[0] < 123.4:
                self.assertFalse(goals, 'Must wait for planner even if recorder connected')
                return {'/record_123'}
            return {'/fsm_node','/record_123'}
        node.goal_connected = peers
        node.run(dict(CFG,execute=execute), lambda name,**data:events.append(name))
        return events,goals,publishers

    def test_recorder_connects_before_planner(self):
        events,goals,_ = self.simulate(True, recorder_first=True)
        self.assertIn('goal_connected', events)
        self.assertGreaterEqual(goals[0].header.stamp.to_sec(),123.4)
        self.assertEqual(len(goals),11)

    def test_readonly(self):
        events, goals, pubs = self.simulate(False)
        self.assertEqual(events,['configuration','preflight_ok'])
        self.assertFalse(goals)
        self.assertNotIn('/goal',pubs)

    def test_released_before_exploration(self):
        events, goals, pubs = self.simulate(True)
        self.assertEqual(events[-3:],['handover_ready','exploration_goal','response_observed'])
        self.assertEqual(pubs['/goal'],['/zhiyi_explore'])
        self.assertEqual(len(goals),11)
        for msg in goals[:-1]:
            self.assertEqual(msg.header.frame_id,'world')
            self.assertAlmostEqual(msg.pose.orientation.z,math.sqrt(.5))


if __name__ == '__main__':
    unittest.main(verbosity=2)
