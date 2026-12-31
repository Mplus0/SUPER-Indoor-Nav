"""Deterministic task control tests. No ROS master or simulator required."""
from pathlib import Path
from unittest import TestCase
from unittest.mock import Mock

import numpy as np

from src.nav_targets import Pose
from src.duplex_route.planner import NoRoute
from src.duplex_route.task import Task

HOME = Pose(0.,0.,1.35,0.)
A = Pose(2.,0.,1.35,1.)
B = Pose(0.,3.,1.35,-1.)


class TaskTests(TestCase):
    def setUp(self):
        self.grid = Mock(path=Path('grid.npz'),digest='test',mode='stairs')
        self.grid.plan.side_effect = lambda start,end,blocked: np.array([start,end])
        self.sent = []
        self.points = np.array([[.5,0.,1.35]])
        self.nav = Task(self.grid,self.sent.append,lambda:self.points,stall=1,retries=1)
        self.addCleanup(self.nav.worker.shutdown)
        self.nav.tick(0.,HOME,0.)

    def start(self):
        self.nav.command('navigate',A)
        self.nav.job.result(timeout=1)
        self.nav.tick(.1,HOME,0.)
        self.assertEqual(self.sent,[A])
        self.assertEqual(len(self.nav.status()["planning_ms"]),1)

    def test_arrival_requires_continuous_stable_odom(self):
        self.start()
        for t in (.4,.8,1.5,1.9,2.3):
            self.nav.tick(t,A,0.)
        self.assertEqual(self.nav.state,'flying')
        self.nav.tick(2.6,A,0.)
        self.assertEqual(self.nav.state,'arrived')
        self.nav.command('navigate',B)
        self.nav.job.result(timeout=1)
        self.nav.tick(2.7,A,0.)
        self.grid.plan.assert_called_with((2.,0.,1.35),(0.,3.,1.35),None)
        self.assertEqual(self.sent[-1],B)

    def test_pause_resume_uses_actual_pose(self):
        self.start()
        self.nav.tick(.2,Pose(.5,0.,1.35,0.),.8)
        self.nav.command('pause')
        stop=self.sent[-1]
        self.assertLess(stop.x,A.x)
        self.nav.tick(.4,stop,.2)
        self.assertEqual(self.nav.state,'pausing')
        self.nav.tick(.6,stop,0.)
        self.nav.tick(1.,stop,0.)
        self.nav.tick(1.2,stop,0.)
        self.assertEqual(self.nav.state,'paused')
        self.nav.command('resume')
        self.nav.job.result(timeout=1)
        self.nav.tick(1.3,stop,0.)
        self.grid.plan.assert_called_with((stop.x,0.,1.35),(2.,0.,1.35),None)

    def test_change_and_cancel_do_not_dispatch_old_path(self):
        self.start()
        with self.assertRaises(ValueError):
            self.nav.command('navigate',B)
        self.nav.command('change_goal',B)
        hold=self.sent[-1]
        self.nav.tick(.2,hold,0.)
        self.nav.tick(.6,hold,0.)
        self.nav.tick(.8,hold,0.)
        self.nav.job.result(timeout=1)
        self.nav.tick(.9,hold,0.)
        self.assertEqual(self.sent[-1],B)
        self.assertEqual(self.nav.task_id,2)
        self.nav.command('cancel')
        for t in (1.,1.4,1.6,15.):
            self.nav.tick(t,self.sent[-1],0.)
        self.assertEqual(self.nav.state,'cancelled')
        self.assertEqual(len(self.sent),4)
        with self.assertRaises(ValueError):
            self.nav.command('resume')

    def test_cancel_before_first_leg(self):
        self.nav.command('navigate',A)
        self.nav.command('cancel')
        self.nav.tick(.1,HOME,0.)
        self.nav.tick(.5,HOME,0.)
        self.nav.tick(.8,HOME,0.)
        self.assertEqual(self.nav.state,'cancelled')
        self.assertEqual(self.sent,[])

    def test_stall_replans_then_stops(self):
        self.start()
        self.nav.tick(1.2,HOME,0.)
        self.assertEqual(self.nav.state,'recovering')
        for t in (1.3,1.65,1.95):
            self.nav.tick(t,self.sent[-1],0.)
        self.nav.job.result(timeout=1)
        self.assertIs(self.grid.plan.call_args.args[2],self.points)
        self.nav.tick(2.,self.sent[-1],0.)
        self.assertEqual(self.sent[-1],A)
        self.assertEqual(self.nav.replans,1)
        self.nav.tick(3.1,HOME,0.)
        for t in (3.2,3.5,3.8):
            self.nav.tick(t,self.sent[-1],0.)
        self.assertEqual(self.nav.state,'failed')
        self.assertEqual(self.grid.plan.call_count,2)

    def test_rejected_goal_keeps_current_task(self):
        self.start()
        self.grid.endpoint.side_effect=NoRoute('occupied')
        with self.assertRaises(NoRoute):
            self.nav.command('change_goal',B)
        self.assertEqual(self.nav.target,A)
        self.assertEqual(self.nav.state,'flying')
        self.assertEqual(self.sent,[A])
        self.assertEqual(len(self.nav.status()["planning_ms"]),1)

    def test_rolling_checks_speed_and_chord_and_preserves_final_hold(self):
        start=Pose(-12.48,2.55,1.35,0.)
        goal=Pose(-12.48,-1.17,3.222,0.)
        mid=Pose(-12.48,.69,2.286,0.)
        moving=Pose(-12.48,1.15,2.05,0.)
        self.grid.plan.side_effect=lambda *_: np.array([
            [start.x,start.y,start.z],[mid.x,mid.y,mid.z],[goal.x,goal.y,goal.z]])
        self.nav.tick(.05,start,0.)
        self.nav.command('navigate',goal)
        self.nav.job.result(timeout=1)
        self.nav.tick(.1,start,0.)
        self.assertEqual(self.nav.status()['mode'],'stairs')
        self.nav.tick(.2,moving,1.,.85)
        self.grid.can_roll.assert_not_called()
        self.grid.can_roll.return_value=False
        self.nav.tick(.3,moving,1.,.45)
        self.assertEqual(len(self.sent),1)
        self.grid.can_roll.return_value=True
        self.nav.tick(.4,moving,1.,.45)
        self.assertEqual(self.sent[-1],goal)
        self.nav.tick(.5,goal,.5)
        self.assertEqual(self.nav.state,'flying')
        for stamp in (.6,1.,1.4,1.7):
            self.nav.tick(stamp,goal,0.)
        self.assertEqual(self.nav.state,'arrived')
