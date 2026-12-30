from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock
import numpy as np
from live_guard import refuge
from hold_service import Holds


class WaitingPoint(unittest.TestCase):
    def setUp(self):
        self.task=NS(task_id=3,state='flying',pose=NS(x=-14.,y=5.5,z=1.35,yaw=0.),
                     speed=0.,stamp=10.,target=object(),command=Mock(),send=Mock(),
                     grid=NS(endpoint=lambda p:(0,),clearance=np.array([.7])))
        self.gate=Holds()
        self.req=NS(action='pause',task_id=3,scan_stamp=10.,hold_y=3.38)
        self.gate.command(self.task,self.req,10.)
        self.task.state='paused'
        self.req.action='aside'

    def test_one_goal_unchanged(self):
        goal=self.task.target
        self.gate.command(self.task,self.req,10.1)
        self.task.send.assert_called_once_with((-14.,3.38,1.35),0.)
        self.assertIs(self.task.target,goal)
        self.assertEqual(self.task.state,'pausing')
        self.assertEqual(self.task.task_id,3)
        self.req.action='resume'
        with self.assertRaises(ValueError):
            self.gate.command(self.task,self.req,10.2)
        self.task.state='paused'
        self.gate.command(self.task,self.req,10.2)
        self.task.command.assert_called_with('resume')
        self.assertIsNone(self.gate.owner)

    def test_wrong_task(self):
        self.task.task_id=4
        with self.assertRaises(ValueError):
            self.gate.command(self.task,self.req,10.)
        self.task.send.assert_not_called()

    def test_stale_scan(self):
        self.req.scan_stamp=9.
        with self.assertRaises(ValueError):
            self.gate.command(self.task,self.req,10.)

    def test_unknown_segment(self):
        self.task.grid.clearance[0]=.3
        with self.assertRaises(ValueError):
            self.gate.command(self.task,self.req,10.)
        self.task.send.assert_not_called()

    def test_swept_volume(self):
        cloud=np.tile([-14.,2.4,1.35],(30,1))
        def choose(v):
            return refuge(cloud,(-14.,5.55,1.35),[(-11.,y,v) for y in (4.48,5.55,6.55)],3.)
        self.assertAlmostEqual(choose(-.55),3.38)
        self.assertIsNone(choose(0.))
        cloud[0]=[-14.,4.55,1.35]
        self.assertIsNone(choose(-.55))
