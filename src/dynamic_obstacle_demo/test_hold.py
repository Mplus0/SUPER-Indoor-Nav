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

    def test_time_to_buffer(self):
        from live_guard import retreat_needed
        pose=(-14.,5.5,1.35)
        tracks=[(-11.,5.5,-.55),(-11.,4.48,-.55)]
        self.assertTrue(retreat_needed(pose,tracks,[0.,.01]))
        self.assertFalse(retreat_needed(pose,tracks,[0.,-.2]))
        self.assertFalse(retreat_needed(pose,tracks,[]))
        self.assertFalse(retreat_needed(pose,[(-10.,5.5,-.45)],[0.]))
        self.assertFalse(retreat_needed(pose,[(-11.,5.5,.55)],[0.]))

    def test_diagonal_visibility_and_body_clearance(self):
        from live_guard import retreat_clear
        pose=(-14.,5.5,1.35)
        cloud=np.tile([-14.7,2.45,1.35],(20,1))
        self.assertTrue(retreat_clear(cloud,pose,3.38))
        # Same rays hitting a distant wall still cross the destination plane.
        far=np.asarray(pose)+4*(cloud-pose)
        self.assertTrue(retreat_clear(far,pose,3.38))
        self.assertFalse(retreat_clear(far+[4.,0.,0.],pose,3.38))
        self.assertFalse(retreat_clear(cloud[:9],pose,3.38))
        for obstacle in ([-15.,3.6,1.35],[-14.25,4.5,2.1]):
            self.assertFalse(retreat_clear(np.vstack([cloud,obstacle]),pose,3.38))
        self.assertFalse(retreat_clear(cloud,(-17.,5.5,1.35),3.38))

    def test_backstep_is_stopped_only_and_map_checked(self):
        self.req.action='aside_back'
        self.task.state='pausing'
        with self.assertRaises(ValueError):
            self.gate.command(self.task,self.req,10.)
        self.task.state='paused'
        self.task.grid.endpoint=lambda p:(int(p[0]<-14.2),)
        self.task.grid.clearance=np.array([.7,.42])
        with self.assertRaises(ValueError):
            self.gate.command(self.task,self.req,10.)
        self.task.send.assert_not_called()
        self.task.grid.clearance[1]=.7
        goal=self.task.target
        self.gate.command(self.task,self.req,10.)
        self.task.send.assert_called_once_with((-14.5,3.38,1.35),0.)
        self.assertEqual(self.gate.phase,'aside_back')
        self.assertIs(self.task.target,goal)

    def test_sensitivity_preserves_recorded_flight(self):
        from timing_sensitivity import bounds
        from pathlib import Path
        import tempfile
        with tempfile.TemporaryDirectory() as directory:
            folder=Path(directory)
            (folder/'trial.json').write_text(
                '{"case":"center3","trigger":0,"status":[{"state":"arrived"}]}')
            csv='0,-12,5.55,1.35\n0.1,-12,5.55,1.35\n'
            (folder/'odom.csv').write_text(csv)
            a,b=bounds(folder,(0.,.4))
            self.assertAlmostEqual(a['lower_m']-b['lower_m'],.22)
            self.assertEqual((folder/'odom.csv').read_text(),csv)
            with self.assertRaises(ValueError):
                bounds(folder,(-.1,))
            (folder/'odom.csv').write_text(csv.replace('0.1,','0.4,'))
            with self.assertRaises(ValueError):
                bounds(folder)

    def test_variable_walker(self):
        from headon import people, speed_bound
        track=np.array([people('surge3',t) for t in np.arange(0.,10.,.01)])
        speeds=-np.diff(track[:,:,0],axis=0)/.01
        np.testing.assert_allclose(speeds.max(axis=0),[.55,.70,.55])
        for j in range(3):
            self.assertLessEqual(speeds[:,j].max(),speed_bound('surge3',j)+1e-10)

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
        self.req.hold_y=0.
        self.gate.command(self.task,self.req,10.2)
        self.task.command.assert_called_with('resume')
        self.assertIsNone(self.gate.owner)
        self.assertEqual(self.gate.phase,'resuming')

    def test_screen_guidance_uses_both_map_and_scan(self):
        from live_guard import corner_lane
        pose=(-15.7,6.05,1.35)
        screen=np.array([[-14.75,y,z] for y in np.linspace(3.6,4.86,18)
                         for z in (.6,1.2,2.25)])
        end=(-8.,5.5,1.35)
        y=corner_lane(screen,pose,end)
        self.assertAlmostEqual(y,6.05)
        far_wall=np.array([[-14.75,7.17,z] for z in (.4,1.35,2.3)])
        self.assertAlmostEqual(corner_lane(np.vstack([screen,far_wall]),pose,end),y)
        self.assertIsNone(corner_lane(screen[screen[:,2]<1.8],pose,end))
        self.assertIsNone(corner_lane(np.vstack([screen,[-14.8,6.,1.4]]),pose,end))
        self.task.pose=NS(x=pose[0],y=pose[1],z=pose[2])
        self.task.target=NS(x=end[0],y=end[1],z=end[2])
        self.task.grid.clearance[0]=.3
        self.req.action='resume'
        self.req.hold_y=y
        with self.assertRaises(ValueError):
            self.gate.command(self.task,self.req,10.)
        self.assertEqual(self.task.state,'paused')
        self.task.grid.clearance[0]=.7
        self.task.replans=0
        self.task.worker=NS(submit=lambda f:f())
        from src.duplex_route.task import Task
        self.task.submit_plan=lambda f:Task.submit_plan(self.task,f)
        self.task.grid.plan=lambda a,b,c:np.array([a,b])
        self.gate.command(self.task,self.req,10.)
        self.assertEqual(self.task.state,'planning')
        np.testing.assert_allclose(self.task.job[0],[pose,(-14.05,6.05,1.35),end])

    def test_screen_guide_rejects_short_reverse_and_low_clearance_routes(self):
        from live_guard import corner_lane
        pose=(-15.7,6.05,1.35)
        screen=np.array([[-14.75,y,z] for y in np.linspace(3.6,4.86,18)
                         for z in (.6,1.2,2.25)])
        for dest in [(-17.,6.,1.35),(-14.,6.,1.35)]:
            self.assertIsNone(corner_lane(screen,pose,dest))
        # The overhead return is outside the body-height plane detector.
        ceiling=np.vstack([screen,[-14.4,6.05,2.10]])
        self.assertIsNone(corner_lane(ceiling,pose,(-8.,5.5,1.35)))

    def test_sparse_actor_log_fails(self):
        from audit_live import continuous_actors
        self.assertFalse(continuous_actors([[2.]],1.,2.))
        self.assertFalse(continuous_actors([[1.],[1.8],[2.]],1.,2.))
        self.assertFalse(continuous_actors([[1.],[1.3],[1.3],[1.6],[1.9]],1.,2.))
        self.assertTrue(continuous_actors([[1.2],[1.5],[1.8],[2.1]],1.,2.))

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

    def test_braking_can_redirect_but_not_resume(self):
        self.task.state='pausing'
        self.task.speed=.86
        self.gate.command(self.task,self.req,10.1)
        self.task.send.assert_called_once()
        self.req.action='resume'
        with self.assertRaises(ValueError):
            self.gate.command(self.task,self.req,10.2)

    def test_shared_navigation_manual_override(self):
        self.gate.owner=None
        for action in ('aside','resume'):
            self.req.action=action
            with self.assertRaises(ValueError):
                self.gate.command(self.task,self.req,10.1)

    def test_wall_and_short_occluded_return(self):
        from live_guard import risk
        points=np.tile([-8.,5.5,0.],(1200,1))
        def check():
            return risk(points,(-14.,5.5,1.35),(-8.,5.5,1.35),.3,[],[])[0]
        points[:50]=[-12.,4.60,1.2]
        self.assertTrue(check())
        points[:10,2]=2.4
        points[10:20,2]=.48
        self.assertFalse(check())
        points[:50,1]=4.82
        self.assertTrue(check())
        points[:50,1]=4.60
        points[51:65]=[-11.95,5.4,.88]
        self.assertTrue(check())

    def test_swept_volume(self):
        cloud=np.tile([-14.,2.4,1.35],(30,1))
        def choose(v):
            return refuge(cloud,(-14.,5.55,1.35),[(-11.,y,v) for y in (4.48,5.55,6.55)],3.)
        self.assertAlmostEqual(choose(-.55),3.38)
        self.assertIsNone(choose(0.))
        cloud[0]=[-14.,4.55,1.35]
        self.assertIsNone(choose(-.55))
