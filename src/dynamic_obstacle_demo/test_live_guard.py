import unittest
import numpy as np
from live_guard import Gate, risk, corridor_target, WEST_TURN
from headon import people, YIELD_CASES


class GateTests(unittest.TestCase):
    def setUp(self):
        self.g = Gate()
        self.paused = dict(task_id=7, state='paused', speed_mps=0.)
        self.g.accepted('pause',7,dict(task_id=7,state='pausing'))

    def step(self,i,blocked=False,valid=True):
        return self.g.decide(self.paused,i*.1,blocked,valid)

    def test_reacquire(self):
        for i in range(14):
            self.assertIsNone(self.step(i))
        self.assertIsNone(self.step(14,True))
        for i in range(15,29):
            self.assertIsNone(self.step(i))
        self.assertEqual(self.step(29),'resume')

    def test_gap_and_dropout(self):
        for i in range(14):
            self.assertIsNone(self.step(i))
        self.assertIsNone(self.step(19))
        for i in range(20,33):
            self.assertIsNone(self.step(i))
        self.assertIsNone(self.step(33,valid=False))
        self.assertIsNone(self.step(34))

    def test_manual_pause(self):
        self.g=Gate()
        for i in range(40):
            self.assertIsNone(self.step(i))

    def test_replacement(self):
        self.paused.update(task_id=8)
        for i in range(40):
            self.assertIsNone(self.step(i))

    def test_no_early_resume(self):
        self.paused.update(state='pausing')
        for i in range(20):
            self.assertIsNone(self.step(i))
        self.paused.update(state='paused',speed_mps=.10)
        for i in range(20,40):
            self.assertIsNone(self.step(i))

    def test_stale_or_blocked(self):
        self.paused.update(state='flying')
        self.assertEqual(self.step(0,valid=False),'pause')
        self.assertEqual(self.step(1,True),'pause')
        self.assertIsNone(self.step(2))

    def test_predicted_crossing(self):
        cloud=np.tile([-8.,5.5,0.],(1100,1))
        def check(tracks,vy):
            return risk(cloud,(-14,5.5,1.35),(-8,5.5,1.35),1.,tracks,vy)[:2]
        self.assertEqual(check([],[]),(False,True))
        self.assertEqual(check([(-11.,4.1,0.)],[.7]),(True,True))
        cloud[:5]=[-11.,5.5,1.]
        self.assertEqual(check([],[]),(True,True))
        cloud[:]=0
        self.assertEqual(check([],[]),(False,False))

    def test_group_spacing(self):
        for mode in YIELD_CASES:
            for t in np.arange(0.,15.,.05):
                pos=np.array(people(mode,t))
                for i in range(1,len(pos)):
                    self.assertGreater(np.linalg.norm(pos[:i]-pos[i],axis=1).min(),.60)

    def test_hall_to_room_and_west_stair_handoff(self):
        status=dict(state='flying',target=dict(x=1.07,y=8.8,z=1.35),crossings=[])
        self.assertEqual(corridor_target(status,(-16,5.5,1.35)),(-6.31,5.5,1.35))
        self.assertIsNone(corridor_target(status,(-5,5.5,1.35)))
        status.update(target=dict(x=-7.44,y=4.74,z=5.094),crossings=['west_up'])
        self.assertEqual(corridor_target(status,(-9,5.5,1.35)),WEST_TURN)
        self.assertIsNone(corridor_target(status,(-13.18,5.5,1.35)))
        self.assertIsNone(corridor_target(status,(-12.48,3.15,1.35)))
        self.assertIsNone(corridor_target(status,(-9,5.5,5.094)))
        status['state']='cancelled'
        self.assertIsNone(corridor_target(status,(-9,5.5,1.35)))


class RejoinTests(unittest.TestCase):
    def test_blocked_diagonal_requires_two_observed_clear_legs(self):
        from live_guard import return_clear
        pose=(-14.,3.35,1.35)
        target=(-6.31,5.5,1.35)
        side=np.tile([-14.,7.3,1.35],(500,1))
        ahead=np.tile([-5.,5.5,1.35],(500,1))
        waiting=np.tile([-12.,3.64,1.35],(30,1))
        scan=np.vstack([side,ahead,waiting])
        self.assertTrue(risk(scan,pose,target,0.,[],[])[0])
        self.assertTrue(return_clear(scan,pose,target,5.5,[],[]))
        for obstacle in ([-14.,4.5,1.35],[-11.,5.5,1.35]):
            cloud=np.vstack([scan,np.tile(obstacle,(20,1))])
            self.assertFalse(return_clear(cloud,pose,target,5.5,[],[]))
        self.assertFalse(return_clear(np.vstack([ahead,ahead]),pose,target,5.5,[],[]))
        self.assertFalse(return_clear(scan,pose,target,5.5,[(-10.,5.5,-.6)],[0.]))
