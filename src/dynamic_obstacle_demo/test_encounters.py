"""Regressions for reactive simulation and occluded departures."""
import unittest
import numpy as np
from encounters import (positions,notice,REACTIVE,DELAY,partition,WALL_X,wall_distance)
from headon import people,speed_bound
from turn_gate import TurnGate,view_clear
from predict import Predictor
from test_spatial import arc
from evaluate_headon import screen


class TestReactions(unittest.TestCase):
    def test_distance_and_partition(self):
        self.assertFalse(notice('keep',(-15.,5.,1.),(-9.5,5.55)))
        self.assertTrue(notice('keep',(-13.,5.,1.),(-9.5,5.55)))
        center=(-13.35,4.48)
        self.assertFalse(notice('corner_cross',(-16.,3.48,1.),center))
        self.assertTrue(notice('corner_cross',(-16.,5.55,1.),center))

    def test_delay_and_direction(self):
        for mode in REACTIVE:
            np.testing.assert_allclose(people(mode,1.+DELAY,1.),people(mode,1.+DELAY))
        def xy(mode,u):
            return positions(mode,u+DELAY,0.)[0]
        self.assertGreater(xy('yield_left',1)[1],5.55)
        self.assertLess(xy('yield_right',1)[1],5.55)
        self.assertGreater(xy('backstep',1)[0],xy('backstep',0)[0])
        np.testing.assert_allclose(xy('freeze',1),xy('freeze',5))
        np.testing.assert_allclose(xy('restart',1),xy('restart',.5))
        self.assertLess(xy('restart',3)[0],xy('restart',1)[0])
        self.assertGreater(xy('hesitate',.85)[1],xy('hesitate',2)[1])
        self.assertLess(xy('corner_retreat',3)[1],xy('corner_retreat',1)[1])

    def test_speed_envelope_and_separation(self):
        for mode in REACTIVE:
            path=np.array([people(mode,t,.8) for t in np.arange(0,16,.025)])
            for j in range(path.shape[1]):
                self.assertLessEqual(np.linalg.norm(np.diff(path[:,j],axis=0),axis=1).max()/.025,speed_bound(mode,j)+1e-6)
                for other in range(j):
                    self.assertGreater(np.linalg.norm(path[:,j]-path[:,other],axis=1).min(),.6)

    def test_screen_clips_nearest_only(self):
        a=np.array([[-12.,4.,1.],[-15.,4.,1.],[-12.,8.,1.],[-12.,4.,9.]])
        before=a.copy()
        self.assertEqual(partition(a,(-16.,4.,1.)),1)
        self.assertEqual(a[0,0],WALL_X)
        np.testing.assert_array_equal(a[1:],before[1:])
        np.testing.assert_allclose(wall_distance(a[:2]),[0,.25])

    def test_planning_margin_is_separate_from_real_wall(self):
        from turn_gate import padded_tip,EXIT
        cloud=padded_tip()
        self.assertGreater(np.max(wall_distance(cloud)),.22)
        self.assertGreater(np.linalg.norm(cloud-EXIT,axis=1).min(),.7)

    def test_transient_mask_does_not_modify_safety_cloud(self):
        from turn_gate import static_mask
        a=np.array([[-13.65,5.5,1.],[-13.35,5.5,2.],[-14.75,4.6,1.],[-12.,5.5,1.]])
        original=a.copy()
        keep=static_mask(a,[(-13.35,5.5,0.)])
        self.assertEqual(keep.tolist(),[False,True,True,True])
        np.testing.assert_array_equal(a,original)
        self.assertFalse(view_clear(np.array([-16.,5.5,1.35]),a))

    def test_explicit_free_beams(self):
        eye=np.array([-16.,5.5,1.35])
        free=np.array([[-10.7,y,z] for y in (4.9,5.5,6.1) for z in (1.,1.5)])
        self.assertTrue(view_clear(eye,free))
        for bad in [free[:4],free[:0],np.vstack((free,[-13.4,5.4,1.35])),free*np.nan]:
            self.assertFalse(view_clear(eye,bad))

    def test_wait_resets_on_gaps_or_obstruction(self):
        gate=TurnGate()
        for t in (0.,.3,.6,1.4,1.7,2.):
            self.assertFalse(gate.ready(t,True))
        self.assertFalse(gate.ready(2.3,False))
        for t in (2.6,2.9,3.2,3.5):
            self.assertFalse(gate.ready(t,True))
        self.assertTrue(gate.ready(3.8,True))

    def test_occlusion_not_measured_track(self):
        p=Predictor(True)
        p.step(.1,arc(-10,5.55))
        p.step(.3,arc(-10.1,5.55))
        empty=np.empty((0,3))
        tracks=p.step(.5,empty)
        self.assertFalse(tracks)
        self.assertTrue(len(p.planning_points(.5,tracks,'responsive')))
        self.assertFalse(len(p.planning_points(1.2,p.step(1.2,empty),'responsive')))

    def test_short_sidestep_preserves_old_lane_and_restart_space(self):
        p=Predictor(True)
        for i in range(5):
            t=i*.2
            tracks=p.step(t,arc(-10,5.55+.12*i))
            extra=p.planning_points(t,tracks,'responsive')
            self.assertLess(extra[:,1].min(),4.05)
            self.assertLess(extra[:,0].min(),-11.6)
        p.planning_points(2.,p.step(2.,np.empty((0,3))),'responsive')
        p.planning_points(3.,p.step(3.,arc(-12,4.5)),'responsive')
        self.assertAlmostEqual(p.first_lane[1],4.5,places=3)

    def test_hold_not_arrival(self):
        data=dict(case='corner_block',held=True,arrived=False,goals=[[]],positive_clearance_bound=True,
            sample_contacts=0,scan_pairs=2,tracking_messages=5,position_plans=10,
            lidar=[dict(frames=1)],occ=[dict(frames=1)],hidden_frames=4,wait_s=11.,
            watch_drift_m=.05,watch_max_speed=.11)
        self.assertFalse(screen(data))
        data['goals'].append([])
        self.assertTrue(screen(data))
        data['case']='corner_cross'
        self.assertTrue(screen(data))
