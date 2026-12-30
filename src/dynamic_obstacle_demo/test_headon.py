"""No ROS required: prediction geometry, polynomial order and scene regression tests."""
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory
import json
from types import SimpleNamespace
import numpy as np
from headon import people,sample_plan,RetryGoal,TargetWindow
from predict import Predictor,forecast,group_shell,LOOKAHEAD,RADIUS,GROUP_MARGIN
from evaluate_headon import clearance,screen
from lidar_scene import intersect
from stability import longest_stop,summarize


class HeadOn(unittest.TestCase):
    def test_approach_refresh_requires_previous_block_and_continuous_clear(self):
        w=TargetWindow()
        for t in [0.,.2,.4]:
            self.assertFalse(w.update(t,.8))
        self.assertFalse(w.update(.6,.42))
        self.assertFalse(w.update(.8,.7))
        self.assertFalse(w.update(1.,float('nan')))
        self.assertFalse(w.update(1.2,.7))
        self.assertFalse(w.update(1.8,.7))
        self.assertFalse(w.update(2.,.7))
        self.assertTrue(w.update(2.2,.7))
        self.assertFalse(w.update(2.4,.60))
        retry=RetryGoal()
        self.assertFalse(retry.ready(3.,2.5,.9,.05,True))
        self.assertFalse(retry.ready(3.1,2.,.9,.5,True))
        self.assertFalse(retry.ready(3.2,2.,.9,.05,False))
        self.assertTrue(retry.ready(3.3,2.,.9,.05,True))
        self.assertFalse(retry.ready(3.4,2.,.9,.05,True))
        self.assertFalse(retry.ready(5.,.3,0.,.05))
        self.assertFalse(retry.ready(7.,.3,0.,.05))

    def test_batch_counts_missing_and_too_close_trials(self):
        with TemporaryDirectory(dir=Path(__file__).resolve().parents[2]) as folder:
            path=Path(folder)/'two.csv'
            self.assertEqual(summarize(path)['status'],'INCOMPLETE')
            path.write_text('phase,elapsed_s,speed_m_s\nACTIVE,0,1\nDONE,1,0\n')
            gap=dict(pass_s=.5,min_sample_m=.501,linear_segment_lower_bound_m=.49)
            metrics=dict(case='two',arrived=True,duration_s=1,trigger_s=0,error_m=.07,
                         actors=[gap,gap],static=gap,sample_contacts=0,goals=[1,2],
                         screen_issues=[])
            path.with_suffix('.metrics.json').write_text(json.dumps(metrics))
            self.assertEqual(summarize(path)['status'],'REVIEW')
            gap.update(min_sample_m=.52,linear_segment_lower_bound_m=.51)
            path.with_suffix('.metrics.json').write_text(json.dumps(metrics))
            self.assertEqual(summarize(path)['status'],'OK')

    def test_stop_excludes_startup_and_goal_dwell(self):
        rows=[dict(elapsed_s=i*.1,speed_m_s=.2 if i in (5,10) else .01)
              for i in range(40)]
        self.assertAlmostEqual(longest_stop(rows,.3,1.2),.3)
        self.assertEqual(longest_stop(rows,.5,.5),0.)

    def test_individual_policy_is_original_union(self):
        tracks=[(-9.5,5.55,-.55),(-8.25,4.48,-.5)]
        np.testing.assert_allclose(Predictor().planning_points(1.,tracks,'individual'),
                                   np.vstack([forecast([t]) for t in tracks]))

    def test_retry_requires_stopped_near_goal_and_fresh_clear_map(self):
        retry=RetryGoal()
        for t in (0.,2.):
            self.assertFalse(retry.ready(t,1.8,.01,.1))
        self.assertFalse(retry.ready(3.,1.,.01,.1))
        self.assertFalse(retry.ready(4.,1.,.09,.1))
        self.assertFalse(retry.ready(5.,1.,.01,.1))
        self.assertFalse(retry.ready(6.,1.,.01,.7))
        self.assertTrue(retry.ready(6.1,1.,.01,.1))
        self.assertFalse(retry.ready(8.,1.,.01,.1))
        self.assertFalse(retry.ready(10.,1.,.01,.1))

    def test_arrival_with_contact_fails(self):
        r=dict(arrived=True,error_m=.07,sample_contacts=1,positive_clearance_bound=False,
               scan_pairs=1,tracking_messages=1,position_plans=3,actors=[],frames_with_detections=0,
               augmented_frames=0,lidar=[dict(frames=0)],occ=[dict(frames=0)])
        self.assertIn('contact or unresolved clearance',screen(r))
        r.update(sample_contacts=0,positive_clearance_bound=True)
        self.assertFalse(screen(r))

    def test_empty_and_staggered(self):
        self.assertEqual(people('clear',1.),[])
        self.assertEqual(people('one',-.01),[])
        self.assertEqual(people('one',2.)[0],(-10.6,5.55))
        self.assertEqual(len(people('three',0)),3)
        self.assertFalse(forecast([]).size)

    def test_pointcloud_velocity(self):
        tracker=Predictor()
        def arc(x,y):
            a=np.linspace(1.9,4.4,75)
            return np.column_stack((x+.30*np.cos(a),y+.3*np.sin(a),np.linspace(.45,1.45,75)))
        walls=arc(-10,7.5)
        self.assertEqual(tracker.step(0,walls),[])
        for t in (.2,.4,.6,.8):
            points=np.vstack([walls,arc(-10-.60*t,5.6),arc(-7-.43*t,4.8)])
            tracks=tracker.step(t,points)
        np.testing.assert_allclose(tracks,[(-10.48,5.6,-.6),(-7.344,4.8,-.43)],atol=.002)
        extension=forecast(tracks[:1])
        self.assertAlmostEqual(extension[:,0].min(),-10.48-.6*LOOKAHEAD-RADIUS)
        # A lost return may contribute to a guard, never to the measurements.
        observed=tracker.step(1.,arc(-10.60,5.6))
        self.assertEqual(len(observed),1)
        self.assertEqual(len(tracker.guards),2)
        np.testing.assert_allclose(tracker.guards[1],[-7.43,4.8,-.43],atol=.002)
        self.assertEqual(len(tracker.step(1.1,points)),2)
        self.assertEqual(len(tracker.guards),2)
        self.assertEqual(tracker.step(2.,walls),[])
        self.assertEqual(tracker.guards,[])

    def test_group_guards_gap_but_not_trailing_face(self):
        tracks=[(-9.5,5.55,-.55),(-8.25,4.48,-.5),(-7.,5.55,-.48)]
        for n in (2,3):
            a=group_shell(tracks[:n])
            np.testing.assert_allclose(a,group_shell(tracks[:n][::-1]))
            self.assertAlmostEqual(a[:,1].min(),4.48-GROUP_MARGIN)
            self.assertAlmostEqual(a[:,1].max(),5.55+GROUP_MARGIN)
            front=a[a[:,0]==a[:,0].min()]
            self.assertLess(np.diff(np.unique(front[:,1])).max(),.1)
            self.assertLess(np.diff(np.unique(front[:,2])).max(),.1)
            self.assertLess(front[0,0],-10.3)
            self.assertEqual(len(np.unique(a[a[:,0]==a[:,0].max(),1])),2)
            # The lead lane remains protected, but the second lane's guard
            # must leave space for the aircraft to finish turning.
            edge=np.array([[y,a[a[:,1]==y,0].min()] for y in np.unique(a[:,1])])
            self.assertLess(np.max(np.linalg.norm(np.diff(edge,axis=0),axis=1)),.10)
            low_edge=np.interp(4.48,edge[:,0],edge[:,1])
            self.assertGreater(low_edge,front[0,0]+.1)
            self.assertLess(low_edge,-8.25-.5*1.25)
            self.assertLess(front[0,0],group_shell(tracks[:n],3.)[:,0].min()-1.)

    def test_group_window_decreases_then_resets(self):
        p=Predictor()
        tracks=[(-9.5,5.55,-.55),(-8.25,4.48,-.5)]
        p.guards=tracks
        early=p.planning_points(1.,tracks)
        during=p.planning_points(1.4,tracks[:1])
        self.assertLess(early[:,0].min(),during[:,0].min())
        self.assertEqual(p.planning_points(2.,[]).size,0)
        np.testing.assert_allclose(p.planning_points(2.1,tracks[:1]),forecast(tracks[:1]))
        np.testing.assert_allclose(p.planning_points(2.5,tracks),early)

    def test_distant_people_not_joined(self):
        cloud=Predictor().planning_points(0.,[(-15.,4.4,-.5),(-7.,5.5,-.5)])
        self.assertFalse(np.any((cloud[:,0]>-14)&(cloud[:,0]<-9)))

    def test_polynomial(self):
        msg=SimpleNamespace(type=1,POSITION_TRAJ=2,piece_num_pos=2,order_pos=1,
                            start_WT_pos=SimpleNamespace(to_sec=lambda:2.),
                            coef_pos_x=[2.,1.,1.,3.],coef_pos_y=[0.,0.,0.,0.],
                            coef_pos_z=[0.,1.,0.,1.],time_pos=[1.,2.])
        self.assertIsNone(sample_plan(msg))
        msg.type=3
        p=sample_plan(msg)
        np.testing.assert_allclose(p[[0,-1]],[[2,1,0,1],[5,5,0,1]])

    def test_caps_and_contacts(self):
        p=np.array([[-10.,5.,0.],[-12.,5.,0.]],dtype=np.float32)
        self.assertEqual(intersect(p,(-11.,5.,2.),(-10.85,5.),np.random.default_rng(1)),1)
        self.assertAlmostEqual(p[0,2],1.7,delta=.02)
        p=np.array([[0.,0.,1.],[0.,0.,2.],[1.,0.,1.]])
        np.testing.assert_allclose(clearance(p,np.zeros((3,2))),[-.5,.1,.5],atol=1e-6)


if __name__=='__main__':
    unittest.main()
