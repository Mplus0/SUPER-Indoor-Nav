"""Geometry, perception and interlock regressions independent of Docker."""
import unittest
import numpy as np
from headon import people
from predict import Predictor, detections
from spatial_guard import check_scan
from evaluate_headon import elapsed


def arc(x,y):
    a=np.linspace(1.65,4.63,120)
    return np.column_stack((x+.30*np.cos(a),y+.30*np.sin(a),np.linspace(.36,1.55,len(a))))


class SpatialTests(unittest.TestCase):
    def test_same_tick_counts_as_triggered(self):
        self.assertEqual(elapsed(1014.25,1007790000000),6.46)
        self.assertLess(elapsed(1014.249999999,1007790000000),6.46)

    def test_nonuniform_motion(self):
        self.assertAlmostEqual(people('sidestep',2.4)[0][1],5.23)
        self.assertEqual(people('pause',1.5)[1],people('pause',2.5)[1])
        self.assertAlmostEqual(people('pause',2.5)[1][0]-people('pause',3.5)[1][0],.72)

    def test_separate_same_x(self):
        for mode in ('parallel2','parallel3'):
            centers=people(mode,0)
            a=np.vstack([arc(*c) for c in centers])
            self.assertEqual(len(detections(a)),0)
            result=sorted(detections(a,True),key=lambda c:c[1])
            np.testing.assert_allclose(result,sorted(centers,key=lambda c:c[1]),atol=.001)

    def test_unresolved_guard_not_fake_detection(self):
        p=Predictor(True)
        tracks=p.step(0.,np.vstack((arc(-9.5,4.89),arc(-9.5,5.55))))
        self.assertFalse(tracks)
        self.assertEqual(len(p.unresolved),1)
        self.assertGreater(len(p.planning_points(0.,tracks)),0)
        p.step(.1,np.empty((0,3)))
        self.assertFalse(p.unresolved)

    def test_perpendicular_velocity(self):
        p=Predictor(True)
        for t in (0.,.15,.30,.45):
            tracks=p.step(t,arc(-9.5-.4*t,5.55-.42*t))
        self.assertAlmostEqual(p.lateral[0],-.42,places=4)
        self.assertLess(p.planning_points(t,tracks)[:,1].min(),tracks[0][1]-1.)

    def test_swept_clearance_all_sides(self):
        pos=np.array([-10.,5.,1.35])
        for direction in (np.array([0,1,0]),np.array([0,-1,0]),
                          np.array([0,0,1]),np.array([0,0,-1])):
            near=np.array([pos+.85*direction])
            path=np.array([[1.1,*(pos+.1*direction)],[1.2,*(pos+.25*direction)]])
            self.assertEqual(check_scan(1.,pos,near,None),0)
            with self.assertRaisesRegex(ValueError,'clearance'):
                check_scan(1.,pos,near,path)
            far=np.array([pos+1.2*direction])
            self.assertEqual(check_scan(1.,pos,far,path),2)

    def test_guard_limits_and_bad_data(self):
        points=np.array([[5.,5.,5.]])
        for z in (.99,1.91):
            with self.assertRaisesRegex(ValueError,'height'):
                check_scan(1.,(0.,0.,z),points,None)
        for invalid in (np.empty((0,3)),points*np.nan):
            with self.assertRaisesRegex(ValueError,'lidar'):
                check_scan(1.,(0,0,1.35),invalid,None)


if __name__=='__main__':
    unittest.main()
