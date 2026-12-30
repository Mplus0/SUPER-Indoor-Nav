"""Run on the host with Python 3.8+ and NumPy."""
import unittest
import numpy as np
from lidar_scene import intersect
from perception import Tracker
from scenario import Trial,SPAWN,TURN,HOLD,END


def rays():
    y,z=np.meshgrid(np.linspace(0,10,150),np.linspace(-1,3,70))
    return np.column_stack((np.full(y.size,-9.),y.ravel(),z.ravel())).astype('f')


class LidarTests(unittest.TestCase):
    def test_occlusion(self):
        points=np.array([[-13,5.5,1.35],[-8,5.5,1.35],[-8,5.5,3.0],[-8,2.,1.35]],dtype='f')
        before=points.copy()
        self.assertEqual(intersect(points,HOLD,(-11.7,5.5),np.random.default_rng(37)),1)
        np.testing.assert_array_equal(points[[0,2,3]],before[[0,2,3]])
        self.assertAlmostEqual(points[1,0],-12,delta=.02)

    def test_moving_and_lost(self):
        tracker=Tracker()
        rng=np.random.default_rng(37)
        raw=rays()
        raw[:,0]=-7
        self.assertEqual(tracker.scan(0,raw)[1],'empty')
        for i in range(6):
            cloud=raw.copy()
            center=(-11.15,4.7+i*.11)
            intersect(cloud,HOLD,center,rng)
            _,label,track=tracker.scan(.2*i+.2,cloud)
            self.assertEqual(label,'track' if i else 'acquiring')
            np.testing.assert_allclose(track[:2],center,atol=.02)
        self.assertAlmostEqual(track[2],.55,delta=.03)
        self.assertEqual(tracker.scan(1.4,raw)[1],'lost')
        self.assertEqual(tracker.scan(1.6,raw[:500])[1],'uncertain')

    def test_unclassified_geometry(self):
        self.assertEqual(Tracker().scan(0,rays())[1],'uncertain')

    def prepare(self):
        t=Trial('lidar')
        t.step(0,SPAWN,0)
        t.step(.1,TURN,0)
        t.step(.2,HOLD,0)
        return t

    def test_stale_and_dropout(self):
        t=self.prepare()
        t.step(.3,HOLD,0,(.3,'track',(-11.,4.3,.55)))
        self.assertEqual(t.phase,'YIELD')
        for i in range(4,35):
            sample=(.4,'track',(-11.,6.8,0.)) if i<18 else (i*.1,'lost',None)
            self.assertIsNone(t.step(i*.1,HOLD,0,sample)[0])
        self.assertEqual(t.phase,'YIELD')

    def test_clear_sequence(self):
        t=self.prepare()
        for i in range(3,10):
            goal,_=t.step(i*.1,HOLD,0,(i*.1,'empty',None))
            if goal:
                self.assertEqual(goal,END)
                self.assertGreaterEqual(i,8)
        self.assertEqual(t.phase,'PASS')


if __name__=='__main__':
    unittest.main(verbosity=2)
