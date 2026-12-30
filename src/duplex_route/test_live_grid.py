"""Run in the built Noetic workspace with libduplex_search on the library path."""
from unittest import TestCase

import numpy as np
from scipy.ndimage import distance_transform_edt

from src.duplex_route.planner import LiveGrid, NoRoute, ROOT, points


class LiveGridTests(TestCase):
    @classmethod
    def setUpClass(cls):
        cls.points = points()
        cls.grid = LiveGrid(ROOT/'maps/duplex_guided/grid.npz')

    def test_cached_clearance(self):
        g = self.grid
        sub = np.s_[20:90,350:510,300:440]
        expected = distance_transform_edt(np.pad(g.cells[sub]==1,1))[1:-1,1:-1,1:-1]*.1
        core = np.s_[7:-7,7:-7,7:-7]
        np.testing.assert_allclose(g.clearance[sub][core],np.minimum(expected[core],.7),atol=1e-6)

    def test_two_stairs_and_no_reference_route(self):
        for a,b,side in [('LOBBY','A202',-1),('D202','M101',1)]:
            route = self.grid.plan(self.points[a],self.points[b])
            self.assertTrue(any(u[0]*side>0 and (u[2]<3.744)!=(v[2]<3.744)
                                for u,v in zip(route,route[1:])))
            np.testing.assert_array_equal(route[-1],self.points[b])
            self.assertLessEqual(np.linalg.norm(np.diff(route,axis=0),axis=1).max(),2.8)
            for u,v in zip(route,route[1:]):
                for p in np.linspace(u,v,151):
                    self.grid.index(p)

    def test_local_obstacle_detours_without_editing_map(self):
        a,b = (-17.,5.5,1.35),(-13.,5.5,1.35)
        obstacle = np.array([[-15.,y,z] for y in np.arange(4.95,6.1,.1)
                                       for z in np.arange(.35,2.65,.1)])
        path = self.grid.plan(a,b,obstacle)
        self.assertGreater(abs(path[:,1]-5.5).max(),.45)
        self.assertLess(abs(self.grid.plan(a,b)[:,1]-5.5).max(),.15)

    def test_all_rooms_reachable_and_outdoor_unknown(self):
        for key,xyz in self.points.items():
            if len(key)==4 and key[1:].isdigit():
                with self.subTest(room=key):
                    path = self.grid.plan(self.points['LOBBY'],xyz)
                    np.testing.assert_array_equal(path[-1],xyz)
        with self.assertRaises(NoRoute):
            self.grid.plan(self.points['LOBBY'],self.points['entry'])
        with self.assertRaises(NoRoute):
            self.grid.plan(self.points['LOBBY'],(-12.,7.3,1.35))

    def test_manual_includes_exterior(self):
        manual = LiveGrid(ROOT/'maps/duplex_manual/grid.npz')
        for a,b in [('TERRACE','entry'),('entry','LOBBY')]:
            route = manual.plan(self.points[a],self.points[b])
            np.testing.assert_array_equal(route[-1],self.points[b])
