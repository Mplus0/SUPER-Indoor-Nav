"""Run in the built Noetic workspace with libduplex_search on the library path."""
from unittest import TestCase

import numpy as np
from scipy.ndimage import distance_transform_edt

from src.duplex_route.planner import LiveGrid, NoRoute, ROOT, points
from src.duplex_route.stairs import STAIRS, LENGTH, WEST_TURN, profile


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

    def test_stairs_follow_both_flights_and_level_landing_in_both_directions(self):
        for stair,lower,upper in [(STAIRS[0],'LOBBY','A202'),(STAIRS[1],'M101','D202')]:
            for a,b in [(lower,upper),(upper,lower)]:
                with self.subTest(start=a, target=b):
                    path=self.grid.plan(self.points[a],self.points[b])
                    s=stair.y-path[:,1]
                    on=(abs(path[:,0]-stair.x)<.01) & (s>=-1e-6) & (s<=LENGTH+1e-6)
                    ordered=path[on] if a==lower else path[on][::-1]
                    np.testing.assert_allclose(stair.y-ordered[:,1],[0,1.86,3.72,5.28,7.14,9],atol=1e-6)
                    np.testing.assert_allclose(ordered[:,2],[1.35,2.286,3.222,3.222,4.158,5.094])
                    self.assertTrue(np.all(np.linalg.norm(np.diff(path,axis=0),axis=1)>.001))

    def test_restart_partway_up_and_change_direction(self):
        pos=(-12.45,-.25,2.75)
        for name,sign in [('A202',1),('LOBBY',-1)]:
            path=self.grid.plan(pos,self.points[name])
            np.testing.assert_array_equal(path[0],pos)
            self.assertGreater(sign*(path[1,2]-pos[2]),0)
            np.testing.assert_array_equal(path[-1],self.points[name])
        with self.assertRaisesRegex(NoRoute,'height'):
            self.grid.endpoint((-12.48,1.85,4.8))

    def test_mid_stair_target_and_blocked_restart(self):
        middle=self.points['west-mid']
        to_stair=self.grid.plan(self.points['LOBBY'],middle)
        np.testing.assert_array_equal(to_stair[-1],middle)
        self.assertLessEqual(to_stair[:,2].max(),3.222)
        upper=(-12.48,-4.59,4.158)
        segment=self.grid.plan(middle,upper)
        np.testing.assert_allclose(segment[1],(-12.48,-2.73,3.222))
        with self.assertRaises(NoRoute):
            self.grid.plan(middle,self.points['A202'],[upper])

    def test_same_floor_detours_around_the_stair_opening(self):
        route=self.grid.plan(self.points['A201'],self.points['A202'])
        self.assertTrue(np.all(route[:,2] > 4.8))
        for a,b in zip(route,route[1:]):
            self.assertFalse(any(STAIRS[0].contains(p) for p in np.linspace(a,b,151)))

    def test_blocked_stairs_choose_alternate_or_refuse(self):
        a,b=self.points['LOBBY'],self.points['A202']
        obstacles=np.array([[s.x,s.y-4.5,3.222] for s in STAIRS])
        reroute=self.grid.plan(a,b,obstacles[:1])
        self.assertTrue(any(STAIRS[1].contains(p) for p in reroute))
        with self.assertRaises(NoRoute):
            self.grid.plan(a,b,obstacles)
        self.assertTrue(any(STAIRS[0].contains(p) for p in self.grid.plan(a,b)))

    def test_rolling_shortcut_checks_height_and_corner(self):
        x,y=STAIRS[0].x,STAIRS[0].y
        a=(x,y-1.4,profile(1.4))
        b=(x,y-1.86,profile(1.86))
        self.assertTrue(self.grid.can_roll(a,b,(x,y-3.72,3.222)))
        self.assertFalse(self.grid.can_roll(a,b,(x+.5,b[1],b[2])))
        self.assertFalse(self.grid.can_roll(a,b,(x,y-3.72,3.65)))

    def test_fast_uses_original_3d_search(self):
        fast=LiveGrid(self.grid.path,mode='fast')
        route=fast.plan(self.points['LOBBY'],self.points['A202'])
        self.assertTrue(any(abs(v[2])>2 and np.linalg.norm(v[:2])<.5 for v in np.diff(route,axis=0)))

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

    def test_guarded_west_turn_stays_out_of_waiting_strip(self):
        grid=LiveGrid(self.grid.path,avoidance=True)
        for a,b in [('P101','A202'),('A202','P101')]:
            path=grid.plan(self.points[a],self.points[b])
            self.assertTrue(any(np.allclose(p,WEST_TURN) for p in path))
            self.assertTrue(any(STAIRS[0].contains(p) for p in path))
            for p,q in zip(path,path[1:]):
                for x,y,z in np.linspace(p,q,80):
                    if -12.1<x<-6.3 and z<2:
                        self.assertGreater(y,4.45)
            np.testing.assert_array_equal(path[-1],self.points[b])

    def test_lobby_return_stays_in_main_aisle(self):
        grid=LiveGrid(ROOT/'maps/duplex_manual/grid.npz',avoidance=True)
        path=grid.plan(self.points['M101'],self.points['LOBBY'])
        self.assertTrue(any(np.allclose(p,WEST_TURN) for p in path))
        for p,q in zip(path,path[1:]):
            for x,y,z in np.linspace(p,q,80):
                if -12.1<x<-6.3:
                    self.assertGreater(y,4.55)
