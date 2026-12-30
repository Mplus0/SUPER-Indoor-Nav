"""Run in the built Noetic image. No ROS master or scene files required."""
import math
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import numpy as np

from zhiyi_mapping.frontier import Planner, LEVELS, reachable, subgoal, viewpoints
from zhiyi_mapping.guide import Survey, duplex_guide
from zhiyi_mapping.grid import (FREE, OCCUPIED, UNKNOWN, R, SHAPE, Kernels,
                                centres, load_grid, save_grid)


class MappingTests(unittest.TestCase):
    def setUp(self):
        self.kernel = Kernels()
        self.grid = np.zeros(SHAPE, np.uint8)

    def test_world_rays_and_persistence(self):
        eye = centres([40,50,20])
        returns = centres([[35,50,20], [40,50,25], [45,55,25]])
        self.assertEqual(self.kernel.integrate(self.grid, eye, returns), 3)
        self.assertEqual(self.grid[20,50,34], UNKNOWN)
        np.testing.assert_equal(self.grid[20,50,36:41], FREE)
        self.assertEqual(self.grid[20,50,35], OCCUPIED)
        self.assertEqual(self.grid[25,50,40], OCCUPIED)
        self.assertEqual(self.grid[25,55,45], OCCUPIED)
        self.assertEqual(self.grid[21,51,41], FREE)
        # A later traversal, distant scan and clipped edge must not erase history.
        self.kernel.integrate(self.grid, eye, centres([[20,50,20]]))
        self.kernel.integrate(self.grid, centres([800,50,20]), centres([[810,50,20]]))
        self.kernel.integrate(self.grid, centres([2,50,20]), centres([[-6,50,20]]))
        self.assertEqual(self.grid[20,50,0], FREE)
        self.assertEqual(self.grid[20,49,-1], UNKNOWN)
        self.assertEqual(self.grid[20,50,35], OCCUPIED)
        self.assertEqual(self.kernel.integrate(self.grid, eye, np.array([[np.nan,0,0],eye])),0)
        with tempfile.TemporaryDirectory() as tmp:
            save_grid(tmp,self.grid,10.)
            path = Path(tmp)/'grid.npz'
            np.testing.assert_array_equal(load_grid(path),self.grid)
            pcd = (Path(tmp)/'occupied.pcd').read_bytes().split(b'DATA binary\n',1)[1]
            points = np.frombuffer(pcd,'<f4').reshape(-1,3)
            expected = centres(np.argwhere(self.grid==OCCUPIED)[:,::-1])
            np.testing.assert_allclose(points,expected,atol=1e-5)
            with np.load(path) as archive:
                fields = dict(archive)
            fields['frame'] = 'odom'
            np.savez(path,**fields)
            with self.assertRaises(ValueError):
                load_grid(path)

    def test_marsim_no_return(self):
        self.kernel.integrate(self.grid, centres([40,50,20]), centres([[360,50,20]]))
        self.assertEqual(self.grid[20,50,199],FREE)
        self.assertEqual(self.grid[20,50,200],UNKNOWN)

    def test_transient_door_hit_and_wall(self):
        eye = centres([40,50,20])
        doorway, wall = centres([[50,50,20], [65,50,20]])
        rays = np.tile(wall, (80,1))
        self.kernel.integrate(self.grid,eye,np.vstack((rays,doorway,doorway)))
        for _ in range(19):
            self.kernel.integrate(self.grid,eye,rays)
        self.assertEqual(self.grid[20,50,50], OCCUPIED)
        # The second hit wins over a bundle of traversals and raises the threshold.
        self.kernel.integrate(self.grid,eye,np.vstack((rays,doorway)))
        for _ in range(4):
            self.kernel.integrate(self.grid,eye,rays)
        self.assertEqual(self.grid[20,50,50], OCCUPIED)
        self.kernel.integrate(self.grid,eye,rays)
        self.assertEqual(self.grid[20,50,50], FREE)
        for _ in range(80):
            self.kernel.integrate(self.grid,eye,centres([[100,50,20]]))
        self.assertEqual(self.grid[20,50,65], OCCUPIED)

    def test_no_return_and_grazing_rays_do_not_erase(self):
        eye = centres([40,50,20])
        self.kernel.integrate(self.grid,eye,centres([[50,50,20]]))
        for _ in range(50):
            self.kernel.integrate(self.grid,eye,centres([[360,50,20],[52,50,20]]))
        self.assertEqual(self.grid[20,50,50], OCCUPIED)
        self.assertEqual(self.grid[20,50,360],UNKNOWN)

    def test_astar_detour_and_corner(self):
        mask = np.ones((7,7),bool)
        mask[:5,3] = False
        cost, path = self.kernel.astar(mask,(2,1),(2,5))
        self.assertTrue(mask[tuple(path.T)].all())
        self.assertGreaterEqual(path[:,0].max(),5)
        self.assertGreater(cost,4*R)
        mask[5:,3] = False
        self.assertIsNone(self.kernel.astar(mask,(2,1),(2,5)))
        self.assertIsNone(self.kernel.astar(np.eye(2,dtype=bool),(0,0),(1,1)))
        cost,_ = self.kernel.astar(np.ones((3,3),bool),(0,0),(2,2))
        self.assertAlmostEqual(cost,2*math.sqrt(2)*R)

    def test_late_outlier_and_repeated_hits(self):
        eye = centres([40,50,20])
        for _ in range(30):
            self.kernel.integrate(self.grid,eye,centres([[60,50,20]]))
        for state in (FREE, FREE, OCCUPIED):
            self.kernel.integrate(self.grid,eye,centres([[50,50,20]]))
            self.assertEqual(self.grid[20,50,50],state)

    def test_guided_view_uses_live_space_and_excludes_previous_views(self):
        area = Survey('test',(-10.,0.,0.,10.),2)
        pose = [-5.,1.,1.35]
        self.assertIsNone(area.select(self.grid,pose))
        self.grid[28:51,400:500,400:500] = FREE
        self.assertIsNone(area.select(self.grid,pose))
        self.grid[28:51,480:500,400:500] = UNKNOWN
        first = area.select(self.grid,pose)
        second = area.select(self.grid,pose)
        self.assertGreater(first[1],5.)
        self.assertLess(first[1],7.5)
        self.assertGreater(np.linalg.norm(first-second),3.5)
        self.assertIsNone(area.select(self.grid,pose))

    def test_guide_and_frontier_handoffs(self):
        stages = list(duplex_guide())
        heights = [p[2] for p in stages if not isinstance(p, Survey)]
        self.assertLess(max(np.abs(np.diff(heights))),2.)
        self.assertGreater(heights[-1],5.)
        self.assertEqual(len({p.name for p in stages if isinstance(p, Survey)}),19)
        path = [(0,x) for x in range(80)]
        self.assertEqual(subgoal(path[:56]),(0,55))
        self.assertEqual(subgoal(path),(0,50))

    def test_frontiers_respect_known_component_and_vertical_clearance(self):
        z = LEVELS[0]
        volume = self.grid[:,:100,:120]
        volume[:,10:90,10:110] = FREE
        volume[z+16,10:90,10:110] = OCCUPIED
        volume[z+1,:,60] = OCCUPIED
        mask = reachable(volume,(45,30),.3,z)
        self.assertFalse(mask[45,58])
        self.assertFalse(mask[45,80])
        self.assertFalse(mask[45,10])
        candidates = viewpoints(volume,mask,z)
        self.assertTrue(candidates)
        for goal,gain in candidates:
            self.assertTrue(mask[goal])
            self.assertGreater(gain,0)

    def test_upper_clearance_boundary_and_open_air(self):
        z = LEVELS[1]
        volume = self.grid[:,:50,:60]
        volume[z-6:z+7] = FREE
        volume[z+16,:,:35] = OCCUPIED
        volume[z,20,:35] = OCCUPIED
        start = (23,15)
        mask = reachable(volume,start,.3,z)
        self.assertTrue(mask[start] and mask[24,15])
        self.assertFalse(mask[23,16])
        self.assertFalse(mask[30,48])
        self.assertIsNone(reachable(volume,start,.3,LEVELS[0]))
        self.assertIsNone(reachable(volume,(22,15),.3,z))

    def test_viewpoint_gain_stops_at_wall(self):
        z = LEVELS[0]
        volume = self.grid[:,:60,:100]
        volume[:,:,:50] = FREE
        mask = np.zeros((60,100),bool)
        mask[:,:46] = True
        self.assertTrue(viewpoints(volume,mask,z))
        # A frontier remains above the wall, but all three horizontal
        # observation slices are occluded from the candidate viewpoints.
        volume[z-3:z+4,:,48] = OCCUPIED
        self.assertFalse(viewpoints(volume,mask,z))
        self.assertIsNone(reachable(volume,(30,48),.3,z))

    @patch('zhiyi_mapping.frontier.viewpoints')
    def test_cost_and_cooldown(self, views):
        planner = Planner(2.,10.)
        mask = np.ones((70,70),bool)
        mask[0:50,31] = False
        start, near_wall, open_goal = (10,28),(10,35),(10,12)
        views.return_value = [(near_wall,1000),(open_goal,1000)]
        planner.choose(self.grid,mask,start,0.,LEVELS[0])
        self.assertEqual(planner.target,open_goal)
        planner.fail(1.,open_goal)
        views.return_value = [(open_goal,1000)]
        self.assertEqual(planner.choose(self.grid,mask,start,2.,LEVELS[0]),('cooldown',None))
        self.assertEqual(planner.choose(self.grid,mask,start,12.,LEVELS[0])[0],'selected')
        self.assertEqual(planner.choose(self.grid,mask,open_goal,13.,LEVELS[0]),('empty',None))


if __name__=='__main__':
    unittest.main()
