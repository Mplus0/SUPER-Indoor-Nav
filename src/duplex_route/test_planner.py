import math
import unittest
import numpy as np
from src.duplex_route.planner import Grid, NoRoute, CASES, route, search


class PlannerTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.grid=Grid()

    def test_endpoints(self):
        for p in [(float('nan'),0,0),(99,0,0),(-12,7.3,1.35),(-50,-40,-2.5)]:
            with self.assertRaises(NoRoute):
                self.grid.index(p)
        self.assertFalse(route(self.grid,'blocked')['waypoints'])

    def test_disconnected(self):
        d=np.zeros((7,7,9))
        d[1:-1,1:-1,1:-1]=.7
        d[:,:,4]=0
        self.assertIsNone(search(d,(3,3,2),(3,3,6)))

    def test_routes(self):
        for case in CASES:
            if case=='blocked':
                continue
            plan=route(self.grid,case)
            self.assertEqual(plan['status'],'planned',case)
            a=plan['start']
            for x,y,z,yaw in plan['waypoints']:
                b=(x,y,z)
                self.assertTrue(-math.pi<=yaw<=math.pi)
                self.assertLessEqual(math.dist(a,b),2.8)
                for p in np.linspace(a,b,151):
                    self.grid.index(p)
                a=b
            self.assertEqual(a,plan['goal'])
            if case in ('west','east'):
                self.assertGreater(abs(plan['start'][2]-a[2]),3.)
