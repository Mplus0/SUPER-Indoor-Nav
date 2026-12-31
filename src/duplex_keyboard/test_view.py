"""Check camera geometry independently of Qt, ROS and the GL context."""
import math
import unittest
import numpy as np
from src.duplex_route.planner import Grid
from src.duplex_keyboard.scene import Camera, CHASE, FPV, ORBIT, geometry


class CameraTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.grid = Grid()

    def test_view_basis(self):
        camera = Camera()
        for mode in (CHASE, FPV, ORBIT):
            data, actual = camera.pose(self.grid, (3.26,5.5,1.35), -math.pi/2, mode,
                                       (0.,.35,1.5))
            self.assertEqual(actual, mode)
            view = data[3:12].reshape(3,3)
            np.testing.assert_allclose(view @ view.T, np.eye(3), atol=1e-6)
            np.testing.assert_allclose(data[12:15], (3.26,5.5,1.35), atol=1e-5)
            if mode == FPV:
                self.assertLess(view[2,1], -.99)
                self.assertLess(data[1], 5.5)
            if mode == CHASE:
                self.assertGreater(data[1], 5.5)
                self.assertGreater(data[2], 1.35)

    def test_blocked_chase(self):
        # Solid wall immediately behind a simulated stationary camera.
        class Wall:
            cells = np.ones((40,40,40), dtype=np.uint8)
            origin = np.zeros(3)
            step = .1
        Wall.cells[:,:,16] = 2
        camera = Camera()
        _, mode = camera.pose(Wall, (2.,2.,1.), 0., CHASE, ())
        self.assertEqual(mode, FPV)
        self.assertLess(camera.range, .43)

    def test_display_mesh(self):
        data, building = geometry()
        self.assertGreater(building, 0)
        self.assertLess(building, len(data))
        self.assertTrue(np.isfinite(data).all())
        self.assertEqual(data.shape[1], 10)
        self.assertTrue(np.all(data[:building,9]<10))
        self.assertTrue(np.all(data[building:,9]>=10))
