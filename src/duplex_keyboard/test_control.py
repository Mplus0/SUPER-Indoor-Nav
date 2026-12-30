import math
import unittest

import numpy as np
from src.duplex_route.planner import Grid, NoRoute
from src.duplex_keyboard.control import CMD, KEYS, Control, Input, check_graph, clear


class World:
    def __init__(self):
        self.cells = np.ones((80, 30, 30), np.uint8)

    def index(self, xyz):
        cell = np.floor(np.array(xyz)*10).astype(int)[::-1]
        if np.any(cell < 0) or np.any(cell >= self.cells.shape):
            raise NoRoute('outside')
        return cell


class FlightTests(unittest.TestCase):
    def setUp(self):
        self.g = World()
        self.c = Control((1.5, 1.5, 1.35), math.pi/2, self.g)
        self.c.tick(.02, Input())

    def test_axes(self):
        _, v, rate = self.c.tick(.02, Input(forward=1))
        np.testing.assert_allclose(v, (0, 1, 0), atol=1e-7)
        _, v, _ = self.c.tick(.02, Input(left=1))
        np.testing.assert_allclose(v, (-1, 0, 0), atol=1e-7)
        _, v, rate = self.c.tick(.02, Input(turn=-1))
        self.assertAlmostEqual(rate, -math.pi/3)

    def test_diagonal_and_precision(self):
        for fine, limit in [(True,.3), (False,1.)]:
            _, v, _ = self.c.tick(.02, Input(1, 1, 1, 0, fine))
            self.assertAlmostEqual(np.linalg.norm(v), limit)

    def test_no_drift(self):
        self.c.tick(.02, Input(up=1))
        p = self.c.xyz.copy()
        for _ in range(60):
            self.c.tick(.02, Input())
        np.testing.assert_array_equal(self.c.xyz, p)

    def test_altitude(self):
        for z, direction in [(.50,-1),(6.4,1)]:
            c = Control((1, 1, z), 0., self.g)
            c.tick(.02, Input())
            self.assertEqual(c.tick(.02, Input(up=direction))[0], 'height')
            self.assertEqual(c.xyz[2], z)

    def test_deadman(self):
        for dt, sample, fresh in [(.02, None, True), (.02, Input(up=1), False),
                                  (.5, Input(forward=1), True)]:
            p = self.c.xyz.copy()
            self.c.tick(dt, sample, fresh)
            self.assertEqual(self.c.tick(.02, Input(up=1))[0], 'neutral')
            np.testing.assert_array_equal(self.c.xyz, p)
            self.c.tick(.02, Input())
            self.assertEqual(self.c.tick(.02, Input(up=1))[0], 'flying')

    def test_latched_stop(self):
        p = self.c.xyz.copy()
        for key in [Input(stop=True, forward=1), Input(reset=True),
                    Input(forward=1, reset=True), None, Input(reset=True), Input()]:
            self.c.tick(.02, key)
            self.assertTrue(self.c.locked)
        self.assertEqual(self.c.tick(.02, Input(reset=True))[0], 'reset')
        self.assertEqual(self.c.tick(.02, Input(up=1))[0], 'neutral')
        np.testing.assert_array_equal(self.c.xyz, p)

    def test_malformed(self):
        for bad in (float('nan'), 2., float('inf')):
            with self.assertRaises(ValueError):
                Input.decode([0,0,bad,0], [0,0,0])
        with self.assertRaises(ValueError):
            Input.decode([], [])

    def test_obstacles_and_unknown(self):
        for code in (0, 2):
            self.g.cells[13, 19, 15] = code
            for _ in range(8):
                state, v, _ = self.c.tick(.02, Input(forward=1))
            self.assertEqual(state, 'blocked')
            self.assertEqual(np.linalg.norm(v), 0)
            self.assertLess(self.c.xyz[1], 1.6)
        self.assertFalse(clear(self.g, (-1., 1., 1.)))

    def test_shipped_map(self):
        g = Grid()
        for y in np.linspace(5.5, 2.6, 150):
            self.assertTrue(clear(g, (3.26, y, 1.35)))
        self.assertFalse(clear(g, (4.1, 3.7, 1.35)))
        self.assertTrue(clear(g, (-16, 3.48, 1.35)))


class OwnershipTests(unittest.TestCase):
    def setUp(self):
        self.pub = {'/lidar_slam/odom': ['/perfect_drone']}
        self.state = [self.pub, {CMD: ['/perfect_drone']}, {}]

    def test_requires_manual(self):
        for planner in (None, True, 'false'):
            with self.assertRaises(RuntimeError):
                check_graph(self.state, planner)
        check_graph(self.state, False)

    def test_conflicting_node(self):
        for key, values in [(CMD, ['/fsm_node']), ('/goal', ['/duplex_nav']),
                            (KEYS, ['/a', '/b'])]:
            with self.assertRaises(RuntimeError):
                check_graph([{**self.pub, key: values}, *self.state[1:]], False)

    def test_exclusive(self):
        self.pub[CMD] = ['/own']
        check_graph(self.state, False, '/own')
        self.pub[CMD].append('/another')
        with self.assertRaises(RuntimeError):
            check_graph(self.state, False, '/own')
