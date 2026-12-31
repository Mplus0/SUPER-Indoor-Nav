"""Analytic checks for the offline geometry and timing calculations."""

import unittest
import numpy as np
from scipy.spatial import cKDTree

from report import pedestrian_gap
from evaluate_duplex import path_clearance


class ClearanceChecks(unittest.TestCase):
    def test_crossing_between_samples(self):
        scene = cKDTree([[0.0, 0.0, 0.0]])
        result = path_clearance(scene, np.array([[-1.0, 0.0, 0.0], [1.0, 0.0, 0.0]]), 0.20)
        self.assertEqual(result["collision_episodes"], 1)
        self.assertAlmostEqual(result["distance_m"], 2.0)
        self.assertAlmostEqual(result["min_clearance_m"], -0.20)

    def test_person_cap_and_body_radius(self):
        t = np.array([0.0, 0.1])
        actors = [(stamp, [(0.0, 0.0), (2.0, 0.0), (3.0, 0.0)]) for stamp in t]
        # Hovering one metre above the cap, subtract both radii and half-step travel.
        q = np.array([[0.0, 0.0, 2.7]] * 2)
        self.assertAlmostEqual(pedestrian_gap(t, q, actors), 0.43)
        self.assertIsNone(pedestrian_gap(t - 1.0, q, actors))

    def test_person_dropout(self):
        t = np.array([0.0, 1.0])
        actors = [(stamp, [(0.0, 0.0)] * 3) for stamp in t]
        with self.assertRaises(ValueError):
            pedestrian_gap(t, np.zeros((2, 3)), actors)


if __name__ == "__main__":
    unittest.main()
