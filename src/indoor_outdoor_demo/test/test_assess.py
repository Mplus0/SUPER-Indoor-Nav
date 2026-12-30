import sys
import unittest
from pathlib import Path
from unittest.mock import patch
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'scripts'))
import assess_entry as ae


class TestAssessment(unittest.TestCase):
    def setUp(self):
        self.events = [
            dict(event='configuration', profile={'map_sha256':'map'}, config={'odom_timeout_s':.6}),
            dict(event='send', odom_stamp=1, xyz=[0,0,0]),
            dict(event='handover_ready', odom_stamp=1.5, xyz=[0,1,0], error_m=.01)]
        self.samples = np.array([1.,1.5]), np.array([[0.,0.,0.],[0.,1.,0.]])

    def test_interpolated_collision(self):
        points = np.array([[0.,.5,.15]])
        with patch.object(ae,'trajectory',return_value=self.samples), \
             patch.object(ae,'truth',return_value=(points,'map')):
            result = ae.assess(self.events,None,.2)
        self.assertEqual(result['collision_episodes'],1)
        self.assertAlmostEqual(result['min_clearance_m'],-.05)
        self.assertFalse(result['exploration_motion_observed'])

    def test_missing_release(self):
        with self.assertRaises(ValueError):
            ae.assess(self.events[:-1],None,.2)

    def test_wrong_run(self):
        self.events[-1]['xyz'] = [1,1,1]
        with patch.object(ae,'trajectory',return_value=self.samples):
            with self.assertRaises(ValueError):
                ae.assess(self.events,None,.2)


if __name__ == '__main__':
    unittest.main()
