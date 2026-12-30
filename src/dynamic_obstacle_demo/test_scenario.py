"""Offline tests. Synthetic odometry is not a ROS simulation result."""
import math
from pathlib import Path
import unittest

from scenario import Trial, SPAWN, TURN, HOLD, END, CROSS_X, conflict, actor


class CrossingTests(unittest.TestCase):
    def enter(self, mode):
        trial = Trial(mode)
        self.assertEqual(trial.step(0, SPAWN, 0)[0], TURN)
        self.assertEqual(trial.step(.1, TURN, 0)[0], HOLD)
        return trial

    def test_empty(self):
        trial = self.enter('empty')
        self.assertEqual(trial.step(.2, HOLD, 0), (END, None))

    def test_cross(self):
        trial = self.enter('cross')
        sent = []
        for i in range(2, 61):
            goal, person = trial.step(i / 10, HOLD, 0)
            if i <= 48:
                self.assertEqual(trial.phase, 'YIELD')
            if goal:
                self.assertGreater(person[1], 6.50)
                sent.append((i, goal))
        self.assertEqual(sent, [(49, END)])
        for i in range(61, 101):
            trial.step(i / 10, (HOLD[0] + 5.5 * (i-60)/40, 5.5, 1.35), 1.375)
        self.assertEqual(trial.phase, 'PASS')
        for i in range(101, 112):
            trial.step(i / 10, END, 0)
        self.assertEqual(trial.phase, 'DONE')
        self.assertAlmostEqual(trial.min_gap, .8, delta=.01)

    def test_blocked(self):
        trial = self.enter('blocked')
        with self.assertRaisesRegex(RuntimeError, 'remains blocked'):
            for i in range(2, 130):
                self.assertIsNone(trial.step(i / 10, HOLD, 0)[0])

    def test_prediction_and_reverse(self):
        self.assertTrue(conflict(actor('cross', 0)))
        self.assertTrue(conflict((CROSS_X, 6.8, -.55)))
        self.assertFalse(conflict((CROSS_X, 6.8, 0)))
        self.assertTrue(conflict((CROSS_X, 6.5, 0)))
        self.assertTrue(conflict((CROSS_X, math.nan, 0)))

    def test_bad_odom(self):
        for t, p in ((.1, HOLD), (.5, HOLD), (.2, (math.nan, 0, 1))):
            with self.assertRaises(ValueError):
                self.enter('cross').step(t, p, 0)

    def test_not_at_spawn(self):
        with self.assertRaisesRegex(RuntimeError, 'fresh indoor'):
            Trial('cross').step(0, END, 0)

    def test_drift(self):
        trial = self.enter('cross')
        trial.step(.2, HOLD, 0)
        with self.assertRaisesRegex(RuntimeError, 'drift'):
            trial.step(.3, (-13., 5.5, 1.35), 0)

    def test_indoor_clearance(self):
        import numpy as np
        path = Path(__file__).resolve().parents[2] / 'scenes/zhiyi_duplex.pcd'
        with path.open('rb') as f:
            for _ in range(32):
                if f.readline().strip() == b'DATA binary':
                    break
            else:
                self.fail('Missing binary indoor map')
            p = np.fromfile(f, '<f4').reshape(-1, 3)
        self.assertEqual(len(p), 15889462)
        x, y, z = p.T
        actor_box = (abs(x-CROSS_X) <= .35) & (y >= 3.85) & (y <= 7.15)
        self.assertFalse((actor_box & (z > .06) & (z <= 1.75)).any())
        for a, b in ((SPAWN, TURN), (TURN, HOLD), (HOLD, END)):
            self.assertFalse(((p >= np.minimum(a,b)-.35) &
                              (p <= np.maximum(a,b)+.35)).all(axis=1).any())


if __name__ == '__main__':
    unittest.main(verbosity=2)
