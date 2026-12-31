"""Replay sensor-frame FAST-LIO2 samples against the saved map, without ROS or truth PCD."""

import math
import unittest
from pathlib import Path

import numpy as np
import yaml
from gps_handoff.geo import LocalFrame
from gps_handoff.localization import Tracker
from gps_handoff.model import GpsModel
from gps_handoff.registration import Registration, rotation

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
LOBBY = (-16.0, 3.48, 1.35, math.pi / 2)
PLAZA = (-16.0, -32.6, 1.63, math.pi / 2)


class Localization(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.building = Registration(ROOT / "maps/duplex_manual/grid.npz")
        with np.load(HERE / "scans.npz") as archive:
            cls.scans = {k: v.astype(float) for k, v in archive.items()}

    def test_unseeded_relocalization_and_pair_consistency(self):
        for name, expected in [("lobby", LOBBY), ("studio", (-7.44, 4.74, 5.094, -1.12))]:
            with self.subTest(name=name):
                nav = Tracker(self.building, None, {})
                raw = np.array([2.0, -0.6, 0.15])
                cloud = self.scans[name] + raw
                self.assertIsNone(nav.update(1.0, raw, cloud, 1.0))
                self.assertEqual(nav.state, "VERIFYING")
                pose = nav.update(1.1, raw, cloud, 1.1)
                self.assertEqual(nav.state, "TRACKING")
                self.assertLess(math.dist(expected[:3], pose), 0.15)
                np.testing.assert_allclose(nav.matrix @ raw + nav.translation, pose)
                self.assertLess(abs(math.atan2(nav.matrix[1, 0], nav.matrix[0, 0]) - expected[3]), 0.05)

    def test_ambiguous_room_and_no_geometry(self):
        self.assertIsNone(self.building.locate(self.scans["piano"]))
        self.assertIsNone(self.building.locate(np.zeros((200, 3))))

    def test_stationary_drift_correction(self):
        nav = Tracker(self.building, LOBBY, {})
        poses = []
        for i in range(201):
            r = min(i / 150.0, 1.0)
            raw = np.array([0.32, -0.2, 0.12]) * r
            scan = self.scans["lobby"] @ rotation(0.05 * r).T + raw
            poses.append(nav.update(i * 0.1, raw, scan, i * 0.1))
        self.assertLess(math.dist(poses[-1], LOBBY[:3]), 0.12)
        self.assertLess(abs(math.atan2(nav.matrix[1, 0], nav.matrix[0, 0]) + 0.05 - LOBBY[3]), 0.04)
        self.assertLess(np.linalg.norm(np.diff(poses, axis=0), axis=1).max(), 0.02)
        self.assertEqual(nav.relocations, 0)

    def test_gps_recovery_after_large_drift_and_false_fix(self):
        scan = self.scans["plaza"]
        point = np.array(PLAZA[:3])
        self.assertIsNone(self.building.locate(scan, point + [9.0, 0.0, 0.0]))
        nav = Tracker(self.building, PLAZA, {})
        raw = np.array([2.5, 0.0, 0.0])
        for i in range(31):
            if i % 2 == 0:
                nav.gps.fix(i * 0.1, point[:2], 0.12)
            pose = nav.update(i * 0.1, raw, scan + raw, i * 0.1, point)
        self.assertGreaterEqual(nav.relocations, 1)
        self.assertEqual(nav.gps.status(3.0)[0], "FUSED")
        self.assertLess(math.dist(pose, point), 0.2)

    def test_loss_and_gap_never_replay_stale_pose(self):
        nav = Tracker(self.building, LOBBY, {})
        raw = np.zeros(3)
        self.assertIsNotNone(nav.update(1.0, raw, self.scans["lobby"], 1.0))
        self.assertIsNone(nav.update(1.1, raw, self.scans["lobby"], 2.0))
        self.assertIsNone(nav.update(2.0, raw, np.zeros((100, 3)), 2.0))
        self.assertEqual(nav.state, "SEARCHING")

    def test_spatial_gps_not_elapsed_time(self):
        cfg = yaml.safe_load((HERE.parent / "config/duplex.yaml").read_text())
        antenna = GpsModel(LocalFrame(**cfg["anchor"]), **cfg["simulation"])
        for t in (0.0, 120.0):
            valid, _, sigma = antenna.sample(t, PLAZA[:3])
            self.assertTrue(valid)
            self.assertLess(sigma, 0.6)
        self.assertGreater(antenna.sample(121.0, [-16, -11.0, 1.35])[2], 0.6)
        for t, z in [(122.0, 1.35), (123.0, 5.094)]:
            self.assertFalse(antenna.sample(t, [-16.0, 3.48, z])[0])
        self.assertFalse(antenna.sample(123.5, [-2, 5.5, 1.35])[0])
        self.assertTrue(antenna.sample(124.0, [38.56, -3.98, 5.094])[0])
