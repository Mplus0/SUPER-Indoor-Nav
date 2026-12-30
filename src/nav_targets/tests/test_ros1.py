import json
import math
import unittest
from pathlib import Path
from types import SimpleNamespace as Box

from src.nav_targets import Pose, resolve_target
from src.nav_targets.ros1 import check_graph, check_target, goal_message, read_odom

ROOT = Path(__file__).resolve().parents[1]
DIGEST = (ROOT.parents[1] / "docker/maps.sha256").read_text().split()[0]


def message():
    return Box(header=Box(), pose=Box(position=Box(), orientation=Box()))


class RosAdapterTests(unittest.TestCase):
    def test_round_trip(self):
        for yaw in (-math.pi, -1.2, 0, 1.3, math.pi):
            pose = Pose(-16, 4.68, 1.35, yaw)
            msg = goal_message(message(), pose, 12)
            self.assertEqual(msg.header.stamp, 12)
            self.assertEqual(msg.header.frame_id, "world")
            odom = Box(header=msg.header, pose=Box(pose=msg.pose))
            observed = read_odom(odom)
            self.assertAlmostEqual(observed.yaw, yaw)
            self.assertEqual((observed.x, observed.y, observed.z), (-16, 4.68, 1.35))

    def test_invalid_odometry_is_rejected(self):
        msg = goal_message(message(), Pose(1, 2, 3, 0), 12)
        odom = Box(header=msg.header, pose=Box(pose=msg.pose))
        msg.header.frame_id = "map"
        with self.assertRaises(RuntimeError):
            read_odom(odom)
        msg.header.frame_id = "world"
        msg.pose.orientation.w = 0
        with self.assertRaises(RuntimeError):
            read_odom(odom)
        msg.pose.orientation.w = 1
        msg.pose.position.z = math.nan
        with self.assertRaises(RuntimeError):
            read_odom(odom)

    def test_fixture_and_scene_checks(self):
        request = dict(kind="name", name="门厅短航段测试点")
        table = json.loads((ROOT / "examples/indoor_check.json").read_text(encoding="utf-8"))
        named = resolve_target(request, table)
        check_target(named, "indoor", DIGEST)
        coord = resolve_target(dict(kind="coord", x=-16, y=4.68, z=1.35, yaw=1.5707963))
        self.assertEqual(named.pose, coord.pose)
        for bad in [dict(map_version="待确认"), dict(map_version="0" * 64),
                    dict(coordinate_frame="map")]:
            with self.assertRaises(ValueError):
                check_target(resolve_target(request, dict(table, **bad)), "indoor", DIGEST)
        with self.assertRaises(RuntimeError):
            check_target(coord, "unknown", DIGEST)

    def test_offline_table_cannot_publish(self):
        table = json.loads((ROOT / "examples/points.json").read_text(encoding="utf-8"))
        target = resolve_target(dict(kind="name", name="云纸展厅"), table)
        with self.assertRaises(ValueError):
            check_target(target, "indoor", DIGEST)

    def test_indoor_fixed_z_only(self):
        target = resolve_target(dict(kind="coord", x=-16, y=4.68, z=4, yaw=0))
        with self.assertRaises(ValueError):
            check_target(target, "indoor", DIGEST)
        check_target(target, "duplex", "f" * 64)

    def test_graph_requires_simulator_planner_and_exclusive_goal(self):
        pubs = {"/lidar_slam/odom": ["/perfect_drone"],
                "/planning/pos_cmd": ["/fsm_node"], "/goal": ["/mine"]}
        subs = {"/goal": ["/fsm_node"], "/planning/pos_cmd": ["/perfect_drone"]}
        self.assertEqual(check_graph((pubs, subs, []), "/mine"), 1)
        subs["/goal"].append("/recorder")
        self.assertEqual(check_graph((pubs, subs, []), "/mine"), 2)
        with self.assertRaises(RuntimeError):
            check_graph((pubs, {}, []), "/mine")
        pubs["/goal"].append("/another")
        with self.assertRaises(RuntimeError):
            check_graph((pubs, subs, []), "/mine")
