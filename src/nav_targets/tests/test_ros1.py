import json
import math
import unittest
from pathlib import Path
from types import SimpleNamespace as Box

from src.nav_targets import ArrivalMonitor, Pose, Target, resolve_target
from src.nav_targets.ros1 import check_graph, check_target, execute, goal_blocked, goal_message, read_odom

ROOT = Path(__file__).resolve().parents[1]
DIGEST = (ROOT.parents[1] / "docker/maps.sha256").read_text().split()[0]


def message():
    return Box(header=Box(), pose=Box(position=Box(), orientation=Box()))


class RosAdapterTests(unittest.TestCase):
    def test_inflated_wall_is_not_a_goal_on_the_same_floor(self):
        wall = [(-12.05, 7.35, 1.35)]
        self.assertTrue(goal_blocked(Pose(-12, 7.3, 1.35, 0), wall))
        self.assertFalse(goal_blocked(Pose(-12, 7.3, 5.094, 0), wall))
        self.assertFalse(goal_blocked(Pose(-12, 7.1, 1.35, 0), wall))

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
        table = json.loads((ROOT / "examples/duplex_check.json").read_text(encoding="utf-8"))
        named = resolve_target(request, table)
        check_target(named, "duplex", DIGEST)
        coord = resolve_target(dict(kind="coord", x=-16, y=4.68, z=1.35, yaw=1.5707963))
        self.assertEqual(named.pose, coord.pose)
        for bad in [dict(map_version="待确认"), dict(map_version="0" * 64),
                    dict(coordinate_frame="map")]:
            with self.assertRaises(ValueError):
                check_target(resolve_target(request, dict(table, **bad)), "duplex", DIGEST)
        with self.assertRaises(RuntimeError):
            check_target(coord, "unknown", DIGEST)

    def test_offline_table_cannot_publish(self):
        table = json.loads((ROOT / "examples/points.json").read_text(encoding="utf-8"))
        target = resolve_target(dict(kind="name", name="云纸展厅"), table)
        with self.assertRaises(ValueError):
            check_target(target, "duplex", DIGEST)

    def test_duplex_preserves_height(self):
        target = resolve_target(dict(kind="coord", x=-16, y=4.68, z=4, yaw=0))
        check_target(target, "duplex", DIGEST)
        self.assertEqual(target.pose.z, 4)

    def test_burst_preserves_brief_excursion_and_ignores_old_frames(self):
        class Stamp(float):
            def __sub__(self, other):
                return Box(to_sec=lambda: float(self) - float(other))

        clock = Box(now=lambda: Stamp(10))
        callbacks = []

        def sample(seconds, x):
            msg = goal_message(message(), Pose(x, 0, 0, 0), Stamp(seconds))
            callbacks[0](Box(header=msg.header, pose=Box(pose=msg.pose)))

        def subscribe(topic, msg_type, callback):
            callbacks.append(callback)
            sample(10, 1)
            return Box(unregister=lambda: None)

        def publish(goal):
            clock.now = lambda: Stamp(11)
            # All samples are delivered before the consumer runs again.
            for seconds, x in [(10.1, 0), (10.3, 1), (10.4, 0), (10.7, 0),
                               (10.6, 1), (10.95, 0)]:
                sample(seconds, x)

        pub = Box(get_num_connections=lambda: 1, publish=publish, unregister=lambda: None)
        ros = Box(Subscriber=subscribe, Publisher=lambda *a, **kw: pub, Time=clock,
                  get_name=lambda: "/mine", is_shutdown=lambda: False)
        pubs = {"/lidar_slam/odom": ["/perfect_drone"], "/planning/pos_cmd": ["/fsm_node"]}
        subs = {"/goal": ["/fsm_node"], "/planning/pos_cmd": ["/perfect_drone"]}
        monitor = ArrivalMonitor(Target(Pose(0, 0, 0, 0)), radius=0.3, hold=0.5,
                                 timeout=2, max_gap=1)
        result = {}
        execute(ros, Box(getSystemState=lambda: (pubs, subs, [])), message, object, monitor, result)
        self.assertEqual(result["status"], "arrived")
        self.assertAlmostEqual(result["elapsed_s"], 0.95)
        self.assertAlmostEqual(result["held_s"], 0.55)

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

    def test_lio_requires_same_pose_and_cloud_source(self):
        subs = {"/goal": ["/fsm_node"], "/planning/pos_cmd": ["/lio_sensors"]}
        for source in ("/lio_world", "/gps_handoff/localizer"):
            pubs = {"/lidar_slam/odom": [source], "/cloud_registered": [source],
                    "/planning/pos_cmd": ["/fsm_node"]}
            self.assertEqual(check_graph((pubs, subs, []), "/mine"), 1)
            for topic, nodes in (("/cloud_registered", ["/perfect_drone"]),
                                 ("/lidar_slam/odom", [source, "/perfect_drone"]),
                                 ("/planning/pos_cmd", ["/fsm_node", "/manual"])):
                with self.assertRaises(RuntimeError):
                    check_graph(({**pubs, topic: nodes}, subs, []), "/mine")
