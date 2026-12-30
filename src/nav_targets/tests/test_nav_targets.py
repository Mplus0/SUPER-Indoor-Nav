import io
import json
import math
import tempfile
import unittest
from contextlib import redirect_stdout
from pathlib import Path

from src.nav_targets import ArrivalMonitor, Pose, Target, resolve_target
from src.nav_targets.__main__ import main


TABLE = Path(__file__).resolve().parents[1] / "examples" / "points.json"
COORD = {"kind": "coord", "x": 2.4, "y": -1.2, "z": 1.35, "yaw": 0.5}
NAMED = {"kind": "name", "name": "云纸展厅"}
ORIGIN = Pose(0, 0, 0, 0)
POLICY = dict(radius=0.2, hold=1, timeout=4, max_gap=0.5)


class ResolutionTests(unittest.TestCase):
    def setUp(self):
        self.table = json.loads(TABLE.read_text(encoding="utf-8"))

    def test_same_pose_and_provenance(self):
        named = resolve_target(NAMED, self.table)
        self.assertEqual(named.pose, resolve_target(COORD).pose)
        self.assertEqual((named.point_id, named.table_version), ("P01", "demo-v1"))

    def test_missing_duplicate_and_empty(self):
        for name, error in [("月帆阅览室", "找不到"), ("星砂回廊", "P02, P03"), (" ", "非空")]:
            with self.subTest(name=name), self.assertRaisesRegex(ValueError, error):
                resolve_target(dict(NAMED, name=name), self.table)

    def test_reject_mixed_and_incomplete_inputs(self):
        for request in [None, {}, {"kind": "coord"}, dict(COORD, name="x"),
                        dict(NAMED, x=1), dict(COORD, kind="other")]:
            with self.subTest(request=request), self.assertRaises(ValueError):
                resolve_target(request, self.table)

    def test_invalid_numbers_in_both_paths(self):
        for bad in [None, True, "1", math.inf, -math.inf, math.nan, 10 ** 500]:
            self.table["points"][0]["yaw"] = bad
            for request in [dict(COORD, yaw=bad), NAMED]:
                with self.subTest(bad=bad, kind=request["kind"]), self.assertRaises(ValueError):
                    resolve_target(request, self.table)

    def test_invalid_table(self):
        for replacement in [{"version": ""}, {"units": {}}, {"points": None},
                            {"points": self.table["points"] * 2}]:
            with self.assertRaises(ValueError):
                resolve_target(NAMED, {**self.table, **replacement})


class ArrivalTests(unittest.TestCase):
    def setUp(self):
        self.monitor = ArrivalMonitor(Target(ORIGIN), **POLICY)

    def test_three_dimensional_error_and_exit_reset(self):
        self.monitor.update(0, ORIGIN)
        self.monitor.update(0.5, ORIGIN)
        outside = self.monitor.update(1, Pose(0.12, 0.16, 0.1, 0))
        self.assertEqual(outside["held_s"], 0)
        self.assertGreater(outside["error_m"], POLICY["radius"])
        self.assertEqual(self.monitor.update(1.5, ORIGIN)["status"], "not_arrived")

    def test_inclusive_boundary_and_terminal_state(self):
        edge = Pose(0, 0, 0.2, 1)
        self.monitor.update(3, edge)
        self.monitor.update(3.5, edge)
        result = self.monitor.update(4, edge)
        self.assertEqual(result["status"], "arrived")
        self.assertEqual(result["held_s"], 1)
        self.assertTrue(result["finished"])
        with self.assertRaises(ValueError):
            self.monitor.update(5, edge)

    def test_missing_and_sparse_data_reset_hold(self):
        self.monitor.update(0, ORIGIN)
        lost = self.monitor.update(0.5)
        self.assertEqual(lost["last_pose_t"], 0)
        self.assertEqual(self.monitor.update(1, ORIGIN)["held_s"], 0)
        sparse = self.monitor.update(3, ORIGIN)
        self.assertFalse(sparse["finished"])
        self.assertEqual(sparse["held_s"], 0)

    def test_timeout_without_pose(self):
        result = self.monitor.update(4)
        self.assertIsNone(result["error_m"])
        self.assertIsNone(result["last_pose"])
        self.assertEqual(result["reason"], "超时")
        self.assertTrue(result["finished"])

    def test_late_success_is_timeout(self):
        for t in (3.1, 3.6):
            self.monitor.update(t, ORIGIN)
        self.assertEqual(self.monitor.update(4.1, ORIGIN)["reason"], "超时")

    def test_failure_takes_priority(self):
        self.monitor.update(0, ORIGIN)
        self.monitor.update(0.5, ORIGIN)
        result = self.monitor.update(1, ORIGIN, failure="不可达")
        self.assertEqual(result["status"], "not_arrived")
        self.assertEqual(result["reason"], "不可达")
        self.assertTrue(result["finished"])

    def test_bad_time_or_policy(self):
        self.monitor.update(1)
        for t in (0, 1, -1, math.nan):
            with self.assertRaises(ValueError):
                self.monitor.update(t)
        for change in [dict(radius=-1), dict(timeout=0), dict(max_gap=math.inf), dict(hold=5)]:
            with self.assertRaises(ValueError):
                ArrivalMonitor(Target(ORIGIN), **{**POLICY, **change})


class CommandTests(unittest.TestCase):
    def invoke(self, *args):
        output = io.StringIO()
        with redirect_stdout(output):
            try:
                code = main(args)
            except SystemExit as exc:
                code = exc.code
        return code, json.loads(output.getvalue())

    def test_parse_only_skips_table(self):
        code, data = self.invoke("--coord", "2.4", "-1.2", "1.35", "0.5",
                                 "--table", "does-not-exist.json")
        self.assertEqual((code, data["status"]), (0, "resolved"))
        self.assertTrue(data["offline"])

    def test_errors_are_structured(self):
        for args in [("--name", "云纸展厅"), ("--coord", "0", "0", "nan", "0"),
                     ("--name", "x", "--coord", "0", "0", "0", "0"),
                     ("--name", "云纸展厅", "--table", str(TABLE), "--track", "x")]:
            code, data = self.invoke(*args)
            self.assertEqual((code, data["status"]), (2, "invalid_input"))

    def test_both_inputs_have_identical_feedback(self):
        meta = dict(map_version="test-v1", coordinate_frame="fixture")
        points = json.loads(TABLE.read_text(encoding="utf-8"))
        pose = dict(x=2.4, y=-1.2, z=1.45, yaw=0.5)
        samples = [{"t": t, "pose": pose} for t in (0, 0.5, 1)]
        with tempfile.TemporaryDirectory() as tmp:
            table, track = Path(tmp) / "table", Path(tmp) / "track"
            table.write_text(json.dumps(dict(points, **meta)), encoding="utf-8")
            track.write_text(json.dumps(dict(meta, samples=samples)), encoding="utf-8")
            args = ["--track", str(track), "--radius", "0.2", "--hold", "1",
                    "--max-gap", "0.5", "--timeout", "4"]
            a, coord = self.invoke("--coord", "2.4", "-1.2", "1.35", "0.5", *args)
            b, named = self.invoke("--name", "云纸展厅", "--table", str(table), *args)
            self.assertEqual((a, b, coord["status"]), (0, 0, "arrived"))
            self.assertAlmostEqual(coord["error_m"], 0.1)
            self.assertEqual(coord["target"]["pose"], named["target"]["pose"])
            for key in ("status", "finished", "reason", "last_pose", "held_s", "error_m"):
                self.assertEqual(coord[key], named[key])

    def test_track_and_metadata(self):
        with tempfile.TemporaryDirectory() as tmp:
            request, table, track = [Path(tmp) / f for f in ("request", "table", "track")]
            request.write_text(json.dumps(NAMED), encoding="utf-8-sig")
            meta = {"coordinate_frame": "fixture", "map_version": "test-v1"}
            points = json.loads(TABLE.read_text(encoding="utf-8"))
            args = ["--request", str(request), "--table", str(table), "--track", str(track),
                    "--radius", "0.2", "--hold", "1", "--max-gap", "0.5", "--timeout", "4"]
            pose = {key: COORD[key] for key in ("x", "y", "z", "yaw")}
            samples = [{"t": t, "pose": pose} for t in (0, 0.5, 1)]
            track.write_text(json.dumps(dict(meta, samples=samples)), encoding="utf-8")
            for change in [{}, dict(meta, coordinate_frame="other"), dict(meta, map_version="v2")]:
                table.write_text(json.dumps(dict(points, **change)), encoding="utf-8")
                self.assertEqual(self.invoke(*args)[0], 2)
            table.write_text(json.dumps(dict(points, **meta)), encoding="utf-8")
            code, result = self.invoke(*args)
            self.assertEqual((code, result["status"]), (0, "arrived"))
            self.assertEqual(result["error_m"], 0)
            track.write_text(json.dumps(dict(meta, samples=samples[:2])), encoding="utf-8")
            code, result = self.invoke(*args)
            self.assertEqual((code, result["status"]), (1, "not_arrived"))
            self.assertFalse(result["finished"])


if __name__ == "__main__":
    unittest.main()
