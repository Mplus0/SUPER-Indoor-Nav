import io
import json
import math
import unittest
from contextlib import redirect_stdout
from unittest.mock import patch

from src.nav_targets import resolve_target
from src.nav_targets.__main__ import main, read_json
from src.nav_targets.targets import ROOMS, room_rows
from src.nav_targets import interactive


class RoomTests(unittest.TestCase):
    def setUp(self):
        self.table = read_json(ROOMS)

    def resolve(self, text, scene="indoor"):
        return resolve_target({"kind":"name","name":text}, self.table, scene)

    def test_all_terms(self):
        for scene, expected in (("indoor", 14), ("duplex", 20)):
            rows = list(room_rows(self.table, scene))
            self.assertEqual(len(rows), expected)
            for r in rows:
                for text in [r["id"], r["name"], *r["aliases"]]:
                    obj = self.resolve(text, scene)
                    self.assertEqual(obj.point_id, r["id"])
                    self.assertEqual(obj.floor, r["floor"])
                    self.assertEqual(list(vars(obj.pose).values()), r["goal_pose"])
                    self.assertEqual(list(vars(obj.door_pose).values()) if obj.door_pose else None,
                                     r["door_pose"])

    def test_handover_sample(self):
        sample = read_json(ROOMS.with_name("zhiyi_rooms_sample.json"))
        self.assertEqual(set(sample["rooms"]), {"LOBBY","A101","V101","M101"})
        for text, code in [("声乐室 ｖ１０１","V101"),("合奏室","M101"),
                           ("大厅","LOBBY"),("一号画室","A101")]:
            obj = resolve_target({"kind":"name","name":text}, sample)
            self.assertEqual(obj.point_id, code)
            self.assertEqual(obj.pose, self.resolve(text).pose)

    def test_reject_ambiguous_or_absent(self):
        self.table["rooms"]["A101"]["aliases"].append("大厅")
        for text in ("大厅","声乐室","画室","露台","未登记"):
            with self.assertRaises(ValueError):
                self.resolve(text)
        self.assertEqual(self.resolve("露台", "duplex").pose.z, 5.094)

    def test_invalid_pose(self):
        for field in ["door_pose","goal_pose"]:
            row = self.table["rooms"]["A101"]
            row[field][2] = math.inf
            with self.assertRaises(ValueError):
                self.resolve("A101")
            row[field][2] = 1.35

    def test_wrong_scene_does_not_publish(self):
        with patch("src.nav_targets.ros1.run_goal") as run, patch.dict("os.environ", SCENE="indoor"):
            with redirect_stdout(io.StringIO()) as output:
                code = main(["--ros","--table",str(ROOMS),"--name","露台",
                             "--radius",".3","--hold","1","--timeout","10","--max-gap",".5"])
            self.assertEqual(code, 2)
            self.assertFalse(json.loads(output.getvalue())["published"])
            run.assert_not_called()

    def test_menu(self):
        answers = ["2","一号画室","2","露台","2","#1","1","-16，3.48 1.35 0","0"]
        with patch("builtins.input",side_effect=answers), redirect_stdout(io.StringIO()) as out:
            self.assertEqual(interactive.main(["--scene","indoor"]), 0)
        self.assertIn("找不到名称",out.getvalue())
        self.assertEqual(out.getvalue().count("[已解析]"),3)
        self.assertIn("门口  x=-35.5",out.getvalue())
