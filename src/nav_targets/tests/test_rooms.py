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

    def resolve(self, text, scene="duplex"):
        return resolve_target({"kind":"name","name":text}, self.table, scene)

    def test_all_terms(self):
        rows = list(room_rows(self.table, "duplex"))
        self.assertEqual(len(rows), 20)
        for r in rows:
            for text in [r["id"], r["name"], *r["aliases"]]:
                obj = self.resolve(text)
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
        for text in ("大厅","声乐室","画室","未登记"):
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
        with patch("src.nav_targets.ros1.run_goal") as run, patch.dict("os.environ", SCENE="unknown"):
            with redirect_stdout(io.StringIO()) as output:
                code = main(["--ros","--table",str(ROOMS),"--name","露台",
                             "--radius",".3","--hold","1","--timeout","10","--max-gap",".5"])
            self.assertEqual(code, 2)
            self.assertFalse(json.loads(output.getvalue())["published"])
            run.assert_not_called()

    def test_menu(self):
        answers = ["2","一号画室","2","露台","2","#1","1","-16，3.48 1.35 0","0"]
        with patch("builtins.input",side_effect=answers), redirect_stdout(io.StringIO()) as out:
            self.assertEqual(interactive.main(["--scene","duplex"]), 0)
        self.assertIn("二楼露台",out.getvalue())
        self.assertEqual(out.getvalue().count("[已解析]"),4)
        self.assertIn("门口  x=-35.5",out.getvalue())

    def test_avoidance_updates_do_not_resubmit_room(self):
        from unittest.mock import Mock
        from src.nav_targets.semantic_ui import menu
        nav=Mock()
        task=dict(task_id=9, state='flying', waypoint_index=1, waypoint_count=8,
                  replans=0,pose=dict(x=-14.,y=5.5,z=1.35),error_m=15.)
        nav.navigate.return_value=task
        nav.get_status.side_effect=[
            dict(task,state='pausing',avoidance='aside_back'),
            dict(task,state='paused',avoidance='waiting'),
            dict(task,state='paused',avoidance='checking'),
            dict(task,state='planning',avoidance='resuming'),
            dict(task,state='arrived',error_m=.05)]
        with patch('builtins.input',side_effect=['P101','q']), patch('time.sleep'), redirect_stdout(io.StringIO()) as output:
            menu(nav)
        for label in ['向侧后方让行','悬停等待行人通过','确认通道已清空','恢复原任务','已到达']:
            self.assertIn(label,output.getvalue())
        nav.navigate.assert_called_once()
        nav.resume.assert_not_called()
        nav.cancel.assert_not_called()
