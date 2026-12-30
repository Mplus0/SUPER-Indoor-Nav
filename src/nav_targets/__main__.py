"""Resolve targets offline by default. Only --ros connects to the simulator."""

import argparse
import json
import os
import sys
from dataclasses import asdict
from pathlib import Path

from . import ArrivalMonitor, Pose, resolve_target
from .targets import check_fields, label


class Arguments(argparse.ArgumentParser):
    def error(self, message):
        print(json.dumps({"offline": True, "status": "invalid_input", "reason": message},
                         ensure_ascii=False))
        self.exit(2)


def unique_object(pairs):
    obj = {}
    for key, value in pairs:
        if key in obj:
            raise ValueError(f"JSON 字段重复 {key}")
        obj[key] = value
    return obj


def read_json(path):
    try:
        return json.loads(Path(path).read_text(encoding="utf-8-sig"),
                          object_pairs_hook=unique_object)
    except (OSError, ValueError) as exc:
        raise ValueError(f"无法读取 {path}，{exc}") from exc


def evaluate(target, track, settings):
    check_fields(track, ("map_version", "coordinate_frame", "samples"))
    for key in ("map_version", "coordinate_frame"):
        recorded = label(track[key], key)
        expected = getattr(target, key)
        if "待确认" in (expected, recorded):
            raise ValueError(f"{key} 待确认，仅允许解析目标")
        if expected is not None and expected != recorded:
            raise ValueError(f"点表与位姿记录的 {key} 不一致")
    samples = track["samples"]
    if not isinstance(samples, list) or not samples:
        raise ValueError("samples 必须为非空数组")
    monitor = ArrivalMonitor(target, **settings)
    for index, sample in enumerate(samples):
        try:
            check_fields(sample, ("t",), ("pose", "failure"))
            pose = sample.get("pose")
            if pose is not None:
                check_fields(pose, ("x", "y", "z", "yaw"))
                pose = Pose(**pose)
            result = monitor.update(sample["t"], pose, sample.get("failure"))
        except ValueError as exc:
            raise ValueError(f"samples[{index}] {exc}") from exc
        if result["finished"]:
            break
    return result


def main(argv=None):
    parser = Arguments(prog="python -m src.nav_targets", allow_abbrev=False,
                       description="默认离线。仅 --ros 会在项目仿真中下发目标。")
    group = parser.add_mutually_exclusive_group(required=True)
    group.add_argument("--coord", nargs=4, type=float, metavar=("X", "Y", "Z", "YAW"))
    group.add_argument("--name", help="点表中的地点全名")
    group.add_argument("--request", help="交接稿格式的单个 JSON 请求文件")
    parser.add_argument("--table", help="名称输入所需的 JSON 点表")
    parser.add_argument("--scene", choices=["indoor", "duplex"], help="默认使用 SCENE 或 indoor")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--track", help="带相对时间的 JSON 位姿记录")
    mode.add_argument("--ros", action="store_true", help="连接当前 Noetic 仿真并发送一次目标")
    parser.add_argument("--radius", type=float, help="位置误差上限，米")
    parser.add_argument("--hold", type=float, help="连续保持时长，秒")
    parser.add_argument("--timeout", type=float, help="任务超时，秒")
    parser.add_argument("--max-gap", type=float, help="允许的最大采样间隔，秒")
    args = parser.parse_args(argv)
    output = {"offline": not args.ros}
    if args.ros:
        output["published"] = False
    try:
        if args.request is not None:
            request = read_json(args.request)
        elif args.coord is not None:
            request = dict(zip(("x", "y", "z", "yaw"), args.coord), kind="coord")
        else:
            request = {"kind": "name", "name": args.name}
        table = None
        if isinstance(request, dict) and request.get("kind") == "name" and args.table:
            table = read_json(args.table)
        scene = args.scene or os.environ.get("SCENE") or "indoor"
        if args.ros and args.scene and args.scene != os.environ.get("SCENE"):
            raise ValueError("指定场景与当前仿真不符")
        target = resolve_target(request, table, scene)
        output.update(request=request, target=asdict(target))
        if target.scene:
            output["target"]["goal_pose"] = asdict(target.pose)
        settings = {k: getattr(args, k) for k in ("radius", "hold", "timeout", "max_gap")}
        if args.ros:
            from .ros1 import run_goal
            if None in settings.values():
                raise ValueError("仿真必须指定 --radius --hold --timeout --max-gap")
            output.update(settings=settings)
            run_goal(target, settings, output)
        elif args.track is not None:
            if None in settings.values():
                raise ValueError("核对位姿必须指定 --radius --hold --timeout --max-gap")
            track = read_json(args.track)
            output.update(evaluate(target, track, settings))
            output.update(settings=settings, map_version=track["map_version"],
                          coordinate_frame=track["coordinate_frame"])
        elif any(v is not None for v in settings.values()):
            raise ValueError("提供判定参数时必须指定 --track 或 --ros")
        else:
            output.update(status="resolved", reason="仅完成解析，未下发、未判定到达")
    except ValueError as exc:
        output.update(status="invalid_input", reason=str(exc))
    except RuntimeError as exc:
        output.update(status="unavailable", reason=str(exc))
    print(json.dumps(output, ensure_ascii=False, allow_nan=False, indent=2))
    return {"resolved": 0, "arrived": 0, "not_arrived": 1,
            "invalid_input": 2, "unavailable": 3}[output["status"]]


if __name__ == "__main__":
    sys.stdout.reconfigure(encoding="utf-8", errors="backslashreplace")
    sys.exit(main())
