"""Chinese terminal menu for the shared offline / ROS 1 target entry point."""

import argparse
import json
import os
import subprocess
import sys
from dataclasses import asdict
from decimal import Decimal
from pathlib import Path

from . import resolve_target
from .__main__ import read_json
from .targets import ROOMS, label, room_rows


FIELDS = ("x", "y", "z", "yaw")
POLICY = ("radius", "hold", "timeout", "max_gap")


def parse_args(argv):
    parser = argparse.ArgumentParser(
        prog="python -m src.nav_targets.interactive", allow_abbrev=False,
        description="连续输入坐标或名称。默认离线，只有 --ros 会向仿真发送目标。")
    parser.add_argument("--table", type=Path, default=ROOMS, help="默认使用团队房间表")
    parser.add_argument("--scene", choices=["indoor", "duplex"], default=os.getenv("SCENE","indoor"))
    parser.add_argument("--ros", action="store_true", help="在当前 Noetic 仿真内逐个发送目标")
    parser.add_argument("--radius", type=float, help="位置误差上限（米）")
    parser.add_argument("--hold", type=float, help="连续保持时长（秒）")
    parser.add_argument("--timeout", type=float, help="超时（秒）")
    parser.add_argument("--max-gap", type=float, help="最大帧间隔（秒）")
    args = parser.parse_args(argv)
    if args.ros:
        if any(getattr(args, key) is None for key in POLICY):
            parser.error("仿真需要 --radius --hold --timeout --max-gap")
    elif any(getattr(args, key) is not None for key in POLICY):
        parser.error("离线菜单仅解析输入，请移除判定参数")
    return args


def pose_text(pose):
    return "  ".join(f"{k}={pose[k]:.6g}" for k in FIELDS)


def list_places(path, scene):
    if path is None:
        print("未指定点表。可以输入坐标，名称模式需要 --table。")
        return None
    try:
        table = read_json(path)
        if isinstance(table, dict) and "rooms" in table:
            print(f"{scene}  ·  {path.name}  ·  world")
            for i, row in enumerate(room_rows(table, scene), 1):
                print(f"  #{i}   {row['id']}   {row['name']}   {row['goal_pose']}")
            return table
        if not isinstance(table, dict) or not isinstance(table.get("points"), list):
            raise ValueError("点表需要 points 数组")
        print(f"点表 {path}  ·  {table.get('version', '未知版本')}  ·  "
              f"坐标系 {table.get('coordinate_frame', '待确认')}")
        if table.get("usage"):
            print(table["usage"])
        for i, row in enumerate(table["points"], 1):
            if not isinstance(row, dict):
                raise ValueError(f"第 {i} 个点应为对象")
            name = label(row.get("name"), f"第 {i} 个点的名称")
            coords = "  ".join(f"{k}={row.get(k, '?')}" for k in FIELDS)
            print(f"  #{i}  {row.get('id', '?')}  {name}  {coords}")
        if not table["points"]:
            print("此表暂无地点。")
        return table
    except ValueError as exc:
        print(f"[点表不可用] {exc}。仍可输入坐标，修复后选 3 重新加载。")
        return None


def parse_request(mode, raw, table, scene="indoor"):
    if mode == "1":
        fields = raw.replace("，", " ").replace(",", " ").split()
        try:
            if len(fields) != len(FIELDS):
                raise ValueError
            return dict(zip(FIELDS, map(float, fields)), kind="coord")
        except ValueError as exc:
            raise ValueError("请按 x y z yaw 输入四个数，位置用米，朝向用弧度") from exc
    if table is None:
        raise ValueError("名称模式需要可用点表")
    if raw.startswith("#") and raw[1:].isdecimal():
        index = int(raw[1:])
        rows = list(room_rows(table, scene)) if "rooms" in table else table["points"]
        if not 1 <= index <= len(rows):
            raise ValueError("序号超出当前点表范围")
        # Even a numbered choice must satisfy the common uniqueness check.
        raw = rows[index - 1]["id" if "rooms" in table else "name"]
    return {"kind": "name", "name": raw}


def run_ros(args, target):
    command = [sys.executable, "-B", "-m", "src.nav_targets", "--ros", "--scene", args.scene]
    for key in POLICY:
        command.extend(["--" + key.replace("_", "-"), str(getattr(args, key))])
    if target.name is None:
        # argparse treats negative scientific notation as another CLI flag.
        numbers = [format(Decimal(str(v)), "f") for v in asdict(target.pose).values()]
        command.extend(["--coord", *numbers])
    else:
        command.extend([f"--name={target.name}", f"--table={args.table}"])
    print("[仿真] 正在检查环境并等待本次目标的结果…", flush=True)
    # A fresh process keeps each rospy node and its subscriber lifecycle separate.
    proc = subprocess.run(command, stdin=subprocess.DEVNULL, stdout=subprocess.PIPE,
                          encoding="utf-8", timeout=args.timeout + 45)
    result = json.loads(proc.stdout)
    status = result.get("status") if isinstance(result, dict) else None
    labels = {"arrived": (0, "已到达"), "not_arrived": (1, "未到达"),
              "invalid_input": (2, "输入无效"), "unavailable": (3, "环境未就绪")}
    if status not in labels or proc.returncode != labels[status][0]:
        raise RuntimeError("结果与进程退出状态不一致")
    print(f"[{labels[status][1]}] {result['reason']}")
    if result.get("last_pose"):
        print("最近位姿  " + pose_text(result["last_pose"]))
    if result.get("elapsed_s") is not None:
        error = result.get("error_m")
        text = "未知" if error is None else f"{error:.4f} 米"
        print(f"位置误差 {text}  ·  连续保持 {result['held_s']:.3f} 秒"
              f"  ·  用时 {result['elapsed_s']:.3f} 秒")
    if result.get("published") and status != "arrived":
        print("监测已结束，目标可能仍在执行。请核对仿真状态后再继续。")


def main(argv=None):
    args = parse_args(argv)
    print("目标导航  /  " + ("ROS 1 仿真 · 回车提交后发送" if args.ros else "离线 · 仅解析目标"))
    print("位置 x y z 用米，yaw 用弧度。目标输入留空可返回菜单。")
    table = list_places(args.table, args.scene)
    try:
        while True:
            choice = input("\n1 坐标   2 地点   3 重载点表   0 退出  > ").strip()
            if choice.lower() in ("0", "q", "exit"):
                return 0
            if choice == "3":
                table = list_places(args.table, args.scene)
                continue
            if choice not in ("1", "2"):
                print("请输入 1、2、3 或 0。")
                continue
            raw = input("x y z yaw  > " if choice == "1" else "完整地点名或 #序号  > ").strip()
            if not raw:
                continue
            try:
                request = parse_request(choice, raw, table, args.scene)
                target = resolve_target(request, table, args.scene)
                if target.name and args.ros and read_json(args.table) != table:
                    raise ValueError("点表已更改，请选 3 重新加载后再提交")
            except ValueError as exc:
                print(f"[输入无效] {exc}，未下发。")
                continue
            if target.name:
                print(f"地点  {target.name}  ·  {target.point_id}  ·  {target.table_version}")
                if target.scene:
                    print(f"楼层  {target.floor}  ·  门口  " +
                          (pose_text(asdict(target.door_pose)) if target.door_pose else "无"))
            print("目标  " + pose_text(asdict(target.pose)))
            if not args.ros:
                print("[已解析] 未下发，未判定到达。")
                continue
            try:
                run_ros(args, target)
            except (OSError, RuntimeError, ValueError, subprocess.TimeoutExpired) as exc:
                print(f"[结果未知] {exc}。请检查仿真状态，不会自动重发。")
    except EOFError:
        return 0
    except KeyboardInterrupt:
        print("\n已退出菜单。退出不会取消规划器已接收的目标。")
        return 130


if __name__ == "__main__":
    sys.stdout.reconfigure(encoding="utf-8", errors="backslashreplace")
    sys.exit(main())
