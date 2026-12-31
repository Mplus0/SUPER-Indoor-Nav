"""Room menu for the running duplex navigation service."""

import argparse
import time

from . import resolve_target
from .__main__ import read_json
from .interactive import parse_request
from .targets import ROOMS, room_rows


PHASES = {
    "planning": "规划中", "flying": "飞行中", "recovering": "正在恢复",
    "pausing": "正在暂停", "paused": "已暂停", "cancelling": "正在取消",
    "changing": "正在更换目标",
}

AVOIDANCE = {
    "monitoring": "走廊监视中", "braking": "减速让行", "aside": "侧移让行",
    "aside_back": "向侧后方让行", "waiting": "悬停等待行人通过",
    "checking": "确认通道已清空", "resuming": "恢复原任务",
    "stale": "等待有效雷达观测", "fault": "扫描保护触发，请检查后手动恢复",
}


def show_rooms(table):
    print("可选地点  ·  duplex")
    for i, room in enumerate(room_rows(table, "duplex"), 1):
        print(f"  #{i:<2}  {room['id']:<7}  {room['name']}")


def select_room(text, table):
    if text.isdecimal():
        text = "#" + text
    return resolve_target(parse_request("2", text, table), table)


def follow(nav, target, task, timeout=180):
    """Monitor only the accepted task. Never resubmit or cancel on timeout."""
    task_id = task["task_id"]
    name = f"{target.point_id} {target.name}"
    print(f"[当前目标] {name}  ·  任务 {task_id}  ·  "
          f"world ({target.pose.x:g}, {target.pose.y:g}, {target.pose.z:g}) m")
    deadline = time.monotonic() + timeout
    previous = None
    while True:
        if task["task_id"] != task_id:
            print(f"[跟踪结束] {name} 的任务已被替换。")
            return
        state = task["state"]
        if state in ("failed", "cancelled"):
            label = "导航失败" if state == "failed" else "已取消"
            print(f"[{label}] {name}  ·  {task.get('reason') or '服务未提供原因'}")
            return
        if state != "arrived" and state not in PHASES:
            print(f"[结果未知] {name}  ·  服务状态 {state}")
            return

        avoidance = AVOIDANCE.get(task.get("avoidance"))
        progress = (state, task["waypoint_index"], task["waypoint_count"], task["replans"], avoidance)
        if progress != previous:
            pos = task["pose"]
            detail = (f"位置 ({pos['x']:.3f}, {pos['y']:.3f}, {pos['z']:.3f}) m"
                      f"  ·  目标误差 {task['error_m']:.4f} m")
            if state == "arrived":
                print(f"[已到达] {name}  ·  {detail}")
                return
            phase = PHASES[state]
            if state == "flying":
                phase += f" {task['waypoint_index']}/{task['waypoint_count']}"
            if avoidance:
                phase += f"  ·  {avoidance}"
            print(f"[导航中] {name}  ·  {phase}  ·  {detail}", flush=True)
            previous = progress
        if time.monotonic() >= deadline:
            print(f"[结果未知] 等待任务 {task_id} 超时，未取消任务。")
            return
        time.sleep(.25)
        task = nav.get_status()


def menu(nav, timeout=180):
    table = read_json(ROOMS)
    show_rooms(table)
    while True:
        text = input("输入序号、房号或房名（L 列表，Q 退出）> ").strip()
        if text.lower() in ("q", "exit"):
            return
        if text.lower() == "l":
            show_rooms(table)
            continue
        try:
            target = select_room(text, table)
            if table != read_json(ROOMS):
                raise ValueError("点表已更改，请重启菜单")
        except ValueError as exc:
            print(f"[输入无效] {exc}，未下发。")
            continue

        p = target.pose
        try:
            task = nav.navigate(p.x, p.y, p.z, p.yaw)
        except ValueError as exc:
            print(f"[请求被拒绝] {target.point_id}  ·  {exc}")
            continue
        follow(nav, target, task, timeout)


def main():
    try:
        import rospy
        from src.duplex_route.client import Navigator
    except ImportError as exc:
        print(f"[服务不可用] {exc}，请在已编译的导航容器中运行。")
        return 2
    parser = argparse.ArgumentParser(description="选房并等待导航结果")
    parser.add_argument("--timeout", type=int, default=180, help="每次等候的最长秒数，超时保留任务")
    args = parser.parse_args(rospy.myargv()[1:])
    if args.timeout <= 0:
        parser.error("--timeout 必须大于 0")
    try:
        menu(Navigator(), args.timeout)
    except EOFError:
        return 0
    except KeyboardInterrupt:
        print("\n退出菜单不会取消已受理的任务。")
        return 130
    except (ValueError, OSError, RuntimeError, rospy.ROSException, rospy.ServiceException) as exc:
        print(f"[交互失败] {exc}。请查询导航状态，未自动重发。")
        return 2
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
