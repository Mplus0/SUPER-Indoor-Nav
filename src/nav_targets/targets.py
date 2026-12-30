"""Resolve either form of input into one position and heading."""

import math
from dataclasses import dataclass
from typing import Optional


def number(value, field):
    if type(value) not in (int, float):
        raise ValueError(f"{field} 必须是有限数值")
    try:
        if math.isfinite(value):
            return float(value)
    except OverflowError:
        pass
    raise ValueError(f"{field} 必须是有限数值")


def label(value, field):
    if not isinstance(value, str) or not value.strip():
        raise ValueError(f"{field} 必须是非空字符串")
    return value.strip()


def check_fields(obj, required, optional=()):
    if not isinstance(obj, dict):
        raise ValueError("需要 JSON 对象")
    missing = set(required) - obj.keys()
    extra = obj.keys() - set(required) - set(optional)
    if missing:
        raise ValueError("缺少字段 " + ", ".join(sorted(missing)))
    if extra:
        raise ValueError("多余字段 " + ", ".join(sorted(extra)))


@dataclass(frozen=True)
class Pose:
    x: float
    y: float
    z: float
    yaw: float

    def __post_init__(self):
        for field in ("x", "y", "z", "yaw"):
            number(getattr(self, field), field)


@dataclass(frozen=True)
class Target:
    pose: Pose
    name: Optional[str] = None
    point_id: Optional[str] = None
    table_version: Optional[str] = None
    map_version: Optional[str] = None
    coordinate_frame: Optional[str] = None


def resolve_target(request, table=None):
    """Validate the request before passing a single pose to downstream code."""
    if not isinstance(request, dict):
        raise ValueError("目标必须是 JSON 对象")
    fields = ("x", "y", "z", "yaw")
    if request.get("kind") == "coord":
        check_fields(request, ("kind", *fields))
        return Target(Pose(*(request[k] for k in fields)))

    if request.get("kind") != "name":
        raise ValueError("kind 只能是 coord 或 name")
    check_fields(request, ("kind", "name"))
    name = label(request["name"], "name")
    if not isinstance(table, dict) or not isinstance(table.get("points"), list):
        raise ValueError("名称输入需要含 points 数组的点表")
    version = label(table.get("version"), "version")
    if table.get("units") != {"x": "m", "y": "m", "z": "m", "yaw": "rad"}:
        raise ValueError("点表单位必须为 x/y/z 米、yaw 弧度")

    ids = set()
    matches = {}
    for point in table["points"]:
        if not isinstance(point, dict):
            raise ValueError("点表中的每一项都必须是对象")
        pid = label(point.get("id"), "点编号")
        if pid in ids:
            raise ValueError(f"重复的点编号 {pid}")
        ids.add(pid)
        if label(point.get("name"), f"{pid}.name") == name:
            matches[pid] = point
    if not matches:
        raise ValueError(f"找不到名称 {name}")
    if len(matches) > 1:
        raise ValueError(f"名称重复 {name}，候选编号 " + ", ".join(matches))
    pid, point = next(iter(matches.items()))
    pose = Pose(*(point.get(k) for k in fields))
    return Target(pose, name, pid, version,
                  label(table.get("map_version"), "map_version"),
                  label(table.get("coordinate_frame"), "coordinate_frame"))
