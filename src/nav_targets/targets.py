"""Resolve either form of input into one position and heading."""

import math
import hashlib
import json
import unicodedata
from pathlib import Path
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
    door_pose: Optional[Pose] = None
    floor: Optional[object] = None
    scene: Optional[str] = None


ROOT = Path(__file__).resolve().parents[2]
ROOMS = ROOT / "scenes/zhiyi_rooms.json"


def key(text):
    return "".join(unicodedata.normalize("NFKC", label(text, "名称")).casefold().split())


def room_rows(table, scene):
    if scene not in ("indoor", "duplex"):
        raise ValueError("场景必须是 indoor 或 duplex")
    if (table.get("frame") != "world" or table.get("pose_order") != ["x", "y", "z", "yaw"]
            or table.get("units") != ["m", "m", "m", "rad"]
            or not isinstance(table.get("rooms"), dict)):
        raise ValueError("房间表的 frame、pose_order、units 或 rooms 无效")
    for code, row in table["rooms"].items():
        if (not isinstance(row, dict) or row.get("id") != code
                or not isinstance(row.get("scene"), list) or not isinstance(row.get("aliases"), list)):
            raise ValueError(f"房间 {code} 元数据无效")
        if scene in row["scene"]:
            yield row


def room_target(name, table, scene):
    matches = [row for row in room_rows(table, scene)
               if key(name) in {key(v) for v in [row["id"], row.get("name"), *row["aliases"]]}]
    if not matches:
        raise ValueError(f"{scene} 找不到名称 {name}")
    if len(matches) > 1:
        raise ValueError("名称重复，候选编号 " + ", ".join(r["id"] for r in matches))
    row = matches[0]
    def unpack(field):
        value = row.get(field)
        if not isinstance(value, list) or len(value) != 4:
            raise ValueError(f"{row['id']} 的 {field} 无效")
        return Pose(*value)
    door = None if row["id"] == "LOBBY" else unpack("door_pose")
    floor = row.get("floor")
    if type(floor) is bool or floor not in (1, 2, "outdoor") or (scene == "indoor" and floor != 1):
        raise ValueError("楼层与场景不符")
    # The shared room files describe both scenes. Bind the selected scene to
    # its committed map hash, then check it against the live simulator.
    manifest = (ROOT / "docker/maps.sha256").read_text().splitlines()
    digest = dict(line.split()[::-1] for line in manifest)[f"scenes/zhiyi_{scene}.pcd"]
    data = json.dumps(table, ensure_ascii=False, sort_keys=True, separators=(",", ":"))
    version = "rooms-" + hashlib.sha256(data.encode()).hexdigest()[:12]
    return Target(unpack("goal_pose"), row["name"], row["id"], version,
                  digest, "world", door, floor, scene)


def resolve_target(request, table=None, scene="indoor"):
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
    if isinstance(table, dict) and "rooms" in table:
        return room_target(name, table, scene)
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
