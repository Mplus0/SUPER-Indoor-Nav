# 房间语义点表 · 郭晓冰联调说明

先用[四点样例](../scenes/zhiyi_rooms_sample.json)联调名称解析，再切换到[全量表](../scenes/zhiyi_rooms.json)。两份文件的字段和查找方式相同。全量表含 18 个教学房间、入口大厅和二楼露台。单层开放其中 14 个目标，双层开放全部 20 个目标。

## 名称到位姿

`rooms` 是按大写编号索引的对象。先用 `scene` 过滤，再匹配 `id`、`name` 或 `aliases`。仅有一个匹配时才返回目标。避免把“画室”或“声乐室”这样的类别自动绑定到第一间教室。

| 样例输入 | id | 中文名 | 目标 XYZ（m） | yaw（rad） |
|---|---|---|---|---|
| 大厅、起点 | LOBBY | 入口大厅 | −16, 3.48, 1.35 | +π/2 |
| A101、一号画室 | A101 | 画室 A101 | −35.5, 8.8, 1.35 | +π/2 |
| 合奏室、合奏厅 | M101 | 合奏厅 | 16.16, −5.7, 1.35 | −π/2 |
| V101、一号声乐室 | V101 | 声乐室 V101 | 3.26, 2.2, 1.35 | −π/2 |

以下示例只解析名称，不连接 ROS。在仓库根目录使用 Python 3 即可。全量表中的“露台”只匹配 `duplex`，在 `indoor` 应返回无匹配。

```python
import json
import unicodedata
from pathlib import Path

table = json.loads(Path("scenes/zhiyi_rooms_sample.json").read_text(encoding="utf-8"))

def key(text):
    return "".join(unicodedata.normalize("NFKC", text).casefold().split())

def resolve(text, scene):
    matches = [r for r in table["rooms"].values()
               if scene in r["scene"]
               and key(text) in {key(s) for s in [r["id"], r["name"], *r["aliases"]]}]
    return matches[0] if len(matches) == 1 else None

room = resolve("声乐室 v101", "indoor")
if room is not None:
    print(room["id"], room["door_pose"], room["goal_pose"])
```

- `door_pose` 和 `goal_pose` 均按 `[x,y,z,yaw]` 排列，位置是 `world` 系绝对米制坐标。yaw 绕 +Z 逆时针为正，零度朝 +X。ROS 四元数按 XYZW 填 `[0,0,sin(yaw/2),cos(yaw/2)]`。
- `floor` 取数字 1、2 或字符串 `outdoor`。首层 Z 为 1.35 m，二楼 Z 为 5.094 m，已计入 3.744 m 楼板标高。露台属于 `outdoor`，与二楼同高。双层需保留 Z，不能用二维目标覆盖。
- 大厅等于模拟器起点，`door_pose` 为 `null`。教学房间取门洞中心为过渡点，沿入室方向 1.5 m 为悬停点。露台从东梯井北侧穿过东侧门廊，过渡点为 `[33.2, -3.98, 5.094, 0]`。
- 首层教学房间另有 `bounds`，顺序为 `[xmin,xmax,ymin,ymax]`，仅供分房统计。名称解析无需读取此字段。
- 实际导航应在已建地图上检查路径和净空。过渡点用于规划穿门方向，避免把门框中心当作长时间悬停点。自主探索期间禁止读取两份点表或使用校验折线。

## 静态检查实测

[校验脚本](../scripts/verify_rooms.py)已在两份原始 XYZ 点云上执行。[逐点报告](rooms_verification.json)含文件 SHA-256、各点距离、逐段最小距离、校验折线和声乐室膨胀结果。各距离均从球心算到最近点云样本。

| 场景 | 点云样本 | 悬停点 | 门口过渡点 | 连续折线 | 最小目标距离 | 最小门口距离 | 最小路径距离 |
|---|---:|---:|---:|---:|---:|---:|---:|
| indoor | 4,564,615 | 14/14 | 13/13 | 14/14 | 0.690450 m | 0.510453 m | 0.510043 m |
| duplex | 15,889,462 | 20/20 | 19/19 | 20/20 | 0.690450 m | 0.510453 m | 0.510043 m |

两图的悬停点最小距离均出现在 A102，路径最小距离均出现在 V104。校验使用半径 0.45 m 的球形包络，检查楼板、吊顶、门楣高度限制，再将周边点云样本投影到每条闭线段，取最近距离。接触包络边界也判为失败。首层从主走廊出发，二楼从西梯上平台分两侧绕开梯井，露台经东侧门廊。校验范围限于各层进门或抵达目标的折线，不含上下楼梯、SUPER 轨迹和控制器跟踪。

## V101–V104 窄门风险

**建议保留默认 `inflation_resolution=0.1`、`inflation_step=3`。** 四扇门在静态膨胀图上均未封闭，但横向余量很小。1.02 m 门宽减去单侧各 0.30 m 后，名义通道宽 0.42 m。另按 0.45 m 包络检查，球心在物理门中心时单侧只余 0.06 m。这两项是独立判据，不能将膨胀值与包络半径相加。

脚本从 [configure.py](../docker/configure.py) 读取参数，按当前 ROG-Map 的角点原点索引和整数球形邻域，将真值点云栅格化。在 Z = 1.35 m、门前后各 0.60 m 区间检查同一 X 列能否直穿。两张地图均得到下表结果。

| 房间 | 门中心 X | 膨胀后可直穿列数 | 满足 0.45 m 包络的列中心 X | 该列最小剩余距离 |
|---|---:|---:|---:|---:|
| V101 | 3.26 m | 3 | 3.25 m | 5.00 cm |
| V102 | 10.58 m | 3 | 10.55 m | 3.00 cm |
| V103 | 21.74 m | 3 | 21.75 m | 5.00 cm |
| V104 | 29.06 m | 3 | 29.05 m | 5.00 cm |

**四扇门都只有中间一列满足包络。** 尤其 V102，栅格中心已偏离物理门中心 3 cm。建议以点表的物理门中心为参考，门前对齐，低速垂直穿门，先观察 `/fsm_node/rog_map/inf_occ` 和实飞横向偏差。若局部图封门，先排查误占据、时延及定位偏差。确有必要时才在独立仿真中对比 `inflation_step=2`，并重新检查整段净空。减小膨胀不会增加物理门宽。

真值点云按 5 cm 体素采样。以上是静态样本距离与栅格估算，不代表实飞余量保证。尚未进行 ROS 飞行测试。

## 复现

仅依赖 Python 3 和 NumPy，无需启动 ROS。修改门表或语义字段时先更新[生成器](../scripts/build_rooms.py)，再重新生成两份 JSON。只校验已有点表时，直接运行最后两行。

```bash
python3 scripts/build_rooms.py
mkdir -p outputs
python3 scripts/verify_rooms.py > outputs/rooms.json
```

标准输出为 JSON，终端另显示逐场景结论和窄门提示。返回码 0 表示全部通过。编号、别名、样例、场景散列或几何检查失败时返回非零。
