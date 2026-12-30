# 郭晓冰 · 目标入口与离线到达判定

从仓库根目录运行，使用 Python 3.8+ 标准库。模块只处理目标和位姿记录，不连接 ROS、不启动仿真、不发送飞行指令。所有命令输出 JSON，`offline` 固定为 `true`。

## 核对同一个目标

```sh
python -m src.nav_targets --coord 2.4 -1.2 1.35 0.5
python -m src.nav_targets --name 云纸展厅 --table src/nav_targets/examples/points.json
python -m unittest discover -s src/nav_targets/tests -v
```

两条输入应返回同一个 `target.pose`。第二条还会返回点编号 `P01` 和点表版本 `demo-v1`。将名称换成“星砂回廊”会提示重名并列出 P02、P03，换成“月帆阅览室”会提示找不到。示例点位均为虚构，不能用于导航。

也可用 `--request 文件路径` 读取以下任意一个 JSON 对象，名称模式仍需 `--table`。

```json
{"kind":"coord","x":2.4,"y":-1.2,"z":1.35,"yaw":0.5}
```

```json
{"kind":"name","name":"云纸展厅"}
```

- `resolve_target(request, table=None)` 是共用入口。坐标输入不读点表。名称去首尾空白后按完整字符串匹配，只接受唯一命中。两个分支都由 `Pose` 检查四个有限数值，位置用米，yaw 用弧度。
- 点表沿用[交接样例](examples/points.json)。必填版本、地图版本、坐标系、单位和 `points`，每个点有唯一字符串编号、名称和四个位姿字段。只查 `points`，忽略样例中的 `queries`。
- 将来由同一规划与执行模块接收 `Target.pose`。入口不检查可达性，不转换坐标，也不修改高度。当前仓库单层配置会覆盖目标高度，联调时须核对最终生效的 Z。

## 用位姿记录核对反馈

把下面的单元测试数据保存为 `track.json`。其中 `fixture` 和 `test-v1` 仅代表虚构的测试坐标系与地图。所有时间均为从本目标开始起算的秒数。

```json
{
  "coordinate_frame": "fixture",
  "map_version": "test-v1",
  "samples": [
    {"t": 0.0, "pose": {"x": 2.4, "y": -1.2, "z": 1.45, "yaw": 0.5}},
    {"t": 0.5, "pose": {"x": 2.4, "y": -1.2, "z": 1.45, "yaw": 0.5}},
    {"t": 1.0, "pose": {"x": 2.4, "y": -1.2, "z": 1.45, "yaw": 0.5}}
  ]
}
```

```sh
python -m src.nav_targets --coord 2.4 -1.2 1.35 0.5 --track track.json --radius 0.2 --hold 1 --timeout 4 --max-gap 0.5
```

此例预期位置误差约 0.1 米、保持 1 秒，返回 `arrived`。命令中的参数只用于演示，正式阈值待确认。命令行要求四个判定参数全部显式给出。

坐标输入按记录的坐标系解释，调用方须确认二者一致。名称输入额外核对地图版本与坐标系。元数据为“待确认”时仅支持解析，不能据此判定到达。单元测试在临时点表中写入虚构标识，以验证两种输入的反馈一致性。

每个最终目标单独创建 `ArrivalMonitor(target, radius=..., hold=..., timeout=..., max_gap=...)`，依时间严格递增调用 `update(t, pose, failure=None)`。按三维欧氏距离判定，记录 yaw，是否考核 yaw 待确认。出界、缺失位姿或采样间隔过长会中断保持计时。缺测可写 `{"t":2.0}`，失败可写 `{"t":2.0,"failure":"不可达"}`。超时以记录里的时间为准，记录提前结束不会补造样本。首次终态之后停止读取。

| 状态 | 退出码 | 含义 |
|---|---|---|
| `resolved` | 0 | 仅完成解析，未下发 |
| `arrived` | 0 | 离线记录满足指定条件 |
| `not_arrived` | 1 | `finished=false` 表示尚未到达，`true` 表示超时或明确失败 |
| `invalid_input` | 2 | 格式、点表、元数据或参数有误，查看 `reason` |

`last_pose`、`last_pose_t` 和 `error_m` 指向最近一次有效观测，未收到有效位姿时为 `null`。在截止时刻恰好完成保持可判到达，明确失败优先。联调话题、消息类型、地图坐标约定和到达阈值仍待确认。
