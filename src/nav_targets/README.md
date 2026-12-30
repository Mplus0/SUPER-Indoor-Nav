# 郭晓冰 · 共用目标入口与到达判定

从仓库根目录运行。默认采用 Python 3.8+ 标准库离线解析。只有显式指定 `--ros` 才会连接当前 Noetic 仿真并发布一次目标。命令行输出 JSON，`offline` 标明当前模式。

## 交接用房间表与交互菜单

按[团队房间接口](../../docs/rooms.md)先过滤场景，再匹配编号、中文名或别名。兼容全角、大小写、空格。只有唯一匹配时才交付 `point_id`、`floor`、`door_pose`、`goal_pose`。大厅没有门口点。位置为 world 系绝对米制坐标，yaw 零向为 +X，绕 +Z 逆时针为正，单位弧度。表版本取规范化 JSON 的 SHA-256 前 12 位，场景版本来自仓库地图清单。禁止将房间表用于自主探索。

```bash
python -m src.nav_targets --name 一号画室 --table scenes/zhiyi_rooms_sample.json
python -m src.nav_targets --scene duplex --name 露台 --table scenes/zhiyi_rooms.json
python -m src.nav_targets.interactive
```

菜单默认使用团队全表。选 1 输入四个数，选 2 输入房号、别名或当前列表的 `#序号`，选 3 刷新，选 0 退出。在已启动的 nav 容器内进入 `/project`，可执行以下命令。ROS 模式下按回车直接发送，当前入口只发布最终悬停点。门口位姿留给上层规划决策，不自动在门槛停留。超时结束监测，未撤回已发送的目标。

```bash
python3 -B -m src.nav_targets.interactive --ros --radius 0.30 --hold 1 --timeout 30 --max-gap 0.5
```

## 单独复跑已知场景实验

从仓库根目录依次运行，不与其他使用同一工作卷的仿真并行。脚本为每例单独设置出生点。测试表只用于已知场景目标验收。默认膨胀步数 3，限速 1.5 m/s，窄门与上楼用 1.0 m/s。判定保持 1 秒、半径 0.30 米、最大帧间隔 0.5 秒，每段限时 24 秒。超时对照例用 1.2 秒，墙体目标用 10 秒。记录在卷内 `/ws/target-runs/<用例>/`，重跑前导出原有记录。

```bash
docker compose run --rm -T nav exec python3 -B /project/src/nav_targets/tests/flight_suite.py art
docker compose run --rm -T nav exec python3 -B /project/src/nav_targets/tests/flight_suite.py stairs
```

双层场景的首层用例为 `art vocal music lobby corridor direct between staged timeout blocked`，楼梯与二楼用例为 `stairs upper`。其中 corridor、staged、stairs 是分段测试，其余仅发送单个目标。`result.json` 的 `verified` 表示所有分段到达，`expectation_met` 表示符合用例预期。墙内用例要求检测到障碍并且未发布目标，超时用例要求发布一次后按时返回超时。两者均不计入到达率。超时只说明限时内未达到条件，不能证明目标不可达。自动规划和执行仍由 SUPER 完成。

### 复核实际航迹

到达判定只检查终点。每次运行 `flight_suite.py` 结束后，在同一 Docker 工作卷里独立核对记录的整条轨迹。例如复核 A103 到 A102 的跨房间测试：

```bash
docker compose run --rm -T nav exec python3 /project/scripts/evaluate_duplex.py /ws/target-runs/between --flight
```

评估脚本从 `result.json` 读取里程计，以不超过 2 cm 的步长插值，计算与双层点云的最小距离再减去机体半径（默认 0.20 m）。结果写入同目录的 `metrics.json`。用例结果不符合预期或出现碰撞时脚本返回非零退出码。点表的 0.45 m 静态包络可用 `--radius 0.45` 单独对照。真值点云只在仿真结束后参与核验。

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
- ROS 模式将两种输入解析出的 `Target.pose` 交给同一个 SUPER 规划器。入口不转换坐标，两个楼层均保留输入高度。下发前检查 `/fsm_node/rog_map/inf_occ` 中的目标栅格。命中膨胀障碍时返回 `blocked=true`、`published=false` 和 `not_arrived`。局部检查不能证明远处未知目标可达，路径仍由 SUPER 规划。

## 在新容器中复跑双层场景门厅短航段

先按[仓库环境说明](../../docs/docker.md)准备 SUPER、镜像和 Catkin 工作卷。使用 LF 换行的 Linux 工作树，确保双层点云校验通过。以下两条命令在仓库根目录**依次**执行，使用独立仿真进程，共用构建卷。执行时不要同时运行其他 nav 实例。

```bash
docker compose run --rm -T nav exec python3 -B /project/src/nav_targets/tests/sim_check.py coord
docker compose run --rm -T nav exec python3 -B /project/src/nav_targets/tests/sim_check.py name
```

[联调脚本](tests/sim_check.py)为每例启动 MARSIM、Perfect Drone 和 SUPER，等待局部占据云，检查初始位置，然后运行下方目标入口。通过条件包括收到且只收到一次正确的目标、目标发布后出现规划器位置指令、里程计满足到达条件。脚本退出码 0 才表示整例通过。各例启动日志保留在卷内 `/ws/nav-check-coord.log` 和 `/ws/nav-check-name.log`。同名 `.bag` 记录目标、位置指令和里程计，复跑同一模式会覆盖该模式的上次记录。

测试点依据 [scripts/DUPLEX.md](../../scripts/DUPLEX.md) 的门厅通道选取。两例均从 `(-16, 3.48, 1.35)` 出发，沿 +Y 方向前进 1.2 米。[duplex_check.json](examples/duplex_check.json) 是专用测试表，与孟佳霖的正式语义点表分开。半径 0.30 米、保持 1 秒、超时 30 秒、最大采样间隔 0.5 秒仅用于这次短段测试，正式验收参数待确认。

## 在已启动的 nav 容器里发送单个目标

使用 `docker compose exec nav bash` 进入已启动规划器的容器。在下列两种输入中任选一种。对照验收请用上面的独立复跑命令，避免第二例从终点起步。

```bash
cd /project
python3 -m src.nav_targets --ros --coord -16 4.68 1.35 1.5707963 --radius 0.30 --hold 1 --timeout 30 --max-gap 0.5
python3 -m src.nav_targets --ros --name 门厅短航段测试点 --table src/nav_targets/examples/duplex_check.json --radius 0.30 --hold 1 --timeout 30 --max-gap 0.5
```

- `--ros` 与 `--track` 互斥。通过 `SCENE` 和 `/ws/run/<场景>/source.sha256` 读取当前场景标识。名称模式要求点表 `map_version` 与该文件的 SHA-256 一致，且 `coordinate_frame` 为 `world`。离线示例 `points.json` 会被拒绝。正式建图版本与场景的对应关系待确认。
- 入口检查 Perfect Drone、SUPER、目标订阅连接和新鲜里程计。检测到其他目标发布者时拒绝发送。经 `/goal` 发送 `geometry_msgs/PoseStamped`，将 yaw 转为绕 Z 轴的四元数。只读 `/lidar_slam/odom`（`nav_msgs/Odometry`），不发布 `/planning/pos_cmd`。
- `published=true` 表示已执行发布调用。按下发后的里程计时间戳累计保持时长，跳过旧帧和乱序帧。超时用单调时钟，即使断流也会退出。误差始终相对原始目标计算，未考核朝向。到达反馈表示位置满足条件，无法证明规划器接收或完成了特定任务。超时只结束监测，不发送急停或取消。

## 仅检查 ROS 消息传输

[回环脚本](tests/ros_transport.py)使用真实 ROS Master、消息和测试节点。只在断网的临时容器内运行，覆盖两条输入与一次超时，不计入飞行验收。

```bash
docker run --rm --network none -e NAV_TEST_ISOLATED=1 -v "$PWD/src:/project/src:ro" -w /project ros:noetic-ros-base-focal@sha256:72b8bc59035dc0a5b8e07aae28c16caa84192971d72d207c72ed734fb1d5e97d python3 -B src/nav_targets/tests/ros_transport.py
```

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
| `arrived` | 0 | 里程计或离线记录满足指定位置和保持条件 |
| `not_arrived` | 1 | `finished=false` 表示尚未到达，`true` 表示超时、目标落在膨胀障碍内或明确失败 |
| `invalid_input` | 2 | 格式、点表、元数据或参数有误，查看 `reason` |
| `unavailable` | 3 | 仿真环境、膨胀地图、话题连接或里程计未就绪，未发布 |

`last_pose`、`last_pose_t` 和 `error_m` 指向最近一次有效观测，未收到有效位姿时为 `null`。在截止时刻恰好完成保持可判到达，明确失败优先。
