# 梁萱的前广场入厅与探索交接

基于主仓库 `919c1c7` 的 [团队交接](../../docs/handover.md)。本包仅用于 ROS 1 Noetic 的 Perfect Drone 仿真。范围是从前广场**悬停**进入首层大厅，释放目标并观察第一条探索目标。没有实现地面解锁、起飞或跨楼层导航。现场不得用大厅重置或切换场景代替接管。

## 哪些环节可以先做

| 环节 | 现在能做的事 | 仍需确认 |
|---|---|---|
| 路线与单测 | 在开发机运行离线检查，或在团队环境做只读预检 | 以仓库内置 SUPER 和 duplex.launch 为准，组内确认最终集成提交 |
| 入厅 | 单独跑到大厅并释放 /goal，不依赖房间表或语义导航 | 与郭晓冰、林圆圆错开发目标时段，停用其他导航、RViz 发点和手动控制 |
| 接管 | 过渡节点注销发布者，输出 handover_ready，保留观察器 | 孟佳霖按下方步骤启动 B。现有流程是分终端启动，若改为自动触发，需另约服务名称、应答与超时 |
| 交片 | 保留无字原片、事件时间、同轮 bag 和配置 | 原四人方案与新分镜不同，先确认谁合片、谁汇总清单、是否要求单独提交连续接管画面 |

## 路线和接口

- 使用 `world` 米制三维坐标。当前交接页的前广场为 `(-16,-32.6,1.63)`，朝 +Y。经 `(-16,-6,1.35)` 附近到 `(-16,3.48,1.35)`。这是过渡阶段的预设参考折线，非自主发现的路线。按 [配置](config/entry.yaml) 等分为 10 个不超过 4 米的短目标。中间点误差不超过 0.40 米才推进。探索节点不接收参考路线或地图真值。
- 入厅节点订阅 `/lidar_slam/odom`（Odometry），只在执行模式向 `/goal` 发 PoseStamped。由 `/fsm_node` 独占 `/planning/pos_cmd`。以里程计判到达，不依赖郭晓冰的反馈接口。若团队统一改为导航服务，替换 [entry_node.py](scripts/entry_node.py) 中的 send 及发布者管理，保留 [mission.py](src/indoor_outdoor_demo/mission.py) 的逐点状态逻辑。不可同时启用两种发送方式。
- 大厅误差 ≤0.20 米、速度 ≤0.08 m/s 持续 ≥0.8 秒时注销发布者。程序核实目标源为空后记录 `handover_ready`。节点继续订阅，期间不会重发旧目标。人手启动模块 B 的默认观察窗口是 120 秒，可在配置中更改。观察者要求 `/zhiyi_explore` 首个 world 目标及至少 0.10 米朝目标方向的距离缩短，这只提供运动响应证据。是否接管成功需对齐同轮 bag 中的目标、规划指令、里程计与探索日志。
- 首次发点前通过 ROS 的 getBusInfo 检查 /fsm_node 是否已建立目标连接。若有默认命名的 /record_* 录包器，也等它连好。只看订阅者数量时，录包器可能先于规划器连接，造成首个目标漏收。启动最多等待 10 秒，后续每次发点前复查。
- 每轮写独立 JSONL，关键事件同步至 `/plaza_entry/status`（std_msgs/String）。事件依次为 `preflight_ok → goal_connected → send × 10 → handover_ready → exploration_goal → response_observed`。交接位姿、位置误差、速度、里程计时间及释放后事件时间均可追溯。收到 `aborted` 后查 reason。超时、竞争目标、跳变或观测过期均停止发新目标。注销发布者不会取消 SUPER 已接收的轨迹。退出后须检查实际飞行状态，不能当作急停。
- 默认每段 25 秒超时，0.6 秒无新里程计会中止。位移超过 `0.25 + 2 × 时间间隔` 米时按疑似跳变处理。这些是本模块的联调初值，不是课程验收线。ROS 主站检查只能发现已经注册的冲突，不能替代团队协调。

## 先离线检查

从仓库根目录执行。需要 Python 3.8+、PyYAML、NumPy、SciPy。第二条还需实际的 duplex PCD，程序复用仓库散列检查。不会连接 ROS。

```bash
python3 -m unittest discover -s src/indoor_outdoor_demo/test -v
python3 src/indoor_outdoor_demo/test/check_route.py
python3 src/indoor_outdoor_demo/test/check_manual.py
```

静态检查计算每一条线段到原始点云采样点的最短距离，候选包络半径取 0.45 米。该数值不能替代规划轨迹、膨胀图、碰撞或真实净距的检查。完整点云只用于离线评估。

第三条先核对人工图来源、entry 和 LOBBY 坐标，再用不大于 2 cm 的间隔采样折线，按 0.20 m 与 0.30 m 球形栅格邻域统计未知与占据格。检查仅在线下执行，不能把人工图加载给探索节点。另可从项目根目录运行 python3 maps/duplex_manual/verify.py 检查整图连通性。

## 在团队机器联调

以下为 Linux Bash。先按 [仓库说明](../../docs/docker.md) 准备 LFS 地图和镜像，使用仓库内置 SUPER。请在自己独占的工作卷上运行。若已有仿真，先导出该轮文件。重新创建容器会中断上一轮。

### 1 编译和启动前广场

```bash
docker compose run --rm -T nav build
SCENE=duplex INIT_X=-16 INIT_Y=-32.6 INIT_Z=1.63 INIT_YAW=1.5707963 \
  INFLATION_STEP=3 MAX_VEL=1.0 docker compose up -d --force-recreate nav
docker compose logs --tail=30 nav
```

等待仿真就绪。终端 A 先做只读检查，看到 preflight_ok 后再开始录包。以下命令在仓库根目录运行，所有终端使用同一个 nav 容器。

```bash
docker compose exec nav bash /project/docker/nav.sh exec roslaunch indoor_outdoor_demo entry.launch
run="entry-$(date -u +%Y%m%dT%H%M%SZ)"
echo "$run"
docker compose exec nav mkdir -p "/ws/results/$run"
docker compose exec nav cp /ws/run/duplex/{sim.yaml,super.yaml,source.sha256} "/ws/results/$run/"
docker compose exec nav bash /project/docker/nav.sh exec rosbag record -O "/ws/results/$run/flight.bag" \
  /lidar_slam/odom /cloud_registered /goal /planning/pos_cmd /tf /plaza_entry/status
```

### 2 终端 B 执行入厅

下方命令会向仿真器发目标。等终端 A 开始录包，复制本轮目录名。提醒其他人停止发目标，提前准备好终端 C。

```bash
read -rp '粘贴终端 A 打印的 entry-轮次名 ' run
docker compose exec nav bash /project/docker/nav.sh exec roslaunch indoor_outdoor_demo entry.launch \
  execute:=true output:="/ws/results/$run"
```

### 3 终端 C 接管

只在终端 B 显示 handover_ready 后执行。保留终端 A、B 和容器。先核实 Publishers 为空，Subscribers 含 /fsm_node，再执行第二段。不要重复运行 collect_duplex.sh 或加载人工图。

```bash
read -rp '粘贴终端 A 打印的 entry-轮次名 ' run
docker compose exec nav bash /project/docker/nav.sh exec rostopic info /goal
```

```bash
docker compose exec nav bash /project/docker/nav.sh exec roslaunch zhiyi_mapping duplex.launch \
  output:="/ws/results/$run/B"
```

留意终端 B 的 exploration_goal 与 response_observed。若未启动 B，观察超时只表示没有确认接管，已有入厅证据会保留。若模块 B 初始化报错，保留当时的位姿和原因，不能重置到大厅补录。入厅交接与大厅起始的探索覆盖率分开统计。

确认无人机开始向探索目标移动后，保持建图节点运行，可在另一终端调用 `docker compose exec nav bash /project/docker/nav.sh exec rosservice call /zhiyi_map/save` 保存局部建图快照。仅观察接管时无需等待完整探索结束。

### 4 评估和导出

结束本轮后先停止探索，按 Ctrl+C 结束录包并等待 .bag 写盘。在终端 A 执行以下命令。评估要求同一目录恰好有一份执行日志，且至少完成到 handover_ready。未到厅的失败轮也要导出并登记，不能从成功率分母中删去。

```bash
docker compose exec nav bash /project/docker/nav.sh exec bash -ec \
  'cd "/ws/results/$1"; python3 /project/src/indoor_outdoor_demo/scripts/assess_entry.py entry-*.jsonl flight.bag > metrics.json; python3 /project/src/indoor_outdoor_demo/test/check_manual.py . > map_route.json' _ "$run"
mkdir -p outputs
docker compose cp "nav:/ws/results/$run" outputs/
git rev-parse HEAD > "outputs/$run/project_commit.txt"
```

评估脚本沿用项目的轨迹插值和点云净距算法，默认机体半径 0.20 米。检查从首个入厅目标到交接之间的轨迹，每 2 厘米或更短插值。输出最小估计净距、碰撞段数、里程、交接误差和时间。不会根据录像猜测净距。另记上游版本、尝试总数、每轮穿门与接管结果、视频时间码。未验证项保留待确认。日志、bag 和素材不要提交 Git。

## 视频与队友确认

按最新分镜预留第 02 镜，15–40 秒。前广场跟拍、穿门 FPV、大厅停稳，标注 duplex、起点、限速和实测交接时间。36 米路径在 1 m/s 限速下无法实时放入 25 秒，保留连续原片，剪辑版如需倍速应明确标注。建议交 1080p、30 fps、H.264 MP4，无字原片与同名字幕，首尾留两秒。示例名为 `02_梁萱_duplex_入厅_r01_v01.mp4`。

- **孟佳霖**，已实测同容器交接。请确认最终集成提交与现场启动 B 的负责人。新版分镜由你汇总素材，原方案由我合片，最终谁导出提交？广场悬停起始是否满足验收？
- **郭晓冰**，我直接用 /goal 执行过渡，按里程计判到达。请确认你这边的导航或语义入口能否在入厅期间不发布 /goal，是否要求统一到达判据？本地复核使用 nav_targets 的 0.30 米连续 1 秒判据，入厅节点仍独立检查速度。超时不会主动取消规划器目标。
- **林圆圆**，请确认错开航点/避障演示的时段、最小净距所用半径和成功次数统计口径，以及是否仍由你汇总六项清单。我的同轮 JSONL、bag、实测结果和片段链接交给谁？
