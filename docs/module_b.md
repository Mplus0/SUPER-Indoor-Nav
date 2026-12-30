# 模块 B · 空图建图、分层探索与双层引导采集

本次交接提供代码、[语义点表与静态校验结果](rooms.md)和复现步骤。静态预检只覆盖仿真与规划链路。历史分楼层探索短测见[验收记录](duplex_acceptance.md)。下列命令均从仓库根目录执行。

## 团队接口

| 接手工作 | 输入与约定 | 首先检查 |
|---|---|---|
| 飞行与控制 | `duplex`，起点 `(-16, 3.48, 1.35)`，只接收 `world` 系 `/goal` | `fsm_node` 独占 `/planning/pos_cmd`。不要同时启用手动控制、RViz 目标工具或其他任务节点 |
| 后续导航 | 使用 `grid.npz` 或 `/zhiyi_map/snapshot`。房间名称和候选坐标见[点表](../scenes/zhiyi_rooms.json) | 先确认重载一致，再检查目标在实际地图中的可达性和净空。三维地图同时记录两层观测 |
| 评估与展示 | 同一轮的 `flight.bag`、`events.jsonl`、`grid.npz`、`occupied.pcd` 和参数文件 | 保留超时与失败样本。真值仅供仿真和离线使用，展示占据表面时固定帧为 `world` |

## 1. 编译、单元测试和独立点表校验

按[环境说明](docker.md)准备 Git LFS 和双层点云。SUPER 源码位于仓库内的 `third_party/SUPER/`。先停用共享工作卷的其他仿真，再执行以下命令。

```bash
docker compose build nav
docker compose run --rm -T nav build
docker compose run --rm -T nav exec python3 /project/src/zhiyi_mapping/test/test_mapping.py
mkdir -p outputs
docker compose run --rm -T nav exec python3 /project/scripts/verify_rooms.py > outputs/rooms.json
```

单元测试使用合成网格。点表校验独立读取双层 PCD 和门表，按半径 0.45 m 检查悬停点、门口和整段折线。双层 18 间教室加大厅和露台，均已通过[静态检查](rooms_verification.json)。在线探索不读房间点表、门表、参考环线或真值 PCD。

**郭晓冰联调**可先使用[四点样例](../scenes/zhiyi_rooms_sample.json)，字段与[全量表](../scenes/zhiyi_rooms.json)一致。V101–V104 的 1.02 m 门在默认 3 步膨胀下各有 3 列可直穿，其中只有中间 1 列满足 0.45 m 包络。V102 的栅格中心线只余约 3 cm。建议保留默认参数，居中低速验证，详见[解析示例与窄门风险](rooms.md)。

## 2. 双层场景的闭环与证据采集

以下命令会在仿真中发出飞行目标。每轮重建 nav 容器，避免沿用上次飞行结束时的位置。默认模式只在起飞楼层内自主选择前沿。从首层大厅启动，也可用 `INIT_X=-7.44 INIT_Y=1.29 INIT_Z=5.094` 从二楼连廊起飞。使用 `--clouds` 会额外录制高带宽雷达数据。

```bash
SCENE=duplex MARSIM_INF_POINTS=1 docker compose up -d --force-recreate nav
bash scripts/collect_duplex.sh
# 短时测试可用 --timeout 180，默认上限为 900 秒
# 需要完整雷达回放时，在新一轮中改用 bash scripts/collect_duplex.sh --clouds
docker compose down
```

**双层引导采集**需显式指定 `--guided`，从默认首层大厅出发。直接运行 roslaunch 时使用 `guided:=true`。可先按[无头 NVIDIA 环境](docker.md#linux-无头-gpu-渲染)设置好 Compose 环境变量。在同一终端执行下面两轮独立实验。

```bash
export MARSIM_INF_POINTS=1 MARSIM_MATCH_VOXEL=1
docker compose up -d --force-recreate nav
bash scripts/collect_duplex.sh --guided --timeout 180
docker compose up -d --force-recreate nav
bash scripts/collect_duplex.sh --guided --timeout 900
docker compose down
```

两种模式均从零初始化三态栅格，只用实时里程计和雷达更新地图。引导模式包含[场景先验](../src/zhiyi_mapping/src/zhiyi_mapping/guide.py)，预设区域顺序、门内外对准点、通道和东梯三维过渡点。在区域内，算法从已观测空闲区筛选视点，根据附近未知体积、净空和移动距离评分，排除距已选视点 3.5 m 以内的点。未知比例低于 4.5%、无合适视点或耗尽该区视点预算时转向下一区。门口和楼梯的实际轨迹由 SUPER 规划。引导模式的结果应单列，不能作为无先验探索验收成绩。

检查 `metrics.json` 的 `guided`、`stop_reason` 与 `collision_episodes`。引导序列执行完毕记为 `guide_complete`，引导点重试仍未到达会以 `anchor_blocked` 结束并保存地图。完成序列不保证达到覆盖率目标，覆盖率以离线评估为准。

`MARSIM_INF_POINTS` 默认关闭，保持基线配置。设为 1 时 MARSIM 输出位于两倍量程的无回波标记。建图器将约 32 m 的标记截至 15.9 m，仅写入空闲，不产生虚假墙面。可在创建容器前设置 `export MARSIM_MATCH_VOXEL=1`，将 MARSIM 的 `downsample_res` 从 0.10 m 调至场景点云的 0.05 m。该参数控制渲染点的投影大小，建图网格仍为 0.10 m。不同配置应分开记录。标准的 `docker compose up` 和 `smoke` 均不会主动启动探索。

[采集脚本](../scripts/collect_duplex.sh)连接现有容器，检查目标和命令发布者、真值订阅者，先录包再启动探索。保存成功后关闭本轮探索和录包，启动未接传感器的建图节点，调用重载服务，逐字节比较地图。随后独立执行离线评估。采集过程不修改内置 SUPER 源码。

每轮容器目录为 `/ws/results/duplex-<UTC时间>`，主机目录为 `outputs/duplex-<UTC时间>/`。若发生错误，脚本尝试复制已生成的文件。请同时检查命令退出状态和以下文件。

| 文件 | 用途 |
|---|---|
| `grid.npz`、`occupied.pcd`、`reload.json` | 三态主地图、二进制 XYZ 占据体素中心、重载比对结果 |
| `flight.bag`、`events.jsonl` | 里程计、目标、位置指令及可选点云。事件包含起止、规划、子目标、停滞与保存状态 |
| `metrics.json` | 总体和逐房覆盖、耗时、航程、最小净空、碰撞段数、停滞次数、最大里程计间隔、终止原因 |
| `observations.json` | 实际融入地图的点云帧数与首尾时间戳、平均融入频率 |
| `environment.txt`、`packages.tsv`、`source.sha256`、`sim.yaml`、`super.yaml`、`params.yaml`、`graph.json` | 版本、运行环境、场景散列、参数和 ROS 话题关系快照 |
| `record.log`、`launch.log`、`reload.log` | 定位录包、探索和重载故障 |

保留工作卷即可在不启动模拟器的情况下重算。将 RUN 改为实际目录名。不要对需要保留的工作卷执行 `docker compose down -v`。

```bash
RUN=duplex-YYYYmmddTHHMMSSZ
docker compose run --rm -T nav exec python3 /project/scripts/evaluate_duplex.py "/ws/results/$RUN" > "outputs/$RUN/metrics-recomputed.json"
```

## 3. 单独使用建图服务

仅建图时，在正在运行的 nav 容器中启动以下节点。此流程与上一节的自动采集分开运行。

```bash
docker compose exec nav bash /project/docker/nav.sh exec roslaunch zhiyi_mapping duplex.launch explore:=false output:=/ws/results/manual
```

在另一终端调用保存。若只加载已有地图，启动时加 `live:=false` 并将 `output` 指向含有 `grid.npz` 的同一目录，再调用 load。在线重载会替换内存地图，传感器随后继续更新。探索实验应从空图启动。

```bash
docker compose exec nav bash /project/docker/nav.sh exec rosservice call /zhiyi_map/save
docker compose exec nav bash /project/docker/nav.sh exec rosservice call /zhiyi_map/load
```

- save 和 load 均为 `std_srvs/Trigger`。保存同一份快照的 NPZ 和 PCD。重载校验格式版本、世界系、原点、分辨率、尺寸和三态值，重置实时观测时间。
- [Snapshot.srv](../src/zhiyi_mapping/srv/Snapshot.srv) 无请求参数。响应包含观测时间、坐标系、分辨率、原点、XYZ 尺寸和 7000 万字节栅格。按需调用，避免高频轮询。
- NPZ v2（`scene=duplex`） 的 `cells` 为 C 顺序 `uint8[z,y,x]`，0 未知、1 空闲、2 占据。原点 `(-50,-40,-2.5)` 为体素下界，XYZ 尺寸 `(1000,700,100)`，分辨率 0.10 m。世界坐标索引为 `floor((xyz-origin)/resolution)`。PCD 只含占据表面，可用 PCL 的 pcd_to_pointcloud 发布到 RViz。
- [建图节点](../src/zhiyi_mapping/scripts/map_node.py)将雷达帧与时间差不超过 150 ms 的最近里程计配对。每帧每格最多计一票，命中优先。无回波射线与距回波终点过近的穿透均不计清除票。命中 1 帧或 2 帧的格子分别需要至少 20 帧或 24 帧穿透才可改为空闲。命中累计达到 3 帧后保留占据。证据计数只存在于本轮内存，重载 v2 地图时将历史占据视为已确认。

## 4. 规划与评估口径

[探索节点](../src/zhiyi_mapping/scripts/explore.py)的默认模式只读里程计和建图快照。启动时根据里程计确定楼层，首层使用 1.35 m，二楼使用 5.094 m。在对应高度附近提取三维六邻域前沿，以 26 邻域聚类，分块选取当前可达视点。根据飞行高度上方的雷达回波识别有顶空间，减少穿过开口向楼外选点。检查已知空闲体素和障碍距离，悬停候选点比通行区域再内缩两格。若新观测恰好让当前格位于净空边界，可从此格离开。

每个候选视点在三个高度分别向 72 个方向采样 6 m，已占据格后的未知体素不计收益。按可见未知量的对数收益减去八连通 A* 路长排序，禁止斜穿障碍角点。已停留观察的位置加入访问记录，后续新视点避开这些位置的 1.5 m 邻域。每段通常向前取 50 个网格步，余下不足 10 步时直接合并尾段，实际轨迹由 SUPER 生成。

默认 8 秒无进展或单段 25 秒触发失败，目标与子目标冷却 35 秒。正常完成要求低速稳定至少 2 秒，连续三次新快照无有效可达前沿。停止发目标后由 SUPER 维持末端悬停。冷却等待不算完成。若当前位置持续 8 秒不满足净空要求，会记录停滞并保存地图。`timeout`、`no_clearance` 或 `outside_grid` 表示异常结束，保留可用快照，不计作探索成功。超时不会取消 SUPER 已接收的末段轨迹。

[离线评估](../scripts/evaluate_duplex.py)仅处理已保存数据。将真值点云体素化到同一网格，按两层建筑范围及楼梯井裁剪，按机体半径膨胀，取与本轮起点六连通的空闲体素。统计两层教学区、连廊和大厅中被观测为 FREE 的比例，并按楼层和 18 个房间分别报告。梯井参与连通性判定，露台与前广场不计入教学区覆盖率。默认球形半径 0.20 m，可用 `--radius` 设置，比较实验时要一致。

从 start 到 stop 按里程计时间截取，线性插值到不超过 2 cm 的步长。最近真值采样点距离减机体半径得到净空，连续非正区间算一次碰撞。点云采样和里程计缺帧会影响估计。建议按[任务书](mission.md)独立运行 5 次，每轮限时 900 秒，逐轮报告结果。90% 覆盖和零碰撞均为待验证目标。
