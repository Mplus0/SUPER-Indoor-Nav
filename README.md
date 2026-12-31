# SUPER Indoor Nav · 致艺楼室内外无人机导航

在深圳大学致艺楼的三维仿真场景中，验证无人机从局部激光观测建图、选择探索目标、跨房间及跨楼层导航的能力。团队统一使用 **Ubuntu 20.04 + ROS 1 Noetic + Docker Compose**，仿真、建图与规划基于 MARSIM、ROG-Map 和 SUPER。

**[联合验收与一键复测](docs/benchmark.md)** · [报告数据工作簿](docs/duplex-evidence/system-20261231/duplex.xlsx) · [逐航段 CSV](docs/duplex-evidence/system-20261231/flights.csv)

本次交付以已建三态地图和预设楼梯为基础，实现模拟 GPS 与 FAST-LIO2 切换、全局重定位、漂移校正、房名选点和一楼走廊多人避让。直接启动 `nav` 使用理想里程计。复现报告时请使用[融合模式](docs/localization.md)和 `./scripts/benchmark.sh`，不要同时启动常驻仿真。

[分模块历史验收](docs/acceptance-duplex.md) · [建图与导航历史记录](docs/duplex_acceptance.md) · [团队开工交接与统一分镜](docs/handover.md) · [自定义出生点、航向、膨胀与限速](docs/docker.md#自定义出生点与规划参数)

## 首次运行

宿主机需要 Docker Engine 或 Docker Desktop、Compose 插件和 Git LFS。六个 ROS 包的源码和 ROS 版本选择脚本已随仓库放在 [third_party/SUPER](third_party/SUPER/)，无需额外克隆或在宿主机安装 ROS。

在仓库根目录拉取地图和 RViz 无人机模型。原始全楼点云 `zhiyi_building.pcd` 仅供建模对照，可跳过。

```bash
git lfs install --local
git lfs pull --include="scenes/zhiyi_duplex.pcd,third_party/SUPER/**/*.dae"
```

首次克隆可使用 `GIT_LFS_SKIP_SMUDGE=1 git clone https://github.com/Mplus0/SUPER-Indoor-Nav.git` 跳过自动下载，再按上面的步骤获取所需地图。校验值见 [地图清单](docker/maps.sha256)。

在本仓库根目录执行：

```bash
# 编译上游六个 ROS 包和团队包，在双层场景做静态预检，结束后自动退出
./scripts/preflight.sh

# 持续运行双层仿真
docker compose up -d nav
docker compose exec nav bash
# 在容器内查看传感器，Ctrl+C 停止统计，exit 返回宿主机
rostopic hz /cloud_registered

# 回到宿主机
docker compose logs -f nav
# Ctrl+C 退出日志后停止
docker compose down
```

预检不下发目标或位置指令。运行中的 ROS 节点位于同一容器，使用 `docker compose exec nav bash` 接入。另起 `docker compose run` 会创建独立的 ROS 环境。

[环境、启动与排错](docs/docker.md) · [任务目标、技术栈与验收](docs/mission.md) · [双层场景](scripts/DUPLEX.md)

## 唯一仿真场景

| SCENE | 几何与用途 | 地图 |
|---|---|---|
| `duplex` | 18 个房间、双内梯、二楼平台和外梯，验证三维目标与室内外切换 | 15,889,462 点 |

双层点云为二进制 XYZ，体素 5 cm，单位米，Z 向上，坐标系 `world`。默认初始悬停点为 `(-16, 3.48, 1.35)`。首层地面 Z = 0，二楼平台 Z = 3.744。用浏览器打开 [双层导览](previews/duplex.html) 查看房间与剖面图。

## 定位方式

默认仿真保留 Perfect Drone 真值里程计。使用 [GPS 与 FAST-LIO2 融合定位](docs/localization.md) 可从前广场出发，在建筑入口模拟 GPS 衰减和失锁，基于已保存的三态地图重定位并持续修正漂移，出楼后恢复 GPS 辅助。定位、点云和 TF 使用同一变换。默认导航继续使用预设楼梯几何。

## 目标导航

室内跨层默认沿东梯或西梯的两段坡道飞行，中间平台保持平飞。需要原来的梯井快速升降时，在启动常驻服务时加 [`--mode fast`](src/duplex_route/README.md#跨楼层方式)。房号、坐标和选房菜单共用同一模式。

**[常驻导航服务和成员调用示例](src/duplex_route/README.md)** 支持在同一次仿真内连续导航、跨层选路、暂停、恢复、取消、途中换目标、查询状态和切换地图。首次使用先执行 `docker compose run --rm -T nav build`。仿真就绪后，在终端 A 运行 `./scripts/navigate.sh start --map guided`，终端 B 用 `./scripts/navigate.sh navigate --name A202 --wait` 导航。两个终端使用同一 Compose 项目。室外转场用 `--map manual`。

### 一楼走廊多人避障

更新后先重新编译，生成 `CorridorHold` 服务。在已有仿真中运行 `./scripts/navigate.sh start --map manual --avoidance`，再用 `./scripts/navigate.sh ui` 选房。监视器会根据雷达观测减速、悬停或侧移，连续确认通道清空后恢复原任务。启动监视器本身不会生成行人。

复现三人迎面走来的独立仿真可用以下命令。请先结束使用同一工作卷的其他仿真。

```bash
docker compose -p multi-nav run --rm -T nav build
./scripts/navigate.sh trial --slow-clock center3
python3 -B src/dynamic_obstacle_demo/audit_live.py
```

详见[运行范围、场景和验收方法](docs/multi-avoidance.md)及[选房与跨层接入](src/duplex_route/README.md#走廊避障)。

开发跨房间和跨层规划时可直接读取[人工扫描地图](maps/duplex_manual/README.md)中的 `maps/duplex_manual/grid.npz`。[平面预览](maps/duplex_manual/overview.png)显示两层实测切片和航迹。需要占据点云时运行 `git lfs pull --include="maps/duplex_manual/occupied.pcd"`。正式自主探索请从空图开始。

从项目根目录运行 `python3 -m src.nav_targets.interactive`，可直接查询一楼、二楼和露台。默认离线，仿真下发和测试步骤见[导航模块说明](src/nav_targets/README.md)。

## 模块 B 开工入口

[交接与验收步骤](docs/module_b.md) · [建图与探索代码](src/zhiyi_mapping) · [全量语义点表](scenes/zhiyi_rooms.json) · [四点样例](scenes/zhiyi_rooms_sample.json) · [名称解析与窄门校验](docs/rooms.md) · [离线评估](scripts/evaluate_duplex.py)

模块 B 有两种从空图启动的采集模式。默认 `bash scripts/collect_duplex.sh` 只在起飞楼层自主选择前沿。加 `--guided` 后从首层大厅起飞，利用预设区域、门内外对准点和东梯过渡点引导跨层，在房间内根据实时观测选点。两种模式均仅用里程计与实时点云更新地图。带场景先验的成绩单独统计。默认启动和静态预检均不会开始探索，运行前请确认没有其他节点发目标。支持[容器内无头 GPU 渲染](docs/docker.md#linux-无头-gpu-渲染)。

## 任务边界

- **当前阶段**已验证双层引导建图、地图重载、已建图跨房间与跨层导航、入厅交接和指定走廊的多人让行、等待与恢复。默认 Perfect Drone 使用理想跟踪与仿真真值里程计。可选融合定位单独评估误差。
- **范围**双层无先验自主探索不在本次验收内。室外台阶与前广场使用人工图，融合模式的仿真真值只供传感器模拟、回波渲染及离线评估使用。
- **实验约束**完整 PCD 仅供仿真器和离线评估使用。探索节点不得订阅全图、读取门表或采用参考路线作为先验。参考环线只用于几何验收和对照实验。

## 仓库约定

- `docker/` 管理系统依赖、运行时参数、ROS 启动与预检。团队新增的 Catkin 包放在 `src/`。
- `scenes/` 保存模型与点云，`previews/` 保存渲染导览，`scripts/` 保存重建与验收脚本。Blender 不属于飞行容器依赖。
- [SUPER 源码与版本说明](third_party/SUPER/README.md) 随本仓库管理。构建时只在 Docker 工作卷内选择 ROS 版本，运行日志和构建目录不入库。
