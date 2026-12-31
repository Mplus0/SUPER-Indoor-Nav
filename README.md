# SUPER Indoor Nav · 致艺楼无人机导航仿真

本项目以深圳大学致艺楼双层场景为实验环境，使用 MARSIM 模拟激光雷达，利用 ROG-Map 和 SUPER 进行局部建图与轨迹规划。上层节点维护全局三态地图，支持按房号导航、跨楼层选路、走廊行人避让和室内外定位切换。

场景包含 18 个房间、东西两座内梯、二楼平台和室外台阶。坐标系为 `world`，单位为米，Z 轴向上。首层地面高度为 0，二楼平台高度为 3.744，默认起点为 `(-16, 3.48, 1.35)`。可在浏览器打开[双层场景导览](previews/duplex.html)。

## 首次运行

推荐使用 Linux、Bash、Docker 和 Docker Compose 插件。容器内为 Ubuntu 20.04 和 ROS 1 Noetic，宿主机无需安装 ROS。建议为 Docker 分配至少 8 GB 内存并预留 12 GB 磁盘空间。首次构建需要联网。以下命令均在项目根目录执行。

**使用实验源码压缩包时**，直接解压并校验地图。压缩包省略了仅供原始楼体对照的 `scenes/zhiyi_building.pcd`，双层场景的运行、评测及重建均使用包内资产。**使用 Git 克隆时**，先安装 Git LFS 并下载双层点云和无人机模型。

```bash
# 仅 Git 克隆需要
git lfs install --local
git lfs pull --include="scenes/zhiyi_duplex.pcd,third_party/SUPER/**/*.dae"
```

```bash
sha256sum -c docker/maps.sha256
./scripts/preflight.sh
```

预检会构建镜像、编译 ROS 包，启动仿真检查里程计、雷达与占据地图后退出。若构建失败或需要 GPU、RViz，请查看[环境与排错](docs/docker.md)。

## 跨楼层导航示例

默认仿真使用 Perfect Drone 理想里程计。在终端 A 启动仿真，等待传感器就绪后运行导航服务。看到 `Navigation ready` 后保持该终端打开。

```bash
docker compose up -d nav
./scripts/navigate.sh start --map guided
```

在终端 B 发送二楼目标。服务根据已建地图和预设楼梯路线规划航程，命令等待任务结束并返回状态。

```bash
./scripts/navigate.sh navigate --name A202 --wait
```

可继续用 `./scripts/navigate.sh ui` 选择房间。实验结束后，在终端 A 按 Ctrl+C 停止服务，再执行 `docker compose down`。同一工作卷内请串行运行实验，避免多个节点同时发布目标。

## 实验与代码入口

| 实验 | 运行说明 | 源码 |
| --- | --- | --- |
| 空图建图与探索 | [采集、重载和覆盖率评估](docs/mapping.md) | [zhiyi_mapping](src/zhiyi_mapping/) |
| 房间名称与坐标解析 | [语义点表与窄门校验](docs/rooms.md) | [nav_targets](src/nav_targets/) |
| 已知地图导航 | [选路、暂停、恢复与换目标](src/duplex_route/README.md) | [duplex_route](src/duplex_route/) |
| 前广场入厅 | [入厅与探索接管](src/indoor_outdoor_demo/README.md) | [indoor_outdoor_demo](src/indoor_outdoor_demo/) |
| GPS 与 FAST-LIO2 融合 | [定位、重定位与误差评估](docs/localization.md) | [gps_handoff](src/gps_handoff/)、[FAST-LIO2 接口](docker/fastlio/) |
| 多人动态避障 | [生成行人、运行与判定](docs/multi-avoidance.md) | [dynamic_obstacle_demo](src/dynamic_obstacle_demo/) |
| 手动飞行 | [键盘和摇杆操作](src/duplex_keyboard/README.md) | [duplex_keyboard](src/duplex_keyboard/) |

## 实验条件与评测

- **探索**　在已启动且没有其他目标发布者的默认仿真中执行 `bash scripts/collect_duplex.sh`，从空图探索起飞楼层。增加 `--guided` 后使用预设区域、门口和东梯过渡点引导跨层。两种模式都用实时里程计和局部雷达更新地图，覆盖率应分别统计。
- **导航**　室内任务使用[引导采集地图](maps/duplex_guided/README.md)，前广场及室外任务使用[人工扫描地图](maps/duplex_manual/README.md)。完整场景点云供仿真和离线评估使用。
- **批量评测**　按[联合评测说明](docs/benchmark.md)构建融合定位工作区后，运行 30 次独立导航和 6 次专项及连续任务。原始录包和统计结果写入 `outputs/`。主要指标包括到达率、真值终点误差、定位均方根误差、静态净空和人机净距。

[场景重建与几何检查](scripts/DUPLEX.md)使用 `scenes/` 中的建模资产。[SUPER 源码](third_party/SUPER/)随项目提供，版本见 [REVISION](third_party/SUPER/REVISION)。首次构建融合定位工作区时，脚本会另行下载指定版本的 FAST-LIO2 及其依赖。
