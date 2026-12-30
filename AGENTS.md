# AGENTS.md

本文件为 `SUPER-Indoor-Nav` 仓库的项目说明与开发指南，概述项目背景、代码布局、仿真环境、核心接口及开发要求。

## 项目背景与目标

`SUPER-Indoor-Nav` 是面向教学楼室内无 GPS 复杂空间的无人机仿真项目，以**深圳大学致艺楼（白色洞洞楼）**单层与双层室内三维场景为验证载体，基于开源无人机规划框架 **SUPER**（集成 **ROG-Map** 与 **MARSIM / Perfect Drone**）开展：

- 未知室内环境的自主探索与持久化三维建图；
- 基于已建地图的跨房间、跨楼层精准导航（涵盖窄门、桌椅、双内梯与室外露台衔接）；
- 走廊动态行人避障与房间名语义选点等扩展能力；
- 可复现的离线量化评测（覆盖率、到达率、终点误差、障碍净空与规划效率）及 Blender 双视角轨迹可视化。

项目在仿真闭环中完成验证，团队统一运行环境为 **Ubuntu 20.04 + ROS 1 Noetic + Docker Compose**。

## 仓库结构

```text
SUPER-Indoor-Nav/
├── docker/             # Dockerfile、运行时配置生成 (configure.py)、ROS 启动与 smoke 预检
├── scenes/             # 致艺楼 Blender 工程、OBJ/MTL、二进制 XYZ 点云 (Git LFS)、门表与参考环线
├── scripts/            # 场景导出/重建/几何验收脚本、上游获取脚本与 preflight 预检入口
├── src/                # 团队自研 ROS 1 Catkin 功能包（宿主机编辑，容器内软链至 /ws/src/indoor_nav）
├── previews/           # 单层 (indoor.html) 与双层 (duplex.html) 交互式渲染导览
├── docs/               # 环境文档 (docker.md)、任务书 (mission.md) 与项目方案 (project_proposal.md)
├── compose.yaml        # 默认仿真与构建编排（另有 compose.x11.yaml、compose.nvidia.yaml）
└── README.md
```

外部依赖 **SUPER** 位于独立工作树（默认 `../Intelligent_Unmanned_System/SUPER`，可通过 `.env` 中的 `SUPER_SRC` 指定），以只读方式挂载到容器 `/upstream`。编译产物、运行时配置与日志存放在 Docker 命名卷 `/ws` 中。

## 开发环境与常用命令

宿主机无需安装 ROS，仅需 Docker 与 Compose 插件（大体积 `.pcd` 地图通过 Git LFS 拉取）：

```bash
# 1. 拉取地图资产并核对校验值
git lfs install --local
git lfs pull --include="scenes/zhiyi_indoor.pcd,scenes/zhiyi_duplex.pcd"

# 2. 构建镜像与编译上游 6 个 ROS 包及 src/ 下团队包
docker compose build nav
docker compose run --rm -T nav build

# 3. 执行单层/双层构建与静态预检
./scripts/preflight.sh indoor duplex

# 4. 启动仿真容器并进入交互终端（默认 SCENE=indoor，可切换为 duplex）
docker compose up -d nav
docker compose exec nav bash

# 5. 仅启动仿真器（不启动 SUPER 规划器，供手动控制调试）
docker compose run --rm nav sim planner:=false

# 6. 停止服务
docker compose down
```

在 Linux 桌面或 NVIDIA GPU 主机上，可叠加 `-f compose.x11.yaml` 与 `-f compose.nvidia.yaml` 启用本地 RViz 与硬件 OpenGL 渲染。

## 场景资产与坐标约定

所有场景均采用**米制右手 Z-up** 坐标系（`frame_id: world`），输入点云为小端二进制 XYZ `PCD v0.7`（体素 `0.05 m`），运行时由 `docker/configure.py` 在 `/ws/run/<scene>/` 下转换为 `PointXYZI` 缓存供 MARSIM 加载。

| `SCENE` | 地图文件 | 几何概览 | 关键标高与参考数据 |
| :--- | :--- | :--- | :--- |
| `indoor` | `scenes/zhiyi_indoor.pcd` | 13 个房间（画室/琴房/声乐室/合奏厅），最窄声乐室门 `1.02 m` | 首层地面 `Z = 0`，吊顶 `2.94 m`，门表见 `scenes/zhiyi_indoor_doors.json` |
| `duplex` | `scenes/zhiyi_duplex.pcd` | 18 个房间 + 东西双内梯 + 二楼平台 + 室外 21 级台阶 | 1F `Z = 0`，2F `Z = 3.744 m`，2F 吊顶 `7.044 m`，门表与参考环线见 `scenes/zhiyi_duplex_*.json` |

- 默认初始悬停点：`(-16.0, 3.48, 1.35)`，`yaw = π/2`（西翼入口展厅）。
- 场景重建与几何静态校验脚本位于 `scripts/`（`verify_indoor.py`、`verify_duplex.py`、`build_indoor.sh`、`build_duplex.sh`）。

## ROS 1 核心接口

| 话题 | 消息类型 | 说明 |
| :--- | :--- | :--- |
| `/lidar_slam/odom` | `nav_msgs/Odometry` | Perfect Drone 发布的无人机位姿与速度里程计（`world`） |
| `/cloud_registered` | `sensor_msgs/PointCloud2` | MARSIM 渲染的局部模拟激光雷达点云（`world`） |
| `/fsm_node/rog_map/occ` | `sensor_msgs/PointCloud2` | ROG-Map 局部滑窗占据栅格可视化（按订阅触发） |
| `/fsm_node/rog_map/inf_occ` | `sensor_msgs/PointCloud2` | ROG-Map 膨胀后障碍栅格可视化 |
| `/goal` | `geometry_msgs/PoseStamped` | 上层向 SUPER 下发的目标位姿（`world`；`duplex` 使用三维坐标） |
| `/planning/pos_cmd` | `quadrotor_msgs/PositionCommand` | SUPER 规划器输出给 Perfect Drone 的位置轨迹指令 |
| `/debug/ground_truth` | `sensor_msgs/PointCloud2` | 仿真真值完整点云（仅用于离线评估与调试） |

## 开发要求

- **模块组织**：团队新增的 ROS 1 功能包放在 `src/` 下，通过 `docker compose run --rm nav build` 纳入 Catkin 工作区；运行参数调整优先通过 `docker/configure.py` 与 launch 文件管理，上游 `SUPER` 保持只读基线。
- **建图与探索设计**：`ROG-Map` 为局部滑窗地图（默认 `24 × 24 × 10 m`），自主探索与跨房间/跨楼层全局导航需独立维护可持久化的全局三维三态地图（记录空闲、占据、未知状态及分辨率、原点、坐标系）。在线探索逻辑应仅依赖实时里程计与局部雷达观测，门表、完整真值点云与参考环线仅用于几何核验、语义点表整理与离线评测。
- **导航与安全控制**：手动控制模式通过 `planner:=false` 独立运行，需具备速度/高度限幅、输入超时悬停与急停；自动模式下由上层统一通过 `/goal` 下发子目标或三维目标，双层场景需提供明确的 `Z` 坐标。
- **评测与复现**：离线评估基于 `rosbag`、保存地图与真值点云完成，实验记录应包含本仓库提交号、上游 `SUPER` 提交号、场景 SHA-256（`docker/maps.sha256`）、参数配置与宿主机运行环境。

## 相关文档

- 环境搭建、构建、RViz 与故障排查：[docs/docker.md](docs/docker.md)
- 任务目标、接口约定与验收里程碑：[docs/mission.md](docs/mission.md)
- 项目细化方案与后续拓展规划：[docs/project_proposal.md](docs/project_proposal.md)
- 场景细节与重建说明：[scripts/INDOOR.md](scripts/INDOOR.md)、[scripts/DUPLEX.md](scripts/DUPLEX.md)
