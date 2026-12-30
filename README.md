# SUPER Indoor Nav · 致艺楼未知环境探索与导航

在深圳大学致艺楼的三维仿真场景中，验证无人机从局部激光观测建图、选择探索目标、跨房间及跨楼层导航的能力。团队统一使用 **Ubuntu 20.04 + ROS 1 Noetic + Docker Compose**，仿真、建图与规划基于 MARSIM、ROG-Map 和 SUPER。

**[团队开工交接与统一分镜](docs/handover.md)** · [自定义出生点、航向、膨胀与限速](docs/docker.md#自定义出生点与规划参数)

## 首次运行

宿主机需要 Docker Engine 或 Docker Desktop，以及支持 `docker compose` 的 Compose 插件。无需在宿主机安装 ROS。请先准备两项输入：

1. 将团队的 SUPER 放在 `../Intelligent_Unmanned_System/SUPER`。没有源码时，有仓库权限的成员可执行 `bash scripts/fetch_super.sh` 获取指定提交。已有其他路径时，复制 `docker/env.example` 为根目录 `.env` 并设置 `SUPER_SRC`。
2. 安装 Git LFS 后在仓库根目录执行以下命令。仅验证单层时可把 `--include` 的值改为 `scenes/zhiyi_indoor.pcd`。原始全楼点云 `zhiyi_building.pcd` 仅供建模对照。

```bash
git lfs install --local
git lfs pull --include="scenes/zhiyi_indoor.pcd,scenes/zhiyi_duplex.pcd"
```

首次克隆可使用 `GIT_LFS_SKIP_SMUDGE=1 git clone https://github.com/Mplus0/SUPER-Indoor-Nav.git` 跳过自动下载，再按上面的步骤获取所需地图。校验值见 [地图清单](docker/maps.sha256)。

在本仓库根目录执行：

```bash
# 编译上游六个 ROS 包和团队包，分别启动两张地图做静态预检，结束后自动退出
./scripts/preflight.sh indoor duplex

# 持续运行，默认单层。切换地图会重新创建 nav 容器
docker compose up -d nav
docker compose exec nav bash
# 在容器内查看传感器，Ctrl+C 停止统计，exit 返回宿主机
rostopic hz /cloud_registered

# 回到宿主机
SCENE=duplex docker compose up -d --force-recreate nav
docker compose logs -f nav
# Ctrl+C 退出日志后停止
docker compose down
```

预检不下发目标或位置指令。运行中的 ROS 节点位于同一容器，使用 `docker compose exec nav bash` 接入。另起 `docker compose run` 会创建独立的 ROS 环境。

[环境、启动与排错](docs/docker.md) · [任务目标、技术栈与验收](docs/mission.md) · [单层场景](scripts/INDOOR.md) · [双层场景](scripts/DUPLEX.md)

## 场景选择

| SCENE | 几何与用途 | 地图 |
|---|---|---|
| `indoor` | 13 个房间，验证窄门、桌椅、走廊和基本建图 | 4,564,615 点 |
| `duplex` | 18 个房间、双内梯、二楼平台和外梯，验证三维目标与室内外切换 | 15,889,462 点 |

两图均为二进制 XYZ，体素 5 cm，单位米，Z 向上，坐标系 `world`。默认初始悬停点为 `(-16, 3.48, 1.35)`，室外起飞只用 `duplex`。首层地面 Z = 0，二楼平台 Z = 3.744。用浏览器打开 [双层导览](previews/duplex.html) 或 [首层导览](previews/indoor.html) 查看房间与剖面图。

## 模块 B 开工入口

[交接与验收步骤](docs/module_b.md) · [建图与探索代码](src/zhiyi_mapping) · [全量语义点表](scenes/zhiyi_rooms.json) · [四点样例](scenes/zhiyi_rooms_sample.json) · [名称解析与窄门校验](docs/rooms.md) · [离线评估](scripts/evaluate_indoor.py)

模块 B 已编写，尚未编译或飞行实测。两张场景的房间点表已通过离线静态检查。默认启动和静态预检均不会开始探索。仅在单层仿真中显式启动探索，运行前请确认没有其他节点发目标。在线探索从空图开始，不读取房间点表和真值地图。

## 任务边界

- **当前阶段**准备可复现的飞行前基线，验证地图加载、里程计、模拟雷达、局部占据地图和控制话题连接。Perfect Drone 使用理想跟踪与仿真真值里程计，定位误差尚未纳入。
- **下一阶段**验证低速飞行、单层自主探索和全局地图保存重载，再开展跨层导航与动态行人避障。
- **实验约束**完整 PCD 仅供仿真器和离线评估使用。探索节点不得订阅全图、读取门表或采用参考路线作为先验。参考环线只用于几何验收和对照实验。

## 仓库约定

- `docker/` 管理系统依赖、运行时参数、ROS 启动与预检。团队新增的 Catkin 包放在 `src/`。
- `scenes/` 保存模型与点云，`previews/` 保存渲染导览，`scripts/` 保存重建与验收脚本。Blender 不属于飞行容器依赖。
- 外部 [SUPER](https://github.com/hku-mars/SUPER) 使用团队工作树。只在 Docker 工作卷内选择 ROS 版本，避免改写组员本机的上游源码。提交前先核对大文件交付方式，运行日志和构建目录不入库。
