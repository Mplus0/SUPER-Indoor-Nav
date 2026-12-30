# Ubuntu 20.04 / ROS 1 Noetic 团队环境

## 输入与版本

在本仓库根目录执行下文命令。建议 Docker Desktop 分配 8 GB 以上内存，预留至少 12 GB 磁盘。默认两个编译任务，低内存机器在 `.env` 设置 `BUILD_JOBS=1`。基础镜像索引提供 arm64 和 amd64，内置 SUPER 版本已在 Linux amd64 上完成编译和双层场景的静态预检。

| 输入 | 版本或位置 |
|---|---|
| 基础镜像 | `ros:noetic-ros-base-focal`，Dockerfile 固定多架构索引摘要 |
| SUPER 团队基线 | [third_party/SUPER](../third_party/SUPER/)，原始提交号见 [REVISION](../third_party/SUPER/REVISION) |
| 容器工作区 | `/ws` 命名卷，非 root 用户 nav。构建目录、参数缓存、日志和临时地图保存在卷中 |
| 主机输入 | 本仓库只读挂载为 `/project`，含 `/project/third_party/SUPER` |
| 地图交付 | `scenes/zhiyi_duplex.pcd`，按 [散列清单](../docker/maps.sha256) 核对 |

克隆本仓库即可取得 SUPER 源码。按[首次运行](../README.md#首次运行)拉取本仓库的 Git LFS 地图和 RViz 模型。构建使用当前工作区内容，包括未提交的修改。实验时记录 `git rev-parse HEAD`、`git status --short` 和 `cat third_party/SUPER/REVISION`。若从建模工程重建，参考 [双层](../scripts/DUPLEX.md) 说明，记录新 SHA-256。

[Noetic 已于 2025 年 5 月结束维护](https://index.ros.org/r/ros/)，[Ubuntu 20.04 同期结束标准支持](https://ubuntu.com/security/esm)。本环境用于隔离的本地仿真，ROS Master 和节点绑定 127.0.0.1，默认不发布端口、不共享主机网络、不要求特权容器。避免在公网暴露 ROS 服务。APT 使用签名校验，仓库内的公钥来自 [rosdistro](https://github.com/ros/rosdistro/blob/master/ros.key)。固定了基础镜像和参考源码版本，系统包仍取自构建时的签名索引。严格复现实验时保存实际镜像及软件包版本。

## 构建与检查

```bash
docker compose config --quiet
docker compose build nav
docker compose run --rm -T nav build
docker compose run --rm -T nav exec bash -c 'cd /project && sha256sum -c docker/maps.sha256'
docker compose run --rm -T nav check
docker compose run --rm -T nav smoke
```

`./scripts/preflight.sh` 可串行完成构建及双层场景的 smoke。不要在同一卷中并发构建和运行仿真。修改 `third_party/SUPER/` 后重新执行 nav build。只改仿真 YAML 生成逻辑时重启服务即可。

- `build` 将内置的六个包复制到 `/ws/src/SUPER`，在卷里运行 `select_ros_version.sh ROS1` 并使用 catkin_make，补齐消息生成顺序，减小调试符号占用。项目的 `src/` 通过符号链接加入工作区，包含 [模块 B](module_b.md) 的 `zhiyi_mapping`。
- `check` 检查 PCD 头、长度、节点文件、ROS 包和图形上下文。第一次转换时检查 XYZ 有限性。对 PCL 的 PointXYZI 读取器，生成额外的固定强度 1.0 缓存，不把该字段解释为真实反射率。源文件 SHA-256 改变时自动重建。缓存位置为 `/ws/run/duplex/map_xyzi.pcd`。
- `smoke` 实际启动 roslaunch、MARSIM、Perfect Drone 和 SUPER 内嵌的 ROG-Map，订阅消息、验证初始坐标和话题关系后退出。不发飞行目标。最近一次输出位于 `/ws/run/duplex/smoke.log`。原始完整点云重映射至 `/debug/ground_truth`，预检要求没有订阅者。
- 默认参数由 [configure.py](../docker/configure.py) 从团队基线生成。地图分辨率与膨胀分辨率均为 0.1 m，膨胀步数 3，启用射线更新，关闭全图预加载。所有目标均保留三维高度，虚拟上下界配置为 −2.0 和 7.1 m，ROG-Map 还会根据栅格与膨胀内缩。室内机器人的半径配置沿用上游 0.2 m，规划限速 1.5 m/s，这些都是待验证的初值。

## 自定义出生点与规划参数

环境变量逐项覆盖。未设置、留空或仅有空白时沿用默认值，数值 0 会按实际输入处理。推荐在单次命令前赋值，避免在根目录 `.env` 中遗留室外坐标。切换参数使用 `up -d --force-recreate nav`，无需重新编译。运行中的容器不会因修改终端环境变量而改变。

| 环境变量 | 默认值 | 写入位置与单位 |
|---|---|---|
| `INIT_X`、`INIT_Y`、`INIT_Z` | `-16`、`3.48`、`1.35` | `sim.yaml → init_position.{x,y,z}`，world 绝对坐标，米 |
| `INIT_YAW` | `1.5707963` | `sim.yaml → init_yaw`，弧度，0 朝 +X，π/2 朝 +Y |
| `INFLATION_STEP` | `3` | `super.yaml → rog_map.inflation_step`，非负整数，每步 0.10 m，需保留垂直空间 |
| `MAX_VEL` | `1.5` | `super.yaml → traj_opt.boundary.max_vel`，正数，m/s。加速度上限仍为 2 m/s² |

**前广场示例**使用双层点云。可在同一场景指定前广场、大厅或二楼的初始位姿。请根据几何检查选择空闲起点，确认门框、桌椅和楼板净空。保留目标高度。参数必须有限，默认膨胀 3 步。窄门风险见[点表校验](rooms.md)。

A* 水平搜索网格为 200 × 200，分辨率 0.10 m。双层场景的长走廊目标可能超出局部窗口。SUPER 会将临时目标从窗口边界回退 2.5 m。当前单向范围 10 m，回退后仍有 7.5 m 的余量。考虑到门口遮挡和点云刷新延迟，当前使用 `planning_horizon=3.0` 和 `receding_dis=1.5`，让规划器在穿门时按较短的路段重规划。

```bash
SCENE=duplex INIT_X=-16 INIT_Y=-32.6 INIT_Z=1.63 INIT_YAW=1.5707963 \
  INFLATION_STEP=3 MAX_VEL=1.0 docker compose up -d --force-recreate nav
# 等待仿真启动后检查本轮实际配置和首帧里程计
docker compose exec nav cat /ws/run/duplex/sim.yaml /ws/run/duplex/super.yaml
docker compose exec nav bash /project/docker/nav.sh exec rostopic echo -n 1 /lidar_slam/odom
```

做单次静态预检时，先停掉使用同一工作卷的仿真。预检沿用指定坐标，显式设置航向时也检查航向，位置各轴容差 0.02 m，航向容差 0.02 rad。恢复基线前清除 shell 和 `.env` 中的覆写，或像下例显式传空。

```bash
docker compose down
SCENE=duplex INIT_X=-16 INIT_Y=-32.6 INIT_Z=1.63 INIT_YAW=1.5707963 docker compose run --rm -T nav smoke
INIT_X= INIT_Y= INIT_Z= INIT_YAW= INFLATION_STEP= MAX_VEL= MARSIM_INF_POINTS=0 \
  docker compose up -d --force-recreate nav
```

入厅交接时先停掉原目标源，再用 `rostopic info /goal` 确认没有发布者、订阅者包含 `/fsm_node`。见[交接页](handover.md)。`scripts/collect_duplex.sh` 从启动建图时开始记录，入厅轨迹单独录包。

## 启动和调试

```bash
docker compose up -d nav
docker compose exec nav bash
# 以下命令在容器内运行
rosnode list
rostopic info /planning/pos_cmd
rostopic hz /cloud_registered
# Ctrl+C 后继续
rostopic echo -n 1 /lidar_slam/odom
mkdir -p /ws/bags
rosbag record -O /ws/bags/duplex.bag /lidar_slam/odom /cloud_registered /goal /planning/pos_cmd /tf
# Ctrl+C 后等待 rosbag 完成写入，exit 回到主机
```

```bash
mkdir -p outputs
docker compose cp nav:/ws/bags/duplex.bag outputs/
docker compose exec -T nav dpkg-query -W > outputs/packages.tsv
docker compose down
# 只启动仿真器，不启动 SUPER，供后续手动控制节点接入
docker compose run --rm nav sim planner:=false
```

默认 `docker compose up` 启动含规划器的仿真。服务已运行时应使用 `docker compose exec nav bash`，独立容器无法访问同一 ROS Master。停止服务使用 `docker compose down`。不要随意加 `-v`，该选项会删除工作卷和未导出的记录。

## 图形与性能

Mac 和无显示器主机默认走 Xvfb + Mesa llvmpipe。GLFW 即使隐藏窗口仍需要 OpenGL 3.3 Core 上下文。当前 Mac 短测使用 Ubuntu 20.04.6、ROS 1.17.4、Mesa 21.2.6、OpenGL Core 4.5，六个包编译成功。以下每项取连续五帧激光消息时间戳，仅表示静态数据链可用。

| 场景 | 输入点数 | 观测频率 | 末帧局部点数 | 占据云 |
|---|---:|---:|---:|---|
| duplex | 15,889,462 | 0.62 Hz | 75,958 | 非空 |

配置目标为 10 Hz。软件渲染在这台 Mac 上未达到目标，不能据此认定符合高速控制要求。建议在目标 Linux GPU 主机上先重跑 smoke，再用 `rostopic hz` 与 rosbag 做至少一分钟的稳态测试，同时观察消息延迟、漏帧和规划耗时。

### Linux 无头 GPU 渲染

适用于 x86_64、NVIDIA Container Toolkit 和已构建的 `zhiyi-noetic:dev`。先查看进程、利用率和显存，选择空闲的非桌面卡。下例的编号 0 需按本机调整。独立 Compose 项目会创建新的 Catkin 工作卷，第一次需要编译。

```bash
nvidia-smi
bash scripts/prepare_virtualgl.sh
export COMPOSE_PROJECT_NAME=zhiyi-headless
export COMPOSE_FILE=compose.yaml:compose.headless.yaml
export NAV_GPU=0 MARSIM_INF_POINTS=1 MARSIM_MATCH_VOXEL=1
docker compose run --rm -T nav build
docker compose run --rm -T nav smoke
docker compose up -d nav
bash scripts/collect_duplex.sh --guided --timeout 180
docker compose down
```

准备脚本下载并校验 VirtualGL 3.1.4 和 libXv 两个 amd64 包，只解压到忽略目录 `outputs/virtualgl`。宿主机需有 curl 和 dpkg-deb。容器内 Xvfb 创建虚拟屏幕，Perfect Drone 通过 VirtualGL 的 EGL 后端渲染，`egl0` 对应容器内的单张可见卡。无需设置 DISPLAY、挂载宿主 X11 socket 或修改桌面权限。

核对日志中的 `OpenGL renderer string` 和 `Observed lidar`。EGL 探测失败会提示并回退到软件 Xvfb。若 Docker 本身无法分配 GPU，使用同一项目名执行 `export COMPOSE_FILE=compose.yaml` 后重新启动服务，可沿用已编译的工作卷。结束后可用 `unset COMPOSE_FILE COMPOSE_PROJECT_NAME NAV_GPU MARSIM_INF_POINTS MARSIM_MATCH_VOXEL` 恢复默认环境。

### Linux X11 桌面与可选 NVIDIA

需要本地 X11/XWayland 会话和 xauth。以下方式适用于当前用户 UID 1000，与镜像 nav 用户一致。其他 UID 需让容器 UID 1000 可以读取临时授权文件，例如使用文件 ACL。不要关闭 X 服务器访问控制。

```bash
export NAV_XAUTH="$(mktemp)"
xauth nlist "$DISPLAY" | sed 's/^..../ffff/' | xauth -f "$NAV_XAUTH" nmerge -
test -s "$NAV_XAUTH"
docker compose -f compose.yaml -f compose.x11.yaml up -d nav
docker compose exec nav bash /project/docker/nav.sh rviz
# 关闭 RViz 后
docker compose down
rm -f "$NAV_XAUTH"
```

Linux NVIDIA 主机需先安装匹配的驱动与 NVIDIA Container Toolkit。保留上述授权变量，在 `up` 命令中再添加 `-f compose.nvidia.yaml`。例如：

```bash
docker compose -f compose.yaml -f compose.x11.yaml -f compose.nvidia.yaml run --rm -T -e SCENE=duplex nav smoke
```

检查日志中的 OpenGL renderer 是否为预期 GPU。此分支只做过 Compose 配置解析，未在本机验证 GPU 或可见 RViz 窗口。RViz 默认固定帧为 world。双层使用带 Z 的 PoseStamped，避免用二维目标工具覆盖高度。

## 常见问题

- 源目录不存在时检查是否完整检出了 `third_party/SUPER/scripts/select_ros_version.sh` 和六个包。Docker Desktop 只需共享当前项目路径。
- 下载失败可修改 `.env` 中的 `ROS_MIRROR` 及 `UBUNTU_MIRROR`。后者是镜像站根地址，构建按架构自动选择 ubuntu 或 ubuntu-ports。不要关闭签名校验。
- 内存不足时减小 `BUILD_JOBS`。若出现传感器稀疏或延迟，不要直接提高速度上限。
- 预检失败可用 `docker compose run --rm -T nav exec tail -100 /ws/run/duplex/smoke.log` 查看日志。需要重新编译时，先停掉共享工作卷的其他服务。
