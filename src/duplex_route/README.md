# 常驻导航服务

在正在运行的 `duplex` 仿真中，根据 `/lidar_slam/odom` 取当前位置。每次提交一个世界系三维目标，服务从已建地图搜索路径并向 SUPER 滚动下发子目标。任务之间保留原仿真和无人机位置。

## 启动

从仓库根目录操作。新加了 Catkin 服务与 C++ 搜索库，切换到此分支后需重新编译。宿主机无需 ROS。使用 GPU 时先按[容器无头显示说明](../../docs/docker.md#linux-无头-gpu-渲染)准备 VirtualGL，并在各终端使用相同的 Compose 项目名和配置。下面的命令也支持默认软件渲染。

终端 A 启动仿真和常驻服务，等日志显示 `Navigation ready`。

```bash
docker compose run --rm -T nav build
MARSIM_INF_POINTS=1 MARSIM_MATCH_VOXEL=1 docker compose up -d nav
./scripts/navigate.sh start --map guided
```

### 跨楼层方式

默认启用 `--mode stairs`。输入房号或三维坐标即可，客户端和跟拍窗口的操作不变。改变模式时先结束当前导航服务，再启动新服务。可通过 `./scripts/navigate.sh get_status` 查看 `mode`，切换地图会保留模式。

| 启动参数 | 跨层行为 |
|---|---|
| `--mode stairs`（默认） | 比较西梯和东梯的完整可行路线，沿两段楼梯连续斜飞，在休息平台平飞 |
| `--mode fast` | 使用原有三维搜索和逐点停稳逻辑，允许直接从梯井升降 |

在已运行的仿真中使用快速模式可执行 `./scripts/navigate.sh start --map guided --mode fast`。

沿梯模式使用[已知建筑内梯尺寸](stairs.py)和已建三态地图。两段楼梯分别水平前进 3.72 m、抬升 1.872 m，中间平台水平前进 1.56 m。以平滑梯坡为基准，机心目标高度为 1.35 m。上楼的世界高度依次为 1.35、3.222、3.222、5.094 m，下楼反向执行。中途暂停后从实际位置接续剩余梯段，反向换目标时沿原梯返回。

梯段按 2 cm 或更小间隔检查连线，限制相对平滑坡面高度在 1.15–1.55 m。持续向前且净空足够时，可在中间航点前 0.85 m 内更新目标，接近坡度变化处缩短至 0.45 m。转角较大、需要重规划或实际垂直速度达到 0.8 m/s 时不提前发点。该速度是提前发点的阈值，SUPER 仍负责连续轨迹，执行端没有独立的垂直速度硬限幅。终点仍需停稳验收。

梯井在楼层内搜索时被屏蔽，路径压缩仅在楼层内进行。跨层时若某座梯子的中心通道或进出路线被占用，规划器会舍弃该候选。室内两梯都不可用时报告失败，不会自动改用快速模式。室外台阶和前广场使用人工图，保留室外三维通路。此模式仅适用于已知的 duplex 建筑，不用于未知环境探索。

### 走廊避障

首次接入或更新后用 `docker compose run --rm -T nav build` 生成 `CorridorHold`。在已经启动仿真的 Compose 项目执行以下命令，保留服务终端。

```bash
./scripts/navigate.sh start --map manual --avoidance
```

另开终端运行 `./scripts/navigate.sh ui --timeout 300`，或照常用 `navigate --name` 和 `navigate --coord`。该开关可搭配 `guided`、`manual`，默认跨层策略仍为 `stairs`。普通选房模式不生成行人。需要合成行人和离线审计时，单独使用[多人仿真入口](../../docs/multi-avoidance.md)。

- **控制权**。服务内部监视雷达和规划轨迹，保持导航服务独占 `/goal`、SUPER 独占位置指令。让行不会更换目标或任务编号。用户暂停的任务需要用户恢复，改目标和取消会撤销原任务的自动恢复权。
- **监视范围**。针对一楼西翼走廊的东向通行和从东侧返回西梯的进场段。东向支持侧移或侧后退让，返程沿主通道接近西梯并可停等。进入楼梯前交回常规规划。楼梯、二楼和其他区域没有多人让行验收。
- **放行**。等待停稳、至少 6 帧连续有效且无阻塞、持续至少 1.35 秒。观测超过 0.40 秒时不能放行。触发扫描保护时检查故障和周围环境，普通仿真中需人工确认后再恢复，独立试验会中止。
- **状态**。`get_status` 的 `avoidance` 字段区分 `off`、`standby`、`monitoring`、`braking`、`aside`、`aside_back`、`waiting`、`checking`、`resuming`、`stale`、`fault`。选房菜单和三维跟拍显示让行动作。主任务仍使用原有的 `state`。
- **兼容性**。不加参数时沿用普通导航。旧版 `--corridor-hold` 只提供外部监视器所需的接口，不与 `--avoidance` 同用。开启内置监视后不要再启动第二个监视器。

### 可选三维跟拍

在同一 Compose 项目中保留选房终端 `./scripts/navigate.sh ui`，另开终端执行 `./scripts/navigate.sh view`。在原菜单输入 `A202`，窗口根据服务返回的实时位姿绘制橙色航迹，显示目标、任务进度和到达误差。点击右上角切换斜俯、机尾和垂直俯视。窗口只查询 `get_status`，关闭后导航、选房和 RViz 继续运行。

需要本地 X11 或 WSLg。Linux X11 请按[桌面启动说明](../../docs/docker.md#linux-x11-桌面与可选-nvidia)设置 `NAV_XAUTH`，查看器只读复用授权文件。中文字体可用 `NAV_VIEW_FONT` 指定宿主机字体绝对路径。窗口按摘要匹配本地 guided 或 manual 地图，未匹配时只显示航迹与状态。航迹从打开窗口起采样，切换任务时清空。

### 命令行导航

终端 B 依次执行。第一条任务自动选择跨层路径，第二条从上一次的实际终点出发。

```bash
./scripts/navigate.sh get_status
./scripts/navigate.sh navigate --name A202 --wait
./scripts/navigate.sh navigate --name A103 --wait
./scripts/navigate.sh navigate --coord -16 3.48 1.35 1.5708 --wait
```

下列命令演示任务控制。第一条不加 `--wait`，等无人机开始运动后再发暂停。换目标和取消需在原任务结束前执行。

```bash
./scripts/navigate.sh navigate --name A101
./scripts/navigate.sh pause --wait
./scripts/navigate.sh resume
./scripts/navigate.sh change_goal --name 合奏室
./scripts/navigate.sh cancel --wait
./scripts/navigate.sh set_map manual
```

使用 `--wait` 时，进程等待到达、暂停完成或取消完成，默认等待 180 s，可用 `--timeout` 调整。退出码 0 表示达到本次命令的预期状态，1 表示任务进入其他终态，2 表示请求被拒绝、通信失败或客户端等待超时。**客户端超时或按 Ctrl+C 不会撤销已接收的任务**。请先查询状态，需要时显式取消。结束后在同一 Compose 项目执行 `docker compose down`。

## 房间选择界面

1. 按上文在终端 A 启动常驻服务，等日志显示 `Navigation ready`。在终端 B 进入仓库根目录，使用同一个 Compose 项目运行：

   ```bash
   ./scripts/navigate.sh ui
   ```

2. 输入房号、中文房名或列表序号，例如选 `A202`（版画工作室）。界面会显示当前目标、导航进度和到达或失败结果。等待期间不能在同一界面换房；按 `Ctrl+C` 只退出界面，不会自动取消已受理的任务。

Windows 下通过 WSL 运行时，入口 `scripts/navigate.sh` 和查看器 `scripts/nav_view.sh` 均使用 LF 换行，仓库已固定这两个文件的检出格式。

## 调用约定

所有服务均位于 `/duplex_nav/`。响应为 `bool success` 及携带 JSON 的 `string message`。成功表示请求已受理，任务结果以状态为准。Python 客户端返回字典，请求被拒绝时抛出 ValueError。

| Python 调用 / ROS 服务名 | ROS 类型 | 行为 |
|---|---|---|
| `navigate(x,y,z,yaw)` | `duplex_route/Navigate` | 新任务，运行中再次调用会被拒绝 |
| `change_goal(x,y,z,yaw)` | `duplex_route/Navigate` | 更换终点并分配新任务号，先停稳后重新规划。暂停时换目标仍保持暂停 |
| `pause()` | `std_srvs/Trigger` | 停止推进旧路径，请求附近悬停，保留终点 |
| `resume()` | `std_srvs/Trigger` | 从暂停后的实际位置重新规划至原终点 |
| `cancel()` | `std_srvs/Trigger` | 停稳后结束任务，不可恢复 |
| `get_status()` | `std_srvs/Trigger` | 查询任务号、状态、实测位姿、速度、终点、误差、子目标、规划跨层方向、重规划次数与地图 |
| `set_map(path)` | `duplex_route/SetMap` | 仅在空闲或任务结束后加载地图。可选 manual、guided 或容器内 v2 grid.npz 路径 |

- 坐标使用 `world`，XYZ 单位米，Z 为绝对高度，yaw 为弧度。末段下发指定 yaw，到达按位置误差 ≤0.30 m、速度 ≤0.08 m/s 连续 1 s 判断，未验收航向。
- `idle → planning → flying → arrived` 是正常流程。另有 `pausing → paused`、`changing → planning`、`cancelling → cancelled`、`recovering → planning`。失败查看 `failed` 和 `reason`。服务拒绝请求时查看 `rejected`。
- `pause` 和 `cancel` 会经 SUPER 请求悬停，需等待实际速度降低并保持 0.5 s。仍可能沿已接收的轨迹继续移动一段距离。不可将它们当作急停或行人安全保护。
- 常驻期间仅本服务发布 `/goal`，`/planning/pos_cmd` 仍由 `/fsm_node` 独占。不要同时启用旧版 `--ros` 单目标发布、入厅发布器、探索或独立行人试验。取消后服务仍在，切换任务模式前先退出服务。

## 成员接入

容器内先执行 `cd /project`，使用已经加载 `/ws/devel/setup.bash` 的 Python 3。节点已初始化时客户端会复用它。

```python
from src.duplex_route.client import Navigator

nav = Navigator()
task = nav.navigate(-7.44, 4.74, 5.094, 1.57)
result = nav.wait(task["task_id"], timeout=180)
print(result["state"], result["error_m"], result["reason"])
```

- **郭晓冰**可复用 `resolve_target` 输出的 `target.pose`，将四个字段传给 `navigate` 或 `change_goal`。命令行 `--name` 已支持团队房号、中文名和别名。
- **林圆圆**在同一 ROS 图内只调用服务。遇阻时调用 `pause()` 并核实 `paused`，确认放行后再调用 `resume()`。行人预测、保护判定与原目标触发逻辑仍由避障模块负责。
- **梁萱**做室外转场使用 `manual`，按上一任务的 `arrived` 状态串接下一段。键盘控制继续使用独立的 `planner:=false` 模式。

## 地图和恢复边界

默认 `manual` 为[人工扫描图](../../maps/duplex_manual/README.md)，覆盖前广场及露台连接点。`guided` 为[室内引导建图成果](../../maps/duplex_guided/README.md)。加载时检查 v2 几何与三态值，同目录存在场景摘要或校验清单时一并核对。切图需重新计算净空，原始地图保持只读。

实时路径由六邻接加权 A* 搜索，未知、占据和到障碍或未知格距离不超过 0.30 m 的格子不可通行。沿梯模式下，一楼扶手端部附近还要求栅格距离至少 0.40 m，提前发点的新连线要求至少 0.50 m。这些值为地图上的机心距离，离线净空另按点云距离扣除机体半径计算。压缩后的 A* 子段最长 2.8 m，段内局部避障交给 SUPER。状态中的 `crossings` 依据规划路径越过二楼标高的位置标注，不代表已经实际通过。

单段 8 s 无进展或总耗时 25 s 时请求停稳，重试时把新鲜的 `/fsm_node/rog_map/inf_occ` 膨胀点临时叠加到搜索网格，默认每任务最多重试 2 次。启动时可调 `--stall`、`--retries`。不可达、停稳无法确认或里程计中断会报告失败。一楼走廊启用避障后，行人让行恢复由连续有效观测触发，独立于上述停滞重试。

原 `python3 -m src.duplex_route.run` 保留作独立用例回归。在线服务不依赖 `CASES`、测试出生点或参考路线。
