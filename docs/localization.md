# 致艺楼 GPS、FAST-LIO2 与已建地图重定位

这是 ROS 1 Noetic 仿真的可选定位方式。默认 `docker compose up -d nav` 保持 Perfect Drone 理想里程计。融合模式使用 MARSIM 瞬时扫描、理想 IMU、模拟 GPS 和已经保存的三态地图。常驻导航继续按预设东西梯几何规划，不涉及双层自主探索。

完整的多人避让、房间导航、双梯和室内外联测可直接使用[联合验收脚本](benchmark.md)。动态用例在仿真器一侧将移动行人的回波写入机体系雷达扫描，随后的 FAST-LIO2 和走廊监视使用同一条观测链。

## 启动

先按[环境说明](docker.md)准备镜像、完整双层点云和模型。在同一工作卷内构建主工作区与 /ws/lio。以下环境变量需要在运行命令的每个终端设置。使用独立项目可保留原仿真工作卷。

```bash
export COMPOSE_PROJECT_NAME=duplex-localization
export COMPOSE_FILE=compose.yaml:compose.localization.yaml
export LIO_MAP=manual LIO_INIT=global MAX_VEL=1.0
```

本轮闭环验收使用 Xvfb 和 NVIDIA EGL。Linux GPU 主机先按[无头渲染说明](docker.md#linux-无头-gpu-渲染)准备 VirtualGL，再选用空闲 GPU。例如选择 0 号卡时，在各终端追加以下设置。仅软件渲染可跳过这一步，计时以仿真时钟为准。

```bash
export COMPOSE_FILE=compose.yaml:compose.localization.yaml:compose.headless.yaml
export NAV_GPU=0
```

首次运行或更新代码后执行以下构建。外部源码按固定版本下载到忽略目录 `outputs/fastlio/vendor`，不会修改 SUPER 源码。

```bash
bash scripts/fastlio_sources.sh
docker compose run --rm -T nav build
docker compose run --rm -T nav exec bash /project/docker/fastlio/build.sh
```

以下命令从前广场的仿真悬停点启动。出生参数只在启动仿真时设置。全局初始化时定位器不会读取配置中的出生坐标和朝向。

```bash
INIT_X=-16 INIT_Y=-32.6 INIT_Z=1.63 INIT_YAW=1.5707963 docker compose up -d nav
./scripts/navigate.sh localization
```

等到 `valid` 为 true 且 `tracking` 为 TRACKING，再在终端 A 启动常驻导航。终端 B 任选菜单或脚本执行任务。纯仿真地图没有行人。可为服务增加 `--avoidance` 启用[一楼走廊监视](../src/duplex_route/README.md#走廊避障)。

```bash
# 终端 A
./scripts/navigate.sh start --map manual
# 终端 B，手动选择目标
./scripts/navigate.sh ui --timeout 300
```

## 定位与恢复

- `LIO_INIT=global` 用静止、近似水平的起飞扫描搜索位姿。室内从扫描估计离地高度，同时在两层地图的多个高度区间上做水平相关搜索，粗搜偏航步长 4°。室外若已有连续有效 GPS，则在观测位置附近搜索航向。用三维点云配准精化并比较不同候选，拒绝低分或接近并列的候选，下一对同戳观测复核通过后才输出。
- `LIO_INIT=known` 以配置的初始位置和偏航开始跟踪，也是融合启动文件的默认设置。若重复房间、楼梯中段或开阔地无法全局定位，可以回到特征更明显的位置重新初始化，或在已知出生位置使用该模式。全局冷启动没有覆盖任意房间和任意姿态的保证。
- `LIO_MAP=manual` 适合室内外任务，`guided` 供室内使用。定位器检查地图格式、地图文件和场景摘要。导航服务的 `set_map` 只更换规划用图。切换定位地图需重新启动融合仿真。
- 融合模式下雷达量程设为 32 m，角分辨率 1°，以便在广场观察建筑立面。地图匹配使用附近 16 m 内的扫描。对齐时以机心为旋转中心，每约 0.5 仿真秒对照保存地图做一次带距离权重的三维 ICP。通过检查的修正逐帧施加，单独的地图平移与旋转校正速率分别限制在 0.08 m/s 和 0.025 rad/s。GPS 正常融合时优先用 GPS 修正水平位置，地图继续校正高度和姿态。
- 里程计断流后状态降级。数据恢复时若间隔过大、检测到位姿跳变，或无可用 GPS 时连续三轮地图匹配不合格，重新进行全局搜索。SEARCHING 和 VERIFYING 期间暂停输出，避免用旧姿态续发。常驻任务可能因此超时失败。先确认定位恢复，再重新发起任务。停稳且任务已结束时可用 `./scripts/navigate.sh relocalize` 主动触发，随后查看 `./scripts/navigate.sh localization`。服务受理只意味着已请求搜索。
- 这套实现把当前扫描反复配准到已建图，在地图覆盖内抑制累计漂移。它不改写 FAST-LIO2 的内部状态和历史地图，未做未知场景的回环检测与全局位姿图优化。

## 数据流

| 信号 | 来源与用途 |
|---|---|
| `/evaluation/truth` | 仿真器发布，仅模拟天线及评估录包使用 |
| `/gps/fix` | 5 Hz NavSatFix，使用虚拟地理锚点，室外水平标准差 0.12 m、高度 0.24 m。按[建筑屋顶范围](../src/gps_handoff/config/duplex.yaml)和距外墙的距离衰减，进入覆盖区报告 NO_FIX |
| `/fastlio/odom`、`/fastlio/cloud_init` | FAST-LIO2 直接输出，在 camera_init 下按原始时间戳严格配对 |
| `/lidar_slam/odom`、`/cloud_registered` | 融合模式唯一发布者为 /gps_handoff/localizer。位姿与点云使用同一个 world ← camera_init 刚体变换，TF 同步更新，速度按相邻局部位置差分并转到 world |
| `/gps_handoff/status` | state 表示 GPS 参与程度，tracking 表示地图跟踪状态，valid 表示当前是否有可用的近期输出。另有匹配分数、累计匹配更新和重定位次数 |

GPS 标准差超过 0.6 m、水平残差超过 2 m、失锁或断流时，普通水平校正停止，保留已有偏移。连续三次有效观测后再融合。全局搜索可用新鲜 GPS 给出候选区域，仍需扫描与地图交叉确认。GPS 无法独立提供姿态，持续错误且场景重复时仍可能无法恢复。输出协方差只对上游值做坐标旋转，未标定整套融合的不确定度。

## 回归与录包

[联测记录](acceptance-duplex.md#gpsfast-lio2-与重定位联测)包含前广场进出、东西梯往返和强制重定位复测，原始指标见[录包摘要](duplex-evidence/localization-20261231.json)。

从仓库根目录独立执行以下测试。扫描样本 `src/gps_handoff/test/scans.npz` 来自 MARSIM 与 FAST-LIO2 在大厅、A202、P101、前广场静止时的同戳点云减去局部传感器位置，使用 0.20 m 分箱稀疏化。样本只供回归，不会载入运行节点。

```bash
docker run --rm --init --network none -e OPENBLAS_NUM_THREADS=1 -v "$PWD:/project:ro" \
  --entrypoint bash zhiyi-noetic:dev -ec 'xvfb-run -a bash /project/src/gps_handoff/test/check.sh'
```

每轮飞行使用新启动的仿真和空闲的常驻服务。在终端 B 执行以下命令之一，期间不要并发发目标。

| 命令 | 仿真起点与顺序 |
|---|---|
| `./scripts/check_localization.sh loop` | 上述前广场起点 → 大厅 → A202 → 大厅 → 前广场 |
| `./scripts/check_localization.sh west` | 默认大厅起点 → A202 → 大厅 |
| `./scripts/check_localization.sh east` | `INIT_X=16.16 INIT_Y=-5.7 INIT_Z=1.35 INIT_YAW=-1.570796` → D202 → M101 |

脚本在 `outputs/fastlio/` 下保存 rosbag、任务响应、配置和指标。离线按估计时间戳插值仿真真值，比较机心三维误差。基线只在首帧将原始 FAST-LIO2 轨迹对齐到起飞位置和航向，之后不再校正。定位误差和到目标的误差分别记录。测试后在同一 Compose 项目执行 `docker compose down`。
