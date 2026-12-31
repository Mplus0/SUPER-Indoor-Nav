# 融合定位与导航批量评测

完整实验包含 10 条独立路线各 3 次，以及 6 次专项与连续任务，共 36 次仿真。

## 指标口径

- **通过判据**。单段不超过 180 仿真秒，导航服务报告到达。服务要求位置误差 ≤0.30 m、估计速度 ≤0.08 m/s 持续 1 秒。离线另查真值机心最后 1 秒每帧距目标 ≤0.30 m、无静态接触。行人出现后另要求人机净距估算下界 ≥0.50 m。连续任务还核对双梯方向、GPS 退出和恢复、让行与放行记录。分段时间为首末里程计时间戳之差，合计时不含启动与录包准备。
- **定位与终点**。`rmse_m` 以 FAST-LIO2 与融合里程计的共同时间戳插值真值，统计机心三维欧氏距离的均方根。多航段按帧数加权。原始 FAST-LIO2 基线只在录包首帧对齐位置与偏航。两条轨迹共用一次飞行，不能解释为两种控制方式各飞一次。`arrival_m` 为末帧真值距目标，`estimated_arrival_m` 为服务估计值。Perfect Drone 理想跟踪和栅格化目标会使不同轮次的终点误差接近。
- **净空**。200 Hz 真值折线按最多 2 cm 间距补点，求到完整场景点云的最近距离并扣 0.20 m 机体球半径。非正净空的连续区间算一次静态接触。行人用高 1.70 m、半径 0.30 m 圆柱，按录包时间插值，核查与机心的三维间隔，扣双半径及相邻采样间机体位移与 1.4 m/s 行人速度上界带来的余量。未出现行人的时段留空。
- **效率**。全局规划计时只包围工作线程实际搜索，用单调墙钟统计，包含恢复时重新搜索。只统计成功返回的路径。速度峰值按连续 200 ms 的累计航程计算，指令峰值另取 `/planning/pos_cmd` 速度模长。CPU 为容器 CPU 秒除以墙钟秒，按段取均值。内存每约 0.5 仿真秒采集一次 cgroup v2 的 `memory.current`，含缓存。并发和主机负载会影响耗时，资源数字不含显存。告警按 SUPER 局部优化失败日志行计数，一次规划可能产生多条。
- **传感器**。模拟雷达 10 Hz，量程 32 m、角分辨率 1°，理想 IMU 200 Hz，噪声 GPS 5 Hz，随机种子 42。感知链路始于机体系扫描，动态用例在进入 FAST-LIO2 前模拟遮挡和行人回波。仅传感器模拟与评估录包读取真值。独立导航采用已知初始位姿，连续任务与重定位专项采用全局初始化。全程使用 `manual` 三态图、`stairs` 路线、`--avoidance` 监视和 1.0 m/s 规划参数。

## 从仓库复现

宿主环境为 Ubuntu 24.04.4、Docker 29.3.1、Compose 5.1.1、RTX 5090，容器为 Ubuntu 20.04、ROS Noetic。按[融合环境说明](localization.md)准备 Git LFS 资产、镜像和工作区。以下命令从仓库根目录运行。无桌面 GPU 主机按[虚拟显示说明](docker.md#linux-无头-gpu-渲染)准备 VirtualGL，构建与运行前在同一终端设置以下变量，GPU 编号按实际选择。

```bash
export COMPOSE_PROJECT_NAME=duplex-eval
export COMPOSE_FILE=compose.yaml:compose.localization.yaml:compose.headless.yaml
export NAV_GPU=0
[ ! -e .git ] || git lfs pull --include="scenes/zhiyi_duplex.pcd,third_party/SUPER/**/*.dae"
sha256sum -c docker/maps.sha256
docker compose build nav
bash scripts/fastlio_sources.sh
docker compose run --rm -T nav build
docker compose run --rm -T nav exec bash /project/docker/fastlio/build.sh
docker compose run --rm -T nav smoke
./scripts/test_duplex.sh
```

全套批测自动启动独立仿真与录包。请使用空闲工作卷，不要在同一项目同时启动常驻 `nav`。脚本默认串行，每个运行编号仅用一次。

```bash
id=$(date -u +%Y%m%dT%H%M%SZ)
./scripts/benchmark.sh all "$id"
REPORT_DIR="outputs/reports/$id" ./scripts/report_benchmark.sh outputs/benchmark/"$id"-*
```

仅复测连续任务可用 `./scripts/benchmark.sh joint`。其他选择包括 `matrix`、`01` 至 `10`、`clear`、`people`、`rejoin`、`exterior`、`recovery`。测试结束后检查 `summary.json` 中各组的 `passed_runs` 与 `runs`，并确认 `matrix.complete_10x3` 为真。脚本能为失败轮次导出数据。程序成功退出仅表示采集或分析完成。
