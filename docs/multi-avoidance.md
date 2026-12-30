# 多人动态避障与导航恢复

基于 `integration/duplex` 的 `fa24c68`。环境为 Windows、Docker Desktop、ROS Noetic、Perfect Drone 理想跟踪、SUPER 与团队 manual 三态图。静态仿真场景为 zhiyi_duplex，使用仓库 docker/maps.sha256 的点云。演示限定为一楼东向走廊的一个坐标任务。

[实验总表](multi-evidence/index.csv) · [航迹与净距对照](multi-evidence/corridor.png) · [公共导航接口](../src/duplex_route/README.md)

## 验收演示

先看 yield3。三人迎面靠近后停下、错开，向走廊侧边让路。观察飞行状态从 FLYING 进入 PAUSING、WAITING，随后 CHECKING CLEARANCE、重新规划并到达 ARRIVED。任务编号和最终目标不变。block3 使用相同的接近动作，三人保持堵塞，预期进入悬停后至少 8 秒不放行，再结束该轮。无人机没有自行降落，测试也没有把堵塞判为到达。

再看 parallel3。三人保持并排直行，飞机从侧边出发，提前留在通行带之外，等待最后一人经过后恢复。该实验改变了起点和触发条件，不能代替原先从中线出发、遇到不让路人群时自主横移的回归。旧版未通过记录继续保留。

| 用例 | 起飞位置 | 已确认的等待秒数 | 人机最小净距 m | 结果 |
|---|---|---:|---:|---|
| control 服务暂停对照 | 中线 | 1.51 | — | 恢复并到达 |
| clear 无人自动对照 | 中线 | 0 | — | 无误停，到达 |
| yield2 双人让路 | 中线 | 5.70 | 1.5844 | 到达 |
| yield3 三人让路，录屏轮 | 中线 | 6.54 | 1.5821 | 到达 |
| block3 持续堵塞 | 中线 | 8.02 | 1.9689 | 观察期保持悬停 |
| reblock 让路后折返再让路 | 中线 | 10.57 | 1.5751 | 到达 |
| parallel2 并排直行 | 侧边 | 8.91 | 0.7300 | 到达 |
| parallel3 并排直行，录屏轮 | 侧边 | 10.79 | 0.7300 | 到达 |

表格按用例选取代表轮，其余轮次与启动失败均见总表。parallel3 首次启动因起点恰在监视范围开区间边界，未收到就绪信号，未飞行。修正判断后复跑。所有到达轮的终点位置误差约 0.071 米。个别轮次 SUPER 出现局部优化警告，后续规划继续执行。结果用于仿真展示，样本不足以估计成功率。

## 运行

在仓库根目录按 [Docker 指南](docker.md) 准备场景 LFS、镜像、Compose 及 Docker 命令。主机 Python 需 numpy、scipy，绘图需 matplotlib 和中文字体，录屏另需 opencv-python 和 imageio-ffmpeg。首次运行或切换分支后重建工作卷中的 Catkin 包。相同 Compose 项目下串行测试。

```powershell
docker compose -p multi-nav run --rm -T nav build
python -B -m unittest discover -s src/dynamic_obstacle_demo
docker compose -p multi-nav run --rm -T nav exec bash -c 'cd /project && python3 -B -m unittest src.duplex_route.test_task src.duplex_route.test_live_grid src.duplex_route.test_planner'
python -B src/dynamic_obstacle_demo/run_live.py --record yield3
python -B src/dynamic_obstacle_demo/run_live.py control clear yield2 block3 reblock parallel2
python -B src/dynamic_obstacle_demo/run_live.py --record parallel3
python -B src/dynamic_obstacle_demo/audit_live.py
python -B src/dynamic_obstacle_demo/plot_live.py
```

每轮独立启动仿真、传感器和常驻服务。输出位于 outputs/live/用例名-时间戳，包括 trial.json、odom.csv、运行日志及选录的 RViz 原片。录屏按主机时间播放，仿真时钟约为主机时间的一半。审计结束查看 index.csv 和每轮 metrics.json。绘图需要 yield3 与 parallel3 均有通过记录。运行脚本退出只表示场景流程结束，完整判定以审计结果为准。

## 接入与判定

- [试验入口](../src/dynamic_obstacle_demo/live_trial.py) 只发一次 navigate，control 对照额外显式暂停和恢复。中线起点 (−16, 5.50, 1.35)，侧边起点 (−16, 3.00, 1.35)。目标 (−8, 5.50, 1.35)，限速 1 m/s。分别在 x 达到 −14.55、−15.60 米时触发行人。所有用例使用相同风险判断。
- 仿真端把 /corridor/raw 的激光射线与移动圆柱求交，输出 /cloud_registered。演员轨迹只用于模拟回波、显示和离线验算。每轮行人按给定动作移动，未训练真实行人行为模型。
- [避障节点](../src/dynamic_obstacle_demo/live_guard.py) 在同一 ROS 图调用 Navigator 的 get_status、pause、resume。仅导航服务发布 /goal。节点不读演员真值，不写飞行控制指令。已有仿真接入时只启动该节点，需先确认走廊范围和点云话题。不要在同一 ROS 图再运行 run_live.py 或旧版目标发布脚本。
- 由点云聚类、圆柱拟合、速度外推和未分类通道内回波共同判断风险。按速度增加前视距离，最远预测 1.35 秒。阻塞或观测无效时提前请求暂停。暂停不是急停，服务仍需制动和确认悬停。当前位置及未来 0.35 秒计划保留独立扫描保护。保护触发属于失败。
- 只恢复本节点成功暂停的同一任务，要求 paused、速度不超过 0.08 m/s、至少 6 次连续有效放行观测且持续至少 1.35 秒。行人折返、数据断档或重新受阻均重置计时。换目标或手动暂停不主动接管。公共接口没有原子任务号条件，演示时应避免其他客户端同时发控制命令。
- [离线审计](../src/dynamic_obstacle_demo/audit_live.py) 检查同一任务、目标、时序、状态变化、实际速度、行人回放一致性及净距。机体半径 0.20 米，行人半径 0.30 米，使用水平净距保守检查，静态点云和动态净距的相邻样本下界均要求至少 0.50 米。模型不涵盖真机定位和控制误差。
- 目前保护区域限定在这段走廊，机心高度 1.00–1.90 米。未覆盖楼梯、二楼、跨区域目标和盲拐角。若悬停点仍在来人路径上，单纯暂停不能防止行人继续靠近。下一步需联合导航端实现可验证的侧向避让点选择和原任务保持。
