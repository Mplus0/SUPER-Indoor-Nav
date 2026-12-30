# 双层导航和走廊避障交接

接手时先看[六项验收清单](acceptance-duplex.md)和[复现命令及实测记录](duplex-route.md)。开发基线为 `919c1c76a44c1da65ef5a90dfac1975ae713f690`，使用 Windows、Docker Desktop、ROS Noetic 和内置 SUPER `15a35511`。场景为 `duplex`，点云 SHA-256 为 `280bb3be1b333af92f28baed86af98616e17912a24d9be9962ed491dce294e2e`。

## 可以验收的范围

| 模块 | 本轮结果 | 复核入口 |
|---|---|---|
| 已知地图导航 | 大厅到 A103、A103 到 A102、西梯上行、东梯下行、东梯口到露台分别到达。东梯首次时间倒退，复测通过 | [六轮记录](duplex-evidence/flights/index.csv) · [航迹](duplex-evidence/flights/routes.png) |
| 异常目标 | 墙内目标被拒绝，无目标发布 | [离线结果](duplex-evidence/route/blocked.json) |
| 单人迎面 | 触发后检测到行人、规划改变、通过并到达。最小人机净距 1.5096 米 | [指标](duplex-evidence/headon/20261230-205249/keep.metrics.json) |
| 多人并排 | 双人、三人均因预测路径附近出现激光点而中止，未到达 | [双人](duplex-evidence/headon/20261230-205455/parallel2.metrics.json) · [三人](duplex-evidence/headon/20261230-205551/parallel3.metrics.json) |

这些结果来自理想跟踪仿真。五条静态路线独立运行，单人也单独启动。尚未完成连续跨层遇人联调。过门和露台等场景的静态净距可低于 0.50 米，不能统一宣称满足走廊净距要求。多人中止不能计为自主悬停或成功避让。

## 接口和复跑顺序

1. 按[环境文档](docker.md)准备 Git LFS 场景和镜像，检查 `maps/duplex_manual/grid.npz` 与 `checkpoints.csv`。在仓库根目录执行报告中的两组单元测试，预期分别通过 3 项和 44 项。
2. 先跑离线 `rooms` 和 `blocked`。在 [planner.py](../src/duplex_route/planner.py) 的 `CASES` 维护起终点。全局搜索使用人工扫描地图，生成世界坐标系下的 XYZ、航向子目标。新增语义点时先核对坐标、所在楼层和地图版本。
3. 用 [run.py](../src/duplex_route/run.py) 启动独立容器内飞行。通过团队 `nav_targets` 逐段发往 `/goal`，停稳后切换。检查 `plan.json`、`result.json`、`metrics.json` 是否齐全，再看汇总表。缺失评估结果的轮次须复跑。
4. 结束静态仿真后，用 [trials.py](../src/dynamic_obstacle_demo/trials.py) 分别跑 `keep`、`parallel2`、`parallel3`。单人用响应式预测，多人用空间预测。对照同轮输入、规划配置和指标。保留本地录屏和 bag，按试验目录编号交接，避免把不同轮次的画面与数据拼在一起。

## 联调注意事项

- 保持唯一的 `/goal` 发布者。联调时保留导航端的目标管理，分离走廊脚本的目标发布与行人触发，避免相互覆盖。局部规划接入 `/corridor/planning_cloud`，核对 `/lidar_slam/odom` 和 `/fsm_node/rog_map/occ` 时间戳。
- 首层试验专用的 3 米虚拟顶面和 1.00–1.90 米机心高度保护不适用于楼梯和二楼。跨层前需按局部楼板、顶面和侧墙净空调整约束。
- 多人先验证减速、等待、重新放行和原目标恢复，再测突然停走、后退和拐角来人。复测时记录到达率、中止原因、最小净距、耗时及连续视频。
- 锁定联调提交号后，逐项补齐清单中的四方证据。仓库保存精选指标和轨迹，原始录屏、日志及 rosbag 在运行端归档。
