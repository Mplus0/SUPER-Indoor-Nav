# 致艺楼双层仿真 · 集成分支验收

2026-12-30，`integration/duplex` 从 `main@ce12cc5` 建立，依次合入 `feat/nav-targets@18370af`、`feat/duplex-avoidance@88f3387` 和 `feat/liangxuan-entry@1fb4f79`。分工以[团队交接](handover.md)为准。当前各场景分别验收，前广场入厅与探索接管使用同一次仿真与同一份录包。

## 本轮结论

[逐项指标及环境记录](duplex-evidence/integration-20261230.json)保留了实验编号、配置和失败情况。全楼建图从 `ed1e573` 启动，随后 `004f225` 只修正横穿行人节点的旧场景名。所有飞行使用容器内 Xvfb、VirtualGL/EGL 和单张 RTX 5090。未挂载桌面显示，未修改内置 SUPER。模拟雷达渲染点尺寸 5 cm，三态地图 10 cm，机体评估半径 0.20 m。

| 模块 | 实测 | 结论 |
|---|---|---|
| 环境 | 从新卷构建 8 个 Catkin 包，预检 14 帧雷达 10.01 Hz。目标入口 30、建图 12、路线 3、避障 44、入厅 17 项测试均通过，ROS 回环通过 | 通过 |
| 建图 | 大厅空图起飞，按场景先验经东梯跨层，730.93 s 飞行 670.33 m，教学区覆盖 99.62%，零碰撞，重载 70,000,000 字节一致 | 通过 |
| 目标与语义 | 坐标和名称短航段均到达。12 项飞行用例中 10 项到达，墙内目标零发布，超时对照按预期返回，未检出碰撞。超时不代表撤销目标 | 通过 |
| 已知图路线 | 人工图上 A103 → A102、西梯上行、东梯下行、二楼东梯口 → 露台、大厅 → A103 五次独立飞行均到达，最大终点误差 0.073 m，未检出碰撞。墙内目标离线拒绝 | 通过 |
| 入厅接管 | 从前广场飞行 36.40 m，61.35 s 后交接，误差 5.83 cm。入厅节点发 10 个目标，注销后约 2.03 s 收到探索节点首个目标。接管后 60 s 发 8 个目标，飞行 30.61 m。两段均无碰撞，重载一致 | 通过 |
| 走廊行人 | 无人对照到达。单人迎面净距 1.553 m，横穿时等待约 4.60 s 后通过，净距 0.756 m。持续堵塞时按预期不放行 | 单人通过 |
| 多人并排 | 双人、三人均在预测轨迹附近检测到激光点，触发仿真保护。中止前最小人机净距分别为 0.821 m、0.847 m，未检出接触 | **均未到达，未通过** |

建图录包内 106 条目标与事件日志一致，其中 93 次到达、13 次途中滚动推进。约第 449.3 秒经东梯越过二楼标高。按 0.20 m 球形半径在已观测空闲区检查，18 个门口与 18 个室内目标均与大厅六连通。按 0.30 m 半径检查时，P103 的门口中心格被排除，18 个室内目标仍全部连通。

多人保护会停止仿真时钟，尚未实现自主刹停、等待及恢复。五条已知图路线各自初始化起点，逐段停稳后继续。跨楼层自动选梯、运用新建地图的任意目标导航、跨层途中遇人等功能仍需单独开发或验证。各项仅代表本轮结果。

## 复现

在仓库根目录按[无头渲染说明](docker.md#linux-无头-gpu-渲染)准备 VirtualGL 和 GPU 编号，使用独立的 `COMPOSE_PROJECT_NAME`，启用 `MARSIM_INF_POINTS=1` 和 `MARSIM_MATCH_VOXEL=1`。同一项目下各次试验依次执行，启动下一轮前导出上一轮记录，避免复用出生位姿或重复发目标。

- **建图**按[模块 B 采集步骤](module_b.md)用默认大厅起点执行 `bash scripts/collect_duplex.sh --guided --timeout 900`。显式开启区域、门口与楼梯先验，从空图建图，不能计入无先验探索成绩。
- **目标入口**按[导航说明](../src/nav_targets/README.md)独立运行 `sim_check.py` 和 `flight_suite.py`，每轮执行轨迹评估。
- **入厅接管**按[入厅说明](../src/indoor_outdoor_demo/README.md)设置前广场出生点及 1.0 m/s 限速。看到 `handover_ready` 且目标发布者为空后，在同一容器中启动默认探索并加 `timeout:=60.0`。保留原录包，入厅和探索分别按各自时间窗评估。
- **全局路线**和**行人**的参数详见[路线及避障说明](duplex-route.md)。在 Linux Bash 中可按下例独立运行，替换用例名称。行人脚本在宿主机通过 Compose 调度，ROS、模拟器和虚拟屏幕均在容器内。未指定项目名时行人脚本沿用 `duplex-avoidance`。

```bash
docker compose run --rm -T nav exec bash -c 'cd /project && python3 -B -m src.duplex_route.run rooms --fly --out /ws/flights'
python3 -B src/dynamic_obstacle_demo/trials.py --headon --sim-clock --prediction spatial keep
python3 -B src/dynamic_obstacle_demo/trials.py --lidar empty cross blocked
```

迎面用例可分别选择 `clear`、`keep`、`parallel2`、`parallel3`。横穿实验在 `outputs/lidar/<轮次>` 生成 CSV 与 bag，使用 `src/dynamic_obstacle_demo/` 下的 `evaluate_lidar.py` 和 `check_clearance.py` 复算。原始录包、配置、日志与演示素材另行归档。

## 交接清单

- 孟佳霖维护集成版本，接手全局导航并核对建图、导航与场景素材。
- 郭晓冰提供坐标与房间名输入、解析结果、到达反馈和无效名称对照。
- 林圆圆保留多人未通过记录，继续开发等待、放行与恢复，汇总四人结果和清单。
- 梁萱保留同轮入厅、稳定悬停和探索响应的证据，按[主线分镜](handover.md)拼接导出。独立实验间的转场标注轮次，视频不可替代距离测量。
