# 双层已知地图导航与动态避障交接

避障组 · 联调候选 · 仓库基线 `919c1c7` · 内置 SUPER `15a35511` · ROS 1 Noetic · Docker Desktop

## 范围与接口

全局路径使用团队人工扫描的三态栅格 `maps/duplex_manual/grid.npz` v2。房间号与楼梯检查点只提供起终点。对未知、占据、图外和净空不足的点拒绝规划。六邻接加权 A* 在限制范围内搜索，代价包含靠近障碍和高度变化的惩罚。首次失败后扩大搜索窗口。规划结果压缩成间隔不超过 2.8 米的子目标，沿连接线每隔不超过 2 厘米检查栅格。0.30 米是栅格中心距离的筛选参数，不能当作实际净空。搜索窗口和节点数有限，搜索失败不证明全图不存在通路。

通过团队 `src.nav_targets` 逐个发布世界坐标系下的 XYZ 和航向，每段到达后才发布下一段。到达要求为半径 0.30 米内保持至少 1 秒，相邻测量不超过 0.5 秒。每段超时 24 秒，失败中止后续发布，结束独立仿真。上层没有直接写位置指令。起终点预先指定，路径自动搜索。当前逐段停稳，未实现不停顿的连续滚动重规划和自动选梯。

## 实测

| 用例 | 子目标数 | 仿真航程 m | 终点误差 m | 最小静态净空 m |
|---|---:|---:|---:|---:|
| A103 至 A102 | 8 | 15.392 | 0.0583 | 0.3296 |
| 西梯上行 | 5 | 11.313 | 0.0730 | 0.5302 |
| 东梯下行复测 | 5 | 12.656 | 0.0500 | 0.6705 |
| 二楼东梯口至露台 | 7 | 17.854 | 0.0542 | 0.4409 |
| 大厅至 A103 | 3 | 6.133 | 0.0583 | 0.3276 |

五种路线共六次飞行。五次通过目标与静态净空复核，均为零模型接触。首次东梯下行有一次里程计时间倒退约 1.076 秒，评估未完成，原记录保留为 INCOMPLETE。限速 1.0 米/秒，膨胀 3 格。评估采用团队 evaluate_duplex.py 对实际里程计轨迹每 2 厘米以内插值，查询原始场景点云并扣除 0.20 米球形机体半径。跨房、露台和大厅的最小净空低于旧版走廊 0.50 米参考线。墙内目标 (−12, 7.3, 1.35) 离线拒绝，未发目标。

[轨迹图](duplex-evidence/flights/routes.png) · [全部轮次](duplex-evidence/flights/index.csv) · [不可达对照](duplex-evidence/route/blocked.json)

每个飞行目录包括 plan.json、result.json、flight.bag 和 sim.log。通过几何复核的目录还有 metrics.json。各次独立起飞，不能拼成一次连续穿楼飞行。已知地图导航不计入自主探索覆盖率。

## 本机复现

从项目根目录用 PowerShell 执行。主机 Python 环境需有 numpy、scipy、matplotlib，录屏另需 opencv-python 和 imageio-ffmpeg。飞行前确认已有双层 PCD、Docker 镜像和工作卷。使用单独的 Compose 项目，避免与原版共享构建产物。不要同时启动两种试验。

```powershell
$env:PATH = "$env:LOCALAPPDATA\Programs\DockerDesktop\resources\bin;$env:PATH"
$py = 'python'
$evidence = Join-Path (Get-Location) 'outputs'
New-Item -ItemType Directory -Force -Path $evidence | Out-Null
& $py -B -m unittest src.duplex_route.test_planner
& $py -B -m unittest discover -s src/dynamic_obstacle_demo
& $py -B -m src.duplex_route.run rooms
docker compose -p duplex-avoidance build nav
docker compose -p duplex-avoidance run --rm -T nav build
docker compose -p duplex-avoidance run --rm -T -v "${evidence}:/evidence" nav exec bash -c 'cd /project && python3 -B -m src.duplex_route.run rooms --fly --out /evidence/flights'
& $py -B -m src.duplex_route.report
& $py -B -m src.duplex_route.plot
```

可将 rooms 换成 west、east、terrace 或 hall。blocked 的预期返回码为 2。绘图额外需要 Matplotlib。

## 动态行人

```powershell
& $py -B src/dynamic_obstacle_demo/trials.py --headon --sim-clock --prediction spatial --rviz record keep
& $py -B src/dynamic_obstacle_demo/trials.py --headon --sim-clock --prediction spatial --rviz record parallel2
& $py -B src/dynamic_obstacle_demo/trials.py --headon --sim-clock --prediction spatial --rviz record parallel3
```

动态用例采用同一双层场景的首层固定走廊，用独立 launch 配置接入传感器回波。延长时钟节拍的主机等待时间，未放宽传感器超时或净距阈值。模拟行人真值供显示和离线复核，SUPER 接收由测量和预测合成的规划点云。机心高度 1.00–1.90 米保护限于首层走廊。目标由该试验单独发布，未与跨层导航同时启动。不能以两次独立成功推断跨楼层遇人时也能通过。

### 首层迎面相遇复测

三个用例分别启动。沿走廊从 (−16, 5.5, 1.35) 向 (−8, 5.5, 1.35) 飞行，在 x 达到 −14.5 米时触发行人。首层规划虚拟顶面设为 3.0 米，跨层任务保持原配置。每种条件各测一次，种子 37。表中净距为采样最小值，单位为米，未到达的记录只覆盖中止前的轨迹。

| 条件与原始指标 | 仿真秒数 | 人机净距 | 静态净距 | 终点误差 | 判定 |
|---|---:|---:|---:|---:|---|
| [单人直行](duplex-evidence/headon/20261230-205249/keep.metrics.json) | 15.86 | 1.5096 | 0.8056 | 0.0707 | 通过 |
| [双人并排](duplex-evidence/headon/20261230-205455/parallel2.metrics.json) | 10.77 | 0.8330 | 0.7742 | 4.5485 | 保护中止，未到达 |
| [三人并排](duplex-evidence/headon/20261230-205551/parallel3.metrics.json) | 11.44 | 0.7944 | 0.6292 | 4.3997 | 保护中止，未到达 |

单人 RViz 原始录屏（本地归档 `outputs/headon/20261230-205249/keep-rviz.mp4`） 按主机时间录制。按仿真时钟，6.190 秒触发，6.215 秒首次观察到激光回波，6.395 秒出现占据点，10.380 秒通过行人所在截面。触发前后的规划在同一截面相差 2.679 米。可用同目录下的 observations.csv、plans.csv 及轨迹 CSV（均带用例名前缀）核对。三轮均无采样接触。多人试验中，激光点进入预计飞行范围的安全缓冲区，程序终止，未验证自主刹停和恢复通行。后续应在进入狭窄区前判断侧向余量，在空间不足时提前减速等待，再验证放行后能否继续到达。

### 调参记录

各轮位于 outputs/headon/20261230-加下列时间的目录，以同轮 super.yaml 后缀文件为准。204313 单人触发扫描保护。将规划视距和重规划距离分别改为 7 米和 4 米后，204527 单人通过，204643、204737 多人触发高度保护。204930、205108 采用 2.35 米虚拟顶面，未完成起始转向，缺少有效指标。205249、205455、205551 为上表三轮。失败记录保留用于复核，不计入通过次数。
