# 多人动态避障与导航恢复

原开发分支基于 `integration/duplex` 的 `fa24c68`。环境为 Windows、Docker Desktop、ROS Noetic、Perfect Drone 理想跟踪、SUPER 与团队 manual 三态图。静态仿真场景为 zhiyi_duplex，使用仓库 docker/maps.sha256 的点云。监视区域为一楼东向走廊。首选演示为 center3。

[四人验收核对表](team-review.md) · [主片与参数](multi-evidence/clip.md)

[实验总表](multi-evidence/index.csv) · [航迹与净距对照](multi-evidence/corridor.png) · [公共导航接口](../src/duplex_route/README.md)

## 集成版入口

常驻服务已支持 [`--avoidance`](../src/duplex_route/README.md#走廊避障)。开启后由服务直接处理雷达、让行和恢复，不需要另启监视器。默认不启用，原导航模式和单独手动飞行入口保持可用。普通场景没有模拟行人，下面的独立试验会启动自己的仿真、行人回波和导航服务。

```bash
docker compose -p multi-nav run --rm -T nav build
./scripts/navigate.sh trial --slow-clock center3
./scripts/navigate.sh trial --slow-clock surge3 block3 reblock room3
python3 -B src/dynamic_obstacle_demo/audit_live.py
```

- 上述示例使用空闲的 `multi-nav` 工作卷。若已设置 `COMPOSE_PROJECT_NAME`，试验入口会沿用它，编译时请使用同一项目名。在同一个工作卷中串行运行，先停止其他仿真。
- Linux 宿主机 UID 与镜像 nav 用户的 UID 1000 不同，脚本用 `setfacl` 给该用户授予本轮输出目录的写权限。该命令由 Ubuntu 的 `acl` 包提供。
- Docker 内使用 Xvfb。软件渲染慢时加 `--slow-clock`，让每个 5 ms 仿真时钟步长约有 18 ms 墙钟时间用于计算。有效扫描时限仍为 0.40 秒。使用 [GPU 无头渲染](docker.md#linux-无头-gpu-渲染) 时可省略该选项。选房窗口长航段可用 `./scripts/navigate.sh ui --timeout 300`，单位为墙钟秒。
- 在 `outputs/live/index.csv` 及各轮 `metrics.json` 查看离线判定。持续堵塞用例 `block3` 要求悬停至少 8 秒，其他用例要求到达。命令结束后需核对审计结果。
- 联测范围覆盖一楼指定走廊的东向让行，以及从东侧经主通道回到西梯口的监视和停等。返程不会向侧后方退让。转入西梯前结束走廊监视，沿梯导航继续使用地图和 SUPER 局部规划。

## 后续优化

[侧后方等待点与行人加速复测](retreat-review.md)记录 d532c1e 之后的改动与独立试验。原主片、下表和末尾的 36 轮复测统计保留原验收版本的数据。

## 验收演示

先看 center3。无人机从中线以 1.35 米高度起飞，三名行人并排迎面走来，持续前行。无人机先制动，确认来人仍在靠近后检查侧向净空，在同一任务内移至侧面等待。视野恢复后重新规划至原目标。主片对应 center3-1798670952440054900。累计悬停 3.09 秒，最小静态净距 0.6571 米，人机最小净距 0.6300 米。累计悬停按相邻两次均为 paused 的采样间隔求和，侧移时间不计入。

对照 yield3。三人迎面靠近后停下、错开，向走廊侧边让路。观察飞行状态从 FLYING 进入 PAUSING、WAITING，随后 CHECKING CLEARANCE、重新规划并到达 ARRIVED。任务编号和最终目标不变。block3 使用相同的接近动作，三人保持堵塞，预期进入悬停后至少 8 秒不放行，再结束该轮。无人机没有自行降落，测试也没有把堵塞判为到达。

旧版对照 parallel3。三人保持并排直行，飞机从侧边出发，提前留在通行带之外，等待最后一人经过后恢复。该实验改变了起点和触发条件，该条件单独计数。中线起飞已在 center2 和 center3 复测。旧版未通过记录继续保留。

| 用例 | 起飞位置 | 已确认的等待秒数 | 人机最小净距 m | 结果 |
|---|---|---:|---:|---|
| center3 三人直行，主片 | 中线 | 3.09 | 0.6300 | 横移后到达 |
| center2 双人直行 | 中线 | 3.45 | 0.6300 | 横移后到达 |
| slow3 三人 0.45 米/秒 | 中线 | 5.81 | 0.6300 | 横移后到达 |
| brisk2 双人 0.65 米/秒 | 中线 | 4.24 | 0.6300 | 制动中调整等待点，到达 |
| room3 三人让路后进琴房 | 中线 | 6.22 | 1.6882 | 到达 P101，误差 0.0539 米 |
| corner_pair 双人遮挡 | 近拐角 | 6.75 | 1.6029 | 一次暂停后恢复，到达 |
| control 服务暂停对照 | 中线 | 1.51 | — | 恢复并到达 |
| clear 无人自动对照 | 中线 | 0 | — | 无误停，到达 |
| yield2 双人让路 | 中线 | 5.70 | 1.5844 | 到达 |
| yield3 三人让路，录屏轮 | 中线 | 6.54 | 1.5821 | 到达 |
| block3 持续堵塞 | 中线 | 8.02 | 1.9689 | 观察期保持悬停 |
| reblock 让路后折返再让路 | 中线 | 10.57 | 1.5751 | 到达 |
| parallel2 并排直行 | 侧边 | 8.91 | 0.7300 | 到达 |
| parallel3 并排直行，录屏轮 | 侧边 | 10.79 | 0.7300 | 到达 |

表格按用例选取代表轮，其余轮次与启动失败均见总表。parallel3 首次启动因起点恰在监视范围开区间边界，未收到就绪信号，未飞行。修正判断后复跑。旧轮次和主片的坐标目标误差约 0.071 米。初版 center3 两轮未能找到可用等待点，brisk2 首轮制动后侧移过晚，均触发扫描保护。corner_pair 首轮在越过遮挡板时因后方回波误停，未到达。corner_pair 第二轮到达，但有额外暂停，仍按预定单次暂停标准记为不通过。失败计入总表，勿将程序中止等同于悬停。个别轮次 SUPER 出现局部优化警告，后续规划继续执行。结果用于仿真展示，样本不足以估计成功率。

## 拐角遮挡复测

[双人从遮挡后走出](multi-evidence/corner_pair-1798687622684791200.json)这一轮只暂停、恢复各一次。累计悬停 6.75 秒，恢复前连续放行 7 帧共 1.59 秒，仍为任务 1。人机和静态最小采样净距分别为 1.6029 和 0.8700 米，按相邻采样线段计算的保守下界分别为 1.5986 和 0.8450 米。终点误差 0.0707 米。可用 `python -B src/dynamic_obstacle_demo/run_live.py --record corner_pair` 复跑，再执行下节的审计命令。

旧轨迹在恢复时切向挡板，曾反复停走。第一版引导点靠近对侧墙，仿真轨迹预测触发净距保护。监视器仅在东向、扫描可识别横向高挡板、目标足够远时尝试引导。早期 2.4 米引导段在重复试验中曾触发高度保护。当前在可见边缘外侧 1.08 至 1.24 米间尽量保持当前 y 坐标，在前方 1.65 米处设置临时航点。激光检查连接段，服务复核地图和任务归属，再从该点接回原目标。对侧纵墙回波只在估计挡板边缘时过滤，仍参与净距检查。未识别挡板时维持普通恢复逻辑。该用例模拟直廊视线被挡后突然出现双人，尚未验证真实 L 形弯道转向。

服务 `/duplex_nav/corridor_hold` 的 `hold_y` 在 `aside` 时表示侧移等待点，在 `resume` 时为 0 表示常规恢复，非零表示请求引导点的y 坐标。服务拒绝引导请求后，仍由监视器根据新观测决定下一次动作。任何绕行仍需通过扫描保护和离线审计。

## 运行

在仓库根目录按 [Docker 指南](docker.md) 准备场景 LFS、镜像、Compose 及 Docker 命令。主机 Python 需 numpy、scipy，绘图需 matplotlib 和中文字体，录屏另需 opencv-python 和 imageio-ffmpeg。首次运行或切换分支后重建工作卷中的 Catkin 包。相同 Compose 项目下串行测试。

```powershell
docker compose -p multi-nav run --rm -T nav build
python -B -m unittest discover -s src/dynamic_obstacle_demo
docker compose -p multi-nav run --rm -T nav exec bash -c 'cd /project && python3 -B -m unittest src.duplex_route.test_task src.duplex_route.test_live_grid src.duplex_route.test_planner'
python -B src/dynamic_obstacle_demo/run_live.py --record center3
python -B src/dynamic_obstacle_demo/run_live.py --record yield3
python -B src/dynamic_obstacle_demo/run_live.py center2 slow3 brisk2
python -B src/dynamic_obstacle_demo/run_live.py room3
python -B src/dynamic_obstacle_demo/run_live.py corner_pair
python -B src/dynamic_obstacle_demo/run_live.py control clear yield2 block3 reblock parallel2
python -B src/dynamic_obstacle_demo/run_live.py --record parallel3
python -B src/dynamic_obstacle_demo/audit_live.py
python -B src/dynamic_obstacle_demo/plot_live.py
```

Windows 本次使用 D 盘 Python 环境。若默认 python 指向系统商店，请替换为实际解释器。运行前确认 Docker Desktop 已启动并能通过 docker compose 调用。运行中心线演示的最短步骤是重新编译后执行上方带 --record center3 的命令，再运行 audit_live.py。录制模式在该轮文件夹生成 RViz 视频和 corridor.bag，后者约 140 MB。多轮运行会占用更多空间。

每轮独立启动仿真、传感器和常驻服务。输出位于 outputs/live/用例名-时间戳，包括 trial.json、odom.csv、运行日志及选录的 RViz 原片。录屏按主机时间播放，仿真时钟约为主机时间的一半。审计结束查看 index.csv 和每轮 metrics.json。绘图需要 yield3 与 center3 均有通过记录。运行脚本退出只表示场景流程结束，完整判定以审计结果为准。

## 接入与判定

- [试验入口](../src/dynamic_obstacle_demo/live_trial.py) 只发一次 navigate，control 对照额外显式暂停和恢复。中线起点 (−16, 5.50, 1.35)，侧边起点 (−16, 3.00, 1.35)。目标 (−8, 5.50, 1.35)，限速 1 m/s。分别在 x 达到 −14.55、−15.60 米时触发行人。corner_pair 从 y=6.15 起飞，刚开始移动即在增加的遮挡板后触发双人走出、停留、撤回。room3 用公共房间名解析器请求琴房 P101，在走廊内遇到三人，离开监视区后由常驻导航继续飞行。所有用例使用相同风险判断。
- 仿真端把 /corridor/raw 的激光射线与移动圆柱求交，输出 /cloud_registered。演员轨迹只用于模拟回波、显示和离线验算。每轮行人按给定动作移动，未训练真实行人行为模型。
- [避障节点](../src/dynamic_obstacle_demo/live_guard.py) 在同一 ROS 图读取 Navigator 状态。默认支持已有的 pause、resume。联调入口另开启下述任务号校验和侧移服务。仅导航服务发布 /goal。节点不读演员真值，不写飞行控制指令。只有兼容旧接口时才单独运行该节点，需先确认走廊范围和点云话题。不要在同一 ROS 图再运行 run_live.py 或旧版目标发布脚本。
- 由点云聚类、圆柱拟合、速度外推和未分类通道内回波共同判断风险。按速度增加前视距离，最远预测 1.35 秒。阻塞或观测无效时提前请求暂停。暂停不是急停，服务仍需制动和确认悬停。当前位置及未来 0.35 秒计划保留独立扫描保护。保护触发属于失败。
- 只恢复本节点成功暂停的同一任务，要求 paused、速度不超过 0.08 m/s、至少 6 次连续有效放行观测且持续至少 1.35 秒。行人折返、数据断档或重新受阻均重置计时。换目标或手动暂停不主动接管。本轮使用原子任务号校验。只运行旧版暂停和恢复接口时，不要并发操作任务。
- 独立试验默认运行集成监视器，control 用例只做手动暂停对照。需要旧版外部监视器时，常驻服务附加 `--corridor-hold`，同一容器内加载 ROS 环境后从 /project 启动 `CORRIDOR_HOLD=1 python3 -B src/dynamic_obstacle_demo/live_guard.py`。仿真行人需使用同一传感器链，不可启动第二个目标发布器。普通服务不加参数时行为不变。
- [侧移服务](../src/dynamic_obstacle_demo/hold_service.py)复用导航服务的互斥锁、地图和目标发布器。只有已接管暂停且任务编号匹配，才能更新等待点或恢复。快走时允许制动过程中更新等待点，恢复始终要求停稳。侧向候选点按观测到的人群左右边界外扩 1.10 米，检查扫描覆盖和侧移范围，在已知图上每 4 厘米校验沿途净空。静态地图条件只作筛选，实测净距仍由离线评估决定。
- [离线审计](../src/dynamic_obstacle_demo/audit_live.py) 检查同一任务、目标、时序、状态变化、实际速度、行人回放一致性及净距。机体半径 0.20 米，行人半径 0.30 米，使用水平净距保守检查，静态点云和动态净距的相邻样本下界均要求至少 0.50 米。模型不涵盖真机定位和控制误差。
- 本轮不包含楼梯和二楼的动态行人，首层高度保护不能直接套用到其他楼层。仅对走廊段使用 0.50 米下界；room3 走出监视区后按团队标准另查全程无接触。遮挡用例另计竖直挡板的距离。在狭窄处若两侧都没有符合条件的等待点，仍会保留保护中止，不保证任何人流下都能通过。

## 本版复测明细

跨版本累计 36 轮，24 轮符合预期，11 轮未通过，1 轮不完整。含开发调参、对照与复测，不能据此推算成功率。

| 复测编号 | 状态 | 判定 | 静态净距 m | 人机净距 m |
|---|---|---|---:|---:|
| [corner_pair-1798687288718161700](multi-evidence/corner_pair-1798687288718161700.json) | arrived | 通过 | 0.8093 | 0.9761 |
| [center3-1798687369020565600](multi-evidence/center3-1798687369020565600.json) | arrived | guard replay actions | 0.6619 | 0.63 |
| [room3-1798687463083320900](multi-evidence/room3-1798687463083320900.json) | arrived | 通过 | 0.3316 | 1.6835 |
| [corner_pair-1798687622684791200](multi-evidence/corner_pair-1798687622684791200.json) | arrived | 通过 | 0.87 | 1.6029 |
| [corner_pair-1798687699099637200](multi-evidence/corner_pair-1798687699099637200.json) | arrived | 通过 | 0.87 | 1.503 |
| [center3-1798687799318356200](multi-evidence/center3-1798687799318356200.json) | arrived | 通过 | 0.6331 | 0.515 |

复测按启动顺序列出，净距为采样最小值，具体下界见各轮 JSON。编号 1798687288718161700 已到达且轨迹审计通过，但录制运行命令最终非零退出，独立标注，不作为交付片源。编号 1798687369020565600 三人试验观测最大间隔为 0.405 秒，出现无效观测后的第二次保护暂停，行人回放连续性检查也未通过，虽到达仍判失败。编号 1798687699099637200 越过挡板后在临时航点附近停稳，距该点约 0.25 米，超过中途航点 0.22 米的到点判据。导航器检测到进度停滞，自动重新规划后于 34.27 秒到达。此轮行人触发暂停一次，另有一次导航恢复，仍存在停顿。编号 1798687799318356200 单独复测通过，但人机净距的线段保守下界仅 0.5072 米，比走廊要求高约 7 毫米。三人并排的侧移时机仍应优先优化，不以主片净距代替其他轮次。建议飞行、离线审计与转码分开运行。房间行程越过走廊后的门口按团队全程无接触标准验收。

本轮 63 项动态模块单元测试、14 项公共导航单元测试通过。独立复读拐角交付录包，唯一目标发布者为常驻导航服务。按 96 帧行人位姿插值复算人机最小净距 1.6029 米，点云最小净距 0.8700 米，挡板净距 0.9905 米。
