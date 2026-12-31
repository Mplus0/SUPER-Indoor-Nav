# 致艺楼双层人工扫描地图

本地图供全局规划、跨房间导航和前广场入厅联调使用。使用人工指定航点，分 11 段采集，在同一 `world` 坐标系中融合。各段有独立起点，不能作为自主探索成绩。正式探索仍从空图启动。

![两层巡航高度切片与实际扫描航迹](overview.png)

## 选择文件

| 文件 | 用途 |
|---|---|
| `grid.npz` | 推荐给全局规划。三态地图 v2，包含未知、已观测空闲和占据。 |
| `occupied.pcd` | PCD v0.7 小端二进制 XYZ，3,027,410 个已占据体素的中心，可在 RViz 或 CloudCompare 查看。空白处可能是未知区域。 |
| `conservative/grid.npz` | 原始保守融合，任一帧命中即保留占据。适合对照检查窄门噪点。 |
| `checkpoints.csv` | 20 个目标、19 个门口或过渡点、9 个楼梯及前广场检查点的世界坐标与连通结果。 |
| `tracks.csv` | 分航段的里程计抽样，时间为各段相对秒数。不同航段之间没有飞行轨迹。 |
| `coverage.json`、`summary.json` | 分层及逐房覆盖率、可达体素数、各检查点连通性、观测统计。 |
| `flights.json`、`track_checks.json` | 每段的帧数、起终点、航程、轨迹净空及碰撞检查。 |
| `source.sha256`、`reload.json`、`surface_check.json` | 原始场景摘要、ROS 重载校验、占据栅格与参考点云的对照结果。 |

## 在 Python 中读取

从地图目录运行下面的代码。原点为体素下界，单位米。航迹、目标和地图都使用右手 Z-up 坐标。地图分辨率 0.10 m，原点 `(-50, -40, -2.5)`，XYZ 尺寸 `(1000, 700, 100)`。数组采用相反的 ZYX 顺序。

```python
import numpy as np

with np.load("grid.npz", allow_pickle=False) as m:
    origin = m["origin"]
    step = float(m["resolution"])
    grid = m["cells"]                 # uint8, [z, y, x]
    size = m["size_xyz"]

goal = np.array([-16.0, 3.48, 1.35])  # 西翼入口大厅
index = np.floor((goal - origin) / step).astype(int)
if np.all((0 <= index) & (index < size)):
    x, y, z = index
    print(grid[z, y, x])             # 0 未知，1 空闲，2 占据
    print(origin + (index + 0.5) * step)
```

运行 `python3 verify.py` 可用 NumPy 和 SciPy 复核连通性。加载主地图时只把值为 1 的格子作为候选通道，再按机体包络处理障碍和未知区。首层常用高度 1.35 m，二楼和露台为 5.094 m。楼梯需要连续变化的 Z。

## 在 ROS 中加载

使用本项目已编译的 Noetic 容器。独立压缩包解压后，确保 `grid.npz` 位于仓库的 `maps/duplex_manual/`。以下命令启动只读地图服务，不启动探索，也不下发目标。终端 A 保持运行。

```bash
docker compose run --rm --name duplex-manual-map nav exec roslaunch zhiyi_mapping duplex.launch \
  live:=false explore:=false output:=/project/maps/duplex_manual
```

在终端 B 加载并检查服务，使用同一容器内的 ROS Master。

```bash
docker exec duplex-manual-map bash /project/docker/nav.sh exec rosservice call /zhiyi_map/load
docker exec duplex-manual-map bash /project/docker/nav.sh exec rosservice type /zhiyi_map/snapshot
```

若要让已启动的仿真直接访问地图服务，改为在该容器中运行以上 roslaunch 和 rosservice 命令。同一时刻只运行一个 `zhiyi_map` 节点。不要对只读目录调用保存服务。

## 实测与边界

- 采集使用 Perfect Drone、MARSIM 和 Xvfb。仿真关闭自动规划器，按人工航点连续移动。累计 1,608.98 m、1,786 帧雷达、141,568 帧里程计。外场补扫使用无回波标记，按项目约定只更新 15.9 m 以内的射线空闲部分。
- 栅格来自 `/cloud_registered` 与 `/lidar_slam/odom`。软件渲染结束后才写入点云时间戳，回放近似采用上一帧发布时的里程计作为下一帧射线起点。各航段在初始位姿悬停后起飞。场景原始 PCD 供模拟器渲染和离线几何验证，未用它填补地图。
- 每帧同一体素最多计一次，命中优先。保守版保留任一帧的命中。主图只将命中 1–2 帧、且穿过该格的独立空闲观测数至少为命中数 20 倍的冲突格改为空闲，共 191,712 格。未知区保持不变。该处理没有改动在线自主建图逻辑。
- 按项目的 0.20 m 半径评估，教学区共有 9,619,182 个可达空闲体素，正确观测为空闲的有 9,596,473 个，覆盖率 **99.76%**。一楼 99.66%，二楼 99.84%。18 个房间逐间均超过 99%。露台和前广场只核查连通性，不计入这一覆盖率。
- 主图按 0.20 m 和 0.30 m 球形栅格腐蚀后，全部 48 个检查点与大厅六连通。保守版在 0.30 m 时为 42/48，主要受琴房门口和 V102 窄门影响。两版都通过了 ROS 服务重载与 70,000,000 字节逐一比对。
- 扫描轨迹每 2 cm 以内插值复核，按 0.20 m 机体半径，最小净空约 0.29 m，未检出碰撞。覆盖率描述已观测空闲体积，不能说明所有障碍都精确还原。主图中仍有 13,554 个标为空闲的格子与参考表面点落在同一体素。规划时保留净空，执行时使用实时局部避障，尤其留意窄门、楼梯扶手和遮挡处。
