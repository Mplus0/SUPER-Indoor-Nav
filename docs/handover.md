# 致艺楼室内导航 · 团队开工交接

**开发基线**　[内置 SUPER](../third_party/SUPER/) · Ubuntu 20.04 / ROS 1 Noetic。实验时记录当前仓库提交和 [SUPER 基线提交](../third_party/SUPER/REVISION)。双层点表已过[静态校验](rooms.md)，分楼层探索、自定义出生点和导航测试结果见[本轮验收与分工](duplex_acceptance.md)。

## 从仓库根目录启动

需要 Docker Compose 和 Git LFS。SUPER 源码随本仓库提供。先停止同一工作卷的仿真。双层 PCD 必须通过[散列清单](../docker/maps.sha256)校验。

```bash
git lfs install --local && git lfs pull --include="scenes/zhiyi_duplex.pcd,third_party/SUPER/**/*.dae"
./scripts/preflight.sh   # 一键构建镜像、Catkin 包并预检双层场景
docker compose run --rm -T nav exec bash -c 'cd /project && sha256sum -c docker/maps.sha256'
```

**双层仿真**使用 `docker compose up -d --force-recreate nav`。从大厅开始独立探索时，仿真就绪后执行 `bash scripts/collect_duplex.sh --clouds` 即可启动 B、录包、保存重载、评估并导出至 `outputs/duplex-*/`。

**梁萱 → 孟佳霖 · 前广场入厅**　终端 A 启动前广场悬停（朝 +Y），待仿真就绪后再录包。

```bash
SCENE=duplex INIT_X=-16 INIT_Y=-32.6 INIT_Z=1.63 INIT_YAW=1.5707963 INFLATION_STEP=3 MAX_VEL=1.0 \
  docker compose up -d --force-recreate nav
docker compose exec nav mkdir -p /ws/bags
docker compose exec nav bash /project/docker/nav.sh exec rosbag record -o /ws/bags/entry \
  /lidar_slam/odom /cloud_registered /goal /planning/pos_cmd /tf
```

录包就绪后由入厅节点经 `/goal` 飞至大厅 `(-16, 3.48, 1.35)`。确认误差 ≤0.30 m 且停稳，退出原目标发布者，保持容器和录包，终端 B 再接管。前广场入厅与大厅起飞实验分别记录。参数与手动模式见[环境说明](docker.md)。

```bash
run="entry-$(date -u +%Y%m%dT%H%M%SZ)"
docker compose exec nav bash /project/docker/nav.sh exec roslaunch zhiyi_mapping duplex.launch \
  output:="/ws/results/$run"
```

地图保存后用 Ctrl+C 结束 B 和 A，等录包写盘完成，在终端 B 导出并停机。

```bash
mkdir -p outputs && docker compose cp nav:/ws/bags/. outputs/
docker compose cp "nav:/ws/results/$run" outputs/
docker compose down
```

## 四人接口约定

**规划联调地图**　[人工扫描图与读取示例](../maps/duplex_manual/README.md)可直接用于开发。孟佳霖可用 `grid.npz` 联调 A103 到 A102、双梯与露台的跨楼层导航连通性；林圆圆可在走廊场景中叠加模拟行人并复用现有避障链路；梁萱可用 `checkpoints.csv` 中的 `entry` 和 `LOBBY` 核对前广场入厅任务。该地图仅用于已知地图导航与避障联调，不能用于正式自主探索的初始化或成绩统计。

[样例](../scenes/zhiyi_rooms_sample.json)与[全表](../scenes/zhiyi_rooms.json)均按 `rooms[id]` 查找。先按 `scene` 数组过滤，再唯一匹配 `id / name / aliases[]`。`floor` 为 1、2 或 `"outdoor"`。`door_pose` 是过渡点（大厅为 null），`goal_pose` 是悬停点，均为 `world` 系 `[x,y,z,yaw]`，单位 m、rad，绕 +Z 逆时针。二楼与露台 Z 已含楼板标高。

| 成员 | 输入、输出与交接 |
|---|---|
| 孟佳霖 | 负责 [模块 B](module_b.md) 建图探索（交付 `grid.npz`、`occupied.pcd`、`metrics.json` 与 bag，探索禁用 `/debug/ground_truth`、语义表、门表和参考路线）、跨楼层导航（基于 `grid.npz` 或 `/zhiyi_map/snapshot` 核查可达性并向 SUPER 发滚动子目标）以及集成分支、版本记录与素材齐全核对 |
| 郭晓冰 | 先用大厅、A101、M101、V101 联调，向林圆圆、梁萱及导航侧交付目标格式、示例、唯一编号、两组位姿与到达反馈。歧义时不发目标，保留三维高度 |
| 林圆圆 | 负责走廊模拟行人运动、观测与动态行人避障：先用固定走廊航点单测，收到郭晓冰样例后核对目标接口并复用现有避障链路；记录相遇、避让和继续通过过程，并汇总四人结果与验收清单交梁萱 |
| 梁萱 | 前广场入厅与探索接管，记录交接时间与位姿（自动模式只发 `/goal`，同一时刻一个目标源，`/planning/pos_cmd` 由 `fsm_node` 独占）；第 2 天录制过渡片段并负责按各人交付片段拼接、导出和提交最终视频 |

## 统一分镜与素材交付 · 180 秒

| 秒段 | 负责人 | 画面与交付 | 必标文字 |
|---|---|---|---|
| 0–15 | 孟佳霖 | Blender 楼体、双层剖面、窄门特写 | 致艺楼、楼层、门宽 1.02 m |
| 15–40 | 梁萱 | 前广场跟拍 → 穿门 FPV → 大厅停稳与接管过渡 | duplex、起点 XYZ、限速、交接时刻 |
| 40–90 | 孟佳霖 | 独立探索建图（RViz 局部观测 → 保存重载）与跨房/跨楼层导航实测 | duplex、0.10 m、实测覆盖率、耗时、倍速、终点误差 |
| 90–115 | 郭晓冰 | 输入坐标及房名 → 编号 → 标出门口、悬停点与到达误差 | 输入词、房号、楼层、目标 XYZ、终点误差 |
| 115–160 | 林圆圆 | 走廊动态行人相遇、避让与继续通过实测 | 场景、实测速度、最小安全距离、避障结果 |
| 160–180 | 林圆圆汇总清单 · 孟佳霖核对齐全 · 梁萱拼接导出 | 汇总四人验收结果表，由梁萱按各人已裁剪/已标注片段拼接导出最终视频 | 轮次、耗时、碰撞次数、成功率分母 |

建议统一 **1920×1080、16:9、30 fps、H.264 MP4**。交无字原片和同名字幕，首尾各留 2 秒。命名为 `镜号_姓名_场景_内容_轮次_版本`，如 `02_梁萱_duplex_入厅_r01_v01.mp4`。附同轮 bag、参数、提交号和取片时间。只标实测值，场景切换与加速明确标注，未完成镜头用已验证片段替换。
