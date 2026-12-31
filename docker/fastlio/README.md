# 双层室内 FAST-LIO2 仿真定位

[融合模式与定位复现](../../docs/localization.md)使用 `compose.localization.yaml`，启用 GPS 辅助、地图重定位和连续漂移修正。下面的独立 FAST-LIO2 模式保留为对照，短程自检中不启动 GPS。

使用 ROS 1 Noetic 的独立 Catkin 工作区 `/ws/lio`。从仓库根目录在 Linux 或 WSL 运行。准备好项目的 `zhiyi-noetic:dev` 镜像和完整双层 PCD 后执行以下命令。使用独立 Compose 项目，避免两个仿真进程共用工作卷。

```bash
export COMPOSE_PROJECT_NAME=fastlio-bb7c492 MARSIM_MATCH_VOXEL=1
bash scripts/fastlio_sources.sh
docker compose run --rm -T nav build
docker compose run --rm -T nav exec bash /project/docker/fastlio/build.sh
docker compose run --rm -T nav exec bash /project/docker/fastlio/run.sh check
docker compose run --rm -T nav exec cat /ws/lio/results/metrics.json
```

`check` 在独立 ROS 图中从一楼大厅静止初始化，沿世界 +Y 平移 2 m，航向从 +90° 转至 0°，随后悬停。此时不开 SUPER。日志、对齐采样的 CSV 和指标写入工作卷的 `/ws/lio/results`，复跑前请导出。

自检启动 roslaunch 后设有 240 秒墙钟超时，即使 `/clock` 停止也会退出并清理进程。除下方误差和连续性要求外，`motion_ok` 仅用估计轨迹检查首末三维净位移是否为 2.0 ± 0.2 m，以及展开偏航角后的有符号转角是否为 −90 ± 5°。原地静止、只平移或反向转动均不能通过。

计时使用同一批估计的首帧和末帧。`duration_s` 为两帧消息时间戳之差，`wall_duration_s` 为两帧回调接收时的单调墙钟之差，`realtime_factor` 为前者除以后者。CSV 最后一列 `wall_elapsed_s` 从首帧接收开始计时，不含启动和退出耗时。

## 可选 world 输入

短程检查通过后，保持相同的 Compose 项目名。下面的 `map` 启动传感器、FAST-LIO、坐标转换、SUPER 和在线建图。改为 `sim` 时只关闭在线建图，改为 `explore` 时还会启动自主探索，届时由探索独占目标发布。原来的 `docker compose up -d nav` 仍使用原定位方式。

```bash
docker compose run --rm -T --name duplex-lio nav exec bash /project/docker/fastlio/run.sh map
```

在另一终端检查状态。以下短目标只适用于默认大厅出生点和 `map` 模式，先确认输出的坐标系为 world 且位姿已稳定。保存地图后，可在前一终端按 Ctrl+C 结束。

```bash
docker exec duplex-lio bash -c 'source /ws/lio/devel/setup.bash && rostopic echo -n 1 /lidar_slam/odom'
docker exec duplex-lio bash -c 'source /ws/lio/devel/setup.bash && rostopic pub -1 /goal geometry_msgs/PoseStamped \
  "{header: {frame_id: world}, pose: {position: {x: -16, y: 4.68, z: 1.35}, orientation: {z: 0.70710678, w: 0.70710678}}}"'
# 等待悬停后再保存
docker exec duplex-lio bash -c 'source /ws/lio/devel/setup.bash && rosservice call /zhiyi_map/save'
docker exec duplex-lio cat /ws/lio/map/observations.json
```

起飞前必须静止、水平，已知出生位置和偏航。用生成的 sim.yaml 中的初始位姿固定 world 到 camera_init 的变换，旋转并平移 FAST-LIO 输出的里程计和注册点云。保留原时间戳，速度使用相邻估计位置差分，供 SUPER 和探索按世界系使用。未做全局重定位、回环或漂移校正。仅使用这组独立启动命令，避免和默认 Perfect Drone 同时发布同名话题。常驻服务现可识别配套的 /lio_sensors 和 /lio_world，也可识别融合模式中的 /gps_handoff/localizer。

## 本地复核

基线 `bb7c492`，SUPER `15a3551`，WSL2、ROS 1 Noetic、CPU 软件渲染。

初测：短程记录含 80 帧估计，仿真时间覆盖 7.9 s，帧间隔 0.1 s；位置 RMSE 2.01 cm，最大位置误差 2.75 cm，最大航向误差 0.0573°。

补测：沿用同一条短程路线，获得 80 帧估计；平移 1.979 m，顺时针转向 89.962°，位置 RMSE 2.06 cm，最大位置误差 2.86 cm。以同一批估计的首末帧计时，仿真时间 7.90 s，墙钟耗时 56.71 s，实时倍率约 0.139×。这不是墙钟下的 10 Hz 实时运行。补测日志与轨迹保存在本地 `outputs/fastlio/selfcheck-20261231-130649/`，不随源码提交。

补测前另行完成的 `map` 联调中，SUPER 收到 1.2 m 目标后产生 213 条位置指令。收尾时估计位置与真值相差约 0.013 m，建图保存了 29 帧，栅格重载成功。完整自主探索、跨楼层漂移和长时间运行未验证。

## 输入与评估边界

- 使用 [FAST-LIO 官方 MARSIM 启动文件](https://github.com/hku-mars/FAST_LIO/blob/7cc4175de6f8ba2edf34bab02a42195b141027e9/launch/mapping_marsim.launch) 和 [marsim.yaml](https://github.com/hku-mars/FAST_LIO/blob/7cc4175de6f8ba2edf34bab02a42195b141027e9/config/marsim.yaml)。采用 `lidar_type=4`，关闭 RViz、累计 PCD 和额外机体系输出。编译只使用 Livox 的 ROS 1 消息定义，去除当前 Noetic 镜像缺失且源码未用的 eigen_conversions 引用。
- `lio_sensors` 复用 MARSIM 的 `renderOnceInBody` 和 Perfect Drone 的理想跟踪模型。雷达与 IMU 同点同轴，`/quad0_pcl_render_node/sensor_cloud` 是 10 Hz 瞬时 XYZI 扫描，角分辨率 1.5°，不添加逐点时间或无回波假点。`/quad_0/imu` 是 200 Hz 机体系比力和角速度，静止时 Z 为 +9.81 m/s²。角速度由相邻仿真姿态的相对旋转计算，不提供姿态观测。
- 两路采样共用 5 ms 一步的 `/clock`，软件渲染时暂停推进。因此指标使用仿真秒，不能推断实时性能。传感器为理想模型，未模拟偏置漂移、振动或滚动扫描。
- 只有 `check.py` 订阅 `/evaluation/truth`，按估计时间戳插值并将参考轨迹表达在起始机体系中。未对估计轨迹做事后拟合。局部短程检查要求时间递增，最大间隔和末帧延迟均小于 0.30 s，最大位置误差小于 0.20 m，最大航向误差小于 5°，至少 95% 扫描有完全同戳的 IMU。这些阈值仅用于本次定位检查。
