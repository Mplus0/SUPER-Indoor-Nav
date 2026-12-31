# GPS 辅助定位与无 GPS 切换

梁萱 · ROS 1 Noetic · 双层场景仿真 · 基于 `integration/duplex@890fc79`。

本包用 GPS 缓慢校正激光惯性里程计（LIO）的水平位置。失去 GPS 时固定已获得的水平偏移，让 LIO 连续更新。启动与运行都需要已对齐到 world 的 LIO。GPS 单独不能提供完整姿态，LIO 断流时停止产生新位姿。

本包有[完整导航接入模式](../../docs/localization.md)和下述独立旁路模式。旁路模式只在独立命名空间输出，默认关闭 GPS 模拟。未接管规划器、入厅任务、键盘或摇杆，未发布 TF、`/goal`、`/planning/pos_cmd`、`/lidar_slam/odom` 或全局 `/cloud_registered`。本包用于离线和旁路验证，不做实机控制。

## 复现

在仓库根目录使用团队 Noetic 镜像。无需场景点云、图形桌面或已启动的 ROS master。重定位回归读取仓库保存的 manual 栅格图和稀疏扫描。容器只读挂载源码，在临时 Catkin 工作区构建新包，依次运行单元测试、合成往返、两个 ROS 节点和话题检查。

```bash
docker run --rm --network none -v "$PWD:/project:ro" --entrypoint bash \
  zhiyi-noetic:dev /project/src/gps_handoff/test/check.sh
```

只复跑原有离线核心部分需要 Python 3.8+、NumPy、PyYAML。

```bash
export PYTHONPATH="$PWD/src/gps_handoff/src:$PYTHONPATH"
python3 -B -m unittest discover -s src/gps_handoff/test -p test_core.py -v
python3 -B src/gps_handoff/test/plaza.py /tmp/gps-trace.csv
```

## 预留接口

话题名均为默认值。里程计、点云和 GPS 用同一 ROS 时钟。上游用 `/clock` 时，须在启动节点前设置 `/use_sim_time`，时间回退后重启本包。暂停仿真时 ROS 超时计时也暂停。

| 方向 | 话题 | 消息与约定 |
|---|---|---|
| 输入 | `/gps_handoff/in/lio_odom` | nav_msgs/Odometry，world 米制位姿、有效四元数、源采集时间戳 |
| 输入 | `/gps_handoff/in/lio_cloud` | 可选 sensor_msgs/PointCloud2，world，FLOAT32 XYZ，保留 intensity 等其他字段 |
| 输入 | `/gps_handoff/in/fix` | sensor_msgs/NavSatFix，WGS84 经纬度和椭球高，水平协方差单位 m² |
| 仅模拟器输入 | `/gps_handoff/test/reference` | nav_msgs/Odometry，world，用于生成带噪声的观测，融合节点不订阅 |
| 输出 | `/gps_handoff/odom` | nav_msgs/Odometry，修正 XY，保留 Z、姿态、输入速度和采集时间戳。协方差沿用上游，尚未估计融合后不确定度 |
| 输出 | `/gps_handoff/cloud_registered` | sensor_msgs/PointCloud2，应用同一时间戳的 XY 偏移，最多各缓存 8 帧，未配对时不发布 |
| 输出 | `/gps_handoff/status` | std_msgs/String，JSON 字段 stamp、state、reason、offset_xy、valid。valid 仅表示近期有可用里程计，不能代替上游定位质量诊断 |

在已构建并 source 的 ROS 工作区中，以下命令可旁路观察郭晓冰 `ac504e4` 的 `lio_world` 输出。需要同一 ROS master 中已有上游和 GPS 数据源。这里只给出接线约定，未实际连接 FAST-LIO。避免直接接入 camera_init 下的 `/fastlio/odom`。

```bash
roslaunch gps_handoff handoff.launch lio:=/lidar_slam/odom cloud:=/cloud_registered fix:=/gps/fix
rostopic echo /gps_handoff/status
```

独立试验中使用 `simulate:=true` 启用 GPS 模拟器。此时由夹具发布 `reference`，禁止另一发布者同时写同一 GPS 话题。可用 `config:=/absolute/path/trial.yaml` 选择参数。模拟故障按首帧后的 ROS 秒注入，融合器不读取故障时刻、建筑入口或参考位姿。试验不订阅上游的 `/evaluation/truth`。

## 算法和边界

- `config/trial.yaml` 中的地理原点是虚拟锚点，对应 world 原点。yaw_deg 是从东向 world +X 逆时针旋转的角度。经 WGS84 地心坐标和本地东、北、天坐标进行双向转换。假定天线与机体原点重合。
- 正常定位按 5 Hz 模拟独立高斯噪声，高度标准差为水平的两倍。支持提高噪声、NO_FIX、停止发包和偏移异常。两条水平轴的标准差上限为 0.6 m，协方差未知、无效坐标及大于 2 m 的水平残差都不参与融合。
- 以 GPS 采集时间在 LIO 历史中插值。连续 3 个合格观测后按质量调整校正增益，偏移变化率上限 0.08 m/s。GPS 无效或超过 0.65 s 未更新则停止修正。无 GPS 时仍会积累 LIO 漂移。未实现回环、重定位、大偏差自动对齐或完整的惯性滤波。
- WAIT_LIO 等待首帧，LIO_ONLY 仅靠里程计，RECOVERING 等待连续有效 GPS，FUSED 使用 GPS 修正，DEGRADED 表示 LIO 超过 0.35 s 未更新。丢失 LIO 时不会用旧位姿续发。偏移限速仅约束本包添加的修正，不能抑制上游自身的跳变。
- 参考定义见 [ROS NavSatFix](https://github.com/ros/common_msgs/blob/noetic-devel/sensor_msgs/msg/NavSatFix.msg) 和 [GeographicLib LocalCartesian](https://github.com/geographiclib/geographiclib/blob/main/src/LocalCartesian.cpp)。

## 早期旁路验证记录与当时的待对接项

Windows / WSL2、Ubuntu 20.04 Noetic 容器。SUPER 基线 `15a35511e2d472a4259fa77c0f2c718a4ec00d2f`，双层场景登记 SHA-256 为 `280bb3be1b333af92f28baed86af98616e17912a24d9be9962ed491dce294e2e`。本次没有运行 SUPER 或加载 PCD。

- `test/plaza.py` 只读入厅配置中的起点和两个锚点，按 10 Hz 插值往返。模拟 LIO 加入初始偏差和线性漂移。112 秒共 1,121 帧。24 秒信号变差，26 秒无定位，28 秒断流，86 秒出现 9 m 异常偏移，88 秒后恢复有效观测，88.4 秒重新融合。64.4 秒内修正量保持不变，最大单步修正 0.008 m。以上仅用于验证切换逻辑。
- `test/ros_trial.py` 运行单独的 12 秒合成消息流，验证真实 ROS 消息序列化、点云与里程计乱序配对、GPS 失效及恢复、停发 LIO 后降级和公共话题隔离。一次复测收发 120 帧里程计和 120 帧点云。计数会随调度波动。
- 郭晓冰需确认 world 里程计和点云是否稳定同戳、室外初始化是否可用、初始化及退化状态的接口。对齐时需排除重复应用 world 变换。若上游已丢失定位但仍发数值正常的消息，当前时间检查无法识别。
- 与孟佳霖确认唯一输出节点、两路公共话题的重映射和各模式的启动检查。正式切换前须处理 TF 一致性、时间基准、超时和停飞策略，并另做 FAST-LIO 实际接入、入厅闭环与操控回归。
