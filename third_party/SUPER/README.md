# SUPER 源码基线

本目录收录 [HKU MaRS Lab 的 SUPER](https://github.com/hku-mars/SUPER) 在本项目使用的[团队版本](https://github.com/Mplus0/Intelligent_Unmanned_System/tree/15a35511e2d472a4259fa77c0f2c718a4ec00d2f/SUPER)。原始提交号记录在 [REVISION](REVISION)，仅用于追溯来源。源码、配置、消息定义和 ROS 模板均由本仓库直接管理，保留原包的版权声明及许可证文件。

- `mars_uav_sim/` 包含消息、激光雷达渲染和 Perfect Drone，RViz 使用的 `meshes/yunque-M.dae` 由本仓库的 Git LFS 管理。
- `rog_map/`、`super_planner/`、`mission_planner/` 分别负责局部建图、轨迹规划和航点任务。
- `scripts/select_ros_version.sh` 在构建副本中切换 ROS 模板。致艺楼场景使用仓库根目录的 `scenes/`，未引入原演示随机地图、宣传素材和开发工具配置。

从仓库根目录执行 [Docker 构建流程](../../docs/docker.md)。容器将本目录中的包复制到 `/ws/src/SUPER`，只在副本中切换 ROS 版本和调整编译参数。更新源码后重新运行 `docker compose run --rm -T nav build`。
