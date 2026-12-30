# 致艺楼键盘手动飞行

梁萱 · 集成基线 `integration/duplex@57a137d` · 仅用于 ROS 1 Noetic / Perfect Drone 仿真。

## 启动

使用仓库的 Linux 或 WSLg 桌面和 Docker，从仓库根目录执行。第一次需要拉取双层 PCD 和模型，并准备团队镜像。已按 [Docker 文档](../../docs/docker.md) 完成这两项的环境可从第三条开始。

```bash
git lfs pull --include="scenes/zhiyi_duplex.pcd,third_party/SUPER/**/*.dae"
docker compose build nav
bash scripts/keyboard.sh build
bash scripts/keyboard.sh v101
```

- `v101` 从走廊 (3.26, 5.50, 1.35) m、朝 −Y 悬停，前方为 1.02 m 声乐室门。点击窗口，保持航向，按 W 约 1.4 秒后松开观察悬停，再按 W 穿门至 Y 约 2.6 m，按空格急停。松开所有键再按 Enter 原地复位。
- `bash scripts/keyboard.sh hall` 从默认大厅开始。Esc 或关闭窗口会结束该次独立仿真。重新运行可从出生点开始。
- `bash scripts/keyboard.sh check` 使用虚拟显示器和独立容器发送 Qt 按键事件，验证门前松键、穿门急停、拒绝带键复位、原地复位、输入中断与松键恢复。成功会打印 `PASS`。无需桌面。
- 默认使用独立 Docker 卷 `duplex-keyboard-workspace`。自定义时构建和运行使用相同的 `KB_WORKSPACE`。支持本地 X11 / WSLg。WSLg 自动使用微软雅黑，Linux 可设置 `KB_FONT` 为宿主机可读的中文字体绝对路径。若桌面使用 Xauthority，请设置对应的 `XAUTHORITY` 路径。

## 操作

默认打开第三人称。点击顶部视角按钮或按数字键，切换时不改变机头朝向、位置或按键状态。建议先按 W 接近 V101，途中按 2 观察门框，通过后按 1 看机身。右上角始终保留二维地图。

| 按键 | 行为 |
|---|---|
| 1 | 第三人称跟拍，靠近墙面自动缩短镜头距离 |
| 2 | 第一人称，沿机头观察，中心显示准星 |
| 3 | 环绕观察，拖动旋转镜头，滚轮调整距离 |
| 4 | 放大俯视地图 |
| T | 开关地图上的飞行轨迹 |
| W / S | 沿机头前进 / 后退 |
| A / D | 向机体左 / 右侧平移 |
| Q / E | 左转 / 右转，最大 60°/s |
| R / F | 上升 / 下降，最大 0.45 m/s |
| 按住 Shift | 速度和转速降至 30% |
| 空格 | 急停并锁定，继续按方向键无效 |
| Enter | 松开其他键后原地解除急停，保持悬停 |
| M / Esc | 切换地图缩放 / 退出本轮 |

组合平移速度最大 1.0 m/s，世界系 Z 限制在 0.50–6.40 m。高度还受所在位置的楼板、吊顶和未知区域限制。地图上方为 +Y，绿色箭头为机头，橙线为本次飞行轨迹的俯视投影。底部为里程计读数，里程计超时时速度留空并保留指令位置。

## 三维显示

升级后重新执行 `bash scripts/keyboard.sh build`，编译镜像中使用 EGL 和 OpenGL 3.3 的 `libduplex_view.so`。三维视图在独立线程中根据实时里程计位置和航向渲染。第一人称为水平机身的模拟观察视角，不采集真实相机图像。跟拍和环绕镜头使用人工图检查视线，距离不足时临时改用机载视角。渲染库加载失败时保留地图操作，错误信息输出到终端。

`duplex_view.npz` 是仓库 `scenes/zhiyi_duplex.blend` 的只读显示网格，包含静态建筑、家具和标识，材质及机身模型经过简化。只供显示，不参与控制和建图。更新场景后可用安装了 bpy 的 Python 从仓库根目录执行 `python src/duplex_keyboard/export_scene.py` 重建，运行仿真不依赖 Blender。自测命令 `bash scripts/keyboard.sh check` 同时覆盖三维画面生成、四个视角和飞行中切换。

## 与导航服务隔离

按 [duplex_route 接入约定](../duplex_route/README.md) 启动独立 `planner:=false` 仿真，复用 `Grid`、人工三态图和 `read_odom`。手动模式不调用自动导航服务，不发布 `/goal`。从手动切回自动时先关闭手动窗口，再按导航文档启动自动仿真和常驻服务。两次仿真不继承位姿，不能在自动飞行途中热切换。

- 启动脚本使用 `--network none`。共用 launch 新增只读标记 `/perfect_drone/planner_enabled`，默认规划器仍开启。标记缺失、规划器开启、其他指令源或常驻服务存在时拒绝手动控制。运行中定期复核 ROS 图。
- Qt 前端每 40 ms 通过 `/duplex_keyboard/input` 发送带时间戳的 Joy。独立控制器约 50 Hz 向 `/planning/pos_cmd` 发布 PositionCommand，状态经 `/duplex_keyboard/status` 发布 JSON。松键或窗口失焦会清空移动输入。输入或里程计超过 0.25 s 未更新时停止积分并保持最后指令位置，恢复后需先松开移动键。急停锁定不会因断联自行解除。
- 每步按不超过 2 cm 的间隔检查候选位置。人工地图外、未知、占据或 0.30 m 球形栅格邻域内包含非空闲格时停止平移，仍允许转向。静态图存在扫描误差，不能代替实时行人避障。急停是 Perfect Drone 仿真置零速度并保持位置，不适用于实机。

## 验证记录

运行单元测试的命令为 `python3 -B -m unittest -v src.duplex_keyboard.test_control`。测试需要 NumPy 与 SciPy。自动键控回归使用上文的 `check`。

WSL2、Ubuntu 20.04、Noetic 软件渲染，内置 SUPER 基线 `15a35511e2d472a4259fa77c0f2c718a4ec00d2f`。场景 SHA-256 为 `280bb3be1b333af92f28baed86af98616e17912a24d9be9962ed491dce294e2e`。

另一次连续 Qt 按键仿真留存了 1,181 帧里程计与 569 条位置指令，指令源只有手动节点。飞行 4.23 m，峰值速度 1.00 m/s。穿过 V101 时最接近门平面的实测点为 (3.260, 3.698, 1.350) m。按仓库离线插值评估、机体半径 0.20 m，最小估算净距 0.310 m，未检出碰撞。暂停输入心跳后约 0.273 s 记录到零速度指令。以上为单次仿真数据。

独立自动模式回归中，键控节点在注册位置发布器前拒绝启动。原常驻导航服务仍从大厅到达 (−16, 5.50, 1.35) m，终点位置误差 7.07 cm。
