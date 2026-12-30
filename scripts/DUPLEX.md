# 致艺楼双层版

打开 `previews/duplex.html`，可切换首层、二楼、室内环线和露台环线。Blender 工程为 `scenes/zhiyi_duplex.blend`，保留原楼体、贴图和首层房间，楼梯、楼板、教室与相机按集合组织。

## 坐标与楼梯

沿用第一步米制 Z-up 原点。首层地面 Z = 0，二楼与原平台同高 Z = 3.744，二楼吊顶下沿 Z = 7.044。西梯中心 X = −12.48，首级从 Y = 2.55 开始。东梯中心 X = 31.10，首级从 Y = −5.34 开始。两梯都向负 Y 上行，每跑 12 级，踏高 0.156、踏深 0.31，中间休息平台深 1.56 米。室外使用原有 21 级台阶，台阶下方的局部地形已压低以免掩埋踏面。

`scenes/zhiyi_duplex_doors.json` 中，房间值为 [门中心 X, 门中心 Y, 门净宽, 从走廊进入房间的 Y 方向符号]。1xx 为首层，2xx 为二楼。该表不含连廊、楼梯与露台。露台出入口位于 X ≈ 33.2，Y ≈ −6.4。建议沿 Y = −3.98 从室内向正 X 出门，避开梯井。

## 静态验证

`scenes/zhiyi_duplex.pcd` 为小端二进制 XYZ，5 cm 体素。楼体上方、校园远景和叶片不参与采样。室外区域限定在建筑及前广场，点云边界外没有围栏或其他替代障碍。加载器如使用 PointXYZI，请注意本文件只有 XYZ 字段。

`scenes/zhiyi_duplex_routes.json` 两组数据均为世界坐标 [x,y,z] 折线，首尾相同，从西翼入口展厅 (-16,3.48,1.35) 出发。interior 经合奏厅东梯上行、西梯下行。exterior 经西梯上行，从二楼连廊至平台，再沿室外楼梯下至广场回到西翼。路线用于几何验收，没有速度、时间戳和转角平滑处理。

运行 `python3 scripts/verify_duplex.py` 复查文件、重复体素、18 个房间入口、内外踏面、路线和楼层。检查按各坐标方向从中心向外扩 0.35 米构造包络，坡段另计前后方向的高差。点云静态检查无法代替基于真实机体、地图膨胀和控制器的仿真测试。

## 重建

从仓库根目录运行以下命令。依赖 Blender 4.5、NumPy 和 C++17，默认使用 `third_party/SUPER` 自带的 GLM。以 `scenes/zhiyi_building.obj`、MTL 和贴图作输入。`duplex_ground.py` 在内存中构造首层，`duplex.py` 接着生成楼梯、二楼、露台和包含两层的门表。脚本会覆盖双层工程、点云、门表、路线、房间表、校验报告和渲染图。若几何发生变化，先核对新点云，再更新 `docker/maps.sha256` 和导航联调点表的 `map_version`，重新执行点表校验。如有手动修改，请另存工程。

```bash
BLENDER="/Applications/Blender.app/Contents/MacOS/Blender" ./scripts/build_duplex.sh
```
