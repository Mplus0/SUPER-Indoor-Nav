# 致艺楼首层

用浏览器打开 `previews/indoor.html`，可从剖面图进入代表房间。Blender 4.5 工程为 `scenes/zhiyi_indoor.blend`，已打包贴图。原始外壳保留在 00 Original shell，室内按房间分集合。90 Views 包含六个透视相机和一台正交剖切相机。校园远景仍使用第一步单独的 OBJ。

## 米制坐标

沿用第一步的 XYZ 世界坐标，Z 向上。西翼入口平台有局部抬高，室内大面地板顶面为 0，吊顶下沿为 2.94，灯具下沿为 2.888。新通道接入东翼原平台下方的同标高楼面。原来高 3.744 米的平台仍在。

`scenes/zhiyi_indoor_doors.json` 按房间编号存放 [门中心 X, 门中心 Y, 门净宽, 从走廊进入房间的 Y 方向符号]。门高均为 2.22 米。可从 (-16,-6,1.35) 沿 +Y 到 (-16,5.5,1.35)，再沿 X 到目标门中心的 X 坐标，沿 Y 穿门到门内 1.5 米。M101 经过东翼南向支廊。上述路线只通过静态几何检查，实际规划还需考虑飞行器尺寸、地图膨胀和定位误差。

## 点云和复现

`scenes/zhiyi_indoor.pcd` 为二进制 XYZ，5 厘米体素。保留首层外墙、窗玻璃和家具，排除远景、树叶、原室外地形、上层及门牌上的文字曲线。离开门厅后没有完整的室外地面。声乐室吸音材料仅为几何表现。渲染使用 Cycles，未做声学计算。

在仓库根目录运行 `python3 scripts/verify_indoor.py` 可独立检查点云。需要 NumPy。完整重建还需 Blender 4.5、C++17 和第一步使用的 GLM。可通过 BLENDER 和 GLM_INCLUDE 指定路径。

```bash
BLENDER="/Applications/Blender.app/Contents/MacOS/Blender" ./scripts/build_indoor.sh
```

重建将从第一步 OBJ 重新生成并覆盖第二步同名工程、点云、门表和七张 PNG。如果在 Blender 内手动编辑，请先另存工程。验证脚本按本版门位和标高校验。
