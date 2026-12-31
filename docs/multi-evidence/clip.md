# 走廊片段交接

- 目标槽位 115–160 秒，时长 45 秒，首尾各留约 2 秒。H.264、1920×1080、30 fps、无音轨。交付文件为 05_corridor_duplex_center3.mp4 和[同名中文字幕](05_corridor_duplex_center3.srt)，片中保留 RViz 状态标记。
- 取自 [center3-1798670952440054900](center3-1798670952440054900.json)，程序版本 9751064，内置 SUPER 版本见 third_party/SUPER/REVISION。单轮连续 RViz 实录，全长 73.7 秒，去除应用菜单、裁切放大到 16:9，正片按原始主机录像约 1.80 倍速播放，无中途拼接。源录屏 1280×800、10 fps，仿真时钟较主机约慢一倍。字幕速度和距离由仿真采样计算。
- 双层场景手工扫描图，初始 (−16, 5.5, 1.35)，目标 (−8, 5.5, 1.35)，三名行人均以 0.55 m/s 迎面并排移动。设定最大速度 1.0 m/s，膨胀 3 格，激光噪声种子 37。机体半径 0.20 米，行人半径 0.30 米。
- 按录包信息共 16,842 条消息，35.7 秒仿真时间。含扫描、目标、占据、规划、多人体位、决策、时钟和里程计。按仓库惯例大文件离线交接。轨迹证据与剪辑须成套使用。

## 本地交付文件校验

```text
654e4d9714f8f1130b6783cce8b1af1de5ccc829736c1f4aeca65777d0a48009  outputs/handover/05_corridor_duplex_center3.mp4
ef7ac3614f3efba28a0d3f31da27fa1ff11bb322ffc1824e6a0b809ac393b245  outputs/handover/05_corridor_duplex_center3.srt
f72b5ef02cd49b8d2f858affa6aa3b8a8a02ef9ff744325f981644cbdc42ad83  outputs/live/center3-1798670952440054900/corridor.bag
73561bdf31c5e54a855e9a5dc0eee1e21c203539c02ae0bb03da86bc25bb6804  outputs/live/center3-1798670952440054900/center3-rviz.mp4
00400c1bf8acea90c07c60760babd823871cf56bf4ece075775eb1fb6c776983  outputs/live/center3-1798670952440054900/odom.csv
26ba5f823fba354dfa9cbfd4b2b8e8f1c16c05286be8f1a84ffef8b44719183c  outputs/live/center3-1798670952440054900/trial.json
1ac7174c2b68e6e22fc979502c20e9537434a74644cebe3456a0dee80cc12356  outputs/live/center3-1798670952440054900/metrics.json
```
