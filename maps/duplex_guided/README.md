# 双层室内导航用图

`grid.npz` 从首层大厅空图起飞，沿东梯进行双层引导采集，仅用里程计和局部激光更新栅格。

文件保持 [NPZ v2](../../docs/mapping.md) 的 `world`、0.10 m、ZYX 三态格式。使用 `scripts/navigate.sh start --map guided` 启动导航。前广场及室外段未充分观测，室内外任务选用 [manual](../duplex_manual/README.md)。两者仅用于已知地图导航和离线验证，不加载给在线探索节点。
