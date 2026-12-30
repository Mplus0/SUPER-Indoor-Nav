# 双层室内导航用图

`grid.npz` 来自集成验收 `duplex-20261230T135741Z` 的单次场景引导建图。从大厅空图起飞，通过东梯，全程仅用里程计及局部激光更新栅格。教学区可达空闲体积覆盖率 99.62%。[本轮数据](../../docs/duplex-evidence/integration-20261230.json)包含该地图的 SHA-256、逐房覆盖及重载校验。

文件保持 [NPZ v2](../../docs/module_b.md) 的 `world`、0.10 m、ZYX 三态格式。使用 `scripts/navigate.sh start --map guided` 启动导航。前广场及室外段未充分观测，室内外任务选用 [manual](../duplex_manual/README.md)。两者仅用于已知地图导航和离线验证，不加载给在线探索节点。
