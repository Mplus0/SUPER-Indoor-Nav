# 团队 ROS 1 包

在此添加 Catkin 包，宿主机编辑，容器只读挂载。运行 `docker compose run --rm nav build` 后重新启动仿真。地图放在 `scenes/`，SUPER 源码放在 [third_party/SUPER](../third_party/SUPER/)，构建产物由 Docker 卷管理。

[zhiyi_mapping](zhiyi_mapping) 将持久建图和双层分楼层探索分为独立节点。地图接口、运行模式、评估和测试入口见[模块 B 交接](../docs/module_b.md)。
