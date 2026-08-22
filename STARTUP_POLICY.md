# lhy-new 启动入口约定

以后只维护以下两个启动脚本，不再新建第三个启动 `.sh`：

- `scripts/start_go2_nav2_ready.sh`：检查版。检查地图、官方 `/utlidar/cloud`、`/utlidar/robot_odom`，启动后检查 `/scan`；发现异常时逐项输出 `ERROR: ...`，并且不继续运行或自动停止。
- `scripts/start_nav2_with_rviz.sh`：直启动版。跳过传感器预检，直接启动 Nav2 和 RViz；仅用于诊断，不代表传感器正常。

默认值：恢复保存的 AMCL 位姿，关闭自动站立。后续修改导航启动行为时，只更新这两个脚本，并先阅读本文件。
