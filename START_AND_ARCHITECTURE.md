# Go2 Nav2 A9 启动与系统详细说明

本文档对应 2026-08-23 保存的 Unitree Go2 实机版本。部署根目录固定为：

```text
/home/unitree/lhy-new
```

系统环境为 Ubuntu 20.04、ROS2 Foxy、CycloneDDS，默认使用网卡 `eth0`、ROS Domain ID `0`。当前导航地图为 `/home/unitree/lhy-new/maps/map_2.yaml`，栅格分辨率为 0.05m。

## 1. 最常用的启动命令

### 1.1 检查后启动（推荐）

```bash
bash /home/unitree/lhy-new/scripts/start_go2_nav2_ready.sh
```

该脚本是正常实机使用入口，会依次检查：

1. 地图 YAML 是否存在；
2. 官方 `/utlidar/cloud` 是否有真实样本；
3. `/utlidar/cloud_deskewed` 是否有真实样本；
4. `/utlidar/robot_odom` 是否有真实样本；
5. 启动 Nav2、雷达转换、安全过滤和 RViz；
6. 检查最终 `/scan` 是否成功生成。

任一传感器检查失败时，脚本会输出具体错误并拒绝启动导航；如果 Nav2 启动后没有 `/scan`，脚本会主动停止导航。

默认行为已经写进脚本：

```text
LHY_RESTORE_POSE=1   恢复上次保存的 AMCL 位姿
LHY_AUTO_STAND=0     不自动让真机站立
```

指定其他地图：

```bash
bash /home/unitree/lhy-new/scripts/start_go2_nav2_ready.sh \
  /home/unitree/lhy-new/maps/map_2.yaml
```

### 1.2 直接启动（跳过启动前传感器检查）

```bash
bash /home/unitree/lhy-new/scripts/start_nav2_with_rviz.sh
```

该入口用于已知雷达正常或需要诊断 ROS 图的情况。它仍会启动同一套 Nav2 和 RViz，但不会因为启动前传感器检查失败而退出。正常实机运行优先使用检查版。

### 1.3 停止

```bash
bash /home/unitree/lhy-new/scripts/stop_nav2.sh
```

停止脚本会先尝试发送零速度，再停止 Nav2、Go2 底层桥、点云转换、安全过滤、AMCL 位姿记录、Robot State Publisher、RViz 模型关节发布器及局部地图辅助节点。

## 2. RViz 和人工操作

浏览器打开：

```text
http://10.163.184.245:6080/vnc.html
```

RViz 配置：

```text
/home/unitree/lhy-new/config/nav2_lhy_new.rviz
```

常用操作：

- `2D Pose Estimate`：在地图上按住拖动，设置狗的实际位置和朝向；定位严重错误时必须先做这一步。
- `Navigation2 Goal`：在目标位置按住拖动，箭头方向就是严格要求的最终朝向。
- `Waypoint mode`：进入多点模式，按顺序布置目标点后发送。
- `LocalPlan`：DWB 当前局部轨迹。
- `GlobalPlan`：NavFn 全局路径。
- `LaserScan`：红色实时雷达点；青紫色栅格是局部代价地图，不是原始点云。

当前到点判定为位置误差不超过 0.06m、方向误差不超过 0.035rad（约 2°），并要求线速度和角速度都低于 0.04 后才宣布成功。

## 3. 编译与首次部署

仓库应放在固定路径：

```bash
cd /home/unitree
git clone https://github.com/xyls999/go2-Nav2-A9.git lhy-new
cd /home/unitree/lhy-new
```

安装 ROS2 Foxy/Nav2、CycloneDDS 和项目依赖后执行：

```bash
bash /home/unitree/lhy-new/scripts/build.sh
```

等价核心命令：

```bash
cd /home/unitree/lhy-new/go2_ros2_ws
source /home/unitree/lhy-new/scripts/env.sh
colcon build --symlink-install --parallel-workers 2 \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
```

环境脚本会加载：

```text
/opt/ros/foxy/setup.bash
/home/unitree/cyclonedds_ws/install/setup.bash（存在时）
/home/unitree/lhy-new/go2_ros2_ws/install/setup.bash（存在时）
```

并设置：

```text
RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
CYCLONEDDS_URI=eth0
PYTHONPATH=/home/unitree/lhy-new/go2_webrtc_connect
ROS_DOMAIN_ID=0
```

## 4. 当前运行架构

```text
Unitree Go2 4D LiDAR
  ├─ /utlidar/cloud
  ├─ /utlidar/cloud_deskewed
  └─ /utlidar/robot_odom
          │
          ▼
cloud_accumulation
  - 时间匹配点云与 LIO 位姿
  - 地面/自体/孤立点过滤
  - 当前配置严格单帧，不跨帧积累
          │ /trans_cloud
          ▼
pointcloud_to_laserscan
          │ /scan (frame: utlidar_lidar)
          ├──────────────► AMCL ─► map -> odom
          ├──────────────► local_costmap obstacle_layer
          └──────────────► cmd_vel_safety_filter

map_2.yaml ─► map_server ─► AMCL / global_costmap / local rear static layer

RViz Goal
  └─► bt_navigator
       └─► NavFn global planner
            └─► DWB local planner ─► /cmd_vel_nav
                                      │
                                      ▼
                              cmd_vel_safety_filter
                                      │ /cmd_vel
                                      ▼
                                Go2 motion bridge
```

## 5. 关键模块与路径

| 功能 | 路径 |
|---|---|
| 检查版一键启动 | `/home/unitree/lhy-new/scripts/start_go2_nav2_ready.sh` |
| 直接一键启动 | `/home/unitree/lhy-new/scripts/start_nav2_with_rviz.sh` |
| 底层 Nav2 启动 | `/home/unitree/lhy-new/scripts/start_nav2.sh` |
| 停止全部导航 | `/home/unitree/lhy-new/scripts/stop_nav2.sh` |
| ROS2 环境 | `/home/unitree/lhy-new/scripts/env.sh` |
| 编译脚本 | `/home/unitree/lhy-new/scripts/build.sh` |
| 总 launch | `/home/unitree/lhy-new/go2_ros2_ws/src/go2_ros2_toolbox/go2_navigation/launch/go2_nav2_lhy_new.launch.py` |
| Nav2 参数 | `/home/unitree/lhy-new/go2_ros2_ws/src/go2_ros2_toolbox/go2_navigation/config/nav2_params_lhy_new.yaml` |
| 无任意旋转行为树 | `/home/unitree/lhy-new/go2_ros2_ws/src/go2_ros2_toolbox/go2_navigation/config/navigate_w_replanning_no_spin.xml` |
| 点云处理 | `/home/unitree/lhy-new/go2_ros2_ws/src/go2_ros2_toolbox/go2_perception/src/cloud_accumulation.cpp` |
| 点云转 LaserScan launch | `/home/unitree/lhy-new/go2_ros2_ws/src/go2_ros2_toolbox/go2_perception/launch/go2_pointcloud_process.launch.py` |
| 速度安全过滤 | `/home/unitree/lhy-new/go2_ros2_ws/src/go2_ros2_toolbox/go2_core/go2_core/cmd_vel_safety_filter.py` |
| 雷达-地图一致性守护 | `/home/unitree/lhy-new/scripts/refine_initial_pose.py` |
| 后方静态地图补盲 | `/home/unitree/lhy-new/go2_ros2_ws/src/go2_ros2_toolbox/go2_core/go2_core/local_static_map_clearer.py` |
| AMCL 位姿记录 | `/home/unitree/lhy-new/go2_ros2_ws/src/go2_ros2_toolbox/go2_core/go2_core/amcl_pose_recorder.py` |
| 当前地图 | `/home/unitree/lhy-new/maps/map_2.yaml`、`map_2.pgm` |
| RViz 配置 | `/home/unitree/lhy-new/config/nav2_lhy_new.rviz` |
| 真实 Go2 URDF | `/home/unitree/lhy-new/go2_ros2_ws/src/go2_description/urdf/go2_description.urdf` |
| Go2 DAE 网格 | `/home/unitree/lhy-new/go2_ros2_ws/src/go2_description/dae/` |
| 显示用站姿发布 | `/home/unitree/lhy-new/scripts/go2_visual_joint_state.py` |
| 核心现场记录 | `/home/unitree/lhy-new/LHY_NEW_CORE_RECORD.md` |

修改源码参数后必须重新编译；运行时实际读取的是 `go2_ros2_ws/install/...` 下的安装结果。

## 6. 当前导航配置概要

### 全局规划

- 规划器：`nav2_navfn_planner/NavfnPlanner`。
- 全局代价地图：只有 `StaticLayer`，没有全局膨胀层。
- 目的：尽量不让软代价把柱间窄道封死，并保留 RViz 目标的最终四元数朝向。

### 局部规划和避障

- 控制器：DWB Local Planner。
- 局部坐标系：`odom`，滚动窗口。
- 局部层：后方静态补盲层、实时雷达 ObstacleLayer、极薄 InflationLayer。
- `observation_persistence=0.0`：雷达障碍不跨时间保留。
- `inflation_radius=0.03m`：局部软膨胀为 3cm。
- `sim_time=0.9s`：缩短推演距离，允许在密集柱间频繁闭环修正。
- 规划或控制失败后清理局部代价地图并继续对同一目标重规划；不会执行无关的固定 90°旋转。

### 当前 footprint 与真实模型

Nav2 当前 footprint：

```text
x = [-0.16, 0.18]m
y = [-0.09, 0.09]m
```

RViz 中 Go2 外观使用官方完整 URDF/DAE，约为 `0.70 × 0.31 × 0.40m`。显示模型与导航 footprint 是两套不同用途的数据：前者帮助观察真实机身比例，后者是为了当前密集柱区通行而保留的紧凑规划包络。紧凑 footprint 不能证明真实机身一定不会碰撞，柱间穿行仍必须低速实机验证。

雷达导航 TF 当前保持：

```text
base_link -> utlidar_lidar = [0.22, 0, 0.43]
```

## 7. 定位与自动恢复

- AMCL 实际订阅 `/scan`，输出 `map -> odom`。
- `amcl_pose_recorder.py` 将最后位姿保存到运行目录 `state/last_amcl_pose.json`；该运行状态不会提交 Git。
- `refine_initial_pose.py --loop --interval 3` 随总 launch 自动运行。
- 启动后前 20 秒只观察。
- 仅在机器人静止且扫描-地图评分连续 3 次超过 0.16 时考虑恢复。
- 附近搜索范围为约 `±0.25m / ±10°`；新结果必须把评分降低至少 40%，且最终小于 0.12，才会重新发布 AMCL 位姿。
- 持续不一致时会清空一次局部 costmap，恢复冷却 15 秒，避免反复清图和定位跳动。

## 8. 运行状态验证

进入环境：

```bash
source /home/unitree/lhy-new/scripts/env.sh
```

检查关键 lifecycle：

```bash
ros2 lifecycle get /amcl
ros2 lifecycle get /planner_server
ros2 lifecycle get /controller_server
ros2 lifecycle get /bt_navigator
```

正常结果应为 `active [3]`。

检查关键话题：

```bash
ros2 topic info /utlidar/cloud -v
ros2 topic info /utlidar/cloud_deskewed -v
ros2 topic info /utlidar/robot_odom -v
ros2 topic info /scan -v
ros2 topic info /amcl_pose -v
ros2 topic info /cmd_vel_nav -v
```

检查 TF：

```bash
ros2 run tf2_ros tf2_echo map base_link
ros2 run tf2_ros tf2_echo base_link utlidar_lidar
```

查看日志：

```bash
tail -f /home/unitree/lhy-new/logs/nav2_launch.log
tail -f /home/unitree/lhy-new/logs/rviz2.log
```

进程存在不代表系统可用；必须同时确认真实话题样本、TF、lifecycle 和日志。

## 9. 常见故障

### `/scan was not generated`

先检查三个上游：

```bash
source /home/unitree/lhy-new/scripts/env.sh
python3 /home/unitree/lhy-new/scripts/sensor_probe.py /utlidar/cloud cloud
python3 /home/unitree/lhy-new/scripts/sensor_probe.py /utlidar/cloud_deskewed cloud
python3 /home/unitree/lhy-new/scripts/sensor_probe.py /utlidar/robot_odom odom
```

任何一个没有真实样本，都不应继续实机导航。

### `Invalid frame ID "map"`

通常表示 map_server/AMCL 尚未 active、地图文件错误或 launch 已退出。检查 lifecycle、`/map` 和 `map -> base_link`，不要只看进程 PID。

### 雷达点与地图明显错位

先停止发目标，让狗静止；在 RViz 用 `2D Pose Estimate` 设置正确位置和朝向。观察一致性守护日志，确认不是动态障碍或单次反射后再决定是否清图。

### RViz 没有模型或只有腿

检查：

```bash
source /home/unitree/lhy-new/scripts/env.sh
ros2 pkg prefix go2_description
ros2 topic info /joint_states
ros2 run tf2_ros tf2_echo base_link FL_foot
```

如果日志出现 `Cannot locate resource package://go2_description/...`，需要重新编译描述包并完全重启旧 RViz 进程。

### 狗在障碍前原地踏步

检查 `nav2_launch.log` 中的：

```text
Blocked predicted footprint collision
No valid trajectories
Transform data too old
```

三者分别代表安全过滤器禁止命令、DWB 没有有效轨迹、定位 TF 过期。不要直接通过继续缩小安全包络来掩盖原因。

## 10. 已知限制

- 原机雷达后方实时覆盖有限，后方主要依赖已建静态地图；未知或发生变化的后方障碍仍可能无法检测。
- 3D 雷达压成 2D 后仍可能受到地面、腿部和反射点影响；当前已使用单帧、地面和邻域过滤，但不能替代真实低速验证。
- 里程计存在足滑误差，AMCL 和扫描-地图一致性守护用于修正，但定位质量仍依赖地图结构和雷达可见特征。
- 当前紧凑 footprint 是柱区通行取向，不等于真实 70cm 机身的完整硬碰撞外形。
- 每次现场修改和验证证据记录在 `LHY_NEW_CORE_RECORD.md`。

## 11. Git 中不保存的运行数据

以下内容由实机启动后生成，不属于源码版本：

```text
logs/
state/
go2_ros2_ws/build/
go2_ros2_ws/install/
go2_ros2_ws/log/
__pycache__/
*.pyc
*.bak
.env
```

克隆仓库后必须重新执行 `scripts/build.sh` 生成本机安装空间。
