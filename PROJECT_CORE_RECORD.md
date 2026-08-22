# GO2-Patrol-Nav 核心记录

> 本文件是 `/home/unitree/lhy-new` 在当前设备上的部署、配置与验证主记录。后续修改路径、依赖、构建结果、机器人 IP、测试结果时，应同步更新本文件。上游功能说明以 `README.md` 为准，详细部署步骤以 `DEPLOYMENT.md` 为准。

## 1. 来源与完整性

- 上游仓库：`https://github.com/xyls999/GO2-Patrol-Nav`
- 分支：`master`
- 部署提交：`4f7f622ad2a2ac90d059804645100fe3af0f3449`
- 上游提交时间：`2026-03-23T08:40:31Z`
- 官方源码归档 SHA-256：`58da4e0ed73036df5e72f9aba0c45692f55cea9448a07532049065fbb59a55d6`
- 远端目录：`/home/unitree/lhy-new`
- 文件数：3112
- `README.md` Git blob：`74e5000cfa83a54995dfb54cf20a539edc1432ed`
- `DEPLOYMENT.md` Git blob：`d7e67379a258adc2f425c603cc56cddec518b806`

2026-08-21 部署时，本机和目标机直连 `github.com:443` 均超时，因此使用 GitHub API 锁定提交并从官方 `codeload.github.com` 下载该提交归档，再经 SFTP 上传。归档在上传前后进行 SHA-256 比对，项目文件的 Git blob 与 GitHub API 文件树一致。当前目录是经验证的源码快照，不含 `.git` 历史；更新时应重新锁定上游提交并记录哈希，不能直接假定 `git pull` 可用。

## 2. 项目方法与模块

项目目标是把 Unitree Go2 的 WebRTC/运动接口、ROS2 Foxy、SLAM Toolbox、Nav2、路径规划与 YOLOv5 目标检测组合成巡检系统。

- `go2_ros2_ws/`：ROS2 工作区、地图、路径规划和路径执行入口。
- `go2_ros2_ws/path_planner.py`：在地图上生成巡检路径和 `commands.yaml`。
- `go2_ros2_ws/path_simulate.py`：路径仿真。
- `go2_ros2_ws/path_runner.py`：通过 WebRTC 对真实 Go2 执行路径，默认 IP 为 `192.168.123.161`。
- `go2_launch_sh/`：SLAM、路径规划、路径执行、目标检测及 Web 控制入口。
- `Target_Detect/`：YOLOv5 目标检测和目录监控。
- `go2_webrtc_connect/`：Go2 WebRTC 通信实现。
- `unitree_ros2/`、`unitree_sdk2/`：Unitree ROS2 与 SDK2 源码。

上游推荐流程：配置路径和机器人 IP -> `rosdep install` -> `colcon build` -> source ROS2/工作区 -> 独立验证模块 -> 仿真验证 -> 授权真机测试。不要跨过仿真和连接检查直接执行运动脚本。

## 3. 当前设备实测

- 主机：`unitree@10.163.184.245:22`
- 系统：Ubuntu 20.04.5 LTS，`aarch64`
- Python：`/usr/bin/python3`，3.8.10
- ROS2：Foxy 已安装；source `/opt/ros/foxy/setup.bash` 后 `ros2` 可用
- 工具：`colcon`、`rosdep` 已安装
- 已有 Python 包：OpenCV 5.0.0.93、PyTorch 2.4.1、torchvision 0.19.1、aiortc 1.9.0、watchdog 4.0.2
- 网络：`eth0=192.168.123.18/24`，`wlan0=10.163.184.245/24`
- 默认机器人：`192.168.123.161` 当前可 ping 通
- ROS2 RMW：`rmw_cyclonedds_cpp`，CycloneDDS 绑定 `eth0`
- ROS2 工作区：已用 `--symlink-install` 完整构建，8 个包全部成功
- 统一环境入口：`/home/unitree/lhy-new/scripts/env.sh`
- 目标检测模型：`Target_Detect/model/best.pt` 不存在

## 4. Nav2 与地图配置

- 用户指定原图：`/home/unitree/lhy_nb/maps/map_2.pgm`
- 隔离后地图：`/home/unitree/lhy-new/maps/map_2.pgm`
- Nav2 YAML：`/home/unitree/lhy-new/maps/map_2.yaml`
- PGM SHA-256：`9f62be01b7cead1b223df6ed88598fd29e7c0eccbd3c1ed2ad5d73b9ab0cd7c0`
- 地图尺寸：320 x 172，0.05 m/cell，约 16.0 x 8.6 m，origin `[-10.3, -6.75, 0]`
- 修正 `free_thresh` 为 `0.196`：原 YAML 的 `0.25` 会把 29,315 个灰色未知单元误判为可通行。修正后是 22,144 个自由、29,315 个未知、3,581 个占用单元。
- Nav2 参数：`go2_navigation/config/nav2_params_lhy_new.yaml`
- 主启动：`go2_navigation/launch/go2_nav2_lhy_new.launch.py`
- 机器人半径 0.22 m，膨胀半径 0.45 m，全局规划不允许穿越未知区。
- Nav2 最大线速度 0.20 m/s；底层桥接硬限制为 vx 0.25 m/s、vy 0.15 m/s、wz 0.60 rad/s，并有 0.50 s 指令超时 StopMove 看门狗。
- 点云融合窗口从上游 30 帧改为 5 帧，约 0.35 s；既保留激光扫描密度，又避免约 2 s 障碍拖影堵死通道。

## 5. 2026-08-21 现场验证结果

- WebRTC：连接成功；20--30 s 内持续收到 400--611 帧 sport state、400--610 帧 low state 和 378--577 帧 lidar pose。电量约 71%，电压约 29.55 V，20 个电机温度约 35--42 C。
- 底层 DDS：最终单一 `/utlidar/robot_pose` 源稳定约 18.9 Hz，单步位姿跳变中位数约 0.000052 m，12 s 内无 >0.25 m 跳变。
- 曾发现 `/home/unitree/lhy_nb/scripts/lidar_file_publisher.py` 残留进程与真实雷达同名发布，每帧造成约 10.3 m 位姿跳变；已终止并加入停止脚本的清理范围。
- 最终 20 s 持续值：原始点云约 14.5 Hz，`/scan` 约 49.3 Hz，`/odom` 约 18.9 Hz，TF 约 68.2 Hz；当次扫描 722 束中 138 束有效，最近障碍约 0.724 m。
- `/map`、`/scan`、`/odom`、`/amcl_pose`、`/tf`、全局/局部代价地图均已收到有效数据。
- `map_server`、`amcl`、`planner_server`、`controller_server`、`bt_navigator` 全部为 `active [3]`。
- 全局代价地图为完整 320 x 172，未知区保持不可规划；局部代价地图 80 x 80。机器人所在单元不是致命/内切障碍，局部到 `cost=99` 的距离约 0.50 m。
- 离线按 0.22 m 机器人半径腐蚀后，包含起点的主连通区有 12,915 单元，占所有可安全通行单元约 99.2%；不存在整张地图被膨胀堵死的情况。
- 不发送运动指令的规划测试：近端 6 个目标全部成功；远端 `(0,-6)`、`(4,-6)`、`(5,0)`、`(4,1)`、`(3,-3)`、`(1,-5)` 6 个目标也全部成功，最长规划路径约 8.56 m。
- 运动接口完成了 WebRTC StopMove 和 ROS2 零速指令的安全验证，未执行非零真机位移。原因是现场 `gait_type` 曾为 3/4，四路足端力持续只有中间两路明显（收尾为 `[0, 37, 37, 0]`），无视觉确认时不满足主动行走安全条件。

## 6. 运行与复测命令

```bash
# 启动完整 Nav2（启动前自动 StopMove 并清理旧栈）
bash /home/unitree/lhy-new/scripts/start_nav2.sh

# 停止 Nav2/控制栈并发送零运动命令
bash /home/unitree/lhy-new/scripts/stop_nav2.sh

# 连续采样地图、位姿、雷达、AMCL、TF 和代价地图
source /home/unitree/lhy-new/scripts/env.sh
python3 /home/unitree/lhy-new/scripts/nav2_health_probe.py --duration 20

# 只计算路径，不发送运动命令
python3 /home/unitree/lhy-new/scripts/nav2_plan_probe.py

# 完整重新构建
cd /home/unitree/lhy-new/go2_ros2_ws
colcon build --symlink-install --parallel-workers 2
```

日志位于 `/home/unitree/lhy-new/logs/`，主启动日志为 `nav2_launch.log`。

## 7. 仍然保留的边界

1. 非零真机运动/真实 NavigateToPose 需现场人员确认四足正常站立、周边清空、可随时急停后再做。
2. `map_2` 的起始位姿沿用现有 `web_patrol_points.yaml` 的 `(0,0,0)`。当前机器人未运动，AMCL 只能以此初值工作；真机行走前应由现场人员在 RViz 确认初始位姿。
3. 上游原始 `go2_launch_sh`、`launcher.py`、`server.py` 仍含 `/home/lxc` 等硬编码路径；本次使用独立的 `scripts/start_nav2.sh` 链路，未把未验证的 Web 入口标记为可用。
4. 目标检测仍缺 `Target_Detect/model/best.pt`。
5. `rosdep` 本机尚未 init/update，需 sudo；现有依赖已足以完整构建和运行 8 个 ROS2 包。

## 8. 变更记录

- 2026-08-21：部署并校验提交 `4f7f622ad2a2ac90d059804645100fe3af0f3449`；完成设备环境、网络、文档和启动路径审查；未构建、未启动 ROS2 栈、未发送运动命令。
- 2026-08-21：完成 Foxy/CycloneDDS 环境、8 包构建、WebRTC 和底层 DDS 验证；修复 Python 3.8 类型语法、位姿 QoS、初始位姿时戳、Nav2 地图 transient-local 订阅和重复位姿源。
- 2026-08-21：用指定 `map_2.pgm/yaml` 启动 Nav2，修正未知区阈值，将点云窗口从 30 帧改为 5 帧，完成连续健康、代价地图、近/远端路径规划与堵死风险验证；出于足端受力状态不满足条件，未执行非零真机运动。
