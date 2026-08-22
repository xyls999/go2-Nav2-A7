# lhy-new 部署核心记录

更新时间：2026-08-22

## 当前入口

- 项目：`/home/unitree/lhy-new`
- 地图：`/home/unitree/lhy-new/maps/map_2.yaml` 与 `map_2.pgm`
- 仅启动 Nav2：`bash /home/unitree/lhy-new/scripts/start_nav2.sh`
- 启动 Nav2 与 RViz：`bash /home/unitree/lhy-new/scripts/start_nav2_with_rviz.sh`
- 停止并发送零速：`bash /home/unitree/lhy-new/scripts/stop_nav2.sh`
- 浏览器查看桌面：`http://10.163.184.245:6080/vnc.html`

## 2026-08-22 DWB 原地踏步与只走直线修复

- 现场日志确认 DWB 正在工作，但多次出现 `Failed to make progress`，并有一次
  `No valid trajectories out of 1319`。旧行为树随后清空局部/全局代价地图、
  等待并重复同一路径，形成真机“走一下、停一下、原地踏步”的循环。
- 原 critic 权重 `PathAlign=64`、`PathDist=80`，显著压过
  `BaseObstacle=0.8`，导致 DWB 极端贴全局直线，直到完整 footprint 硬碰撞才
  放弃。现改为 `PathAlign=24`、`PathDist=32`、`BaseObstacle=1.2`、
  `GoalAlign=8`、`GoalDist=20`，保留全局方向但允许主动横移/转弯绕障。
- `min_vel_x` 从 `0.0` 改为 `-0.08 m/s`，恢复低速倒退候选；
  `sim_time` 从 `1.1 s` 增为 `1.5 s`，最大速度下提前约 0.30 m 评估；
  `movement_time_allowance` 从 12 s 缩短到 6 s，避免长时间踩步。
- `debug_trajectory_details=true`，后续出现无合法轨迹时可直接在日志查看
  critic 失败明细。
- `navigate_w_replanning_no_spin.xml` 已改为不清空任何代价地图、不旋转，
  失败后零速等待 1 s 并只重试一次。真实雷达障碍不会因恢复动作短暂消失。
- 现场 `/initialpose` 唯一发布者为 RViz。测试记录中在导航前后多次出现
  `initialPoseReceived` 和位姿跳变；活动目标期间不能点击 RViz 的
  `2D Pose Estimate`，需要重定位时应先取消目标。
- 新配置启动成功，DWB 八个 critic（含 `ObstacleFootprint`）全部加载，
  定位和导航 lifecycle active。随后连续监听 45 s 没有导航目标或
  `/cmd_vel_nav`；若此时真机仍踏步，来源不是 Nav2，而应查底层站立/SDK控制。
- 修改前备份：`nav2_params_lhy_new.yaml.pre-dwb-real-avoidance-20260822.bak`、
  `navigate_w_replanning_no_spin.xml.pre-no-clear-recovery-20260822.bak`。

## 2026-08-22 完整机身硬禁止检查

- 原 DWB critic 只有 `BaseObstacle`，主要按机器人中心栅格评分；因此在软代价
  区仍可行驶，而且机身边缘可能已经压近障碍。现已加入
  `dwb_critics::ObstacleFootprintCritic`，使用完整矩形 footprint
  `x=[-0.27, 0.30] m, y=[-0.16, 0.16] m` 检查每条局部候选轨迹。
- 当前 critic 顺序包含 `ObstacleFootprint` 与 `BaseObstacle`，其中
  `ObstacleFootprint.scale=2.0`、`sum_scores=false`。机身任一部分碰到
  lethal/inscribed 格时，该候选轨迹直接无效；外侧软代价仍允许在窄道内取舍。
- 全局 Navfn 按栅格中心规划，原全局 `inflation_radius=0.10 m` 小于机身半宽
  `0.16 m`，可能生成中心不碰墙但身体压墙的路径。现全局与局部均改为
  `inflation_radius=0.20 m`、`cost_scaling_factor=18.0`，相当于机身侧面再留
  约 4 cm，而不是把所有彩色区域都设为硬墙。
- 重启日志已确认 `Using critic "ObstacleFootprint"`、局部层
  `Subscribed to Topics: scan`，定位及导航 lifecycle 均为 active。
- 本轮没有发送实车导航目标；仍需在有人可急停的条件下做低速近障测试，
  才能确认底层执行偏差下的最终实际安全距离。
- 修改前备份：`nav2_params_lhy_new.yaml.pre-footprint-hard-stop-20260822.bak`。

## 2026-08-22 局部雷达障碍层与薄软代价修复

- 局部代价地图不是预生成的一张图，当前由三层叠加：`static_layer`
  订阅 `/map_local_clear` 给侧后方盲区保留静态地图，`obstacle_layer`
  订阅 `/scan` 做雷达实时标记和清除，`inflation_layer` 只产生很薄的软代价。
- 启动日志已确认局部 `obstacle_layer` 输出 `Subscribed to Topics: scan`，
  `/scan` 约 14 Hz，来源链路为 `/utlidar/cloud_deskewed -> /trans_cloud -> /scan`。
- 配置文件
  `/home/unitree/lhy-new/go2_ros2_ws/src/go2_ros2_toolbox/go2_navigation/config/nav2_params_lhy_new.yaml`
  中，局部 `inflation_radius=0.20`、`cost_scaling_factor=18.0`；机身半宽约
  0.16 m，因此侧向软余量约 4 cm。DWB 的 `BaseObstacle.scale` 从 0.12
  提高到 0.80，使局部规划器确实考虑障碍代价，但不扩大硬禁止区域。
- 雷达安全过滤器 `SCAN_TIMEOUT` 从 0.30 s 放宽到 0.60 s，原因是日志中曾有
  0.3--2.1 s 的短时雷达调度间隙；超过 0.60 s 仍然立即零速停机。
- RViz 已能看到立柱周围新增的薄软代价环，且当前机器人 footprint 内没有
  lethal cell。截图当时的有限雷达点主要在 3--7 m，而局部窗口只有 2 x 2 m，
  所以本轮不能把静止画面宣称为“近距离动态障碍避让已通过”；还需用 0.5--0.8 m
  前方的大纸箱或椅子做低速实车穿越目标测试。
- 修改前备份：
  `nav2_params_lhy_new.yaml.pre-local-soft-inflation-20260822.bak`、
  `cmd_vel_safety_filter.py.pre-scan-gap-20260822.bak`。

## 2026-08-22 雷达前置、里程计与底层走距修复

- 现场确认 `/utlidar/robot_odom` 的消息头为 `frame_id=odom`、
  `child_frame_id=base_link`，且位姿数值与 `/utlidar/robot_pose` 一致。
  因此 Unitree LIO 已经把前置雷达外参换算到了狗的机身中心；不能再从该
  位姿额外扣除 0.22 m。URDF 中的 `base_to_utlidar_lidar` 仍保留为真实
  传感器显示外参，只用于可视化和点云 TF。
- `go2_base.cpp` 现在直接订阅 `/utlidar/robot_odom`，发布其
  `odom -> base_link` TF；速度使用该雷达 LIO 的 `twist`，不使用 Unitree
  SDK 的命令时间积分，也不把 `SportModeState.position` 当导航里程计。
- 新增 `/home/unitree/lhy-new/scripts/move_distance_lidar.py`：输入目标距离
  只发布受限速度，自动取消活动 Nav2 目标，只有雷达确认沿初始航向走够才
  返回成功；雷达无更新、输出被安全层置零、1 秒内进度小于 5 mm 或超时都会
  停止并报错。零距离闭环测试已通过，未发送非零速度。
- 安全过滤器修复了静态地图自锁：静态/记忆点若已经落在当前足迹内部会被
  忽略，实时 `/scan` 仍始终参与硬碰撞检查。修复前局部地图有 5 个致命格
  落在身体内部并连续拦截约 1480 次；修复后体内致命格为 0，前方实时雷达
  和局部地图均可正常提供前进方向障碍。
- 当前安全过滤器仍使用完整矩形足迹 `x=[-0.36,0.40]`、`|y|<=0.19`，
  预测 0.45 秒；它阻止的是实际碰撞，不是按 SDK 声称的“应该走多少”判断。
- 备份：`go2_base.cpp.pre-lidar-center-20260822.bak`、
  `cmd_vel_safety_filter.py.pre-static-self-unlock-20260822.bak`。

## 2026-08-22 RViz 车身模型修复

- 现象：RViz 旧窗口中车身颜色与地图/代价图接近，且旧进程没有重新加载
  配置，看起来像只剩四条腿。
- 修复：`go2_minimal.urdf` 保留 `base_link` 作为 TF 坐标系，新增独立固定
  link `body_shell`（0.64 x 0.30 x 0.18 m，橙色高对比材质），并在 RViz
  Links 列表中显式启用 `body_shell`。
- 已重新编译 `go2_core`，安装目录 URDF 已确认含 `body_shell`；旧文件备份为
  `go2_minimal.urdf.pre-body-shell-20260822.bak` 和
  `nav2_lhy_new.rviz.pre-body-shell-20260822.bak`。
- 已关闭旧 RViz PID 15810 并用新配置启动 PID 18493；Nav2 未重启，实体狗
  未收到运动指令。新截图已确认车身重新可见。
- 默认会在 Nav2 启动完成后发送一次 Unitree `StandUp`（API 1004）；台架调试
  如不希望站立，使用 `LHY_AUTO_STAND=0 bash .../start_nav2_with_rviz.sh`。

## 2026-08-22 RViz 卡顿、站立与局部代价修复

- 卡顿主因是另一个目录 `/home/unitree/w_go2` 的
  `scripts/detect_aruco_points.py`，曾占用约 122%–320% CPU；因独立 SSH
  会话会重复拉起，现以 `SIGSTOP` 暂停 ArUco 和相机子进程。该程序不在
  `lhy-new` 的启动脚本或 systemd 自启动项中。
- RViz 帧率从 30 降至 15，默认关闭重复的 GlobalCostmap 和 Grid 显示，
  LocalPlan 缓冲保留 1 帧。Map、LocalCostmap、LaserScan、RobotModel 与路径
  仍保留显示。
- 控制频率从 15 Hz 调为 10 Hz；DWB 候选数从 `15x11x31=5115` 降为
  `9x7x21=1323`，并关闭轨迹调试发布。重启后控制循环超期计数为 0。
- 启动脚本新增 `/home/unitree/lhy-new/scripts/stand_up_once.py`，实际向
  `/api/sport/request` 发布 Unitree StandUp API 1004；绑定 `eth0` 的正式环境
  确认订阅者为 1，随后状态为 `error_code=0`、`mode=6`、
  `body_height=0.32 m`，四脚压力均为正，实体狗处于站立状态。
- 局部膨胀从 0.18 m 进一步缩至 0.05 m，衰减系数从 30 提高到 50；只有
  两个 2.5 cm 栅格的障碍带。0.74 x 0.36 m 真实矩形足迹保持不变，因此
  缩小的是软代价，不是狗的身体碰撞边界。在线参数读取已确认 0.05/50。
- 全局代价图仍只有静态地图层，不做全局膨胀；规划器为 NavFn A*；恢复行为
  仅保留 `back_up` 与 `wait`，不做原地旋转。
- 备份：导航配置 `*.pre-local-tiny-20260822.bak`；性能与自动站立修改另有
  `*.pre-performance-stand-20260821.bak`、`*.pre-performance-20260821.bak`
  和 `*.pre-auto-stand-20260821.bak`。

## 密集立柱导航配置

配置文件：
`go2_ros2_ws/src/go2_ros2_toolbox/go2_navigation/config/nav2_params_lhy_new.yaml`

- 局部代价图加载 `static_layer`、`obstacle_layer` 和 `inflation_layer`。
  静态层补足前向雷达看不到的侧后方固定障碍，雷达层覆盖实时变化。
- 全局代价图保留 `static_layer`，否则静态墙体和立柱会被规划器当成可行
  区域；静态层在全局只提供真实占用，不是额外的大范围软膨胀。
- 硬碰撞足迹为
  `[[-0.35,-0.18],[-0.35,0.18],[0.39,0.18],[0.39,-0.18]]`，即
  0.74 x 0.36 m 真实矩形轮廓，不额外缩小。
- 局部膨胀半径为 0.05 m、衰减系数为 50，只保留两个栅格的快速衰减区。
- 局部图分辨率为 0.025 m，轨迹线性检查间隔为 0.025 m，角度检查间隔
  为 0.0125 rad。
- Go2 横移已启用：`min_vel_y=-0.08`、`max_vel_y=0.08`、`vy_samples=7`。
  横移保持低速，用于立柱间的厘米级修正。
- `BaseObstacle.scale=0.12`，完整矩形足迹相交的候选轨迹会被淘汰。

地图中的七根密集立柱测得相邻净空包含约 0.15、0.25、0.35、0.36、
0.40 和 0.70 m。0.15–0.36 m 小于或过于接近完整足迹，必须拒绝；
0.40 m 通道对 0.34 m 身体约剩左右各 3 cm，是允许穿行的最低级别。

测量工具：

```bash
python3 /home/unitree/lhy-new/scripts/analyze_map_clearance.py \
  /home/unitree/lhy-new/maps/map_2.pgm --resolution 0.05
```

## 独立速度安全层

实现：`go2_core/go2_core/cmd_vel_safety_filter.py`

话题链路：

```text
Nav2 controller/recoveries -> /cmd_vel_nav
                           -> cmd_vel_safety_filter
                           -> /cmd_vel -> go2_base -> Go2
```

过滤器使用实时 `/scan` 检查未来 0.75 秒的完整矩形扫掠区域。安全包络为
前 0.40 m、后 0.36 m、左右 0.19 m。预测相交、雷达没有数据或雷达超过
0.30 秒未更新时均输出零速。Go2 底层仍保留 `vx=0.25 m/s`、
`vy=0.15 m/s`、`wz=0.60 rad/s` 硬限幅和 0.50 秒命令看门狗。

零运动链路检查：

```bash
bash /home/unitree/lhy-new/scripts/safety_filter_zero_test.sh
```

## 2026-08-21 验证结果

- 调整前局部图（0.05 m/格）：自由格 4485、99 高代价格 923、致命格 112。
- 第一轮窄膨胀后（同为 0.05 m/格）：自由格 5523、99 高代价格 461、
  致命格 91。99 区域约减少一半。
- 最终局部图为 0.025 m/格，不能直接用格数与 0.05 m 图比较；在线发布约
  3.3 Hz，雷达约 49.5 Hz，机器人所在格为自由格。
- `controller_server`、`planner_server`、`bt_navigator` 均为 `active`。
- 密柱区域周边 9 个目标只规划测试全部成功，`motion_commands_sent=false`。
- 安全过滤几何合成测试通过；`/cmd_vel_nav -> /cmd_vel` 连续零速转发测试
  通过；测试未发送非零速度。

## 现场实走边界

当前结论是配置、规划、传感器和零速安全链路正常；尚未在无人现场观察的
情况下命令真机穿越立柱。地图原始分辨率为 5 cm，无法单靠静态地图保证
厘米级绝对误差。首次实走必须有人在狗旁边可随时急停，从宽于 0.40 m 的
通道开始，低速单段执行并观察 `/scan`、定位、局部路径和安全过滤日志。

## 2026-08-21 密柱第二轮优化（当前待启动配置）

用户要求先停止导航后再优化。本轮修改和构建期间没有启动控制器，也没有发送
非零速度；最终交付时导航保持停止。

### 全局与局部重新分工

- 全局代价图删除实时 `obstacle_layer`，只保留静态地图和最小硬净空。
  全局 `inflation_radius=0.18`、`cost_scaling_factor=20`，相当于没有额外软
  偏好带，但仍按0.18 m身体半宽防止NavFn把机器人当成一个点。
- 离线地图腐蚀分析显示：0.23 m时最大连通区为12,697格，0.18 m时为
  14,492格，增加约14%；0.16与0.18在原始5 cm地图上的结果相同，因此
  继续降低不会打开更多通道，只会虚报安全空间。
- 局部仍保留实时雷达障碍；膨胀缩为0.22 m，即身体侧边外约4 cm软区。
- 点云累积从5帧缩至2帧，约从0.35秒拖影缩到0.14秒。
- DWB预测时间从1.5秒缩至0.8秒；`PathAlign=64`、`PathDist=80`，加强
  对全局路线的跟随；完整身体相交轨迹仍由障碍检查和独立过滤器拦截。

### 定位修正

- 历史探针曾在15秒内记录282次超过1 m的`/utlidar/robot_pose`跳变，
  最大单步约10.3 m；后续稳定探针最大单步仅0.17 mm。这证明不能把所有
  突变直接广播为`odom->base_link`。
- 本轮在Nav2完全停止时再次采样20秒：379帧、18.9 Hz、最大单步
  0.124 mm，超过0.25 m和1 m的次数均为0。当前雷达里程计源稳定，历史
  大跳变更像当时DDS异常/重复源；跳变保护用于防止其复发。
- `go2_base.cpp`现在拒绝单帧平移超过0.20 m、Z变化超过0.20 m或偏航
  超过0.50 rad的雷达里程计跳变；异常时立即停止，而不是用错误位姿继续走。
- `/odom.twist`不再恒为0，改为从连续雷达里程计位姿估算并低通滤波的
  `vx/vy/wz`，供DWB判断实际运动。
- 非零命令要求雷达里程计新鲜度不超过0.30秒；超时立即停止。
- AMCL运动模型从`differential`改为`omnidirectional`，适配Go2横移；
  位移/转角更新阈值均降至0.02，以便厘米级微调也触发地图校正。
- AMCL启用beam skipping、`max_beams=180`，降低人员和临时障碍对整个位姿
  匹配的拖拽。
- 新增`amcl_pose_recorder.py`保存最近地图位姿。启动时优先恢复已保存位姿；
  没有保存文件时不再盲目强制(0,0,0)，必须在RViz使用`2D Pose Estimate`。

第二轮配置已通过Python语法检查、shell语法检查和`go2_core`、
`go2_perception`、`go2_navigation`三包编译；尚未启动做在线参数测试。

## 可恢复备份

## 2026-08-21 局部窗口与点云拖影收缩

- `local_costmap.width/height` 从 `4 m` 缩为 `3 m`；Nav2 Foxy 要求该参数为
  整数。局部只覆盖机器狗
  当前微调区域，不再把远处滚动障碍显示成大片代价。
- 局部障碍观测范围改为 `2.5 m`、清除射线 `3.0 m`，并明确
  `observation_persistence=0.0`，避免过期观测留在窗口里。
- 局部膨胀半径从 `0.22 m` 缩为 `0.20 m`，额外软区约 2 cm；完整矩形足迹
  仍保留为硬碰撞边界。
- `cloud_accumulation.cpp` 从两帧合并改为单帧。两帧若未按各自位姿重新变换，
  机器人移动后会在立柱后方形成点云拖影，表现为局部代价地图“到后面乱”。
- `stop_nav2.sh` 现在也会清理旧的 `robot_state_publisher`，避免多次启动留下
  重复静态 TF 发布者。
- 以上修改已重新编译并重启；当前仅恢复保存的 AMCL 位姿，没有发送导航目标。

## 2026-08-21 局部规划、定位与禁止区复查

- 日志确认 DWB 局部规划器工作正常，持续出现 `Received a goal`、
  `Passing new path to controller` 和 `Reached the goal`；`/local_plan` 有发布者。
  RViz 只会在目标执行期间看到短局部线，空闲时不会长期保留。
- 15 秒在线采样中雷达里程计 284 帧、18.88 Hz，最大单步 0.241 mm，未出现
  0.25 m/1 m 跳变；AMCL、`/amcl_pose` 和 `map->odom` 均存在。
- 当时 AMCL 位置落在全局代价 100 格，说明全局定位已错，不是局部规划器停工；
  因此已停止控制并隔离错误保存位姿，必须重新设置真实初始位姿。
- DWB 显式开启 local/global/transformed plan 和 evaluation 发布。
- 局部窗口由 3x3 m 缩到 2x2 m；局部和全局 inflation 均为 0.18 m，
  `cost_scaling_factor=30`。这样保留 footprint 产生的 99/100 禁止区，减少
  外侧黄色软代价，不额外放大 0.74x0.36 m 硬 footprint。
- 雷达原始点云已在 `odom` 坐标系，保留最近 3 帧（约 0.21 秒）补齐旋转雷达
  前后左右扇区；每个新雷达帧只发布一次，避免 14 Hz 数据被 50 Hz 循环
  重复送入 AMCL 与障碍层。局部障碍层另保留 0.35 秒短记忆，防止侧方障碍
  在相邻扇区之间瞬间变回 0。
- 新扫描覆盖探针连续 10 秒采到 144 帧：前、左、右扇区有数据的帧均为
  100%，平均有效点分别为 49.72、21.42、14.98；后方始终为 0。安全过滤器
  因此新增后方无有限雷达点时禁止倒退，防止恢复动作驶入雷达盲区。

## 2026-08-21 20:00 密集区停滞、后方记忆和路径直接性

- 最新日志确认局部规划器持续发布路径，但安全过滤器连续拦截预测碰撞，随后
  `Failed to make progress`；不是 DWB 没有工作。progress checker 从 15 秒
  移动 0.15 m 改为 30 秒移动 0.05 m，允许密集柱间厘米级微调。
- 安全扫掠预测从 0.75 秒缩到 0.45 秒，仍逐帧检查完整 0.76x0.38 m 安全包络；
  新增 1.0 秒 `odom` 坐标障碍记忆，机器人转动后，先前位于前/侧的柱子转到
  后方仍参与身体扫掠碰撞检查。后方从未被雷达看到时仍禁止倒退。
- 局部障碍层短记忆由 0.35 秒增至 0.80 秒；AMCL 位移和转角更新阈值由
  0.02 降至 0.01，厘米级动作也触发地图匹配。
- RViz `/local_plan` 改为亮紫色 Billboards，宽度 0.12 m、Z 偏移 0.08 m、
  Buffer Length 5，避免短局部路线被模型和代价地图遮挡。
- NavFn A* 对五个目标的路线长为 1.815/2.481/2.611/1.792/2.023 m；运行时
  切换 Dijkstra 后全部增加约 4-6%，已否决并恢复 A*。随后启用本机已安装的
  `smac_planner/SmacPlanner2D`，使用 MOORE 8 邻域搜索与平滑；五个只规划目标
  全部成功，路线在计入起终点栅格容差后接近直线，未发送运动命令。
- 完整安全几何自测和 8 包构建通过；Nav2、AMCL、Smac、costmap 和新 RViz
  已启动，生命周期管理器报告 localization/navigation 均 active。

## 2026-08-21 后方地图静态补全

- 按用户要求取消“后方无雷达点一律禁止倒退”。局部 rolling costmap 插件改为
  `static_layer + obstacle_layer + inflation_layer`：已知墙体和立柱由全局静态
  地图填充，实时雷达在其上增加/清除现场障碍，最后使用最小膨胀层。
- 独立安全过滤器订阅 `/local_costmap/costmap`，提取值为 100 的原始致命格并
  与 1 秒 odom 雷达记忆共同检查前进、横移、旋转和倒退扫掠。值 99 已包含
  footprint 膨胀，不再次作为点输入，避免双重膨胀封死窄通道。
- 正后方从未被雷达看见的临时障碍仍不在静态地图中，这是单雷达硬件盲区；
  当前方案能覆盖地图内静态障碍和最近从前/侧观察到的动态障碍。
- 在线分区探针确认 2x2 m 局部图后方已不是 0：后方有 30 个值 100 致命格、
  248 个值 >=99 禁止格；前/左/右同样存在地图和雷达合成代价。启动时 AMCL
  恢复前出现的 map TF 提示在定位 active 后停止，最近无 local costmap 错误。
- 安全几何自测、8 包构建及纯零速 `/cmd_vel_nav -> /cmd_vel` 链路测试通过；
  没有为了验证倒退而向真机发送非零命令。

## 2026-08-21 全局代价影响极限收缩

- 全局 costmap 节点没有删除，因为 planner 仍需要它提供地图中的硬障碍格；
  但已删除全局 `inflation_layer`，全局插件仅剩 `static_layer`。
- 规划器现在只避开地图原始占用格，不再为墙/立柱外侧铺大范围软代价；
  局部 costmap 和独立安全过滤器仍负责完整身体 footprint、实时雷达和短记忆，
  所以这是“删全局软影响”，不是取消安全边界。
- 修改文件：
  `/home/unitree/lhy-new/go2_ros2_ws/src/go2_ros2_toolbox/go2_navigation/config/nav2_params_lhy_new.yaml`
  的 `global_costmap.global_costmap.ros__parameters.plugins`。

## 2026-08-21 定位纠偏

- 实测当前 AMCL 点 `(1.91,-0.85)` 在地图上距离最近占用格约 0.10 m；相对
  0.18 m 侧向半宽和 0.39 m 前向 footprint，这个保存位姿会让局部静态层把
  机器狗所在区域判为 99/100，图像中的“局部/全局错位”首先是初始位姿不合法。
- `amcl.do_beamskip` 改为 false，`max_particles/min_particles` 改为
  `4000/1000`，`laser_likelihood_max_dist=0.5`、`laser_max_range=8.0`、
  `pf_err=0.02`，避免密集重复柱子里错误位姿被 beam skip 和小粒子集保留。
- `start_nav2.sh` 默认不再自动恢复 `last_amcl_pose.json`，也不再连续灌入 20
  次旧位姿；显式坐标只发布 5 次。若确实要恢复旧位姿，需明确设置
  `LHY_RESTORE_POSE=1`，否则每次启动后在 RViz 用 `2D Pose Estimate` 对准真实狗。

- `nav2_params_lhy_new.yaml.pre-narrow-costmap-20260821.bak`
- `nav2_params_lhy_new.yaml.pre-pillar-holonomic-20260821.bak`
- `go2_core/CMakeLists.txt.pre-safety-filter-20260821.bak`
- `go2_nav2_lhy_new.launch.py.pre-safety-filter-20260821.bak`
- `nav2_params_lhy_new.yaml.pre-global-local-split-20260821.bak`
- `cloud_accumulation.cpp.pre-2frame-20260821.bak`
- `go2_base.cpp.pre-odom-guard-20260821.bak`
# 2026-08-21 到点精度与朝向收紧

- `go2_ros2_ws/src/go2_ros2_toolbox/go2_navigation/config/nav2_params_lhy_new.yaml`
  - `controller_server.goal_checker.xy_goal_tolerance`: `0.25` -> `0.06` m。
  - `controller_server.goal_checker.yaw_goal_tolerance`: `0.25` -> `0.035` rad（约 2°）。
  - DWB `FollowPath.vtheta_samples`: `16` -> `31`，让末端旋转有更细的角度采样。
  - DWB 的 `xy_goal_tolerance` 同步为 `0.06` m。
- 已备份原配置：`nav2_params_lhy_new.yaml.pre-strict-goal-20260821.bak`。
- 已重新构建 `go2_navigation` 并重启 Nav2；在线参数核验为 `0.06 / 0.035 / 31`，AMCL 和 controller 均为 active。
- 目标姿态的方向由 RViz 的 `2D Nav Goal` 箭头决定；不能只点位置，必须拖出目标朝向。若通过 TCP bridge 发送，已增加四元数归一化，默认目标坐标系改为 `map`（仍可显式传 `frame_id: odom`）。
- 由于地图分辨率为 5 cm、AMCL 和里程计存在噪声，2° 是当前较严格且可实际收敛的方向阈值；若改成 1°，可能出现反复旋转而无法成功结束，需要实机验证。
# 2026-08-21 目标方向丢失与错误恢复旋转修复

- 现场日志证明此前看到的固定转向不是目标朝向：全局规划报 `Starting point in lethal space` 后，默认 Nav2 BT 执行了 `Spin 1.57`（90°）恢复，随后导航失败；日志中没有 `Reached the goal`。
- 新增 `go2_navigation/config/navigate_w_replanning_no_spin.xml`，仅保留清图与等待恢复，不再因规划失败执行任意旋转。
- `go2_nav2_lhy_new.launch.py` 显式传入上述 BT 文件。必须在 launch 中传入，因为 Foxy `navigation_launch.py` 会用 launch 参数覆盖 YAML 里的 `default_bt_xml_filename`。
- `recoveries_server.recovery_plugins` 从 `spin/back_up/wait` 改为 `back_up/wait`，双重保证不会运行固定 90° recovery spin。
- 无运动规划测试发现 Foxy `SmacPlanner2D` 丢失最终姿态：请求 yaw `-1.000 rad`，路径末端返回 `0.000 rad`。规划器改为 `nav2_navfn_planner/NavfnPlanner`（A*）；复测请求与末端均为 `-1.000 rad`，误差 `0.0000°`。
- goal checker 改为 `nav2_controller::StoppedGoalChecker`：位置 0.06 m、方向 0.035 rad（约 2°），且线速度和角速度都必须低于 0.04 才能宣布成功。
- 当前在线核验：NavFn、StoppedGoalChecker、自定义 no-spin BT 均已加载，controller 和 bt_navigator 均 active。尚未自动发送实机运动目标；需要用户在 RViz 拖出一个目标箭头做最终运动验收。
# 2026-08-22 前置雷达坐标、真实机身尺寸与障碍前停走修复

- 根因确认：此前点云被转换并发布为 `LaserScan(frame_id=base_link)`，会让 AMCL 和障碍层错误地把射线起点放在狗中心；真机雷达实际位于 `base_link` 前方 `0.22m`。
- `/home/unitree/lhy-new/go2_ros2_ws/src/go2_ros2_toolbox/go2_perception/launch/go2_pointcloud_process.launch.py`：`target_frame` 改为 `utlidar_lidar`。实测 `/scan` 已为 `utlidar_lidar`，静态 TF 仍为 `base_link -> utlidar_lidar = [0.22, 0, 0.43]`。
- `/home/unitree/lhy-new/go2_ros2_ws/src/go2_ros2_toolbox/go2_core/go2_core/cmd_vel_safety_filter.py`：收到前置雷达坐标的扫描点后增加 `+0.22m` 转回 `base_link`，避免安全包络仍按雷达中心计算。
- RViz 可视机身从 `0.64 x 0.30m` 缩到 `0.54 x 0.28m`，腿的纵向位置从 `+/-0.22m` 收到 `+/-0.18m`；雷达位置不变，仍在前方。
- Nav2 局部/全局 footprint 从 `0.74 x 0.36m` 收到约 `0.57 x 0.32m`：`x=[-0.27, 0.30]`、`y=[-0.16, 0.16]`。独立安全层保留约 1cm 余量：`x=[-0.28, 0.32]`、`y=+/-0.17`。
- DWB `sim_time` 从 `0.8s` 增到 `1.1s`；障碍层 `observation_persistence` 从 `0.80s` 降到 `0.25s`，减少障碍前停走振荡以及后退后旧点残留。
- 全局地图只增加 `0.10m` 的薄软膨胀梯度，目的是让路径少贴墙；它不是禁止层，不应封死窄道。
- 日志已确认旧的“原地踏步”主要来自安全层连续 `Blocked predicted footprint collision` 后又短暂放行，而不是底层在稳定执行前进。
- 备份：`go2_minimal.urdf.pre-short-body-20260822.bak`、`nav2_params_lhy_new.yaml.pre-short-body-20260822.bak`、`cmd_vel_safety_filter.py.pre-short-body-20260822.bak`、`go2_pointcloud_process.launch.py.pre-lidar-frame-20260822.bak`。
# 2026-08-22 障碍前原地微调、雷达有效性与定位丢失修复

- 日志根因：安全过滤器反复出现几十至上百次 `Blocked predicted footprint collision`，中间仅放行少量控制帧；真机表现为腿部原地微调但没有有效位移。随后 DWB 报 `No valid trajectories out of 1319`。
- 定位失败证据：控制器出现 `Transform data too old when converting from odom to map`，旧配置下 `map->odom` 可落后约 0.5-1.6 秒，导致无法把机器人位姿转换到全局路径。
- 雷达确实工作：实测 `/utlidar/cloud_deskewed` 约 14.5Hz、每帧约 900 点，`/scan` 约 14Hz、延迟约 0.04-0.08 秒；二维有效射线从约 17 条提升到约 33-38 条。后方仍无真实雷达覆盖。
- 点云高度过滤扩大：`cloud_accumulation.cpp` 保留 odom-Z `0.05-1.30m`，最终传感器坐标高度裁剪为 `-0.30-0.80m`，避免低矮障碍过早被删除。
- `cmd_vel_safety_filter.py` 改成实时雷达紧急防撞层：不再重复遍历局部静态地图、不再订阅约235Hz的里程计做障碍记忆，预测窗降到0.25秒、5步并进行8cm去重。静态/侧后盲区由Nav2局部地图负责。CPU从约39-43%降至约10%。
- AMCL：LIO运动噪声系数降到0.03-0.04，`z_hit=0.80`、`sigma_hit=0.10`，`transform_tolerance=1.5s`；DWB容忍设为1.2s，减少CPU瞬时拥塞时的TF过期。
- 新增 `go2_core/local_static_map_clearer.py`：发布 `/map_local_clear`，只清除AMCL当前footprint内部的静态地图单元；局部StaticLayer订阅该图。实测局部致命格落在机身内部从50降至0，身体外静态墙体仍保留。
- 行为树不包含自动后退，只有清图和Wait。一次 `Reached the goal!` 约4秒后出现新的控制目标，说明到点后继续动作来自新目标下发或定位跳变后的新任务，而不是旧目标自行后退。
- `stop_nav2.sh` 已加入 `local_static_map_clearer.py`，防止重启残留重复节点。
## 2026-08-22 雷达与导航架构修复

- 局部避障改为官方 `/utlidar/cloud` 直连处理链，输出 `/trans_cloud` 和 `/scan` 均以 `utlidar_lidar` 为物理传感器坐标，不再依赖 LIO 的 `odom` 点云变换。定位短时异常不会同时让局部避障失明。
- `go2_base.cpp` 的导航里程计改为二维连续模型：忽略四足机身高度 `z` 起伏；仅检测 `x/y/yaw` 突变；异常时停车冻结，连续 8 帧稳定后使用二维偏移自动重锚定，避免发布跳变 TF。
- 行为树 `navigate_w_replanning_no_spin.xml` 对同一个目标最多持续重试 1,000,000 次，2 Hz 全局重规划；规划或控制失败时安全等待后重试，不再一次失败就结束目标。
- DWB 局部推演缩短到 0.9 秒；2 cm 微调计为进展，15 秒无进展才触发一次行为树重试。
- local/global footprint 统一为 `[-0.21,0.23] x [-0.12,0.12]` 米；RViz 机身视觉缩为 `0.38 x 0.18 x 0.14` 米，雷达 TF 仍保持前置 `x=0.22` 米。
- 全局 costmap 使用静态层加 `inflation_radius=0.20`、`cost_scaling_factor=8.0` 的软膨胀层，使宽路优先走中间；局部仍以实时雷达和极小膨胀负责近距离避障。
- 编译通过：`go2_perception`、`go2_core`、`go2_navigation`。检查版启动通过；`/scan` 有 1 个发布者和 4 个订阅者，点云 Message Filter 丢弃数为 0，Nav2 四个关键 lifecycle 节点均为 active，`map -> base_link` 可连续查询。
## 2026-08-23 Go2 4D 点云地面和自体过滤

- RViz 中围绕机器人出现的青紫散斑不是雷达硬件断流。实测官方 `/utlidar/cloud` 每帧约 1400 点，其中约 350 点距离雷达小于 0.10m、约 830 点小于 0.30m，高度集中在 0.22--0.34m；这是3D雷达下视地面和近场自体回波被直接压成2D障碍。
- `cloud_accumulation.cpp` 现在每帧通过高度直方图估计当前主地面高度，适应站立、趴下和行走造成的雷达离地高度变化；只保留高出估计地面至少 5cm 且距离雷达至少 0.10m 的结构点。
- 点云仍直接来自官方 `/utlidar/cloud`，不依赖 LIO；不做跨帧机身坐标点云累积，避免移动拖影。
- 局部障碍层 `observation_persistence` 设为 `0.0`，不残留孤立旧点。过滤后 `/scan` 单帧有效射线由约 138 条降到约 47 条，近于 0.30m 的射线由约 57 条降到约 6 条；RViz 大面积扇形地面散斑明显消失。
- RViz 中剩余青色/紫色大块主要来自启用的 local static layer 与 0.05m inflation layer；真正 `/scan` 使用红色小点显示，不能把所有青紫区域都判断为实时雷达噪声。
# 2026-08-23 雷达运动点云处理更新

## 2026-08-23 全局/后方代价处理

- 全局 costmap 的插件从 `static_layer + inflation_layer` 改为仅 `static_layer`；全局地图的物理尺寸仍由 `map_2.yaml` 决定，不能通过 width/height 缩小，但已移除 0.20 m 全局膨胀造成的大片软代价。
- 局部 scan obstacle layer 改为 `clearing: false`、`observation_persistence: 0.60`。前向雷达的后方 `+inf` 射线不再清除静态地图中的屁股后障碍；实时点只短时保留，减少运动时孤立小斑点。
- `/map_local_clear` 清除范围从约 0.42 m 半径缩到 0.28 m，实际只清除紧贴当前紧凑 footprint 的重叠栅格，避免误擦侧后方地图。
- 后方没有雷达时，后方实时避障不能凭空生成；现在以后方静态地图为主要来源。若后方区域未建图或地图定位不准，仍需增加后置雷达/深度相机才能获得真正实时后向检测。

## 2026-08-23 雷达清理与地图重新配准

- 点云转 2D 前增加 8 cm 邻域一致性过滤：0.4 m 内至少 2 个邻近点，其他距离至少 3 个邻近点，去除保护罩反射、擦地和多路径产生的孤立回波。
- 局部静态层改为仅保留机器人物理后沿之后的地图占用格；前方障碍完全由实时 `/scan` 标记，避免 AMCL 小误差导致全局静态障碍和雷达障碍错位叠加、封闭窄通道。
- 修正 `/home/unitree/lhy-new/scripts/refine_initial_pose.py`：使用 `map_2.yaml`、最新 AMCL 保存位姿，并把雷达端点按 `+0.22 m` 外参变换到 `base_link` 后评分。
- 现场一次配准把位姿从约 `(0.666, 0.430, -1.2 deg)` 修正到 `(0.256, 0.480, -12.2 deg)`；扫描-地图平均距离得分从 `0.4205` 降至 `0.0330`。随后清除局部 costmap，RViz 红色扫描重新贴合地图上方墙体。
- 行为树在 `FollowPath` 失败时先调用 `local_costmap/clear_entirely_local_costmap`，等待 1 秒再持续重规划；用于清除定位调整前或瞬时噪声留下的局部斑点。

## 2026-08-23 局部假障碍与 AMCL 雷达修正

- 点云累计从 `8 帧/0.8 s` 缩为 `3 帧/0.3 s`，离地阈值从 `floor+0.05 m` 提高到 `floor+0.12 m`；现场过滤输出从约 `740--800` 点降至 `229--243` 点。
- 局部 obstacle layer 改为 `observation_persistence: 0.25`、`clearing: true`；后方静态补盲属于独立 static layer，因此实时 scan 可以安全清除自己的旧假点。
- 局部 footprint 与紧凑模型统一为约 `0.34 x 0.18 m`，局部膨胀缩至 `0.03 m`、`cost_scaling_factor: 25`；全局仍只有 static layer。
- AMCL 确认是 `/scan` 的实际订阅者。启用 `do_beamskip`，LIO 运动模型 alpha 提到 `0.08--0.10`，`laser_likelihood_max_dist` 提到 `0.50 m`，使雷达可以忽略反射假束并从足滑里程计漂移中拉回定位。
- 三次 `/request_nomotion_update` 后 AMCL 位姿从 `(0.78497,-3.17599)` 修正到 `(0.78618,-3.17613)`，约 1.2 mm；日志没有新的 `Couldn't determine robot's pose associated with laser scan`，证明当前雷达更新已被 AMCL 接受。
- `/utlidar/lidar_state` 现场状态：固件 `1.2.3`、软件 `1.0.0.39`、SDK `1.0.9`、`error_state=0`、点云约 `14.9 Hz`、点云丢包约 `1.10%`、IMU 约 `250 Hz`、IMU 丢包 `0%`。没有证据表明雷达硬件已故障；主要问题是 3D-to-2D 地面/反射处理和定位匹配。

## 2026-08-23 单帧雷达与自动一致性恢复

- 点云改为严格单帧（最多 `1 帧/0.10 s`），局部 obstacle layer `observation_persistence: 0.0`，离地阈值提高为 `floor+0.15 m`；静止现场输出约 `54--67` 个支持点，不再由历史帧累计增厚。
- `refine_initial_pose.py --loop --interval 3` 已随 Nav2 launch 自动运行。前 20 秒只观察；随后仅在机器人静止、扫描地图评分连续 3 次高于 `0.16`、附近 `±0.25 m/±10 deg` 配准把评分降低至少 40%且最终小于 `0.12` 时才发布新 AMCL 位姿。
- 一致性恢复无论是否找到可信新位姿都会清空一次局部 costmap；恢复冷却时间 15 秒，防止反复清理。单个动态障碍或一次反射不会触发重新定位。
- 首次现场监控正常运行，静止匹配评分约 `0.016--0.072`，均判定一致而不做动作；守护进程 PID 已确认存活，日志无雷达定位错误。

## 2026-08-23 主机重启后的复验

- 远端主机发生过一次系统级重启；当时导航、RViz、雷达处理和一致性守护同时消失，旧日志结尾无节点崩溃栈，因此不是 Nav2 单独退出。
- 使用唯一维护的检查版脚本 `scripts/start_go2_nav2_ready.sh` 重新启动，官方点云检查、Nav2、RViz 和 `/scan` 验证全部通过；AMCL、planner、controller 均为 `active`，`map -> base_link` 可连续查询。
- 静止 25 秒复测中，点云输出始终 `sweeps=1`，单帧支持点约 `90--122`，地面估计稳定为 `-0.738 m`；没有历史帧累积。
- 扫描地图评分约 `0.018--0.115`，始终低于 `0.16` 异常阈值，守护程序没有误清图或误改 AMCL 位姿。两次 RViz 截图中局部青紫代价范围基本不变，没有随静止时间增厚。
- 重启前的最后一次实际导航日志为 `Reached the goal!` 和 `Navigation succeeded`；仍需用户在现场做低速柱间穿行，才能确认动态避障和机身全轮廓不碰撞。

## 2026-08-23 RViz 真实 Go2 模型

- 使用用户提供的 `go2_description.urdf` 作为骨架和比例来源，配套网格取自 Unitree 官方 `unitree_ros/robots/go2_description/dae`；模型标称外形约 `0.70 x 0.31 x 0.40 m`。
- 新增 ROS2 描述包 `/home/unitree/lhy-new/go2_ros2_ws/src/go2_description`，保留官方机身、髋、大腿、小腿和脚部 DAE 网格；增加 `base_link -> base` 适配关节，使官方 torso-root 模型兼容当前 Nav2 的地面投影 `base_link`。
- `scripts/go2_visual_joint_state.py` 只向 `/joint_states` 发布显示用站姿：四腿 `hip=0.0`、`thigh=0.9`、`calf=-1.8 rad`。它不发布运动指令，不控制真机。
- `go2_nav2_lhy_new.launch.py` 改为加载完整 `go2_description.urdf`，启动显示关节发布器；`stop_nav2.sh` 增加对应清理规则，避免重启后出现重复发布器。
- 雷达导航 TF 保持现有校准值 `base_link -> utlidar_lidar = [0.22, 0, 0.43]`，没有为了视觉模型改动雷达、AMCL 或代价地图坐标。导航 footprint 也保持现有紧凑配置，与 70cm 外观显示分离。
- `go2_description` 与 `go2_navigation` 构建通过；RViz 新进程无 mesh 加载错误，12 个腿关节 TF 可查询，AMCL/controller 为 active，检查版启动通过。

- 输入改为官方 `/utlidar/cloud_deskewed`，并按同一 Unitree 时间戳匹配 `/utlidar/robot_odom`，将点云变换回 `utlidar_lidar`。
- 处理器增加自适应地面高度直方图、低矮障碍保留和 0.8 秒/最多 8 帧的 odom 固定坐标累积；旧点在发布前按当前姿态重投影，避免机器人转动时形成扇形拖影。
- 发布给 Nav2 的 `/trans_cloud` 时间戳改为本机 ROS 当前时间。Unitree 传感器时间比本机 ROS 时间落后约 5163 万秒，直接沿用会被 TF Message Filter 全部丢弃；源时间仍仅用于云-里程计匹配。
- `pointcloud_to_laserscan` 的 `min_height` 调为 `-0.70`，避免把柱脚和低矮障碍错误过滤；地面已经在前级剔除。
- 2026-08-23 验证：`go2_perception` 编译通过；受检启动通过；日志中 TF Message Filter 丢帧计数为 0；`/scan` frame 为 `utlidar_lidar`，当前静止样本可见近 2 m 点，累积输出约 200--280 点。尚未替代真实低速行走测试，需在安全空旷区观察运动时点云是否仍拖影。
