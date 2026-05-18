# FAST-LIVO Map To Nav2 Map Notes

记录日期：2026-05-17

这个目录保存 FAST-LIVO 点云地图、`pcd2pgm` 转换出来的 Nav2 栅格地图，以及手动编辑后的最终地图。

## 当前最终地图

后续 Nav2 优先使用这个 YAML：

```bash
/home/unitree/my_ros2_workspace/maps/manual_edits/final_map.yaml
```

对应图片：

```bash
/home/unitree/my_ros2_workspace/maps/manual_edits/final_map.pgm
```

当前 YAML 内容：

```yaml
image: final_map.pgm
mode: trinary
resolution: 0.05
origin: [-32.9, -30.7, 0]
negate: 0
occupied_thresh: 0.65
free_thresh: 0.25
```

## 数据来源

当前 Foxglove 里看到的 `/map_cloud` 来自：

```bash
/home/unitree/my_ros2_workspace/maps/fastlivo_map.pcd
```

它和 FAST-LIVO2 输出的降采样点云一致：

```bash
/home/unitree/catkin_ws/src/FAST-LIVO2/Log/pcd/all_downsampled_points.pcd
```

原始大点云：

```bash
/home/unitree/my_ros2_workspace/maps/fastlivo_map_raw.pcd
/home/unitree/catkin_ws/src/FAST-LIVO2/Log/pcd/all_raw_points.pcd
```

注意：之前在 `/home/unitree/*.bag` 找到的 rosbag 主要只有 `/camera/color/image_raw`，没有完整的 `/livox/lidar` 数据；当前 Nav2 地图是从 FAST-LIVO 已生成的 PCD 转出来的。

## pcd2pgm 仓库

使用的仓库：

```text
https://github.com/LihanChen2004/pcd2pgm
```

本地位置：

```bash
/home/unitree/fastlivo_nav_work/pcd2pgm
```

容器内编译位置：

```bash
/workspace/colcon_ws/src/pcd2pgm
```

编译命令：

```bash
docker exec g1cal bash -lc \
'source /opt/ros/humble/setup.bash;
 cd /workspace/colcon_ws;
 colcon build --symlink-install --packages-select pcd2pgm --cmake-args -DCMAKE_BUILD_TYPE=Release'
```

如果重新复制源码到容器：

```bash
docker exec g1cal bash -lc 'rm -rf /workspace/colcon_ws/src/pcd2pgm'
docker cp /home/unitree/fastlivo_nav_work/pcd2pgm g1cal:/workspace/colcon_ws/src/pcd2pgm
```

## pcd2pgm 参数

当前调过的一版参数文件：

```bash
/home/unitree/fastlivo_nav_work/pcd2pgm/config/pcd2pgm.yaml
```

核心参数：

```yaml
pcd_file: /workspace/maps/fastlivo_map.pcd
flag_pass_through: true
map_resolution: 0.05
map_topic_name: map_tuned
thre_z_min: 0.05
thre_z_max: 1.8
thre_radius: 0.25
thres_point_count: 3
odom_to_lidar_odom: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
```

这版转换时的点数：

```text
原始点云: 94513
高度过滤后: 30063
离群过滤后: 28531
```

## 从 PCD 生成 PGM/YAML

启动 `pcd2pgm` 节点：

```bash
docker exec -d g1cal bash -lc \
'source /opt/ros/humble/setup.bash;
 source /workspace/colcon_ws/install/setup.bash;
 ros2 run pcd2pgm pcd2pgm_node --ros-args \
   --params-file /workspace/colcon_ws/install/pcd2pgm/share/pcd2pgm/config/pcd2pgm.yaml \
   > /tmp/pcd2pgm_tuned.log 2>&1'
```

保存成 Nav2 map：

```bash
docker exec g1cal bash -lc \
'source /opt/ros/humble/setup.bash;
 source /workspace/colcon_ws/install/setup.bash;
 cd /workspace/maps;
 ros2 run nav2_map_server map_saver_cli \
   -t map_tuned \
   -f fastlivo_nav_pcd2pgm_tuned \
   --fmt pgm \
   --mode trinary \
   --ros-args -p save_map_timeout:=10.0'
```

停止临时 `pcd2pgm`：

```bash
docker exec g1cal bash -lc 'pkill -x pcd2pgm_node 2>/dev/null || true'
```

## 已生成的中间地图

初版：

```bash
/home/unitree/my_ros2_workspace/maps/fastlivo_nav_pcd2pgm.yaml
/home/unitree/my_ros2_workspace/maps/fastlivo_nav_pcd2pgm.pgm
```

调参后：

```bash
/home/unitree/my_ros2_workspace/maps/fastlivo_nav_pcd2pgm_tuned.yaml
/home/unitree/my_ros2_workspace/maps/fastlivo_nav_pcd2pgm_tuned.pgm
```

障碍膨胀后：

```bash
/home/unitree/my_ros2_workspace/maps/fastlivo_nav_pcd2pgm_tuned_inflated.yaml
/home/unitree/my_ros2_workspace/maps/fastlivo_nav_pcd2pgm_tuned_inflated.pgm
```

自动删除左侧疑似轨迹残留后：

```bash
/home/unitree/my_ros2_workspace/maps/fastlivo_nav_pcd2pgm_tuned_inflated_edited.yaml
/home/unitree/my_ros2_workspace/maps/fastlivo_nav_pcd2pgm_tuned_inflated_edited.pgm
```

删除区域对比图：

```bash
/home/unitree/my_ros2_workspace/maps/fastlivo_nav_pcd2pgm_tuned_inflated_edited_diff.png
```

## 手动地图编辑器

编辑器位置：

```bash
/home/unitree/fastlivo_nav_work/map_editor
```

启动：

```bash
/home/unitree/fastlivo_nav_work/map_editor/start_map_editor.sh
```

指定端口：

```bash
/home/unitree/fastlivo_nav_work/map_editor/start_map_editor.sh 8770
```

停止：

```bash
/home/unitree/fastlivo_nav_work/map_editor/stop_map_editor.sh
```

访问地址：

```text
http://10.228.196.46:8770
```

如果 IP 变化，启动脚本会重新打印当前访问地址。

编辑器功能：

```text
黑色笔刷: 画障碍
白色橡皮: 擦成可通行区域
灰色笔刷: 标未知区域
滚轮: 缩放
拖动工具/Shift 拖动: 平移
撤销/重做
保存 PGM/YAML
```

手动编辑输出目录：

```bash
/home/unitree/my_ros2_workspace/maps/manual_edits
```

当前最终手动地图：

```bash
/home/unitree/my_ros2_workspace/maps/manual_edits/final_map.yaml
/home/unitree/my_ros2_workspace/maps/manual_edits/final_map.pgm
```

## 给 Nav2 使用

Nav2/map server 加载地图时使用：

```bash
/home/unitree/my_ros2_workspace/maps/manual_edits/final_map.yaml
```

如果在容器 `g1cal` 内使用，对应路径通常是：

```bash
/workspace/maps/manual_edits/final_map.yaml
```

## 下一步接入 Nav2

参考仓库：

```text
https://github.com/AlanZhu2006/nyush_rm_sentry
https://github.com/bethalageetachandraraju/G1_lidar_navigation
```

两个仓库各自适合参考的部分不同。

`nyush_rm_sentry` 适合参考 Nav2 主链路：

```text
Livox/Mid360 -> FAST-LIO/定位 -> /scan 或 PointCloud2 obstacle -> Nav2 -> /cmd_vel -> 底盘桥
```

它的文档里明确区分：

```text
PCD 只用于离线建图/转 PGM
Nav2/map_server 启动后加载的是 yaml + pgm
动态障碍用 /scan 或点云进入 costmap
```

`G1_lidar_navigation` 是 ROS1/move_base，不直接照搬，但适合参考 G1 实机部分：

```text
g1_onboard/g1_walk.py: /cmd_vel -> unitree_sdk2py LocoClient.Move()
g1_nav/param/*.yaml: G1 机器人半径、膨胀半径、侧移/后退速度约束
g1_nav/src/Trans_TF_2d.cpp: 把 FAST-LIO 的 3D body pose 压成 2D navigation frame
g1_tools/velocity_smoother_ema: 对 /cmd_vel 做 EMA 平滑
```

本机已有的 `g1_local_nav/cmd_vel_to_g1.py` 本质上就是 `g1_walk.py` 的 ROS2 安全版：

```text
/cmd_vel -> LocoClient.Move(vx, vy, vyaw, True)
```

并且比原 ROS1 `g1_walk.py` 多了：

```text
速度限幅
cmd_vel 断流看门狗
enable=false 安全闸
运行时 ros2 param set 解锁
退出时 StopMove
```

因此不建议直接跑 ROS1 的 `g1_walk.py`，而是把它作为语义参考，继续使用本机的 `cmd_vel_to_g1.py`。

本机建议先按这个顺序接：

1. `map_server` 加载 `manual_edits/final_map.yaml`。
2. `planner_server / controller_server / bt_navigator / behavior_server` 用 Nav2。
3. `global_costmap` 加 `static_layer` 使用这张地图。
4. `local_costmap` 继续用 `/livox/lidar` 的 `PointCloud2` 做动态避障。
5. `/cmd_vel` 继续走 `g1_local_nav/cmd_vel_to_g1.py`，安全闸默认 `enable=false`。

### 定位方案选择

不要让 FAST-LIVO/ICP 和 AMCL 同时发布同一个 TF。

Nav2 标准 TF 链应该是：

```text
map -> odom -> base_link
```

其中：

```text
odom -> base_link
```

由 `g1_odom_publisher` 或底盘里程计发布。

全局定位节点只应该发布：

```text
map -> odom
```

因此第一版建议：

```text
FAST-LIVO/ICP 定位作为主定位源，发布 map->odom
AMCL 先不要广播 TF，最多用于对比或后续备用
```

原因：

- 当前已有 FAST-LIVO 3D PCD 地图和实时 `/livox/lidar`，更容易先闭环。
- AMCL 需要稳定 `/scan`，如果用 Mid360 点云转 LaserScan，还要确认 `pointcloud_to_laserscan` 可用并调高度/角度滤波。
- 如果 AMCL 和 FAST-LIVO 同时广播 `map->odom`，TF 会冲突，Nav2 会抖或直接报 TF 错。

后续可升级为：

```text
FAST-LIVO/ICP 给 AMCL 初始位姿 -> AMCL 负责 map->odom
```

或者：

```text
FAST-LIVO/ICP 持续负责 map->odom -> AMCL tf_broadcast=false 只做监控
```

### 当前缺口

本机已有：

```text
/livox/lidar
/livox/imu
/odom
odom -> base_link
final_map.yaml
cmd_vel_to_g1
```

还需要补：

```text
1. 一个 map->odom 定位发布方式
2. 一个加载 final_map.yaml 的 Nav2 map bringup
3. 如果要 AMCL，再补 /scan，通常来自 pointcloud_to_laserscan
```

最小闭环建议先实现：

```text
lidar_localizer/lio_localizer 输出 map->odom
Nav2 加载 final_map.yaml
local_costmap 用 /livox/lidar
发 NavigateToPose 小目标测试
确认 /cmd_vel 正常但先不解锁 G1
最后 ros2 param set /cmd_vel_to_g1 enable true
```

### 参数融合建议

从 `G1_lidar_navigation` 借鉴 G1 尺寸和保守行走约束：

```yaml
robot_radius: 0.40
footprint_padding: 0.10
inflation_radius: 0.60
cost_scaling_factor: 2.0
```

ROS1 DWA 里给过比较激进的速度：

```yaml
max_vel_x: 1.0
min_vel_x: -0.5
max_vel_y: 0.3
min_vel_y: -0.3
max_rot_vel: 1.0
```

但本机第一次 Nav2 实机建议更保守，沿用 `g1_params.yaml`：

```yaml
max_vx: 0.30
max_vy: 0.20
max_vyaw: 0.40
```

Nav2 里对应：

```text
controller velocity limits <= cmd_vel_to_g1 limits
velocity_smoother max_velocity <= cmd_vel_to_g1 limits
collision_monitor 保留 stop zone
```

如果后续机器人走得稳定，再逐步提高，不要一次搬 ROS1 仓库里的 1.0 m/s 参数。

### 2D Frame 融合

`G1_lidar_navigation` 的关键经验是：FAST-LIO 的 body pose 是 3D 的，包含 z/roll/pitch；2D navigation 只应该吃：

```text
x, y, yaw
```

所以本机定位节点最终应输出稳定的 2D TF：

```text
map -> odom
odom -> base_link
base_link -> livox_frame
```

其中 `map->odom` 来自 FAST-LIVO/ICP 或 AMCL 二选一，`odom->base_link` 来自 G1 里程计。

不要直接让 3D `map->base_link` 和 G1 `odom->base_link` 同时存在并交给 Nav2 猜，否则 Nav2 的 costmap/controller 容易 TF 混乱。

## Foxglove Nav2 仿真查看

可以像 RViz 一样用 Foxglove 看一个干跑仿真：

```bash
/home/unitree/fastlivo_nav_work/start_nav2_foxglove_sim.sh
```

默认 WebSocket：

```text
ws://10.228.196.46:8767
```

停止：

```bash
/home/unitree/fastlivo_nav_work/stop_nav2_foxglove_sim.sh
```

这个仿真会启动：

```text
final_map.yaml -> /map
fake /scan
/cmd_vel 积分出来的 /odom
TF: map -> odom -> base_link
/sim_robot_marker
/sim_path
Nav2 planner/controller
foxglove_bridge
```

Foxglove 里建议看这些 topic：

```text
/map
/tf
/tf_static
/scan
/plan
/plan_smoothed
/global_costmap/costmap
/local_costmap/costmap
/cmd_vel
/odom
/sim_robot_marker
/sim_path
```

发送导航目标可以先用命令行：

```bash
docker exec g1cal bash -lc \
'source /opt/ros/humble/setup.bash;
 ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
 "{pose: {header: {frame_id: map}, pose: {position: {x: 1.0, y: 0.0, z: 0.0}, orientation: {w: 1.0}}}}"'
```

也可以在 Foxglove 里发布 `/initialpose` 来重置模拟机器人位置。这个只是在改仿真位姿，不代表真实 AMCL 已经靠雷达完成定位。

注意：这个模式没有真实雷达匹配地图，因此它验证的是：

```text
地图能加载
TF 链路可用
Nav2 能规划
Nav2 能输出 /cmd_vel
模拟机器人能按 /cmd_vel 积分移动
```

它不能证明真实定位已经成功。真实定位仍然需要实时 `/livox/lidar`，或者回放包含 `/livox/lidar` 的 rosbag。

## 一键启动全栈导航

本机版一键脚本：

```bash
/home/unitree/fastlivo_nav_work/start_robot.sh
```

停止：

```bash
/home/unitree/fastlivo_nav_work/stop_robot.sh
```

默认启动：

```text
ROS2 Livox/Realsense drivers
g1_odom_publisher: /odom + odom->base_link
cmd_vel_to_g1: /cmd_vel -> G1 LocoClient, enable=false
map_publisher: /map_cloud
lidar_localizer: /localization/pose
pose_to_map_odom: map->odom
pointcloud_to_laserscan: /livox/lidar -> /scan
Nav2 map_server/planner/controller/costmaps
foxglove_bridge: ws://10.228.196.46:8767
```

安全默认：

```text
/cmd_vel_to_g1 enable=false
```

确认 Foxglove 里 TF、定位、costmap、plan、`/cmd_vel` 都正常后，再手动解锁：

```bash
docker exec g1cal bash -lc \
'source /opt/ros/humble/setup.bash;
 ros2 param set /cmd_vel_to_g1 enable true'
```

常用检查：

```bash
docker exec g1cal bash -lc \
'source /opt/ros/humble/setup.bash;
 ros2 topic hz /livox/lidar'

docker exec g1cal bash -lc \
'source /opt/ros/humble/setup.bash;
 ros2 topic hz /scan'

docker exec g1cal bash -lc \
'source /opt/ros/humble/setup.bash;
 ros2 topic echo /localization/pose --once'

docker exec g1cal bash -lc \
'source /opt/ros/humble/setup.bash;
 ros2 run tf2_ros tf2_echo map odom'
```

日志：

```bash
docker exec g1cal bash -lc \
'ls -lh /tmp/g1_start_robot;
 tail -80 /tmp/g1_start_robot/nav2.log'
```

## Rosbag 数据审计和定位检查

2026-05-17 重新完整检查过 `/home/unitree`、`/workspace` 下的 bag 数据。

### 已找到的 bag

ROS1 bag：

```text
/home/unitree/1970-03-06-09-01-59.bag   0.42s    5 msgs
/home/unitree/1970-03-06-09-06-38.bag   74.95s   1120 msgs
/home/unitree/1970-03-06-09-30-26.bag   96.69s   1456 msgs
/home/unitree/1970-03-06-09-38-14.bag   397.28s  5950 msgs
/home/unitree/1970-03-06-09-44-53.bag   49.69s   742 msgs
/home/unitree/1970-03-06-10-00-04.bag   56.39s   852 msgs
```

这 6 个 ROS1 bag 全部只有：

```text
/camera/color/image_raw  sensor_msgs/Image
```

抽帧检查结果全部是：

```text
encoding=rgb8
size=640x480
frame_id=camera_color_optical_frame
```

也就是说它们只是普通 RGB 彩色图，没有：

```text
/livox/lidar
/livox/imu
/scan
/camera/depth/image_rect_raw
/camera/*/camera_info
/tf
/odom
```

所以这些旧 ROS1 bag 不能直接用于 LiDAR localization，也不能可靠转成 AMCL/Nav2 需要的 `/scan`。

ROS2 Livox observation bag：

```text
/home/unitree/my_ros2_workspace/maps/test_observation_livox_20260517
```

内容：

```text
Duration: 6.85s
Size: 34.9 MiB
Messages: 1448
/livox/lidar   sensor_msgs/msg/PointCloud2  69 msgs
/livox/imu     sensor_msgs/msg/Imu          1378 msgs
/tf_static     tf2_msgs/msg/TFMessage       1 msg
```

这个 bag 可以用于测试 FAST-LIVO/ICP 类定位，因为它有真实 LiDAR observation。

### 相机能不能转 scan

旧 ROS1 bag 的 RGB 图不能直接转 `/scan`。原因是单目 RGB 没有真实尺度深度；即使用神经网络估深，也不是稳定的 metric scan，不适合拿来验证 AMCL/Nav2 定位。

实时 Realsense 当前有 depth topic：

```text
/camera/camera/depth/image_rect_raw
/camera/camera/aligned_depth_to_color/image_raw
```

抽查 encoding：

```text
16UC1
640x480
```

这类实时 depth image 理论上可以用 `depthimage_to_laserscan` 转成 `/scan`，前提是同时有对应的 `camera_info` 和正确 TF。但这只能作为近距离 2D 避障或 AMCL 备用输入；对于当前 FAST-LIVO prior map 定位，优先还是用 `/livox/lidar`。

### 当前实时雷达状态

实时 ROS2 图上当前有：

```text
/livox/lidar  sensor_msgs/msg/PointCloud2
/livox/imu    sensor_msgs/msg/Imu
```

`/livox/lidar` 发布者：

```text
livox_lidar_publisher
```

实测频率约：

```text
9-10 Hz
```

注意：如果当前开着 `start_nav2_foxglove_sim.sh`，`/scan` 是 `nav2_foxglove_sim` 发布的假 scan，不是真雷达 scan。

### Static prior 截取测试

Foxglove 里看到的静态点云 `/map_cloud` 来自：

```text
/home/unitree/my_ros2_workspace/maps/fastlivo_map.pcd
```

它是 prior map，不是实时 observation。可以从它截取一段，转换成假的 `/synthetic/lidar` 来测试 localizer/TF/Foxglove 链路：

```bash
docker cp /home/unitree/fastlivo_nav_work/synthetic_prior_observation.py \
  g1cal:/tmp/synthetic_prior_observation.py

docker exec g1cal bash -lc \
'source /opt/ros/humble/setup.bash;
 python3 /tmp/synthetic_prior_observation.py \
   --map /workspace/maps/fastlivo_map.pcd \
   --x -7.8 --y 9.2 --yaw 0.0 --radius 8.0'
```

另开一个终端跑 localizer，并把 `/livox/lidar` remap 到 `/synthetic/lidar`：

```bash
docker exec g1cal bash -lc \
'source /opt/ros/humble/setup.bash;
 python3 /workspace/localization/lidar_localizer.py \
   /workspace/maps/fastlivo_map.pcd \
   --init -7.8 9.2 0.0 \
   --ros-args -r /livox/lidar:=/synthetic/lidar'
```

一次测试结果：

```text
synthetic observation: 11015 points
estimated pose: (-7.80, 9.20, -0.00)
fitness: 1.00
RMSE: 0.4 cm
```

这个结果只能说明定位程序能把“从 prior map 裁出的点云”配回 prior map。它不能证明真实定位，因为输入和地图来自同一份 PCD。

### 怎么检查定位是否真的成功

先确认 observation 存在：

```bash
docker exec g1cal bash -lc \
'source /opt/ros/humble/setup.bash;
 ros2 topic hz /livox/lidar'
```

检查定位输出：

```bash
docker exec g1cal bash -lc \
'source /opt/ros/humble/setup.bash;
 ros2 topic echo /localization/pose --once'
```

检查 TF 链：

```bash
docker exec g1cal bash -lc \
'source /opt/ros/humble/setup.bash;
 ros2 run tf2_ros tf2_echo map base_link'
```

或者最终接 Nav2 时应该检查：

```bash
docker exec g1cal bash -lc \
'source /opt/ros/humble/setup.bash;
 ros2 run tf2_ros tf2_echo map odom'
```

定位成功时应该同时满足：

```text
/livox/lidar 有稳定数据
/localization/pose 连续更新
定位日志里 fitness/RMSE 稳定，不持续发散
Foxglove 里实时 scan/cloud 和 prior map 对齐
TF 不冲突，最终是 map -> odom -> base_link
```

之前用 Livox observation bag 跑过一次定位测试，结果：

```text
fitness: 0.58-0.61
RMSE: 7.1-7.6 cm
result: PASS
```

## 注意事项

- Nav2 使用的是 2D `.pgm/.yaml`，不是直接使用 3D `.pcd`。
- PCD 里的噪点不一定要全清，只要最终 PGM 里墙体、障碍、可通行区域合理即可。
- 玻璃/落地窗如果在 PGM 里断开并形成白色通路，建议在手动编辑器里补黑。
- 地图外圈如果是白色，Nav2 可能认为可通行；必要时手动涂黑或涂未知灰色。
- 手动编辑后优先保存新文件，不要直接覆盖原始中间地图，方便回退。
