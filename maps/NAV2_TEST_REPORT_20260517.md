# NAV2 / FAST-LIVO Test Report

Date: 2026-05-17

## Goal

Validate the current map/navigation pipeline:

```text
PLY / PCD -> clean 3D PCD prior map -> FAST-LIVO/ICP localization
PLY / PCD -> 2D PGM + YAML -> Nav2 map_server/navigation map
rosbag / real observation -> localization test -> Nav2 planning and /cmd_vel dry-run
```

## Inputs

### 3D prior map

FAST-LIVO downsampled prior map:

```bash
/home/unitree/my_ros2_workspace/maps/fastlivo_map.pcd
```

Source FAST-LIVO output:

```bash
/home/unitree/catkin_ws/src/FAST-LIVO2/Log/pcd/all_downsampled_points.pcd
```

Raw FAST-LIVO map:

```bash
/home/unitree/my_ros2_workspace/maps/fastlivo_map_raw.pcd
/home/unitree/catkin_ws/src/FAST-LIVO2/Log/pcd/all_raw_points.pcd
```

### 2D Nav2 map

Final manually edited map:

```bash
/home/unitree/my_ros2_workspace/maps/manual_edits/final_map.yaml
/home/unitree/my_ros2_workspace/maps/manual_edits/final_map.pgm
```

Map metadata:

```yaml
image: final_map.pgm
mode: trinary
resolution: 0.05
origin: [-32.9, -30.7, 0]
negate: 0
occupied_thresh: 0.65
free_thresh: 0.25
```

## Rosbag observation status

Existing ROS1 bags under `/home/unitree/*.bag` were checked. They are not usable for LiDAR localization because they only contain:

```text
/camera/color/image_raw
```

A new ROS2 observation bag was recorded from the live Livox topics:

```bash
/home/unitree/my_ros2_workspace/maps/test_observation_livox_20260517
```

Container path:

```bash
/workspace/maps/test_observation_livox_20260517
```

Bag info:

```text
Duration: 6.849613494 s
Size: 34.9 MiB
Messages: 1448
/livox/lidar: 69 sensor_msgs/msg/PointCloud2 messages
/livox/imu: 1378 sensor_msgs/msg/Imu messages
/tf_static: 1 tf2_msgs/msg/TFMessage message
```

Command used:

```bash
docker exec g1cal bash -lc \
'source /opt/ros/humble/setup.bash;
 ros2 bag record -o /workspace/maps/test_observation_livox_20260517 \
   /livox/lidar /livox/imu /tf_static'
```

## Localization test

Test command:

```bash
docker exec g1cal bash -lc \
'source /opt/ros/humble/setup.bash;
 timeout 18 python3 /workspace/localization/lidar_localizer.py \
   /workspace/maps/fastlivo_map.pcd \
   --init -7.9 8.8 1.69'
```

Result:

```text
PASS
```

The localizer loaded:

```text
87093 map points
```

Observed localization output:

```text
pos approximately (-7.7, 9.5, -0.4)
fitness: 0.58 - 0.61
point-to-plane RMSE: 7.1 - 7.6 cm
per-step motion after convergence: about 0.01 - 0.08 m
```

Representative lines:

```text
[中 ] pos=(-7.81,9.05,-0.41) fitness=0.58 rmse=7.4cm
[OK ] pos=(-7.72,9.51,-0.39) fitness=0.60 rmse=7.2cm
[OK ] pos=(-7.70,9.46,-0.39) fitness=0.61 rmse=7.2cm
[OK ] pos=(-7.71,9.46,-0.39) fitness=0.61 rmse=7.4cm
```

Note:

The current `lidar_localizer.py` still publishes `map -> base_link`. For proper Nav2 integration it should be changed to publish `map -> odom`, while `g1_odom_publisher` publishes `odom -> base_link`.

## Nav2 map_server test

Test command:

```bash
docker exec g1cal bash -lc \
'source /opt/ros/humble/setup.bash;
 ros2 launch nav2_bringup bringup_launch.py \
   use_sim_time:=False \
   map:=/workspace/maps/manual_edits/final_map.yaml \
   params_file:=/workspace/maps/nav2_headless_test_params.yaml \
   autostart:=True'
```

Result:

```text
PASS
```

Observed `/map` metadata:

```text
resolution: 0.05000000074505806
width: 1153
height: 1594
origin: [-32.9, -30.7, 0.0]
```

Lifecycle nodes observed:

```text
/amcl
/behavior_server
/bt_navigator
/controller_server
/global_costmap/global_costmap
/local_costmap/local_costmap
/map_server
/planner_server
/smoother_server
/velocity_smoother
/waypoint_follower
```

## Nav2 planning and /cmd_vel dry-run

This test used fake sensors, so the robot did not move:

```text
fake /scan at 10 Hz
fake /odom
fake TF map -> odom -> base_link
```

Goal sent:

```bash
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  "{pose: {header: {frame_id: map}, pose: {position: {x: 1.0, y: 0.0, z: 0.0}, orientation: {w: 1.0}}}}"
```

Result:

```text
PASS
```

Action server accepted the goal:

```text
Goal accepted with ID: 487f526b841f499b8e23632edd807b74
```

Observed `/cmd_vel`:

```text
linear.x: 0.2678571428571428
linear.y: 0.0
angular.z: 0.0
```

This proves that the current map + Nav2 stack can plan and produce velocity commands in a headless dry-run.

## Current readiness summary

```text
3D PCD prior map exists: PASS
2D final PGM/YAML map exists: PASS
Old ROS1 bags usable for localization: FAIL, camera only
New ROS2 Livox observation bag recorded: PASS
FAST-LIVO/ICP localization against prior PCD: PASS
Nav2 map_server loads final_map.yaml: PASS
Nav2 accepts goal and outputs /cmd_vel: PASS, dry-run only
Real G1 motion test: NOT RUN, safety lock remains required
```

## Next required engineering step

Before real navigation on G1:

1. Change localization TF output from `map -> base_link` to `map -> odom`.
2. Keep `g1_odom_publisher` as the only `odom -> base_link` source.
3. Keep `cmd_vel_to_g1 enable=false` until Foxglove/RViz confirms TF, costmaps, plan, and `/cmd_vel`.
4. Then unlock carefully:

```bash
ros2 param set /cmd_vel_to_g1 enable true
```

