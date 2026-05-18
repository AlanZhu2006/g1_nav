# g1_local_nav — Unitree G1 局部导航 + 目标跟随

针对**你这台真实机器人**做的模板（不是通用模板）：
Unitree G1 人形 + Jetson Orin NX + RealSense D435i + Livox Mid-360。

目标：RealSense 目标检测 + 局部避障 + **不建全局地图** + 机器人自主过去。

---

## 为什么不能直接用 realsense_explorer_bot 那类项目

那些项目都假设**轮式底盘直接吃 `cmd_vel`**。G1 是人形，有自己的全身运控，
通过 `unitree_sdk2py` 的 `LocoClient` 接收 `(vx, vy, vyaw)`。所以真正缺的、
也是本模板的核心，是两个桥接节点：

| 节点 | 作用 |
|------|------|
| `cmd_vel_to_g1` | ROS 2 `/cmd_vel` → `LocoClient.Move(vx,vy,vyaw)`，带断流看门狗 |
| `g1_odom_publisher` | G1 `rt/odommodestate` → `nav_msgs/Odometry` + TF `odom→base_link` |

另外两点和通用方案不同：
- **避障用 Livox Mid-360，不用相机**。相机只 ~87° 前视，LiDAR 是 360°。
- 相机（D435i）只负责 `yolo_target_node` 看见目标。

## 架构

```
                 ┌──────────── 容器 g1nav (ROS 2 Humble) ────────────┐
RealSense D435i ──┤ realsense2_camera ─► yolo_target_node ─► /target_pose
Livox Mid-360  ──┤ livox 驱动 ─► /livox/lidar(PointCloud2) ─► Nav2 costmap
                  │                                              │
                  │   Nav2: planner + MPPI controller            │
                  │        + collision_monitor (无地图/无AMCL)    ▼
                  │                                        /cmd_vel
                  │   cmd_vel_to_g1 ──unitree_sdk2py──► G1 LocoClient.Move()
G1 主控板 ──DDS──┤   g1_odom_publisher ◄──unitree_sdk2py── rt/odommodestate
                  └────────────────────────────────────────────────┘
```

## 节点

| 可执行 | 输入 | 输出 |
|--------|------|------|
| `cmd_vel_to_g1` | `/cmd_vel` | → G1 (LocoClient) |
| `g1_odom_publisher` | G1 DDS 状态 | `/odom`, TF |
| `yolo_target_node` | RealSense 彩色+深度 | `/target_pose`, `/target_found` |
| `simple_follower` | `/target_pose` | `/cmd_vel`（第一阶段用，无避障）|

---

## 部署

### 1. 拷贝到机器人
把本目录放到 colcon 工作区的 src 下：
```
scp -r g1_local_nav unitree@10.228.196.46:/home/unitree/my_ros2_workspace/colcon_ws/src/
```

### 2. 构建容器镜像（机器人上，一次性）
```
cd /home/unitree/my_ros2_workspace/colcon_ws/src/g1_local_nav
bash docker/build.sh          # 生成 g1nav:latest
```

### 3. 编译工作区（容器内）
```
bash docker/run.sh 'cd /workspace/colcon_ws && colcon build --packages-select g1_local_nav livox_ros_driver2'
```

---

## 运行

### 第一阶段 — 目标跟随 MVP（最快跑通，无 Nav2 / 无 LiDAR）
```
bash docker/run.sh 'ros2 launch g1_local_nav phase1_follow.launch.py'
```
默认**不发速度**（安全闸）。确认机器人已切到可行走步态、周围空旷后，另开一个：
```
bash docker/run.sh 'ros2 param set /cmd_vel_to_g1 enable true'
```

### 第二阶段 — Nav2 局部导航（绕障）
```
bash docker/run.sh 'ros2 launch g1_local_nav phase2_nav.launch.py'
```
发导航目标：
```
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  "{pose: {header: {frame_id: odom}, pose: {position: {x: 2.0, y: 0.0}}}}"
```

---

## ⚠️ 安全

1. **真人形机器人，会摔会撞人。** 首次测试把 G1 吊起来或在空旷区，手柄
   （`/wirelesscontroller`）随时可接管。
2. `cmd_vel_to_g1` 的 `enable` 默认 `false`；速度被 `config/g1_params.yaml`
   里的 `max_vx/vy/vyaw` 硬钳制，初次把它们调到极小。
3. 本模板**不会自动让机器人站立/行走**。请先用官方 App 或手柄把 G1 切到
   主运控 / 平衡站立步态，本模板只发速度指令。
4. 第一阶段 `simple_follower` **没有避障**，仅限可控环境；避障在第二阶段
   由 Nav2 + LiDAR + `collision_monitor` 负责。

## 待办（留给你接的部分）

- `target_to_goal`：把 `/target_pose` 转成 Nav2 的 `NavigateToPose` 目标，
  实现"检测到目标 → 自主走过去"。第一阶段用 `simple_follower` 顶着。
- G1 URDF / 完整 TF（`base_link` ↔ `camera`、`livox_frame` 外参）。
  当前 `g1_odom_publisher` 只发 `odom→base_link`；相机和 LiDAR 的静态 TF
  需按实际安装位置用 `static_transform_publisher` 补上。
- YOLO 提速：把 `yolov8n.pt` 导出为 TensorRT `.engine` 跑在 Orin GPU。

## 关键事实（本机实测）

- G1 控制栈跑在**主控板**，这台 Jetson 是开发/感知单元
- `unitree_sdk2py` 已装宿主机，`LocoClient.Move(vx,vy,vyaw,continous_move)` 可用
- DDS 初始化：`ChannelFactoryInitialize(0, "eth0")`（内网 192.168.123.x）
- Livox 驱动需 `LD_LIBRARY_PATH=/workspace/Livox-SDK2/build/sdk_core`
- LiDAR 配置 `MID360_config.json`：host `192.168.123.164` / LiDAR `192.168.123.120`
