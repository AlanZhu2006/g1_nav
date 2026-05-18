"""第三阶段: 先验地图 PointGoal 导航 (Nav2 + map_server + FAST_LIO_LOCALIZATION).

数据流:
  [前置] 定位单独启动: ros2 launch open3d_loc localization_3d_g1.launch.py
         -> 提供 map->odom TF + /baselink2map ; global_init -> 收 /initialpose 自举
  Livox Mid-360 -> /livox/lidar (PointCloud2) -> Nav2 costmap (障碍)
  map_server   -> /map  (2D 先验地图, 与定位的3D地图同源)
  Nav2: map_server + global静态costmap + local滚动costmap + NavFn规划 + MPPI控制 + collision_monitor
        controller -> /cmd_vel_raw -> collision_monitor -> /cmd_vel
  cmd_vel_to_g1 -> G1 LocoClient.Move()  (默认 enable=false 安全闸)

发目标:
  ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
    "{pose: {header: {frame_id: map}, pose: {position: {x: 1.0, y: 0.0}}}}"

[待核实 - 框架v1] TF树整合: 定位栈已提供 map->odom->camera_init->...->base_link;
  g1_odom_publisher 也广播 odom->base_link, 会与之冲突 (base_link 双父)。
  细化阶段需二选一: 要么定位栈只给 map->odom, odom->base_link 由 g1_odom_publisher 独占。
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('g1_local_nav')
    params = os.path.join(pkg, 'config', 'g1_params.yaml')
    nav2_yaml = os.path.join(pkg, 'config', 'nav2_pointgoal.yaml')

    drivers = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg, 'launch', 'drivers.launch.py')),
        launch_arguments={'enable_lidar': 'true'}.items(),
    )

    bridges = [
        Node(package='g1_local_nav', executable='g1_odom_publisher',
             name='g1_odom_publisher', parameters=[params], output='screen'),
        Node(package='g1_local_nav', executable='cmd_vel_to_g1',
             name='cmd_vel_to_g1', parameters=[params], output='screen'),
    ]

    nav2_nodes = ['map_server', 'controller_server', 'planner_server',
                  'behavior_server', 'bt_navigator', 'collision_monitor']
    nav2 = [
        Node(package='nav2_map_server', executable='map_server',
             name='map_server', parameters=[nav2_yaml], output='screen'),
        Node(package='nav2_controller', executable='controller_server',
             parameters=[nav2_yaml], output='screen',
             remappings=[('cmd_vel', 'cmd_vel_raw')]),
        Node(package='nav2_planner', executable='planner_server',
             parameters=[nav2_yaml], output='screen'),
        Node(package='nav2_behaviors', executable='behavior_server',
             parameters=[nav2_yaml], output='screen'),
        Node(package='nav2_bt_navigator', executable='bt_navigator',
             parameters=[nav2_yaml], output='screen'),
        Node(package='nav2_collision_monitor', executable='collision_monitor',
             parameters=[nav2_yaml], output='screen'),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_nav',
             parameters=[{'autostart': True, 'node_names': nav2_nodes}],
             output='screen'),
    ]

    return LaunchDescription([drivers] + bridges + nav2)
