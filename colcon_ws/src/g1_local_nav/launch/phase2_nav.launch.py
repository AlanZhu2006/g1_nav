"""第二阶段: RealSense + Livox + Nav2 局部导航 + G1 桥接.

数据流:
  Livox Mid-360 -> /livox/lidar(PointCloud2) -> Nav2 local/global costmap
  g1_odom_publisher -> /odom + TF(odom->base_link)
  Nav2 (planner + MPPI controller + collision_monitor) -> /cmd_vel
  cmd_vel_to_g1 -> G1 LocoClient.Move()
  yolo_target_node -> /target_pose  (目标 -> 导航目标点的转换节点请自行接入)

发目标: ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose ...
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
    nav2_yaml = os.path.join(pkg, 'config', 'nav2_local.yaml')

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
        Node(package='g1_local_nav', executable='yolo_target_node',
             name='yolo_target_node', parameters=[params], output='screen'),
    ]

    nav2_nodes = ['controller_server', 'planner_server',
                  'behavior_server', 'bt_navigator', 'collision_monitor']
    nav2 = [
        Node(package='nav2_controller', executable='controller_server',
             parameters=[nav2_yaml], output='screen'),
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
