"""第一阶段 MVP: RealSense + YOLO + 简易跟随 (无 Nav2 / 无 LiDAR).

数据流:
  RealSense -> yolo_target_node -> /target_pose -> simple_follower
            -> /cmd_vel -> cmd_vel_to_g1 -> G1 LocoClient.Move()

安全: cmd_vel_to_g1 的 enable 默认 false。确认环境安全后:
  ros2 param set /cmd_vel_to_g1 enable true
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

    drivers = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg, 'launch', 'drivers.launch.py')),
        launch_arguments={'enable_lidar': 'false'}.items(),
    )

    return LaunchDescription([
        drivers,
        Node(package='g1_local_nav', executable='yolo_target_node',
             name='yolo_target_node', parameters=[params], output='screen'),
        Node(package='g1_local_nav', executable='simple_follower',
             name='simple_follower', parameters=[params], output='screen'),
        Node(package='g1_local_nav', executable='cmd_vel_to_g1',
             name='cmd_vel_to_g1', parameters=[params], output='screen'),
    ])
