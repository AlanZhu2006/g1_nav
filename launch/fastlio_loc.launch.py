"""
FAST-LIO2 在先验地图里定位 —— 一键启动:
  livox 驱动(CustomMsg) + icp 重定位 + FAST-LIO2 + map->odom 发布。

FAST-LIO lidar_type=1 需要 Livox CustomMsg, 所以 livox 用 xfer_format=1。
初始位姿用 initial_x/y/a (可被 Foxglove/RViz 的 2D Pose Estimate 覆盖)。
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import TimerAction
from launch_ros.actions import Node

MAP = '/workspace/maps/fastlivo_map_roll180.pcd'
MID360_CFG = ('/workspace/colcon_ws/install/livox_ros_driver2/share/'
              'livox_ros_driver2/config/MID360_config.json')

# 初始位姿猜测 (全局重定位给出的最优解附近)
INIT_X, INIT_Y, INIT_A = -2.5, 5.8, 0.0


def generate_launch_description():
    fast_lio_param = os.path.join(
        get_package_share_directory('fast_lio'), 'config',
        'fast_lio_relocalization_param.yaml')

    livox = Node(
        package='livox_ros_driver2', executable='livox_ros_driver2_node',
        name='livox_lidar_publisher', output='screen',
        parameters=[{
            'xfer_format': 1,            # 1 = Livox CustomMsg
            'multi_topic': 0,
            'data_src': 0,
            'publish_freq': 10.0,
            'output_data_type': 0,
            'frame_id': 'livox_frame',
            'user_config_path': MID360_CFG,
            'cmdline_input_bd_code': '',
        }])

    transform_pub = Node(
        package='icp_relocalization', executable='transform_publisher',
        name='transform_publisher', output='screen')

    icp_node = Node(
        package='icp_relocalization', executable='icp_node', name='icp_node',
        output='screen',
        parameters=[{
            'initial_x': INIT_X, 'initial_y': INIT_Y,
            'initial_z': 0.0, 'initial_a': INIT_A,
            'map_voxel_leaf_size': 0.5,
            'cloud_voxel_leaf_size': 0.3,
            'map_frame_id': 'map',
            'solver_max_iter': 100,
            'max_correspondence_distance': 3.0,
            'RANSAC_outlier_rejection_threshold': 0.5,
            'map_path': MAP,
            'fitness_score_thre': 0.45,
            'converged_count_thre': 40,
            'pcl_type': 'livox',
        }])

    fast_lio = Node(
        package='fast_lio', executable='fastlio_mapping',
        parameters=[fast_lio_param], output='screen',
        remappings=[('/Odometry', '/state_estimation')])

    # livox 和 transform_publisher 先起, 5s 后起 icp + fast-lio
    return LaunchDescription([
        livox,
        transform_pub,
        TimerAction(period=6.0, actions=[icp_node, fast_lio]),
    ])
