"""phase3 dry-run: Nav2 地图 PointGoal 全栈 + 假机器人仿真. 零真实机器人/传感器.

  sim_robot: 发假 /scan, 积分 /cmd_vel -> /odom + TF(map->odom, odom->base_link)
  Nav2 (nav2_pointgoal.yaml): map_server + 规划 + MPPI控制 + collision_monitor
       controller -> /cmd_vel_raw -> collision_monitor -> /cmd_vel -> sim_robot 闭环

用法 (容器内):
  ros2 launch g1_local_nav phase3_drytest.launch.py
  # 另一终端发目标:
  ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
    "{pose: {header: {frame_id: map}, pose: {position: {x: 2.0, y: 0.0}}}}"
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('g1_local_nav')
    nav2_yaml = os.path.join(pkg, 'config', 'nav2_pointgoal.yaml')

    nav2_nodes = ['map_server', 'controller_server', 'planner_server',
                  'behavior_server', 'bt_navigator', 'collision_monitor']

    return LaunchDescription([
        Node(package='g1_local_nav', executable='sim_robot',
             name='sim_robot', output='screen'),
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
    ])
