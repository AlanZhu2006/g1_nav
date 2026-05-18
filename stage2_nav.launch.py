"""Stage 2: Nav2 地图 PointGoal 跑在实时定位上 (机器人静止).
  定位栈(另起)提供 map->odom->base_link TF + /cloud_registered_1
  Nav2: map_server + 全局静态costmap + 局部滚动costmap + NavFn + MPPI + collision_monitor
  costmap 障碍源 = /cloud_registered_1 (PointCloud2)
  controller -> /cmd_vel_raw -> collision_monitor -> /cmd_vel  (无 cmd_vel_to_g1, 仅验证)
"""
from launch import LaunchDescription
from launch_ros.actions import Node

NAV2_YAML = '/workspace/nav2_stage2.yaml'


def generate_launch_description():
    nav2_nodes = ['map_server', 'controller_server', 'planner_server',
                  'behavior_server', 'bt_navigator', 'collision_monitor']
    return LaunchDescription([
        Node(package='nav2_map_server', executable='map_server',
             name='map_server', parameters=[NAV2_YAML], output='screen'),
        Node(package='nav2_controller', executable='controller_server',
             parameters=[NAV2_YAML], output='screen',
             remappings=[('cmd_vel', 'cmd_vel_raw')]),
        Node(package='nav2_planner', executable='planner_server',
             parameters=[NAV2_YAML], output='screen'),
        Node(package='nav2_behaviors', executable='behavior_server',
             parameters=[NAV2_YAML], output='screen'),
        Node(package='nav2_bt_navigator', executable='bt_navigator',
             parameters=[NAV2_YAML], output='screen'),
        Node(package='nav2_collision_monitor', executable='collision_monitor',
             parameters=[NAV2_YAML], output='screen'),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_nav',
             parameters=[{'autostart': True, 'node_names': nav2_nodes}],
             output='screen'),
    ])
