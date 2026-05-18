"""驱动层: RealSense D435i (+ 可选 Livox Mid-360).

RealSense 只出彩色 + 对齐深度, 不出点云 (避障用 LiDAR, 不用相机)。
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    enable_lidar = LaunchConfiguration('enable_lidar')
    livox_config = LaunchConfiguration('livox_config')
    camera_serial = LaunchConfiguration('camera_serial')

    realsense = Node(
        package='realsense2_camera',
        executable='realsense2_camera_node',
        name='camera',
        namespace='camera',
        parameters=[{
            # 本机有两个 D435i, 必须按序列号固定, 否则会随机抓到另一个
            # (另一个在 USB2 上、序列号读不出, 取不到帧)。
            # 必须 value_type=str 强制为字符串, 否则纯数字序列号会被当成 int。
            'serial_no': ParameterValue(camera_serial, value_type=str),
            'enable_color': True,
            'enable_depth': True,
            'enable_infra1': False,          # 关 IR: 不需要, 省 USB 带宽 (否则深度掉帧)
            'enable_infra2': False,
            'align_depth.enable': True,      # -> aligned_depth_to_color
            'pointcloud.enable': False,      # 相机不出点云
            'enable_gyro': False,
            'enable_accel': False,
            'rgb_camera.color_profile': '640x480x30',
            'depth_module.depth_profile': '640x480x30',
        }],
        output='screen',
    )

    # Livox Mid-360: 输出标准 PointCloud2 (xfer_format=0) 给 Nav2 costmap
    livox = Node(
        package='livox_ros_driver2',
        executable='livox_ros_driver2_node',
        name='livox_lidar_publisher',
        condition=IfCondition(enable_lidar),   # enable_lidar:=false 时不启动
        parameters=[{
            'xfer_format': 0,            # 0 = sensor_msgs/PointCloud2
            'multi_topic': 0,
            'data_src': 0,
            'publish_freq': 10.0,
            'output_data_type': 0,
            'frame_id': 'livox_frame',
            'user_config_path': livox_config,
            'cmdline_input_bd_code': '',
        }],
        output='screen',
    )

    return LaunchDescription([
        DeclareLaunchArgument('enable_lidar', default_value='true'),
        # 本机两个 D435i, librealsense 真实序列号:
        #   047322071024 -> USB3 (用这个; 当前 USB 线接触不良, 需重插)
        #   242222071045 -> 误插在 USB2 口, 仅 2.6Hz, 不要用
        DeclareLaunchArgument('camera_serial', default_value='047322071024'),
        DeclareLaunchArgument(
            'livox_config',
            default_value='/workspace/colcon_ws/install/livox_ros_driver2/'
                           'share/livox_ros_driver2/config/MID360_config.json'),
        realsense,
        livox,
    ])
