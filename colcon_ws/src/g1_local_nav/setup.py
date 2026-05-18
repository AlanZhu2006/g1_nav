import os
from glob import glob
from setuptools import setup

package_name = 'g1_local_nav'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'),
            glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'),
            glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='unitree',
    maintainer_email='yfang@ieee.org',
    description='Unitree G1 局部导航 + 目标跟随 (无全局地图)',
    license='MIT',
    entry_points={
        'console_scripts': [
            'cmd_vel_to_g1 = g1_local_nav.cmd_vel_to_g1:main',
            'g1_odom_publisher = g1_local_nav.g1_odom_publisher:main',
            'yolo_target_node = g1_local_nav.yolo_target_node:main',
            'simple_follower = g1_local_nav.simple_follower:main',
            'sim_robot = g1_local_nav.sim_robot:main',
        ],
    },
)
