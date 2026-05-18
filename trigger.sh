#!/bin/bash
source /opt/ros/humble/setup.bash
ros2 topic pub --once /start_localization std_msgs/msg/Empty "{}"
