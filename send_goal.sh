#!/bin/bash
source /opt/ros/humble/setup.bash
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose "{pose: {header: {frame_id: map}, pose: {position: {x: -16.46, y: 9.07, z: 0.0}, orientation: {x: 0.009, y: 0.004, z: 0.997, w: -0.082}}}}"
