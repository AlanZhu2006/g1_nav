#!/bin/bash
source /opt/ros/humble/setup.bash
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose "{pose: {header: {frame_id: map}, pose: {position: {x: -8.0, y: 9.7, z: 0.0}, orientation: {w: 1.0}}}}" --feedback
