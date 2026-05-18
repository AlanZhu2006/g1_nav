#pragma once

// Compatibility shim for ROS 2 Humble package mixes where tf2_geometry_msgs
// includes the newer .hpp name but tf2_ros still installs the older .h header.
#include <tf2_ros/buffer_interface.h>
