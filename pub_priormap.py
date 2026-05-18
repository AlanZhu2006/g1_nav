#!/usr/bin/env python3
import rclpy, numpy as np, open3d as o3d
from rclpy.qos import QoSProfile, DurabilityPolicy
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header
rclpy.init()
node = rclpy.create_node('prior_map_pub')
m = o3d.io.read_point_cloud('/workspace/maps/fastlivo_map_raw.pcd')
m = m.voxel_down_sample(0.2)
pts = np.asarray(m.points)
qos = QoSProfile(depth=1); qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
pub = node.create_publisher(PointCloud2, '/prior_map', qos)
h = Header(); h.frame_id = 'map'; h.stamp = node.get_clock().now().to_msg()
pub.publish(point_cloud2.create_cloud_xyz32(h, pts.tolist()))
node.get_logger().info('prior_map (latched) published %d pts' % len(pts))
rclpy.spin(node)
