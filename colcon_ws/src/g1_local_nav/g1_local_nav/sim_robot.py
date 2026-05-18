#!/usr/bin/env python3
"""
Small Foxglove/Nav2 dry-run simulator.

It publishes:
- /scan: empty LaserScan so Nav2 costmaps stay alive
- /odom and TF odom -> base_link: integrated from /cmd_vel
- TF map -> odom: identity transform
- /sim_robot_marker and /sim_path: easy visualization in Foxglove

Publishing /initialpose resets the simulated robot pose.
"""

import math
from typing import Optional

import rclpy
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, TransformStamped, Twist
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from tf2_ros import TransformBroadcaster
from visualization_msgs.msg import Marker


def yaw_to_quaternion(yaw: float):
    half = yaw * 0.5
    return 0.0, 0.0, math.sin(half), math.cos(half)


def quaternion_to_yaw(q) -> float:
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z),
    )


class Nav2FoxgloveSim(Node):
    def __init__(self):
        super().__init__("nav2_foxglove_sim")

        self.declare_parameter("start_x", 0.0)
        self.declare_parameter("start_y", 0.0)
        self.declare_parameter("start_yaw", 0.0)
        self.declare_parameter("cmd_timeout_sec", 0.5)
        self.declare_parameter("scan_range", 5.0)
        self.declare_parameter("rate_hz", 30.0)

        self.x = float(self.get_parameter("start_x").value)
        self.y = float(self.get_parameter("start_y").value)
        self.yaw = float(self.get_parameter("start_yaw").value)
        self.cmd_timeout_sec = float(self.get_parameter("cmd_timeout_sec").value)
        self.scan_range = float(self.get_parameter("scan_range").value)
        rate_hz = float(self.get_parameter("rate_hz").value)

        self.cmd: Optional[Twist] = None
        self.last_cmd_time = self.get_clock().now()
        self.last_tick_time = self.get_clock().now()

        self.scan_pub = self.create_publisher(LaserScan, "/scan", 10)
        self.odom_pub = self.create_publisher(Odometry, "/odom", 10)
        self.marker_pub = self.create_publisher(Marker, "/sim_robot_marker", 10)
        self.path_pub = self.create_publisher(Path, "/sim_path", 10)
        self.path = Path()
        self.path.header.frame_id = "map"

        self.create_subscription(Twist, "/cmd_vel", self.on_cmd_vel, 10)
        self.create_subscription(PoseWithCovarianceStamped, "/initialpose", self.on_initialpose, 10)
        self.tf_broadcaster = TransformBroadcaster(self)

        period = 1.0 / max(rate_hz, 1.0)
        self.timer = self.create_timer(period, self.tick)
        self.get_logger().info(
            "Nav2 Foxglove sim started. Publish /initialpose to reset pose; /cmd_vel drives simulated odom."
        )

    def on_cmd_vel(self, msg: Twist):
        self.cmd = msg
        self.last_cmd_time = self.get_clock().now()

    def on_initialpose(self, msg: PoseWithCovarianceStamped):
        self.x = float(msg.pose.pose.position.x)
        self.y = float(msg.pose.pose.position.y)
        self.yaw = quaternion_to_yaw(msg.pose.pose.orientation)
        self.path.poses.clear()
        self.get_logger().info(
            f"Reset simulated pose to x={self.x:.2f}, y={self.y:.2f}, yaw={self.yaw:.2f}"
        )

    def tick(self):
        now = self.get_clock().now()
        dt = max((now - self.last_tick_time).nanoseconds * 1e-9, 0.0)
        self.last_tick_time = now

        vx = vy = wz = 0.0
        if self.cmd is not None:
            age = (now - self.last_cmd_time).nanoseconds * 1e-9
            if age <= self.cmd_timeout_sec:
                vx = float(self.cmd.linear.x)
                vy = float(self.cmd.linear.y)
                wz = float(self.cmd.angular.z)

        cos_yaw = math.cos(self.yaw)
        sin_yaw = math.sin(self.yaw)
        self.x += (vx * cos_yaw - vy * sin_yaw) * dt
        self.y += (vx * sin_yaw + vy * cos_yaw) * dt
        self.yaw = math.atan2(math.sin(self.yaw + wz * dt), math.cos(self.yaw + wz * dt))

        self.publish_scan(now)
        self.publish_tf_odom_marker_path(now, vx, vy, wz)

    def publish_scan(self, now):
        scan = LaserScan()
        scan.header.stamp = now.to_msg()
        scan.header.frame_id = "base_link"
        scan.angle_min = -math.pi
        scan.angle_max = math.pi
        scan.angle_increment = math.pi / 180.0
        scan.scan_time = 0.1
        scan.range_min = 0.1
        scan.range_max = 10.0
        scan.ranges = [self.scan_range] * 360
        self.scan_pub.publish(scan)

    def publish_tf_odom_marker_path(self, now, vx: float, vy: float, wz: float):
        qx, qy, qz, qw = yaw_to_quaternion(self.yaw)

        map_to_odom = TransformStamped()
        map_to_odom.header.stamp = now.to_msg()
        map_to_odom.header.frame_id = "map"
        map_to_odom.child_frame_id = "odom"
        map_to_odom.transform.rotation.w = 1.0

        odom_to_base = TransformStamped()
        odom_to_base.header.stamp = now.to_msg()
        odom_to_base.header.frame_id = "odom"
        odom_to_base.child_frame_id = "base_link"
        odom_to_base.transform.translation.x = self.x
        odom_to_base.transform.translation.y = self.y
        odom_to_base.transform.rotation.x = qx
        odom_to_base.transform.rotation.y = qy
        odom_to_base.transform.rotation.z = qz
        odom_to_base.transform.rotation.w = qw
        self.tf_broadcaster.sendTransform([map_to_odom, odom_to_base])

        odom = Odometry()
        odom.header.stamp = now.to_msg()
        odom.header.frame_id = "odom"
        odom.child_frame_id = "base_link"
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.orientation.x = qx
        odom.pose.pose.orientation.y = qy
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw
        odom.twist.twist.linear.x = vx
        odom.twist.twist.linear.y = vy
        odom.twist.twist.angular.z = wz
        self.odom_pub.publish(odom)

        marker = Marker()
        marker.header.stamp = now.to_msg()
        marker.header.frame_id = "map"
        marker.ns = "nav2_foxglove_sim"
        marker.id = 1
        marker.type = Marker.ARROW
        marker.action = Marker.ADD
        marker.pose.position.x = self.x
        marker.pose.position.y = self.y
        marker.pose.orientation.x = qx
        marker.pose.orientation.y = qy
        marker.pose.orientation.z = qz
        marker.pose.orientation.w = qw
        marker.scale.x = 0.65
        marker.scale.y = 0.18
        marker.scale.z = 0.18
        marker.color.r = 0.05
        marker.color.g = 0.45
        marker.color.b = 1.0
        marker.color.a = 1.0
        self.marker_pub.publish(marker)

        stamped = PoseStamped()
        stamped.header.stamp = now.to_msg()
        stamped.header.frame_id = "map"
        stamped.pose = odom.pose.pose
        self.path.header.stamp = now.to_msg()
        self.path.poses.append(stamped)
        if len(self.path.poses) > 1000:
            self.path.poses = self.path.poses[-1000:]
        self.path_pub.publish(self.path)


def main():
    rclpy.init()
    node = Nav2FoxgloveSim()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
