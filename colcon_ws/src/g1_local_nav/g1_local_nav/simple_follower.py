#!/usr/bin/env python3
"""
第一阶段 MVP 跟随器 : /target_pose  ->  /cmd_vel  (不依赖 Nav2)

逻辑就是用户方案里的"目标在左->左转, 在右->右转, 远->前进", 用 P 控制实现。
注意相机光学系坐标约定:
    z = 前方距离 (深度)
    x = 右为正
    y = 下为正
所以:
    转向误差  ~ -x   (目标偏右 x>0 -> 需要右转 -> vyaw<0)
    前进误差  ~ z - 期望跟随距离

无目标时 (/target_found=false) 立即停。这一阶段没有避障 ——
只在空旷、可控环境用，避障留给第二阶段的 Nav2 + LiDAR。
"""
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, Twist
from std_msgs.msg import Bool


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


class SimpleFollower(Node):
    def __init__(self):
        super().__init__('simple_follower')

        self.declare_parameter('follow_distance', 1.2)   # m  期望保持距离
        self.declare_parameter('dist_deadband', 0.20)    # m  距离死区
        self.declare_parameter('k_yaw', 1.5)             # 转向 P 增益
        self.declare_parameter('k_vx', 0.6)              # 前进 P 增益
        self.declare_parameter('max_vx', 0.25)
        self.declare_parameter('max_vyaw', 0.4)
        self.declare_parameter('target_timeout', 0.7)    # s  丢目标即停

        p = self.get_parameter
        self.follow_distance = p('follow_distance').value
        self.dist_deadband = p('dist_deadband').value
        self.k_yaw = p('k_yaw').value
        self.k_vx = p('k_vx').value
        self.max_vx = p('max_vx').value
        self.max_vyaw = p('max_vyaw').value
        self.timeout = p('target_timeout').value

        self.cmd_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.create_subscription(PoseStamped, 'target_pose', self._on_target, 10)
        self.create_subscription(Bool, 'target_found', self._on_found, 10)

        self._last_target = None
        self._last_stamp = self.get_clock().now()
        self._found = False
        self.create_timer(0.1, self._tick)   # 10 Hz

    def _on_found(self, msg: Bool):
        self._found = msg.data

    def _on_target(self, msg: PoseStamped):
        self._last_target = msg.pose.position
        self._last_stamp = self.get_clock().now()

    def _tick(self):
        cmd = Twist()
        age = (self.get_clock().now() - self._last_stamp).nanoseconds * 1e-9
        if (not self._found) or self._last_target is None or age > self.timeout:
            self.cmd_pub.publish(cmd)   # 停
            return

        tx = self._last_target.x   # 右为正
        tz = self._last_target.z   # 前方距离

        # 转向: 把目标转到正前方
        cmd.angular.z = clamp(-self.k_yaw * tx, -self.max_vyaw, self.max_vyaw)

        # 前进: 维持 follow_distance
        dist_err = tz - self.follow_distance
        if abs(dist_err) > self.dist_deadband:
            cmd.linear.x = clamp(self.k_vx * dist_err, -self.max_vx, self.max_vx)
        self.cmd_pub.publish(cmd)


def main():
    rclpy.init()
    node = SimpleFollower()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
