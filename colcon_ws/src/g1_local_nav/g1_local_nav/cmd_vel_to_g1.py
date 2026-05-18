#!/usr/bin/env python3
"""
桥接节点 ① : ROS 2 /cmd_vel (geometry_msgs/Twist)  ->  Unitree G1 LocoClient.Move()

Nav2 / 任何 ROS 2 导航器输出的是标准 cmd_vel；G1 不吃 cmd_vel，
它通过 unitree_sdk2py 的 LocoClient 接收 (vx, vy, vyaw) 速度指令。
本节点负责这层转换，并带一个看门狗：cmd_vel 断流就立即停。

安全要点:
  - 不会自动让机器人进入行走状态。请先用官方 App/手柄把 G1 切到
    可行走的步态(主运控/平衡站立)，本节点只发速度。
  - 速度被 max_* 参数硬性钳制。
  - 收不到 cmd_vel 超过 cmd_timeout 秒 -> 自动发 0 速度。
"""
import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist

from unitree_sdk2py.core.channel import ChannelFactoryInitialize
from unitree_sdk2py.g1.loco.g1_loco_client import LocoClient


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


class CmdVelToG1(Node):
    def __init__(self):
        super().__init__('cmd_vel_to_g1')

        # ---- 参数 ----
        self.declare_parameter('network_interface', 'eth0')   # G1 内网网卡
        self.declare_parameter('domain_id', 0)
        self.declare_parameter('max_vx', 0.30)                # m/s  前后
        self.declare_parameter('max_vy', 0.20)                # m/s  侧移
        self.declare_parameter('max_vyaw', 0.40)              # rad/s 转向
        self.declare_parameter('cmd_timeout', 0.5)            # s    看门狗
        self.declare_parameter('publish_rate', 10.0)          # Hz   下发频率
        self.declare_parameter('enable', False)               # 安全闸: 默认不动

        p = self.get_parameter
        iface = p('network_interface').value
        self.max_vx = p('max_vx').value
        self.max_vy = p('max_vy').value
        self.max_vyaw = p('max_vyaw').value
        self.cmd_timeout = p('cmd_timeout').value
        self.enable = p('enable').value
        rate = p('publish_rate').value

        # ---- 连接 G1 ----
        self.get_logger().info(f'初始化 Unitree DDS, 网卡={iface} ...')
        ChannelFactoryInitialize(p('domain_id').value, iface)
        self.client = LocoClient()
        try:
            self.client.SetTimeout(10.0)
        except Exception:
            pass
        self.client.Init()
        self.get_logger().info('G1 LocoClient 就绪')

        self._target = (0.0, 0.0, 0.0)
        self._last_cmd = self.get_clock().now()

        self.create_subscription(Twist, 'cmd_vel', self._on_cmd, 10)
        self.create_timer(1.0 / rate, self._tick)

        if not self.enable:
            self.get_logger().warn(
                'enable=false -> 只接收不下发。确认安全后用 '
                '`ros2 param set /cmd_vel_to_g1 enable true` 解锁。')

    def _on_cmd(self, msg: Twist):
        vx = clamp(msg.linear.x,  -self.max_vx,  self.max_vx)
        vy = clamp(msg.linear.y,  -self.max_vy,  self.max_vy)
        vyaw = clamp(msg.angular.z, -self.max_vyaw, self.max_vyaw)
        self._target = (vx, vy, vyaw)
        self._last_cmd = self.get_clock().now()

    def _tick(self):
        # 看门狗: cmd_vel 断流即停
        age = (self.get_clock().now() - self._last_cmd).nanoseconds * 1e-9
        if age > self.cmd_timeout:
            self._target = (0.0, 0.0, 0.0)

        self.enable = self.get_parameter('enable').value  # 支持运行时解锁
        vx, vy, vyaw = self._target
        if not self.enable:
            vx = vy = vyaw = 0.0

        try:
            # continous_move=True : 持续速度流模式, 适合 ~10Hz 重复下发
            self.client.Move(vx, vy, vyaw, True)
        except Exception as e:
            self.get_logger().error(f'Move 调用失败: {e}')

    def stop(self):
        try:
            self.client.Move(0.0, 0.0, 0.0, True)
            self.client.StopMove()
        except Exception:
            pass


def main():
    rclpy.init()
    node = CmdVelToG1()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
