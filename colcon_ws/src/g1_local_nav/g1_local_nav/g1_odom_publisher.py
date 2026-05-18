#!/usr/bin/env python3
"""
桥接节点 ② : Unitree G1 状态 (rt/odommodestate)  ->  ROS 2 里程计

Nav2 的 local costmap / controller 需要:
    - nav_msgs/Odometry  话题
    - TF: odom -> base_link

G1 的运控板通过 DDS 话题 rt/odommodestate 发布 SportModeState,
含 position[3] / velocity[3] / yaw_speed / imu_state.quaternion。
本节点用 unitree_sdk2py 直接订阅该 DDS 话题, 转成标准 ROS 2 里程计。

注意: 这是运控里程计(腿式里程计), 会有累计漂移 —— 局部导航足够,
不要拿它当全局定位。
"""
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster

from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelSubscriber
from unitree_sdk2py.idl.unitree_go.msg.dds_ import SportModeState_


class G1OdomPublisher(Node):
    def __init__(self):
        super().__init__('g1_odom_publisher')

        self.declare_parameter('network_interface', 'eth0')
        self.declare_parameter('domain_id', 0)
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('dds_topic', 'rt/odommodestate')

        p = self.get_parameter
        self.odom_frame = p('odom_frame').value
        self.base_frame = p('base_frame').value
        iface = p('network_interface').value

        qos = QoSProfile(depth=10)
        qos.reliability = ReliabilityPolicy.RELIABLE
        self.pub = self.create_publisher(Odometry, 'odom', qos)
        self.tf = TransformBroadcaster(self)

        self.get_logger().info(f'初始化 Unitree DDS, 网卡={iface} ...')
        ChannelFactoryInitialize(p('domain_id').value, iface)
        self.sub = ChannelSubscriber(p('dds_topic').value, SportModeState_)
        self.sub.Init(self._on_state, 10)
        self.get_logger().info(f"已订阅 {p('dds_topic').value}")

    def _on_state(self, st: SportModeState_):
        now = self.get_clock().now().to_msg()

        # Unitree IMU 四元数顺序 = [w, x, y, z]; ROS = [x, y, z, w]
        q = st.imu_state.quaternion
        px, py, pz = st.position[0], st.position[1], st.position[2]
        vx, vy, vz = st.velocity[0], st.velocity[1], st.velocity[2]

        odom = Odometry()
        odom.header.stamp = now
        odom.header.frame_id = self.odom_frame
        odom.child_frame_id = self.base_frame
        odom.pose.pose.position.x = float(px)
        odom.pose.pose.position.y = float(py)
        odom.pose.pose.position.z = float(pz)
        odom.pose.pose.orientation.w = float(q[0])
        odom.pose.pose.orientation.x = float(q[1])
        odom.pose.pose.orientation.y = float(q[2])
        odom.pose.pose.orientation.z = float(q[3])
        # twist 在 child_frame(base_link) 下: G1 velocity 为机体系, 正好
        odom.twist.twist.linear.x = float(vx)
        odom.twist.twist.linear.y = float(vy)
        odom.twist.twist.linear.z = float(vz)
        odom.twist.twist.angular.z = float(st.yaw_speed)
        self.pub.publish(odom)

        t = TransformStamped()
        t.header.stamp = now
        t.header.frame_id = self.odom_frame
        t.child_frame_id = self.base_frame
        t.transform.translation.x = float(px)
        t.transform.translation.y = float(py)
        t.transform.translation.z = float(pz)
        t.transform.rotation = odom.pose.pose.orientation
        self.tf.sendTransform(t)


def main():
    rclpy.init()
    node = G1OdomPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
