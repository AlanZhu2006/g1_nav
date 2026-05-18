#!/usr/bin/env python3
"""
目标检测节点 : RealSense D435i 彩色+深度  ->  YOLOv8  ->  目标 3D 位姿

输出:
    /target_pose   geometry_msgs/PoseStamped   目标在相机光学系下的 3D 坐标
    /target_found  std_msgs/Bool               本帧是否检测到目标

依赖 realsense2_camera 已在发布 (见 drivers.launch.py):
    彩色:        ~/color/image_raw
    对齐深度:    ~/aligned_depth_to_color/image_raw
    内参:        ~/color/camera_info

避障不用相机 —— 用 Livox Mid-360 (见 nav2_local.yaml)。相机只负责"看见目标"。
"""
import numpy as np
import rclpy
from rclpy.node import Node
from message_filters import Subscriber, ApproximateTimeSynchronizer
from sensor_msgs.msg import Image, CameraInfo
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Bool
from cv_bridge import CvBridge

try:
    from ultralytics import YOLO
except ImportError:
    YOLO = None


class YoloTargetNode(Node):
    def __init__(self):
        super().__init__('yolo_target_node')

        self.declare_parameter('model', 'yolov8n.pt')
        self.declare_parameter('target_class', 'person')   # 要跟随的类别
        self.declare_parameter('conf', 0.5)
        self.declare_parameter('color_topic', '/camera/camera/color/image_raw')
        self.declare_parameter('depth_topic',
                               '/camera/camera/aligned_depth_to_color/image_raw')
        self.declare_parameter('info_topic', '/camera/camera/color/camera_info')
        self.declare_parameter('depth_unit', 0.001)        # mm -> m

        p = self.get_parameter
        self.target_class = p('target_class').value
        self.conf = p('conf').value
        self.depth_unit = p('depth_unit').value

        if YOLO is None:
            raise RuntimeError('未安装 ultralytics —— pip install ultralytics')
        self.model = YOLO(p('model').value)
        self.names = self.model.names
        self.bridge = CvBridge()
        self.K = None

        self.create_subscription(CameraInfo, p('info_topic').value,
                                 self._on_info, 5)
        color = Subscriber(self, Image, p('color_topic').value)
        depth = Subscriber(self, Image, p('depth_topic').value)
        self.sync = ApproximateTimeSynchronizer([color, depth], 10, 0.05)
        self.sync.registerCallback(self._on_frame)

        self.pose_pub = self.create_publisher(PoseStamped, 'target_pose', 10)
        self.found_pub = self.create_publisher(Bool, 'target_found', 10)
        self.get_logger().info(f'YOLO 就绪, 跟随类别="{self.target_class}"')

    def _on_info(self, msg: CameraInfo):
        self.K = np.array(msg.k).reshape(3, 3)
        self.frame_id = msg.header.frame_id

    def _on_frame(self, color_msg: Image, depth_msg: Image):
        if self.K is None:
            return
        rgb = self.bridge.imgmsg_to_cv2(color_msg, 'bgr8')
        depth = self.bridge.imgmsg_to_cv2(depth_msg, depth_msg.encoding)

        res = self.model.predict(rgb, conf=self.conf, verbose=False)[0]
        best = None  # (面积, u, v)
        for box in res.boxes:
            if self.names[int(box.cls)] != self.target_class:
                continue
            x1, y1, x2, y2 = box.xyxy[0].tolist()
            area = (x2 - x1) * (y2 - y1)
            if best is None or area > best[0]:
                best = (area, int((x1 + x2) / 2), int((y1 + y2) / 2))

        found = Bool()
        found.data = best is not None
        self.found_pub.publish(found)
        if best is None:
            return

        _, u, v = best
        # 取中心点附近深度中值, 抗噪
        win = depth[max(0, v-3):v+4, max(0, u-3):u+4].astype(np.float32)
        win = win[win > 0]
        if win.size == 0:
            return
        z = float(np.median(win)) * self.depth_unit
        # 像素 + 深度 反投影到相机光学系 3D
        fx, fy = self.K[0, 0], self.K[1, 1]
        cx, cy = self.K[0, 2], self.K[1, 2]
        x = (u - cx) * z / fx
        y = (v - cy) * z / fy

        pose = PoseStamped()
        pose.header.stamp = color_msg.header.stamp
        pose.header.frame_id = self.frame_id      # 相机光学系
        pose.pose.position.x = x
        pose.pose.position.y = y
        pose.pose.position.z = z
        pose.pose.orientation.w = 1.0
        self.pose_pub.publish(pose)


def main():
    rclpy.init()
    node = YoloTargetNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
