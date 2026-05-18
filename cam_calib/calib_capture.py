#!/usr/bin/env python3
"""
相机-LiDAR 标定数据采集。

机器人保持静止时运行一次 -> 抓 1 个 sample:
  - Livox 点云 (累积数秒, livox 系)        -> livox.npy
  - RealSense 深度反投影点云 (相机光学系)  -> camera.npy
  - 彩色图 + 深度图 + 内参                  -> color.png / depth.npy / K.txt

换个机器人姿态再跑一次, 多采几个 sample。

用法 (容器内, 已 source ROS 2 + 工作区):
  python3 calib_capture.py <sample目录> [livox累积秒数=5]
例:
  python3 calib_capture.py /workspace/cam_calib/camA/s0 5
"""
import sys
import os
import time
import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, CameraInfo, PointCloud2
from sensor_msgs_py import point_cloud2 as pc2
from cv_bridge import CvBridge
import cv2

# 话题 (与 drivers.launch.py 一致)
T_INFO  = '/camera/camera/color/camera_info'
T_DEPTH = '/camera/camera/aligned_depth_to_color/image_raw'
T_COLOR = '/camera/camera/color/image_raw'
T_LIVOX = '/livox/lidar'


def livox_xyz(msg):
    """PointCloud2 -> Nx3 float32, 兼容不同 ROS2 小版本。"""
    pts = pc2.read_points(msg, field_names=('x', 'y', 'z'), skip_nans=True)
    arr = np.array(list(pts))
    if arr.size == 0:
        return np.empty((0, 3), np.float32)
    if arr.dtype.names:                       # 结构化数组
        arr = np.stack([arr['x'], arr['y'], arr['z']], axis=-1)
    return arr.reshape(-1, 3).astype(np.float32)


def main():
    if len(sys.argv) < 2:
        print(__doc__)
        sys.exit(1)
    outdir = sys.argv[1]
    accum = float(sys.argv[2]) if len(sys.argv) > 2 else 5.0
    os.makedirs(outdir, exist_ok=True)

    rclpy.init()
    node = rclpy.create_node('calib_capture')
    bridge = CvBridge()
    st = {'K': None, 'depth': None, 'color': None, 'livox': [], 'collect': False}

    def on_info(m):
        st['K'] = np.array(m.k, dtype=np.float64).reshape(3, 3)

    def on_depth(m):
        st['depth'] = bridge.imgmsg_to_cv2(m, m.encoding)

    def on_color(m):
        st['color'] = bridge.imgmsg_to_cv2(m, 'bgr8')

    def on_livox(m):
        if st['collect']:
            p = livox_xyz(m)
            if len(p):
                st['livox'].append(p)

    node.create_subscription(CameraInfo, T_INFO, on_info, 5)
    node.create_subscription(Image, T_DEPTH, on_depth, qos_profile_sensor_data)
    node.create_subscription(Image, T_COLOR, on_color, qos_profile_sensor_data)
    node.create_subscription(PointCloud2, T_LIVOX, on_livox, qos_profile_sensor_data)

    # 1. 等相机/雷达上线
    print('等待相机内参 + 深度 + 彩色 ...')
    t0 = time.time()
    while rclpy.ok() and (st['K'] is None or st['depth'] is None or st['color'] is None):
        rclpy.spin_once(node, timeout_sec=0.2)
        if time.time() - t0 > 25:
            print('!! 超时: 收不到相机数据, 检查 drivers.launch.py 是否在跑')
            return

    # 2. 累积 Livox (保持机器人静止)
    print(f'相机 OK。开始累积 Livox {accum:.0f}s —— 现在请保持机器人完全静止 ...')
    st['livox'] = []
    st['collect'] = True
    t0 = time.time()
    while rclpy.ok() and time.time() - t0 < accum:
        rclpy.spin_once(node, timeout_sec=0.1)
    st['collect'] = False

    if not st['livox']:
        print('!! 没收到 Livox 点云, 检查 /livox/lidar')
        return
    livox = np.vstack(st['livox'])

    # 3. 深度图反投影成相机系点云
    K = st['K']
    fx, fy, cx, cy = K[0, 0], K[1, 1], K[0, 2], K[1, 2]
    depth = st['depth'].astype(np.float32)
    if depth.max() > 100:          # 单位 mm -> m
        depth = depth / 1000.0
    h, w = depth.shape
    uu, vv = np.meshgrid(np.arange(w), np.arange(h))
    z = depth.reshape(-1)
    x = (uu.reshape(-1) - cx) * z / fx
    y = (vv.reshape(-1) - cy) * z / fy
    cam = np.stack([x, y, z], axis=-1)
    cam = cam[(z > 0.2) & (z < 6.0)].astype(np.float32)   # 0.2~6m 有效

    # 4. 保存
    np.save(os.path.join(outdir, 'livox.npy'), livox)
    np.save(os.path.join(outdir, 'camera.npy'), cam)
    np.save(os.path.join(outdir, 'depth.npy'), st['depth'])
    np.savetxt(os.path.join(outdir, 'K.txt'), K)
    cv2.imwrite(os.path.join(outdir, 'color.png'), st['color'])

    print(f'已保存到 {outdir}')
    print(f'  livox.npy : {len(livox):>8d} 点')
    print(f'  camera.npy: {len(cam):>8d} 点 (深度反投影)')
    print(f'  color.png / depth.npy / K.txt')
    if len(cam) < 5000 or len(livox) < 5000:
        print('  !! 点数偏少, 确认物体在视野内、距离 0.5~3m')

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
