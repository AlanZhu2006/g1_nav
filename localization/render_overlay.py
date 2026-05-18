#!/usr/bin/env python3
"""
抓一帧 /livox/lidar + 定位器位姿 /localization/pose, 把实时扫描按位姿
变换到 map 系, 和先验地图叠在一起渲染 (俯视 + 侧视) -> PNG。
用于目视判断定位对不对。

用法 (容器内): python3 render_overlay.py <地图pcd> <输出png>
"""
import sys
import math
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2 as pc2
from geometry_msgs.msg import PoseStamped


def load_pcd_xyz(path):
    raw = open(path, 'rb').read()
    i = raw.find(b'DATA ')
    j = raw.find(b'\n', i)
    H = {}
    for ln in raw[:i].decode('ascii', 'ignore').splitlines():
        t = ln.split()
        if t and not t[0].startswith('#'):
            H[t[0]] = t[1:]
    n = int(H['POINTS'][0])
    sizes = [int(x) for x in H['SIZE']]
    counts = [int(x) for x in H['COUNT']]
    ps = sum(s * c for s, c in zip(sizes, counts))
    a = np.frombuffer(raw[j + 1:j + 1 + n * ps], np.uint8).reshape(n, ps)
    return a[:, 0:12].copy().view(np.float32).reshape(n, 3).astype(np.float64)


def cloud_xyz(msg):
    a = np.array(list(pc2.read_points(msg, field_names=('x', 'y', 'z'),
                                      skip_nans=True)))
    if a.size == 0:
        return np.empty((0, 3))
    if a.dtype.names:
        a = np.stack([a['x'], a['y'], a['z']], axis=-1)
    return a.reshape(-1, 3).astype(np.float64)


def R_from_quat(x, y, z, w):
    n = math.sqrt(x * x + y * y + z * z + w * w) or 1.0
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def main():
    map_path, out_png = sys.argv[1], sys.argv[2]
    mp = load_pcd_xyz(map_path)
    if len(mp) > 400000:
        mp = mp[np.random.choice(len(mp), 400000, replace=False)]

    rclpy.init()
    node = rclpy.create_node('render_overlay')
    st = {'scan': None, 'pose': None}
    node.create_subscription(PointCloud2, '/livox/lidar',
                             lambda m: st.update(scan=cloud_xyz(m)),
                             qos_profile_sensor_data)
    node.create_subscription(PoseStamped, '/localization/pose',
                             lambda m: st.update(pose=m), 10)
    import time
    t0 = time.time()
    while rclpy.ok() and (st['scan'] is None or st['pose'] is None):
        rclpy.spin_once(node, timeout_sec=0.2)
        if time.time() - t0 > 20:
            print('超时: scan 或 pose 没收到', st['scan'] is not None,
                  st['pose'] is not None)
            return

    p = st['pose'].pose
    R = R_from_quat(p.orientation.x, p.orientation.y,
                    p.orientation.z, p.orientation.w)
    t = np.array([p.position.x, p.position.y, p.position.z])
    scan_m = st['scan'] @ R.T + t          # 扫描 -> map 系

    print(f'地图 {len(mp)} 点, 扫描 {len(scan_m)} 点, '
          f'机器人位姿 ({t[0]:.2f},{t[1]:.2f},{t[2]:.2f})')

    fwd = R[:, 0]   # 机器人前向 (x 轴) 在 map 系
    fig, ax = plt.subplots(1, 2, figsize=(22, 10))
    for k, (title, half) in enumerate([('full map', None), ('zoom +-8m', 8.0)]):
        ax[k].scatter(mp[:, 0], mp[:, 1], s=0.5, c='lightgray', label='map')
        ax[k].scatter(scan_m[:, 0], scan_m[:, 1], s=1.0, c='red', label='live lidar')
        ax[k].scatter([t[0]], [t[1]], s=260, c='blue', marker='*', label='robot')
        ax[k].annotate('', xy=(t[0] + 2 * fwd[0], t[1] + 2 * fwd[1]),
                       xytext=(t[0], t[1]),
                       arrowprops=dict(color='blue', width=2, headwidth=10))
        ax[k].set_title(f'{title}   robot=({t[0]:.2f},{t[1]:.2f})')
        ax[k].grid(True, alpha=0.4)
        ax[k].set_aspect('equal')
        ax[k].set_xlabel('X (m)')
        ax[k].set_ylabel('Y (m)')
        if half:
            ax[k].set_xlim(t[0] - half, t[0] + half)
            ax[k].set_ylim(t[1] - half, t[1] + half)
    ax[0].legend(loc='upper right')
    fig.suptitle('live lidar(red) over prior map(gray) -- aligned = localization OK')
    fig.savefig(out_png, dpi=95, bbox_inches='tight')
    print(f'已保存 {out_png}')
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
