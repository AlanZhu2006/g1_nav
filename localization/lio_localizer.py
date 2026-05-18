#!/usr/bin/env python3
"""
LIO 重定位 (松耦合): 启动时全局重定位找初始位姿, 之后陀螺预测旋转 +
点到面 ICP 跟踪, 持续广播 TF  map -> base_link。

全局重定位: 在中心点周围撒网格候选位姿, 每个跑粗 ICP, 挑 fitness 最高,
再精配 —— 不需要先验方向, 自动找到机器人在地图上的真实位置。

用法 (容器内):
  python3 lio_localizer.py <地图pcd> --reloc CX CY R   # 在(CX,CY)半径R内全局重定位
  python3 lio_localizer.py <地图pcd> --init X Y YAW     # 直接给初值, 跳过重定位
"""
import sys
import math
import time
from collections import deque
import numpy as np
from scipy.spatial import cKDTree
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2, Imu
from sensor_msgs_py import point_cloud2 as pc2
from geometry_msgs.msg import (TransformStamped, PoseWithCovarianceStamped,
                               PoseStamped)
from tf2_ros import TransformBroadcaster, StaticTransformBroadcaster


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


def voxel(pts, v):
    if len(pts) == 0:
        return pts
    k = np.floor(pts / v).astype(np.int64)
    _, idx = np.unique(k, axis=0, return_index=True)
    return pts[idx]


def cloud_xyz(msg):
    a = np.array(list(pc2.read_points(msg, field_names=('x', 'y', 'z'),
                                      skip_nans=True)))
    if a.size == 0:
        return np.empty((0, 3))
    if a.dtype.names:
        a = np.stack([a['x'], a['y'], a['z']], axis=-1)
    return a.reshape(-1, 3).astype(np.float64)


def compute_normals(pts, tree, k=12):
    _, idx = tree.query(pts, k=k, workers=-1)
    d = pts[idx] - pts[idx].mean(axis=1, keepdims=True)
    cov = np.einsum('nki,nkj->nij', d, d) / k
    _, v = np.linalg.eigh(cov)
    return v[:, :, 0]


def expmap(om):
    th = float(np.linalg.norm(om))
    if th < 1e-12:
        return np.eye(3)
    k = om / th
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + math.sin(th) * K + (1 - math.cos(th)) * (K @ K)


def yaw_T(x, y, yaw, z=0.0):
    c, s = math.cos(yaw), math.sin(yaw)
    T = np.eye(4)
    T[:3, :3] = [[c, -s, 0], [s, c, 0], [0, 0, 1]]
    T[:3, 3] = [x, y, z]
    return T


def quat_from_R(R):
    tr = R[0, 0] + R[1, 1] + R[2, 2]
    if tr > 0:
        s = math.sqrt(tr + 1.0) * 2
        w, x = 0.25 * s, (R[2, 1] - R[1, 2]) / s
        y, z = (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = math.sqrt(1 + R[0, 0] - R[1, 1] - R[2, 2]) * 2
        w, x = (R[2, 1] - R[1, 2]) / s, 0.25 * s
        y, z = (R[0, 1] + R[1, 0]) / s, (R[0, 2] + R[2, 0]) / s
    elif R[1, 1] > R[2, 2]:
        s = math.sqrt(1 + R[1, 1] - R[0, 0] - R[2, 2]) * 2
        w, x = (R[0, 2] - R[2, 0]) / s, (R[0, 1] + R[1, 0]) / s
        y, z = 0.25 * s, (R[1, 2] + R[2, 1]) / s
    else:
        s = math.sqrt(1 + R[2, 2] - R[0, 0] - R[1, 1]) * 2
        w, x = (R[1, 0] - R[0, 1]) / s, (R[0, 2] + R[2, 0]) / s
        y, z = (R[1, 2] + R[2, 1]) / s, 0.25 * s
    return x, y, z, w


def R_from_quat(x, y, z, w):
    n = math.sqrt(x * x + y * y + z * z + w * w) or 1.0
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def icp_p2pl(src, tree, mp, nrm, T0, max_dist, iters):
    T = T0.copy()
    for _ in range(iters):
        a = src @ T[:3, :3].T + T[:3, 3]
        d, idx = tree.query(a, k=1, workers=-1)
        m = d < max_dist
        if m.sum() < 60:
            break
        aa, bb, nn = a[m], mp[idx[m]], nrm[idx[m]]
        r = np.einsum('ij,ij->i', aa - bb, nn)
        J = np.concatenate([np.cross(aa, nn), nn], axis=1)
        H = J.T @ J + 1e-6 * np.eye(6)
        try:
            x = np.linalg.solve(H, -J.T @ r)
        except np.linalg.LinAlgError:
            break
        dT = np.eye(4)
        dT[:3, :3], dT[:3, 3] = expmap(x[:3]), x[3:]
        T = dT @ T
        if np.linalg.norm(x) < 1e-4:
            break
    a = src @ T[:3, :3].T + T[:3, 3]
    d, idx = tree.query(a, k=1, workers=-1)
    m = d < 0.3
    fit = float(m.mean())
    rmse = float(np.abs(np.einsum('ij,ij->i', a[m] - mp[idx[m]],
                                  nrm[idx[m]])).mean()) if m.any() else 9.9
    return T, fit, rmse


def relocalize(scan, tree, mp, nrm, cx, cy, rad):
    """全局重定位: 网格撒点 + 粗ICP挑最优 + 精配。"""
    coarse = voxel(scan, 0.30)
    fine = voxel(scan, 0.12)
    print(f'全局重定位: 中心({cx},{cy}) 半径{rad}m, 粗扫描{len(coarse)}点', flush=True)
    cand = []
    xs = np.arange(cx - rad, cx + rad + 0.01, 1.5)
    ys = np.arange(cy - rad, cy + rad + 0.01, 1.5)
    for x in xs:
        for y in ys:
            for yaw in np.arange(0, 6.28, math.pi / 4):
                T, fit, rmse = icp_p2pl(coarse, tree, mp, nrm,
                                        yaw_T(x, y, yaw), 0.8, 6)
                cand.append((fit, T))
    cand.sort(key=lambda c: c[0], reverse=True)
    print(f'  {len(cand)} 个候选, 最佳粗 fitness={cand[0][0]:.2f}, 精配前 5 ...',
          flush=True)
    best = None
    for _, T0 in cand[:5]:
        T = T0
        for md, it in [(0.5, 15), (0.2, 20), (0.1, 20)]:
            T, fit, rmse = icp_p2pl(fine, tree, mp, nrm, T, md, it)
        if best is None or fit > best[1]:
            best = (T, fit, rmse)
    T, fit, rmse = best
    print(f'  重定位结果: pos=({T[0,3]:.2f},{T[1,3]:.2f},{T[2,3]:.2f}) '
          f'fitness={fit:.2f} rmse={rmse*100:.1f}cm', flush=True)
    return T


def main():
    if len(sys.argv) < 2:
        print(__doc__)
        sys.exit(1)
    map_path = sys.argv[1]

    print(f'加载地图 {map_path} ...', flush=True)
    mp = voxel(load_pcd_xyz(map_path), 0.10)
    tree = cKDTree(mp)
    print(f'地图 {len(mp)} 点, 算法向 ...', flush=True)
    nrm = compute_normals(mp, tree)
    print('地图就绪', flush=True)

    rclpy.init()
    node = rclpy.create_node('lio_localizer')
    tfb = TransformBroadcaster(node)
    stfb = StaticTransformBroadcaster(node)
    posepub = node.create_publisher(PoseStamped, '/localization/pose', 10)
    clk = node.get_clock()
    st = {'T': np.eye(4), 'scans': deque(maxlen=6), 'imu': deque(maxlen=800),
          'last_t': None}

    def on_scan(msg):
        p = cloud_xyz(msg)
        if len(p):
            r = np.linalg.norm(p, axis=1)
            p = p[(r > 0.5) & (r < 18.0)]
            if len(p):
                st['scans'].append(p)

    def on_imu(msg):
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        w = msg.angular_velocity
        st['imu'].append((t, np.array([w.x, w.y, w.z])))

    def on_initpose(msg):
        q, p = msg.pose.pose.orientation, msg.pose.pose.position
        M = np.eye(4)
        M[:3, :3] = R_from_quat(q.x, q.y, q.z, q.w)
        M[:3, 3] = [p.x, p.y, p.z]
        st['T'] = M
        node.get_logger().info(f'/initialpose 重设 -> ({p.x:.2f},{p.y:.2f})')

    node.create_subscription(PointCloud2, '/livox/lidar', on_scan,
                             qos_profile_sensor_data)
    node.create_subscription(Imu, '/livox/imu', on_imu, qos_profile_sensor_data)
    node.create_subscription(PoseWithCovarianceStamped, '/initialpose',
                             on_initpose, 10)

    s = TransformStamped()
    s.header.stamp = clk.now().to_msg()
    s.header.frame_id, s.child_frame_id = 'base_link', 'livox_frame'
    s.transform.rotation.w = 1.0
    stfb.sendTransform(s)

    # 收集扫描
    print('收集扫描 5s ...', flush=True)
    t0 = time.time()
    while rclpy.ok() and time.time() - t0 < 5.0:
        rclpy.spin_once(node, timeout_sec=0.1)
    if not st['scans']:
        print('!! 没收到 /livox/lidar', flush=True)
        return
    scan0 = np.vstack(st['scans'])

    # 初始位姿: --init 或全局重定位
    if '--init' in sys.argv:
        k = sys.argv.index('--init')
        st['T'] = yaw_T(float(sys.argv[k + 1]), float(sys.argv[k + 2]),
                        float(sys.argv[k + 3]))
    else:
        k = sys.argv.index('--reloc')
        cx, cy, rad = (float(sys.argv[k + 1]), float(sys.argv[k + 2]),
                       float(sys.argv[k + 3]))
        st['T'] = relocalize(scan0, tree, mp, nrm, cx, cy, rad)

    def gyro_dR(t0, t1):
        rv = np.zeros(3)
        prev = None
        for (t, w) in list(st['imu']):
            if t < t0 or t > t1:
                continue
            if prev is not None:
                rv += w * (t - prev[0])
            prev = (t, w)
        return expmap(rv)

    def tick():
        if not st['scans']:
            return
        now = clk.now()
        now_s = now.nanoseconds * 1e-9
        cur = voxel(np.vstack(st['scans']), 0.12)
        if len(cur) < 200:
            return
        Tp = st['T'].copy()
        if st['last_t'] is not None:
            Tp[:3, :3] = st['T'][:3, :3] @ gyro_dR(st['last_t'], now_s)
        Tn = Tp
        for md, it in [(0.4, 10), (0.18, 14), (0.10, 14)]:
            Tn, fit, rmse = icp_p2pl(cur, tree, mp, nrm, Tn, md, it)
        if fit < 0.35:
            node.get_logger().warn(f'fitness 低 ({fit:.2f}), 保持上一位姿')
            return
        st['T'] = Tn
        st['last_t'] = now_s
        nowm = now.to_msg()
        tf = TransformStamped()
        tf.header.stamp, tf.header.frame_id, tf.child_frame_id = \
            nowm, 'map', 'base_link'
        tf.transform.translation.x = float(Tn[0, 3])
        tf.transform.translation.y = float(Tn[1, 3])
        tf.transform.translation.z = float(Tn[2, 3])
        qx, qy, qz, qw = quat_from_R(Tn[:3, :3])
        tf.transform.rotation.x, tf.transform.rotation.y = qx, qy
        tf.transform.rotation.z, tf.transform.rotation.w = qz, qw
        tfb.sendTransform(tf)
        ps = PoseStamped()
        ps.header.stamp, ps.header.frame_id = nowm, 'map'
        ps.pose.position.x = float(Tn[0, 3])
        ps.pose.position.y = float(Tn[1, 3])
        ps.pose.position.z = float(Tn[2, 3])
        ps.pose.orientation.x, ps.pose.orientation.y = qx, qy
        ps.pose.orientation.z, ps.pose.orientation.w = qz, qw
        posepub.publish(ps)
        flag = 'OK ' if fit > 0.55 else '中 '
        node.get_logger().info(
            f'[{flag}] pos=({Tn[0,3]:.2f},{Tn[1,3]:.2f},{Tn[2,3]:.2f}) '
            f'fit={fit:.2f} rmse={rmse*100:.1f}cm')

    node.create_timer(0.4, tick)
    print('LIO 定位跟踪运行中。', flush=True)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, Exception):
        pass


if __name__ == '__main__':
    main()
