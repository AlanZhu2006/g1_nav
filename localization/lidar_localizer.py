#!/usr/bin/env python3
"""
LiDAR 重定位: 实时 Livox 扫描 用 点到面 ICP (scan-to-map) 配准到
FAST-LIVO2 先验地图, 持续广播 TF  map -> base_link。

点到面 ICP: 室内全是平面结构, 点到面比点到点紧得多, 不会沿平面滑。
纯 numpy + scipy.cKDTree, 不依赖 open3d。

用法 (容器内, 已 source ROS 2):
  python3 lidar_localizer.py <地图pcd> [--init X Y YAW] [--no-tf]
初始位姿: 默认 identity; 或 --init; 或 Foxglove 发 /initialpose。
--no-tf: 只发布 /localization/pose, 不发布 map->base_link。
"""
import sys
import math
import numpy as np
from scipy.spatial import cKDTree
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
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


def filter_scan(pts):
    if len(pts) == 0:
        return pts
    r = np.linalg.norm(pts, axis=1)
    return pts[(r > 0.5) & (r < 15.0) & (pts[:, 2] > -1.8) & (pts[:, 2] < 2.5)]


def compute_normals(pts, tree, k=12):
    _, idx = tree.query(pts, k=k, workers=-1)
    nb = pts[idx]                                  # (N,k,3)
    d = nb - nb.mean(axis=1, keepdims=True)
    cov = np.einsum('nki,nkj->nij', d, d) / k
    _, v = np.linalg.eigh(cov)                     # 升序特征值
    return v[:, :, 0]                              # 最小特征值方向 = 法向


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


def yaw_from_R(R):
    return math.atan2(R[1, 0], R[0, 0])


def pose_delta(T_old, T_new):
    step = float(np.linalg.norm(T_new[:3, 3] - T_old[:3, 3]))
    yaw_step = abs(math.atan2(math.sin(yaw_from_R(T_new[:3, :3]) -
                                       yaw_from_R(T_old[:3, :3])),
                              math.cos(yaw_from_R(T_new[:3, :3]) -
                                       yaw_from_R(T_old[:3, :3]))))
    return step, yaw_step


def expmap(om):
    th = np.linalg.norm(om)
    if th < 1e-12:
        return np.eye(3)
    k = om / th
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + math.sin(th) * K + (1 - math.cos(th)) * (K @ K)


def icp_p2pl(src, tree, mp, nrm, T0, max_dist, iters):
    """点到面 ICP。返回 T(map<-livox), fitness(@0.3m), rmse(点到面)。"""
    T = T0.copy()
    for _ in range(iters):
        a = src @ T[:3, :3].T + T[:3, 3]
        d, idx = tree.query(a, k=1, workers=-1)
        m = d < max_dist
        if m.sum() < 80:
            break
        aa, bb, nn = a[m], mp[idx[m]], nrm[idx[m]]
        r = np.einsum('ij,ij->i', aa - bb, nn)         # 点到面残差
        J = np.concatenate([np.cross(aa, nn), nn], axis=1)   # (M,6)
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
    # 一致口径评估
    a = src @ T[:3, :3].T + T[:3, 3]
    d, idx = tree.query(a, k=1, workers=-1)
    m = d < 0.3
    fit = float(m.mean())
    rmse = float(np.abs(np.einsum('ij,ij->i', a[m] - mp[idx[m]],
                                  nrm[idx[m]])).mean()) if m.any() else 9.9
    return T, fit, rmse


def main():
    if len(sys.argv) < 2:
        print(__doc__)
        sys.exit(1)
    map_path = sys.argv[1]
    publish_tf = '--no-tf' not in sys.argv
    T = np.eye(4)
    if '--init' in sys.argv:
        k = sys.argv.index('--init')
        X, Y, YAW = (float(sys.argv[k + 1]), float(sys.argv[k + 2]),
                     float(sys.argv[k + 3]))
        c, s = math.cos(YAW), math.sin(YAW)
        T[:3, :3] = [[c, -s, 0], [s, c, 0], [0, 0, 1]]
        T[:3, 3] = [X, Y, 0]

    print(f'加载地图 {map_path} ...', flush=True)
    mp = voxel(load_pcd_xyz(map_path), 0.10)
    tree = cKDTree(mp)
    print(f'地图 {len(mp)} 点, 计算法向 ...', flush=True)
    nrm = compute_normals(mp, tree)
    print('法向就绪, KD-tree 就绪', flush=True)

    rclpy.init()
    node = rclpy.create_node('lidar_localizer')
    tfb = TransformBroadcaster(node)
    stfb = StaticTransformBroadcaster(node)
    posepub = node.create_publisher(PoseStamped, '/localization/pose', 10)
    st = {'T': T, 'scan': None}

    def on_scan(msg):
        p = cloud_xyz(msg)
        if len(p):
            p = filter_scan(p)
            if len(p):
                st['scan'] = p

    def on_initpose(msg):
        q, p = msg.pose.pose.orientation, msg.pose.pose.position
        M = np.eye(4)
        M[:3, :3] = R_from_quat(q.x, q.y, q.z, q.w)
        M[:3, 3] = [p.x, p.y, p.z]
        st['T'] = M
        node.get_logger().info(f'/initialpose 重设 -> ({p.x:.2f},{p.y:.2f})')

    node.create_subscription(PointCloud2, '/livox/lidar', on_scan,
                             qos_profile_sensor_data)
    node.create_subscription(PoseWithCovarianceStamped, '/initialpose',
                             on_initpose, 10)

    s = TransformStamped()
    s.header.stamp = node.get_clock().now().to_msg()
    s.header.frame_id, s.child_frame_id = 'base_link', 'livox_frame'
    s.transform.rotation.w = 1.0
    stfb.sendTransform(s)

    def tick():
        if st['scan'] is None:
            return
        # Keep only the latest scan in the LiDAR frame. Accumulating raw scans
        # while the robot is moving smears the cloud and can pull ICP into a
        # plausible but wrong corridor/wall match.
        cur = voxel(st['scan'], 0.12)
        if len(cur) < 200:
            return
        Told = st['T'].copy()
        Tn = Told.copy()
        for md, it in [(0.6, 12), (0.3, 20), (0.15, 20)]:
            Tn, fit, rmse = icp_p2pl(cur, tree, mp, nrm, Tn, md, it)
        step, yaw_step = pose_delta(Told, Tn)
        accept = fit > 0.40 and rmse < 0.15 and step < 1.20 and yaw_step < 0.80
        if accept:
            st['T'] = Tn
        else:
            Tn = Told
        now = node.get_clock().now().to_msg()
        tf = TransformStamped()
        tf.header.stamp, tf.header.frame_id, tf.child_frame_id = \
            now, 'map', 'base_link'
        tf.transform.translation.x = float(Tn[0, 3])
        tf.transform.translation.y = float(Tn[1, 3])
        tf.transform.translation.z = float(Tn[2, 3])
        qx, qy, qz, qw = quat_from_R(Tn[:3, :3])
        tf.transform.rotation.x, tf.transform.rotation.y = qx, qy
        tf.transform.rotation.z, tf.transform.rotation.w = qz, qw
        if publish_tf:
            tfb.sendTransform(tf)
        ps = PoseStamped()
        ps.header.stamp, ps.header.frame_id = now, 'map'
        ps.pose.position.x = float(Tn[0, 3])
        ps.pose.position.y = float(Tn[1, 3])
        ps.pose.position.z = float(Tn[2, 3])
        ps.pose.orientation.x, ps.pose.orientation.y = qx, qy
        ps.pose.orientation.z, ps.pose.orientation.w = qz, qw
        posepub.publish(ps)
        flag = 'OK ' if fit > 0.6 else ('中 ' if accept else 'HOLD')
        node.get_logger().info(
            f'[{flag}] pos=({Tn[0,3]:.2f},{Tn[1,3]:.2f},{Tn[2,3]:.2f}) '
            f'fitness={fit:.2f} rmse={rmse*100:.1f}cm '
            f'step={step:.2f}m yaw={math.degrees(yaw_step):.1f}deg')

    node.create_timer(0.8, tick)
    print('定位运行中 (点到面 ICP)。Ctrl-C 停止。', flush=True)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
