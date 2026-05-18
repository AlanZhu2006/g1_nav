#!/usr/bin/env python3
"""
相机-LiDAR 外参标定: RealSense 深度点云 配准到 Livox 点云。
输出 T_livox_camera (相机点 -> livox 系) = 要发布的 TF livox->camera 的值。

无可用初值 -> 旋转暴力搜索: 相机↔LiDAR 的旋转约为 24 种轴对齐旋转之一,
逐个试粗 ICP, 挑 fitness 最高者作初值, 再多尺度精配。
平移用质心对齐自动给出, 不需要先验。

用法 (容器内):
  python3 calib_register.py <sample目录> [--zmax 3.0]
"""
import sys
import os
import numpy as np
import open3d as o3d
import cv2


def to_pc(pts):
    pc = o3d.geometry.PointCloud()
    pc.points = o3d.utility.Vector3dVector(np.asarray(pts, np.float64))
    return pc


def rotations_24():
    axes = [np.array(a, float) for a in
            [(1, 0, 0), (0, 1, 0), (0, 0, 1), (-1, 0, 0), (0, -1, 0), (0, 0, -1)]]
    Rs = []
    for x in axes:
        for y in axes:
            if abs(float(x @ y)) > 0.5:        # 必须垂直
                continue
            z = np.cross(x, y)
            R = np.column_stack([x, y, z])     # 相机基向量在 livox 系下的像
            if np.linalg.det(R) > 0.5:
                Rs.append(R)
    return Rs


def prep(pc, v):
    p = pc.voxel_down_sample(v)
    p.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=v * 3, max_nn=30))
    return p


def main():
    d = sys.argv[1]
    zmax = float(sys.argv[sys.argv.index('--zmax') + 1]) if '--zmax' in sys.argv else 3.0

    cam_np = np.load(os.path.join(d, 'camera.npy')).astype(np.float64)
    liv_np = np.load(os.path.join(d, 'livox.npy')).astype(np.float64)
    cam_np = cam_np[(cam_np[:, 2] > 0.3) & (cam_np[:, 2] < zmax)]

    cam = to_pc(cam_np)
    cam, _ = cam.remove_statistical_outlier(nb_neighbors=20, std_ratio=2.0)
    liv = to_pc(liv_np)
    print(f'相机近处点云 {len(cam.points)} (z<{zmax}m) | Livox {len(liv.points)}')

    c_cam = np.asarray(cam.points).mean(0)
    c_liv = np.asarray(liv.points).mean(0)

    # --- 旋转搜索: 24 个候选, 各跑一次粗 ICP ---
    cam_c = prep(cam, 0.05)
    liv_c = prep(liv, 0.05)
    p2p = o3d.pipelines.registration.TransformationEstimationPointToPoint()
    crit = o3d.pipelines.registration.ICPConvergenceCriteria(max_iteration=50)
    best = None
    for i, R in enumerate(rotations_24()):
        T0 = np.eye(4)
        T0[:3, :3] = R
        T0[:3, 3] = c_liv - R @ c_cam            # 质心对齐
        r = o3d.pipelines.registration.registration_icp(
            cam_c, liv_c, 0.30, T0, p2p, crit)
        score = r.fitness
        if best is None or score > best[0]:
            best = (score, r.inlier_rmse, r.transformation, i)
    print(f'旋转搜索: 最佳候选 #{best[3]}  fitness={best[0]:.3f}  rmse={best[1]*1000:.0f}mm')
    T = best[2]

    # --- 多尺度精配 ---
    p2l = o3d.pipelines.registration.TransformationEstimationPointToPlane()
    for v, md in [(0.04, 0.30), (0.02, 0.12), (0.01, 0.05)]:
        s, t = prep(cam, v), prep(liv, v)
        r = o3d.pipelines.registration.registration_icp(
            s, t, md, T, p2l,
            o3d.pipelines.registration.ICPConvergenceCriteria(max_iteration=80))
        T = r.transformation
        print(f'  voxel={v:.2f} maxd={md:.2f}  fitness={r.fitness:.3f}  rmse={r.inlier_rmse*1000:.1f}mm')

    np.savetxt(os.path.join(d, 'T_livox_camera.txt'), T)
    tr = T[:3, 3]
    print('\n=== T_livox_camera ===')
    print(np.array2string(T, precision=6, suppress_small=True))
    print(f'平移 = ({tr[0]:.3f},{tr[1]:.3f},{tr[2]:.3f}) m  模长 {np.linalg.norm(tr):.3f} m')
    print(f'fitness={r.fitness:.3f}  inlier_rmse={r.inlier_rmse*1000:.1f}mm')
    if np.linalg.norm(tr) > 0.4:
        print('!! 平移过大(头部两传感器应~0.1-0.2m), 配准仍失败')
    elif r.fitness > 0.6 and r.inlier_rmse < 0.04:
        print('** 配准看起来成功, 看 check.png 投影确认 **')
    else:
        print('?? 结果存疑, 看 check.png 投影判断')

    # 投影验证
    cpath = os.path.join(d, 'color.png')
    if os.path.exists(cpath):
        K = np.loadtxt(os.path.join(d, 'K.txt'))
        img = cv2.imread(cpath)
        H, W = img.shape[:2]
        Tcl = np.linalg.inv(T)
        pc = (Tcl[:3, :3] @ liv_np.T).T + Tcl[:3, 3]
        pc = pc[pc[:, 2] > 0.2]
        u = K[0, 0] * pc[:, 0] / pc[:, 2] + K[0, 2]
        v = K[1, 1] * pc[:, 1] / pc[:, 2] + K[1, 2]
        z = pc[:, 2]
        ib = (u >= 0) & (u < W) & (v >= 0) & (v < H)
        u, v, z = u[ib].astype(int), v[ib].astype(int), z[ib]
        col = cv2.applyColorMap(
            np.clip((z - 0.5) / 8 * 255, 0, 255).astype(np.uint8).reshape(-1, 1),
            cv2.COLORMAP_JET).reshape(-1, 3)
        img[v, u] = col
        cv2.imwrite(os.path.join(d, 'check.png'), img)
        print(f'投影验证图: {d}/check.png')


if __name__ == '__main__':
    main()
