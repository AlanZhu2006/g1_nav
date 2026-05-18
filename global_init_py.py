#!/usr/bin/env python3
# global_init (Python/rclpy) — 一键全局定位自举
#   /start_localization 触发 -> 累积 fast_lio /cloud_registered_1 -> FPFH+RANSAC+ICP
#   (用 open3d-python, 验证过的 global_reg.py 配方) -> 发 /initialpose
import rclpy, threading, math, time
import numpy as np
import open3d as o3d
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from std_msgs.msg import Empty, Header
from sensor_msgs.msg import PointCloud2
from geometry_msgs.msg import PoseWithCovarianceStamped
from sensor_msgs_py import point_cloud2


def prep(pcd, v):
    d = pcd.voxel_down_sample(v)
    d.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=v * 2.0, max_nn=30))
    f = o3d.pipelines.registration.compute_fpfh_feature(
        d, o3d.geometry.KDTreeSearchParamHybrid(radius=v * 5.0, max_nn=100))
    return d, f


def quat_from_R(R):
    t = R[0, 0] + R[1, 1] + R[2, 2]
    if t > 0:
        s = math.sqrt(t + 1.0) * 2
        return ((R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s,
                (R[1, 0] - R[0, 1]) / s, 0.25 * s)
    if R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2
        return (0.25 * s, (R[0, 1] + R[1, 0]) / s, (R[0, 2] + R[2, 0]) / s,
                (R[2, 1] - R[1, 2]) / s)
    if R[1, 1] > R[2, 2]:
        s = math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2
        return ((R[0, 1] + R[1, 0]) / s, 0.25 * s, (R[1, 2] + R[2, 1]) / s,
                (R[0, 2] - R[2, 0]) / s)
    s = math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2
    return ((R[0, 2] + R[2, 0]) / s, (R[1, 2] + R[2, 1]) / s, 0.25 * s,
            (R[1, 0] - R[0, 1]) / s)


def cloud_to_np(msg):
    pts = point_cloud2.read_points(msg, field_names=('x', 'y', 'z'), skip_nans=True)
    return np.array([[float(p[0]), float(p[1]), float(p[2])] for p in pts], dtype=np.float64)


class GlobalInit(Node):
    def __init__(self):
        super().__init__('global_init_node')
        self.map_path = self.declare_parameter('path_map', '').value
        self.accum_dur = float(self.declare_parameter('accum_dur', 5.0).value)
        self.voxel = float(self.declare_parameter('voxel', 0.4).value)
        self.fitness_min = float(self.declare_parameter('fitness_min', 0.3).value)

        self.get_logger().warn('global_init(py): loading map %s ...' % self.map_path)
        self.omap = o3d.io.read_point_cloud(self.map_path)
        if len(self.omap.points) == 0:
            self.get_logger().error('map load FAILED'); raise SystemExit
        self.get_logger().warn('global_init(py): map %d pts, FPFH preprocessing ...'
                               % len(self.omap.points))
        self.map_down, self.map_fpfh = prep(self.omap, self.voxel)
        self.get_logger().warn('global_init(py): map preprocessed -> %d pts. READY.'
                               % len(self.map_down.points))

        self.lock = threading.Lock()
        self.accumulating = False
        self.busy = False
        self.accum_start = 0.0
        self.submap = []

        latched = QoSProfile(depth=1)
        latched.durability = DurabilityPolicy.TRANSIENT_LOCAL
        self.pub_pose = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 1)
        self.pub_submap = self.create_publisher(PointCloud2, '/global_init/submap', latched)
        self.pub_aligned = self.create_publisher(PointCloud2, '/global_init/submap_aligned', latched)
        self.create_subscription(PointCloud2, '/cloud_registered_1', self.cloud_cb, 50)
        self.create_subscription(Empty, '/start_localization', self.trigger_cb, 1)
        self.get_logger().warn('global_init(py): waiting /start_localization')

    def trigger_cb(self, _msg):
        with self.lock:
            if self.busy:
                self.get_logger().warn('busy, ignore trigger'); return
            self.submap = []
            self.accumulating = True
            self.accum_start = time.time()
        self.get_logger().warn('====== START: walk robot for %.0fs ======' % self.accum_dur)

    def cloud_cb(self, msg):
        do_reg = False
        with self.lock:
            if not self.accumulating:
                return
            arr = cloud_to_np(msg)
            if arr.size:
                self.submap.append(arr)
            if time.time() - self.accum_start >= self.accum_dur:
                self.accumulating = False
                self.busy = True
                do_reg = True
        if do_reg:
            try:
                self.run_registration()
            finally:
                with self.lock:
                    self.busy = False

    def pub_cloud(self, pub, pts, frame):
        h = Header()
        h.stamp = self.get_clock().now().to_msg()
        h.frame_id = frame
        pub.publish(point_cloud2.create_cloud_xyz32(h, pts.tolist()))

    def run_registration(self):
        allpts = np.vstack(self.submap) if self.submap else np.zeros((0, 3))
        self.get_logger().warn('accumulated %d pts, running FPFH+RANSAC ...' % len(allpts))
        sub = o3d.geometry.PointCloud()
        sub.points = o3d.utility.Vector3dVector(allpts)
        self.pub_cloud(self.pub_submap, allpts, 'camera_init')

        sd, sf = prep(sub, self.voxel)
        self.get_logger().warn('submap down -> %d, map down -> %d'
                               % (len(sd.points), len(self.map_down.points)))
        dmax = self.voxel * 1.5
        res = o3d.pipelines.registration.registration_ransac_based_on_feature_matching(
            sd, self.map_down, sf, self.map_fpfh, True, dmax,
            o3d.pipelines.registration.TransformationEstimationPointToPoint(False), 3,
            [o3d.pipelines.registration.CorrespondenceCheckerBasedOnEdgeLength(0.9),
             o3d.pipelines.registration.CorrespondenceCheckerBasedOnDistance(dmax)],
            o3d.pipelines.registration.RANSACConvergenceCriteria(4000000, 0.999))
        self.get_logger().warn('RANSAC fitness=%.3f rmse=%.3f' % (res.fitness, res.inlier_rmse))
        icp = o3d.pipelines.registration.registration_icp(
            sd, self.map_down, self.voxel, res.transformation,
            o3d.pipelines.registration.TransformationEstimationPointToPlane())
        T = np.asarray(icp.transformation)
        self.get_logger().warn('ICP    fitness=%.3f rmse=%.3f' % (icp.fitness, icp.inlier_rmse))

        if icp.fitness < self.fitness_min:
            self.get_logger().error(
                '====== LOCALIZATION FAILED (fitness %.3f < %.2f) ====== walk more, retry'
                % (icp.fitness, self.fitness_min))
            return

        sub2 = o3d.geometry.PointCloud()
        sub2.points = o3d.utility.Vector3dVector(allpts)
        sub2.transform(T)
        self.pub_cloud(self.pub_aligned, np.asarray(sub2.points), 'map')

        R = T[:3, :3]
        qx, qy, qz, qw = quat_from_R(R)
        p = PoseWithCovarianceStamped()
        p.header.stamp = self.get_clock().now().to_msg()
        p.header.frame_id = 'map'
        p.pose.pose.position.x = float(T[0, 3])
        p.pose.pose.position.y = float(T[1, 3])
        p.pose.pose.position.z = float(T[2, 3])
        p.pose.pose.orientation.x = float(qx)
        p.pose.pose.orientation.y = float(qy)
        p.pose.pose.orientation.z = float(qz)
        p.pose.pose.orientation.w = float(qw)
        self.pub_pose.publish(p)
        yaw = math.degrees(math.atan2(R[1, 0], R[0, 0]))
        self.get_logger().warn(
            '====== LOCALIZED: x=%.2f y=%.2f z=%.2f yaw=%.1f deg -> /initialpose published ======'
            % (T[0, 3], T[1, 3], T[2, 3], yaw))


def main():
    rclpy.init()
    node = GlobalInit()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        rclpy.shutdown()


if __name__ == '__main__':
    main()
