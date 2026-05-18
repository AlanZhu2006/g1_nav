#!/usr/bin/env python3
import rclpy, struct, sys
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, HistoryPolicy
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
rclpy.init()
node = rclpy.create_node('cap_submap')
qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, history=HistoryPolicy.KEEP_LAST)
got = {}
def cb(msg):
    pts = list(point_cloud2.read_points(msg, field_names=('x','y','z'), skip_nans=True))
    got['pts'] = pts
sub = node.create_subscription(PointCloud2, '/global_init/submap', cb, qos)
import time
t0 = time.time()
while rclpy.ok() and 'pts' not in got and time.time()-t0 < 15:
    rclpy.spin_once(node, timeout_sec=0.5)
if 'pts' in got:
    pts = got['pts']; n = len(pts)
    with open('/workspace/gi_submap.pcd','wb') as f:
        f.write(("# .PCD v0.7\nVERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\nWIDTH %d\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS %d\nDATA binary\n"%(n,n)).encode())
        for p in pts: f.write(struct.pack('<fff', float(p[0]),float(p[1]),float(p[2])))
    print('SAVED %d pts -> /workspace/gi_submap.pcd'%n)
else:
    print('NO submap msg received')
rclpy.shutdown()
