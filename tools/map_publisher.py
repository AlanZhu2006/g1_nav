#!/usr/bin/env python3
"""
加载 PCD 点云地图, 发布成 latched PointCloud2 —— 供 Foxglove / RViz 显示。

支持 FAST-LIVO2 输出的 PCD (FIELDS x y z rgb, binary)。

用法 (容器内, 已 source ROS 2):
  python3 map_publisher.py <pcd路径> [frame_id=map] [topic=/map_cloud]
"""
import sys
import array
import rclpy
from rclpy.qos import QoSProfile, DurabilityPolicy, HistoryPolicy
from sensor_msgs.msg import PointCloud2, PointField

DT = {'F': {4: PointField.FLOAT32, 8: PointField.FLOAT64},
      'U': {1: PointField.UINT8, 2: PointField.UINT16, 4: PointField.UINT32},
      'I': {1: PointField.INT8, 2: PointField.INT16, 4: PointField.INT32}}


def load_pcd(path):
    raw = open(path, 'rb').read()
    i = raw.find(b'DATA ')
    j = raw.find(b'\n', i)
    header = raw[:j].decode('ascii', 'ignore')
    fmt = raw[i + 5:j].decode().strip()
    body = raw[j + 1:]
    H = {}
    for ln in header.splitlines():
        t = ln.split()
        if t and not t[0].startswith('#'):
            H[t[0]] = t[1:]
    if fmt != 'binary':
        raise RuntimeError(f'只支持 binary PCD, 这个是 "{fmt}"')
    n = int(H['POINTS'][0])
    fields, sizes, types = H['FIELDS'], [int(x) for x in H['SIZE']], H['TYPE']
    counts = [int(x) for x in H['COUNT']]
    pstep = sum(s * c for s, c in zip(sizes, counts))
    # 构造 PointField 列表
    pf, off = [], 0
    for fn, s, ty, c in zip(fields, sizes, types, counts):
        pf.append(PointField(name=fn, offset=off, datatype=DT[ty][s], count=c))
        off += s * c
    return body[:n * pstep], n, pstep, pf, fields


def main():
    if len(sys.argv) < 2:
        print(__doc__)
        sys.exit(1)
    pcd = sys.argv[1]
    frame = sys.argv[2] if len(sys.argv) > 2 else 'map'
    topic = sys.argv[3] if len(sys.argv) > 3 else '/map_cloud'

    data, n, pstep, pf, fields = load_pcd(pcd)
    print(f'PCD 已加载: {n} 点, {pstep} 字节/点, 字段 {fields}')

    rclpy.init()
    node = rclpy.create_node('map_publisher')
    qos = QoSProfile(depth=1)
    qos.durability = DurabilityPolicy.TRANSIENT_LOCAL   # latched: 后连的也能收到
    qos.history = HistoryPolicy.KEEP_LAST
    pub = node.create_publisher(PointCloud2, topic, qos)

    msg = PointCloud2()
    msg.header.frame_id = frame
    msg.height = 1
    msg.width = n
    msg.fields = pf
    msg.is_bigendian = False
    msg.point_step = pstep
    msg.row_step = pstep * n
    msg.data = array.array('B', data)
    msg.is_dense = True

    def tick():
        msg.header.stamp = node.get_clock().now().to_msg()
        pub.publish(msg)

    node.create_timer(2.0, tick)
    tick()
    print(f'发布中: {topic}  frame={frame}  ({n} 点)。Ctrl-C 停止。')
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
