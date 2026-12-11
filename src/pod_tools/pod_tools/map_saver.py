"""map_saver: accumulate registered (world-frame) clouds into a voxel-filtered map PCD.

Subscribes to a PointCloud2 already in the odometry world frame (FAST-LIO: /cloud_registered,
best with publish.dense_publish_en: true) and writes a binary PCD (x y z intensity) on exit.

  ros2 run pod_tools map_saver --out map.pcd [--topic /cloud_registered] [--voxel 0.05]
"""
import argparse
import sys

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2


def cloud_to_xyzi(msg):
    offs = {f.name: f.offset for f in msg.fields}
    n = msg.width * msg.height
    buf = np.frombuffer(msg.data, dtype=np.uint8).reshape(n, msg.point_step)
    out = np.empty((n, 4), np.float32)
    for i, k in enumerate(("x", "y", "z", "intensity")):
        if k in offs:
            out[:, i] = buf[:, offs[k]:offs[k] + 4].copy().view(np.float32).ravel()
        else:
            out[:, i] = 0.0
    return out[np.isfinite(out[:, :3]).all(1)]


def voxel_filter(p, voxel):
    if len(p) == 0:
        return p
    key = np.floor(p[:, :3] / voxel).astype(np.int64)
    _, idx = np.unique(key, axis=0, return_index=True)
    return p[idx]


def write_pcd(path, p):
    p = np.ascontiguousarray(p, dtype=np.float32)
    hdr = ("# .PCD v0.7 - Point Cloud Data file format\nVERSION 0.7\nFIELDS x y z intensity\n"
           "SIZE 4 4 4 4\nTYPE F F F F\nCOUNT 1 1 1 1\n"
           f"WIDTH {len(p)}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {len(p)}\nDATA binary\n")
    with open(path, "wb") as f:
        f.write(hdr.encode())
        f.write(p.tobytes())


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    ap.add_argument("--topic", default="/cloud_registered")
    ap.add_argument("--voxel", type=float, default=0.05)
    a = ap.parse_args(rclpy.utilities.remove_ros_args(argv or sys.argv)[1:])
    rclpy.init(args=argv)
    node = Node("map_saver")
    chunks, merged = [], [np.empty((0, 4), np.float32)]
    count = [0]

    def cb(msg):
        chunks.append(voxel_filter(cloud_to_xyzi(msg), a.voxel))
        count[0] += 1
        if len(chunks) >= 20:
            merged[0] = voxel_filter(np.vstack([merged[0]] + chunks), a.voxel)
            chunks.clear()

    qos = QoSProfile(depth=50, reliability=ReliabilityPolicy.RELIABLE)
    node.create_subscription(PointCloud2, a.topic, cb, qos)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    m = voxel_filter(np.vstack([merged[0]] + chunks), a.voxel)
    write_pcd(a.out, m)
    print(f"map_saver: {count[0]} clouds -> {len(m)} points ({a.voxel} m voxels) -> {a.out}", flush=True)


if __name__ == "__main__":
    main()
