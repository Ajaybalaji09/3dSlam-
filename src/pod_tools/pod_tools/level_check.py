"""level_check: Phase 2 acceptance check for the static extrinsics.

Collects a few seconds of Livox CustomMsg scans, transforms them into pod_base with the
extrinsics YAML, and finds the dominant planes with RANSAC. Reports:
  * the floor (largest roughly horizontal plane below the pod): tilt in pod_base and its
    height (expect ~0 tilt; height = -(pod height above the floor), 0 if the pod is on it)
  * walls (large roughly vertical planes): angle from vertical
  * the same floor seen in the raw livox_frame (should be tilted by ~20 deg)

Run with the pod standing still on a flat floor, with a wall in view.
  ros2 run pod_tools level_check --seconds 2
"""
import argparse
import os
import sys
import time

import numpy as np
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from scipy.spatial.transform import Rotation as R

from livox_ros_driver2.msg import CustomMsg


def entry_to_T(e):
    M = np.eye(4)
    M[:3, :3] = R.from_euler("xyz", e["rpy"]).as_matrix()
    M[:3, 3] = e["xyz"]
    return M


def load_T_pod_livox(path):
    doc = yaml.safe_load(open(path))
    sec = doc.get(doc.get("use", "cad")) or doc["cad"]
    return entry_to_T(sec["pod_base->livox_frame"])


def ransac_plane(P, thresh=0.02, iters=400, rng=np.random.default_rng(0)):
    best, best_n = None, 0
    for _ in range(iters):
        s = P[rng.choice(len(P), 3, replace=False)]
        n = np.cross(s[1] - s[0], s[2] - s[0])
        nn = np.linalg.norm(n)
        if nn < 1e-9:
            continue
        n /= nn
        d = -n @ s[0]
        inl = np.abs(P @ n + d) < thresh
        c = inl.sum()
        if c > best_n:
            best_n, best = c, inl
    Q = P[best]
    c = Q.mean(0)
    _, _, vt = np.linalg.svd(Q - c, full_matrices=False)
    n = vt[2]
    if n[2] < 0 or (abs(n[2]) < 0.5 and n @ c > 0):
        n = -n
    return n, -n @ c, best


def collect(seconds):
    rclpy.init()
    node = Node("level_check")
    pts = []

    def cb(msg):
        a = np.array([(p.x, p.y, p.z, p.reflectivity) for p in msg.points], dtype=float)
        pts.append(a)

    node.create_subscription(CustomMsg, "/livox/lidar", cb, qos_profile_sensor_data)
    t_end = time.monotonic() + seconds + 0.5
    t_timeout = time.monotonic() + seconds + 10
    while time.monotonic() < t_end or (not pts and time.monotonic() < t_timeout):
        rclpy.spin_once(node, timeout_sec=0.1)
    node.destroy_node()
    rclpy.shutdown()
    if not pts:
        sys.exit("no /livox/lidar data")
    return np.vstack(pts)


def main(argv=None):
    p = argparse.ArgumentParser()
    p.add_argument("--seconds", type=float, default=2.0)
    p.add_argument("--extrinsics", default="")
    p.add_argument("--save", default="", help="save the pod_base cloud as .npy")
    args = p.parse_args(rclpy.utilities.remove_ros_args(argv or sys.argv)[1:])
    ext = args.extrinsics or os.path.join(get_package_share_directory("pod_bringup"),
                                          "config", "sensors", "extrinsics.yaml")
    T = load_T_pod_livox(ext)
    raw = collect(args.seconds)
    Pl = raw[:, :3]
    r = np.linalg.norm(Pl, axis=1)
    Pl = Pl[(r > 0.3) & (r < 15.0)]
    Pp = Pl @ T[:3, :3].T + T[:3, 3]
    if args.save:
        np.save(args.save, Pp)
    print(f"{len(raw)} points, {len(Pp)} used (0.3-15 m)")

    rest = np.arange(len(Pp))
    found = []
    for _ in range(6):
        if len(rest) < 500:
            break
        n, d, inl = ransac_plane(Pp[rest])
        idx = rest[inl]
        if len(idx) < 300:
            break
        found.append((n, d, idx))
        rest = rest[~inl]

    floor_done = False
    for n, d, idx in found:
        tilt_from_vertical_axis = np.degrees(np.arccos(min(1.0, abs(n[2]))))
        kind = "horizontal" if tilt_from_vertical_axis < 15 else (
            "vertical" if tilt_from_vertical_axis > 75 else "slanted")
        c = Pp[idx].mean(0)
        line = (f"plane {kind:10s} pts={len(idx):6d} normal={n.round(4)} centroid={c.round(2)} ")
        if kind == "horizontal":
            line += f"tilt={tilt_from_vertical_axis:.2f} deg  height z={-d / n[2]:+.3f} m"
            if not floor_done and c[2] < 0.05:
                floor_done = True
                n_l = T[:3, :3].T @ n
                raw_tilt = np.degrees(np.arccos(abs(n_l[2])))
                line += f"   <- FLOOR (in raw livox_frame: normal {n_l.round(3)}, tilt {raw_tilt:.1f} deg)"
                roll = np.degrees(np.arctan2(n[1], n[2]))
                pitch = np.degrees(np.arctan2(-n[0], n[2]))
                line += f"\n{'':10s}floor normal as pod roll={roll:+.2f} deg pitch={pitch:+.2f} deg"
        elif kind == "vertical":
            line += f"off-vertical={90 - tilt_from_vertical_axis:.2f} deg"
        print(line)
    # Explicit floor fit: the pod is meant to stand on the floor, so its points are near z = 0.
    r = np.hypot(Pp[:, 0], Pp[:, 1])
    F = Pp[(r > 0.3) & (r < 3.0) & (np.abs(Pp[:, 2]) < 0.06)]
    if len(F) > 200:
        n, d, inl = ransac_plane(F, thresh=0.015)
        Q = F[inl]
        c = Q.mean(0)
        tilt = np.degrees(np.arccos(min(1.0, abs(n[2]))))
        roll = np.degrees(np.arctan2(n[1], n[2]))
        pitch = np.degrees(np.arctan2(-n[0], n[2]))
        res = np.median(np.abs((Q - c) @ n))
        print(f"FLOOR (|z|<6 cm, 0.3-3 m): pts={len(Q)} normal={n.round(4)} tilt={tilt:.2f} deg "
              f"(pitch {pitch:+.2f}, roll {roll:+.2f}) height={c @ n:+.3f} m resid={res*1e3:.1f} mm "
              f"-> {'PASS' if tilt < 1.0 else 'FAIL'} (< 1 deg)")
    elif not floor_done:
        print("no floor plane found near z = 0 (is the pod standing on the floor?)")


if __name__ == "__main__":
    main()
