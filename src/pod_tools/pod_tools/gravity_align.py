"""gravity_align: rotate FAST-LIO / FAST-LIVO2 results into a gravity-aligned frame.

FAST-LIO's world frame (camera_init) is the IMU frame at start-up. On the pod the Mid-360S is
pitched 20 deg nose-down, so trajectories and maps come out tilted by ~20 deg. This tool takes
the mean accelerometer reading over the first --still seconds of the bag (pod at rest),
finds the smallest rotation that maps it to +z (yaw unchanged), and applies it to TUM
trajectories and PCD maps.

  ros2 run pod_tools gravity_align --bag bags/X --tum results/X/lio.tum [--pcd results/X/lio_map.pcd]
  -> writes *_aligned.tum / *_aligned.pcd and prints the rotation
"""
import argparse
import sys

import numpy as np
from rosbags.highlevel import AnyReader
from rosbags.typesys import Stores, get_typestore
from pathlib import Path
from scipy.spatial.transform import Rotation as R

from pod_tools.map_render import read_pcd
from pod_tools.map_saver import write_pcd


def mean_acc(bag, topic, still):
    acc, t0 = [], None
    with AnyReader([Path(bag)], default_typestore=get_typestore(Stores.ROS2_HUMBLE)) as r:
        cons = [c for c in r.connections if c.topic == topic]
        for con, t, raw in r.messages(connections=cons):
            if t0 is None:
                t0 = t
            if (t - t0) * 1e-9 > still:
                break
            m = r.deserialize(raw, con.msgtype)
            a = m.linear_acceleration
            acc.append((a.x, a.y, a.z))
    a = np.array(acc)
    return a.mean(0), a.std(0), len(a)


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--bag", required=True)
    ap.add_argument("--imu", default="/livox/imu")
    ap.add_argument("--still", type=float, default=1.0)
    ap.add_argument("--tum", nargs="*", default=[])
    ap.add_argument("--pcd", nargs="*", default=[])
    a = ap.parse_args(argv if argv is not None else sys.argv[1:])

    g, gs, n = mean_acc(a.bag, a.imu, a.still)
    gh = g / np.linalg.norm(g)
    rot, _ = R.align_vectors([[0, 0, 1]], [gh])
    tilt = np.degrees(np.arccos(np.clip(gh[2], -1, 1)))
    print(f"IMU first {a.still:.1f} s: {n} samples, mean acc {g.round(4)} (|a|={np.linalg.norm(g):.4f}, "
          f"std {gs.round(4)}); tilt {tilt:.2f} deg; align rotvec {rot.as_rotvec().round(5)}")
    if gs.max() > 0.02:
        print("WARNING: accelerometer not still in that window, alignment may be off")

    for f in a.tum:
        d = np.loadtxt(f, ndmin=2)
        d[:, 1:4] = rot.apply(d[:, 1:4])
        d[:, 4:8] = (rot * R.from_quat(d[:, 4:8])).as_quat()
        out = f[:-4] + "_aligned.tum"
        np.savetxt(out, d, fmt=["%.9f"] + ["%.6f"] * 3 + ["%.8f"] * 4)
        print("wrote", out)
    for f in a.pcd:
        P = read_pcd(f)
        Q = np.zeros((len(P), 4), np.float32)
        Q[:, :3] = rot.apply(P)
        out = f[:-4] + "_aligned.pcd"
        write_pcd(out, Q)
        print("wrote", out)


if __name__ == "__main__":
    main()
