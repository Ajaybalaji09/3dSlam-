"""Apply the back end's final map -> odom corrections to an odometry trajectory.

For each odometry pose (TUM, odom frame) the correction of the latest keyframe at or before that time,
T_map_odom(k) = T_map_base(k) * inv(T_odom_base(k)) from <map_dir>/poses.tum and odom_poses.tum, is
applied. The result is the loop-closed trajectory in the map frame (TUM), for eval_drift / evo.

  ros2 run pod_tools map_correct_tum <odom.tum> <map_dir> --out <map.tum>
"""
import argparse
import os

import numpy as np
from scipy.spatial.transform import Rotation as R


def load(path):
    a = np.loadtxt(path, ndmin=2)
    T = np.tile(np.eye(4), (len(a), 1, 1))
    T[:, :3, :3] = R.from_quat(a[:, 4:8]).as_matrix()
    T[:, :3, 3] = a[:, 1:4]
    return a[:, 0], T


def save(path, t, T):
    q = R.from_matrix(T[:, :3, :3]).as_quat()
    np.savetxt(path, np.column_stack([t, T[:, :3, 3], q]), fmt="%.9f " + " ".join(["%.6f"] * 7))


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("odom_tum")
    ap.add_argument("map_dir")
    ap.add_argument("--out", required=True)
    a = ap.parse_args(argv)
    t, T = load(a.odom_tum)
    tk, Tm = load(os.path.join(a.map_dir, "poses.tum"))
    _, To = load(os.path.join(a.map_dir, "odom_poses.tum"))
    C = Tm @ np.linalg.inv(To)  # T_map_odom per keyframe
    idx = np.clip(np.searchsorted(tk, t + 1e-6) - 1, 0, len(tk) - 1)
    save(a.out, t, C[idx] @ T)
    final = C[-1]
    print(f"{len(tk)} keyframes; final map->odom: t {np.round(final[:3, 3], 3)} m, "
          f"rot {np.degrees(np.linalg.norm(R.from_matrix(final[:3, :3]).as_rotvec())):.2f} deg -> {a.out}")


if __name__ == "__main__":
    main()
