"""eval_drift: return-to-start drift of TUM trajectories (plan section 1 / Phase 3).

For bags that start and end at the same marked spot:
  drift      = |p_end - p_start|            (m)
  drift_pct  = drift / path length * 100
  yaw_err    = heading difference end vs start (deg)
The start/end pose is averaged over the first/last --still seconds.

  ros2 run pod_tools eval_drift run1.tum [run2.tum ...] [--md results.md]
"""
import argparse
import os
import sys

import numpy as np
from scipy.spatial.transform import Rotation as R


def load(path):
    a = np.loadtxt(path, ndmin=2)
    if len(a) == 0:
        raise ValueError("empty")
    return a[:, 0], a[:, 1:4], a[:, 4:8]


def evaluate(path, still=1.0):
    t, p, q = load(path)
    s = t <= t[0] + still
    e = t >= t[-1] - still
    p0, p1 = p[s].mean(0), p[e].mean(0)
    seg = np.linalg.norm(np.diff(p, axis=0), axis=1)
    length = seg.sum()
    yaw0 = R.from_quat(q[s][-1]).as_euler("zyx", degrees=True)[0]
    yaw1 = R.from_quat(q[e][0]).as_euler("zyx", degrees=True)[0]
    dyaw = (yaw1 - yaw0 + 180) % 360 - 180
    drift = np.linalg.norm(p1 - p0)
    return {
        "file": os.path.basename(path), "duration_s": t[-1] - t[0], "length_m": length,
        "drift_m": drift, "drift_pct": 100 * drift / length if length > 0 else float("nan"),
        "dxyz": p1 - p0, "yaw_err_deg": dyaw, "max_dist_m": np.linalg.norm(p - p0, axis=1).max(),
    }


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("files", nargs="+")
    ap.add_argument("--still", type=float, default=1.0)
    ap.add_argument("--md", default="", help="append a markdown table to this file")
    a = ap.parse_args(argv if argv is not None else sys.argv[1:])
    rows = []
    hdr = "| run | duration s | path m | drift m | drift % | dz m | yaw err deg |\n|---|---|---|---|---|---|---|"
    print(hdr)
    for f in a.files:
        r = evaluate(f, a.still)
        line = (f"| {r['file']} | {r['duration_s']:.0f} | {r['length_m']:.1f} | {r['drift_m']:.3f} | "
                f"{r['drift_pct']:.2f} | {r['dxyz'][2]:+.3f} | {r['yaw_err_deg']:+.2f} |")
        rows.append(line)
        print(line)
    if a.md:
        with open(a.md, "a") as fh:
            fh.write(hdr + "\n" + "\n".join(rows) + "\n")


if __name__ == "__main__":
    main()
