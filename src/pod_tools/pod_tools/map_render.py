"""map_render: quick-look images of a map PCD (no GUI, no matplotlib).

Removes ceilings (points more than --above m over the nearest trajectory pose) and draws:
  <prefix>_top.png      floor-plan view coloured by height, trajectory overlaid
  <prefix>_oblique.png  3D oblique view coloured by height

  ros2 run pod_tools map_render map.pcd --traj lio.tum --out results/x/map
"""
import argparse
import sys

import numpy as np
from PIL import Image, ImageDraw
from scipy.spatial import cKDTree


def read_pcd(path):
    with open(path, "rb") as f:
        hdr = {}
        while True:
            line = f.readline().decode("ascii", "replace").strip()
            k, _, v = line.partition(" ")
            hdr[k] = v.split()
            if k == "DATA":
                break
        data = f.read()
    fields, sizes, types = hdr["FIELDS"], list(map(int, hdr["SIZE"])), hdr["TYPE"]
    counts = list(map(int, hdr.get("COUNT", ["1"] * len(fields))))
    n = int(hdr["POINTS"][0])
    if hdr["DATA"][0] != "binary":
        raise SystemExit("only binary PCD supported")
    dt = np.dtype([(f, {("F", 4): "<f4", ("F", 8): "<f8", ("U", 1): "u1", ("U", 2): "<u2",
                        ("U", 4): "<u4", ("I", 4): "<i4", ("I", 2): "<i2", ("I", 1): "i1"}[(t, s)], (c,))
                   for f, s, t, c in zip(fields, sizes, types, counts)])
    a = np.frombuffer(data, dtype=dt, count=n)
    return np.stack([a["x"][:, 0], a["y"][:, 0], a["z"][:, 0]], 1).astype(np.float64)


def turbo(v):
    """v in [0,1] -> RGB uint8 (polynomial fit of the turbo colormap)."""
    v = np.clip(v, 0, 1)[:, None]
    c = np.array([[0.1357, 4.6154, -42.6603, 132.1311, -152.9424, 59.2864],
                  [0.0914, 2.1942, 4.8430, -14.1850, 4.2773, 2.8296],
                  [0.1067, 12.6419, -60.5820, 110.3628, -89.9031, 27.3482]])
    pw = np.hstack([v ** i for i in range(6)])
    return (np.clip(pw @ c.T, 0, 1) * 255).astype(np.uint8)


def splat(img_w, img_h, u, v, depth, col, size=1):
    """Draw points far-to-near into an RGB array."""
    img = np.full((img_h, img_w, 3), 255, np.uint8)
    o = np.argsort(-depth)
    u, v, col = u[o].astype(int), v[o].astype(int), col[o]
    for du in range(size):
        for dv in range(size):
            uu, vv = u + du, v + dv
            ok = (uu >= 0) & (uu < img_w) & (vv >= 0) & (vv < img_h)
            img[vv[ok], uu[ok]] = col[ok]
    return img


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("pcd")
    ap.add_argument("--traj", default="", help="TUM trajectory (for ceiling removal and overlay)")
    ap.add_argument("--out", required=True, help="output prefix")
    ap.add_argument("--above", type=float, default=0.8, help="drop points this far above the path")
    ap.add_argument("--px", type=int, default=1100)
    a = ap.parse_args(argv if argv is not None else sys.argv[1:])

    P = read_pcd(a.pcd)
    T = np.loadtxt(a.traj)[:, 1:4] if a.traj else None
    n0 = len(P)
    if T is not None:
        d, i = cKDTree(T[:, :2]).query(P[:, :2])
        keep = (P[:, 2] < T[i, 2] + a.above) & (d < 15.0)
        P = P[keep]
    zlo, zhi = np.percentile(P[:, 2], [1, 99])
    col = turbo((P[:, 2] - zlo) / max(zhi - zlo, 1e-6))
    print(f"{n0} points, {len(P)} after ceiling removal; colour z {zlo:.2f}..{zhi:.2f} m")

    # ---- top view
    lo, hi = P[:, :2].min(0), P[:, :2].max(0)
    m = 30
    s = (a.px - 2 * m) / max(hi - lo)
    W, H = int((hi[0] - lo[0]) * s) + 2 * m, int((hi[1] - lo[1]) * s) + 2 * m + 30
    u = m + (P[:, 0] - lo[0]) * s
    v = H - 30 - m - (P[:, 1] - lo[1]) * s
    img = Image.fromarray(splat(W, H, u, v, -P[:, 2], col, size=2))
    d = ImageDraw.Draw(img)
    if T is not None:
        d.line([(m + (x - lo[0]) * s, H - 30 - m - (y - lo[1]) * s) for x, y in T[:, :2]],
               fill=(0, 0, 0), width=2)
        x0, y0 = m + (T[0, 0] - lo[0]) * s, H - 30 - m - (T[0, 1] - lo[1]) * s
        d.ellipse([x0 - 7, y0 - 7, x0 + 7, y0 + 7], outline=(0, 160, 0), width=3)
    d.line([m, H - 15, m + 5 * s, H - 15], fill=(0, 0, 0), width=4)
    d.text((m + 5 * s + 6, H - 22), "5 m", fill=(0, 0, 0))
    d.text((m, 5), f"top view, colour = height {zlo:.1f}..{zhi:.1f} m, black = trajectory, green = start",
           fill=(0, 0, 0))
    img.save(a.out + "_top.png")

    # ---- oblique view: yaw 35 deg, pitch 50 deg down
    c = P.mean(0)
    Q = P - c
    yaw, pit = np.radians(35), np.radians(-50)  # negative: look down from above
    Rz = np.array([[np.cos(yaw), -np.sin(yaw), 0], [np.sin(yaw), np.cos(yaw), 0], [0, 0, 1]])
    Rx = np.array([[1, 0, 0], [0, np.cos(pit), -np.sin(pit)], [0, np.sin(pit), np.cos(pit)]])
    V = Q @ (Rx @ Rz).T
    lo2, hi2 = V[:, :2].min(0), V[:, :2].max(0)
    s2 = (a.px - 2 * m) / max(hi2 - lo2)
    W2, H2 = int((hi2[0] - lo2[0]) * s2) + 2 * m, int((hi2[1] - lo2[1]) * s2) + 2 * m
    img2 = splat(W2, H2, m + (V[:, 0] - lo2[0]) * s2, H2 - m - (V[:, 1] - lo2[1]) * s2, -V[:, 2], col, 2)
    Image.fromarray(img2).save(a.out + "_oblique.png")
    print("wrote", a.out + "_top.png", a.out + "_oblique.png")


if __name__ == "__main__":
    main()
