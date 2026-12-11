"""view_pcd: open a map PCD in an Open3D window, coloured by height.

  ros2 run pod_tools view_pcd results/<bag>/lio_map_aligned.pcd
  ros2 run pod_tools view_pcd results/<bag>/lio_map_aligned.pcd --traj results/<bag>/lio_aligned.tum --no-ceiling

Mouse: left-drag rotate, right/ctrl-drag pan, wheel zoom. Keys: +/- point size, R reset view,
H full help in the terminal, Q quit.
"""
import argparse
import sys

import numpy as np
import open3d as o3d

from pod_tools.map_render import read_pcd, turbo


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("pcd")
    ap.add_argument("--traj", default="", help="TUM trajectory to draw (black line)")
    ap.add_argument("--no-ceiling", action="store_true",
                    help="hide points more than --above m over the trajectory (needs --traj)")
    ap.add_argument("--above", type=float, default=0.8)
    ap.add_argument("--voxel", type=float, default=0.0, help="extra downsampling for slow GPUs")
    a = ap.parse_args(argv if argv is not None else sys.argv[1:])

    P = read_pcd(a.pcd)
    geoms = []
    T = np.loadtxt(a.traj, ndmin=2)[:, 1:4] if a.traj else None
    if T is not None and a.no_ceiling:
        from scipy.spatial import cKDTree
        _, i = cKDTree(T[:, :2]).query(P[:, :2])
        P = P[P[:, 2] < T[i, 2] + a.above]
    zlo, zhi = np.percentile(P[:, 2], [1, 99])
    pc = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(P))
    pc.colors = o3d.utility.Vector3dVector(turbo((P[:, 2] - zlo) / max(zhi - zlo, 1e-6)) / 255.0)
    if a.voxel > 0:
        pc = pc.voxel_down_sample(a.voxel)
    geoms.append(pc)
    if T is not None:
        ls = o3d.geometry.LineSet(o3d.utility.Vector3dVector(T),
                                  o3d.utility.Vector2iVector([[k, k + 1] for k in range(len(T) - 1)]))
        ls.paint_uniform_color([0, 0, 0])
        geoms.append(ls)
    geoms.append(o3d.geometry.TriangleMesh.create_coordinate_frame(size=1.0))
    print(f"{len(pc.points)} points, colour = height {zlo:.2f}..{zhi:.2f} m. Close the window or press Q to quit.")
    o3d.visualization.draw_geometries(geoms, window_name=a.pcd, width=1400, height=900)


if __name__ == "__main__":
    main()
