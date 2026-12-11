"""cad_extrinsics: build every pod extrinsic from CAD + datasheet numbers, compose them,
and print / write them in the formats needed by the URDF, FAST-LIO2 and FAST-LIVO2.

Never hand-compose rotations: change the inputs here and re-run.

Sources (see docs/progress.md, Phase 2):
  * pod CAD (base/tower/camera_bracket STEP, checked against the STLs):
      LiDAR plate: normal (0.342, 0, 0.940), hole-pattern centre (20.79, 0, 100.82) mm
      Camera bracket face: normal (0.985, 0, -0.174), rear-hole mid point (27.16, -6, 72.44) mm
  * Livox Mid-360S user manual v1.0 (2026): point cloud origin O is 47.0 mm above the
    bottom face on the body axis; hole pattern 48 x 36 mm centred on it; +X points away
    from the M12 connector; IMU at (11.0, 23.29, -44.12) mm in O-XYZ, axes aligned.
  * realsense2_description _d435.urdf.xacro: camera_link is 17.5 mm (+y) from the body
    centre, front glass 4.3 mm ahead of camera_link, body depth 25.05 mm.
    VERIFY: the two rear M3 holes are centred on the body (y and z).
  * The D435i is mounted UPSIDE DOWN (rolled 180 deg about its viewing axis), as designed:
    that puts its USB-C port on the robot's left (+Y, CAD cam_usb = 1). Confirmed 2026-12-07
    from live IR/RGB frames (image rotated 180 deg).

Usage:
  ros2 run pod_tools cad_extrinsics                      # print
  ros2 run pod_tools cad_extrinsics --write <extrinsics.yaml>
"""
import argparse
import sys

import numpy as np
import yaml
from scipy.spatial.transform import Rotation as R


def T(t_m, rpy_deg=(0, 0, 0)):
    """4x4 transform. rpy = fixed-axis x, y, z (same as URDF rpy)."""
    M = np.eye(4)
    M[:3, :3] = R.from_euler("xyz", rpy_deg, degrees=True).as_matrix()
    M[:3, 3] = t_m
    return M


def inv(M):
    Mi = np.eye(4)
    Mi[:3, :3] = M[:3, :3].T
    Mi[:3, 3] = -M[:3, :3].T @ M[:3, 3]
    return Mi


# ---------------------------------------------------------------- inputs (metres, degrees)
LIDAR_TILT_DEG = 20.0
CAM_TILT_DEG = 10.0
H_LIDAR_ORIGIN = 0.047            # Mid-360S manual: O is 47.0 mm above bottom face
P_IMU_IN_LIVOX = [0.011, 0.02329, -0.04412]   # Mid-360S manual, axes aligned with O-XYZ
D435_DEPTH = 0.02505
D435_GLASS_AHEAD_OF_LINK = 0.0043  # zero_depth_to_glass + glass_to_front
D435_LINK_Y_FROM_CENTRE = 0.0175
CAM_ROLL_DEG = 180.0               # camera mounted upside down (see header)

T_pod_lidarmount = T([0.02079, 0.0, 0.10082], (0, LIDAR_TILT_DEG, 0))
T_lidarmount_livox = T([0.0, 0.0, H_LIDAR_ORIGIN])
T_livox_imu = T(P_IMU_IN_LIVOX)
T_pod_cammount = T([0.02716, -0.006, 0.07244], (0, CAM_TILT_DEG, 0))
# camera mount frame: rear-hole mid point on the camera's rear face, x = camera forward,
# y = pod left, z = pod up (tilted 10 deg). The camera body is rolled CAM_ROLL_DEG about x
# inside it; camera_link sits D435_LINK_Y_FROM_CENTRE to the camera's own left of the centre.
T_cammount_camlink = (T([0, 0, 0], (CAM_ROLL_DEG, 0, 0))
                      @ T([D435_DEPTH - D435_GLASS_AHEAD_OF_LINK, D435_LINK_Y_FROM_CENTRE, 0.0]))
# camera_link -> optical (z fwd, x right, y down)
T_link_optical = T([0, 0, 0], (-90, 0, -90))
# D435 nominal stream offsets in camera_link (factory calibration replaces these)
T_camlink_infra1 = T([0, 0.0, 0])
T_camlink_color = T([0, 0.015, 0])


def compose():
    f = {}
    f["pod_base->lidar_mount"] = T_pod_lidarmount
    f["lidar_mount->livox_frame"] = T_lidarmount_livox
    f["livox_frame->livox_imu"] = T_livox_imu
    f["pod_base->camera_mount"] = T_pod_cammount
    f["camera_mount->camera_link"] = T_cammount_camlink
    T_pod_livox = T_pod_lidarmount @ T_lidarmount_livox
    T_pod_imu = T_pod_livox @ T_livox_imu
    T_pod_camlink = T_pod_cammount @ T_cammount_camlink
    T_pod_ir1opt = T_pod_camlink @ T_camlink_infra1 @ T_link_optical
    T_pod_coloropt = T_pod_camlink @ T_camlink_color @ T_link_optical
    f["pod_base->livox_frame"] = T_pod_livox
    f["pod_base->livox_imu"] = T_pod_imu
    f["pod_base->camera_link"] = T_pod_camlink
    f["pod_base->camera_infra1_optical_frame"] = T_pod_ir1opt
    f["pod_base->camera_color_optical_frame"] = T_pod_coloropt
    # FAST-LIO2 / FAST-LIVO2: extrinsic_T/R = LiDAR pose in the IMU frame (p_imu = R*p_l + T)
    f["imu->lidar (FAST-LIO extrinsic)"] = inv(T_livox_imu)
    # FAST-LIVO2: Rcl/Pcl map a LiDAR point into the camera optical frame (p_c = Rcl*p_l + Pcl)
    f["cam_ir1_optical<-lidar (Rcl,Pcl)"] = inv(T_pod_ir1opt) @ T_pod_livox
    f["cam_color_optical<-lidar (Rcl,Pcl)"] = inv(T_pod_coloropt) @ T_pod_livox
    return f


def to_entry(M):
    rpy = R.from_matrix(M[:3, :3]).as_euler("xyz")
    q = R.from_matrix(M[:3, :3]).as_quat()  # x y z w
    return {
        "xyz": [round(float(v), 6) for v in M[:3, 3]],
        "rpy": [round(float(v), 6) for v in rpy],
        "quat_xyzw": [round(float(v), 6) for v in q],
        "R_rowmajor": [round(float(v), 6) for v in M[:3, :3].flatten()],
    }


def sanity(f):
    ok = True
    # 1. a floor point 2 m ahead of the pod (pod flat, floor at z = 0) must be at z ~ 0
    #    when pushed through livox -> pod.
    T_pod_livox = f["pod_base->livox_frame"]
    p_pod = np.array([2.0, 0.0, 0.0, 1.0])
    p_l = inv(T_pod_livox) @ p_pod
    back = T_pod_livox @ p_l
    ok &= abs(back[2]) < 1e-9
    # 2. in the raw LiDAR frame the floor normal must be tilted by 20 deg, with +x down
    n_l = T_pod_livox[:3, :3].T @ np.array([0, 0, 1.0])
    tilt = np.degrees(np.arccos(n_l[2]))
    print(f"[sanity] floor point 2 m ahead in livox frame: {p_l[:3].round(4)} (z>0: the point is above the 20 deg nose-down LiDAR x axis)")
    print(f"[sanity] floor normal in livox frame {n_l.round(4)}: tilt {tilt:.2f} deg "
          f"(expect 20, x component negative = nose down)")
    print(f"[sanity] expected static accel in livox_imu frame [g]: {n_l.round(3)} "
          f"(measured 2026-12-07: [-0.342, 0.013, 0.940])")
    ok &= abs(tilt - LIDAR_TILT_DEG) < 1e-6 and n_l[0] < 0
    # 3. camera optical axis must point forward and 10 deg down
    z_opt = f["pod_base->camera_infra1_optical_frame"][:3, 2]
    down = np.degrees(np.arcsin(-z_opt[2]))
    print(f"[sanity] IR optical axis in pod_base {z_opt.round(4)}: {down:.2f} deg below horizon")
    ok &= z_opt[0] > 0.9 and abs(down - CAM_TILT_DEG) < 1e-6
    # 4. image orientation: optical +y is "image down". Upside-down mount -> it points up.
    y_opt = f["pod_base->camera_infra1_optical_frame"][:3, 1]
    print(f"[sanity] image-down axis in pod_base {y_opt.round(4)}: "
          f"{'points UP (camera upside down)' if y_opt[2] > 0 else 'points down (camera upright)'}")
    ok &= (y_opt[2] > 0) == (abs(CAM_ROLL_DEG) > 90)
    print("[sanity]", "PASS" if ok else "FAIL")
    return ok


def main(argv=None):
    p = argparse.ArgumentParser()
    p.add_argument("--write", default="", help="write/update the 'cad' section of this YAML")
    args = p.parse_args(argv if argv is not None else sys.argv[1:])
    f = compose()
    for k, M in f.items():
        e = to_entry(M)
        print(f"{k:40s} xyz={e['xyz']} rpy={e['rpy']}")
    print()
    imu_l = f["imu->lidar (FAST-LIO extrinsic)"]
    print("# FAST-LIO2 / FAST-LIVO2 mapping (LiDAR in IMU frame)")
    print(f"extrinsic_T: {[round(float(v), 5) for v in imu_l[:3, 3]]}")
    print(f"extrinsic_R: {[round(float(v), 6) for v in imu_l[:3, :3].flatten()]}")
    for name in ("cam_ir1_optical<-lidar (Rcl,Pcl)", "cam_color_optical<-lidar (Rcl,Pcl)"):
        M = f[name]
        print(f"# FAST-LIVO2 {name}")
        print(f"Rcl: {[round(float(v), 6) for v in M[:3, :3].flatten()]}")
        print(f"Pcl: {[round(float(v), 5) for v in M[:3, 3]]}")
    print()
    ok = sanity(f)

    if args.write:
        try:
            with open(args.write) as fh:
                doc = yaml.safe_load(fh) or {}
        except FileNotFoundError:
            doc = {}
        doc["cad"] = {k: to_entry(M) for k, M in f.items()}
        doc.setdefault("calibrated", {})
        doc.setdefault("use", "cad")
        with open(args.write, "w") as fh:
            fh.write("# Pod extrinsics. 'cad' is written by `ros2 run pod_tools cad_extrinsics --write`.\n"
                     "# Put calibration results under 'calibrated' with the same keys and set\n"
                     "# use: calibrated. Keep both so the gap to the CAD prior stays visible.\n")
            yaml.safe_dump(doc, fh, sort_keys=False, width=120)
        print(f"wrote {args.write}")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
