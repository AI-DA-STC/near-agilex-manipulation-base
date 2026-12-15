#!/usr/bin/env python3
"""sim_cameras.py - the two cameras pipeline 5 uses, inside LIBERO (robosuite 1.4 / MuJoCo), with their calibration.

  top    a fixed top-down RGB-D camera (pipeline 5's Orbbec on its mast): LIBERO's `birdview` camera, moved from 3 m to TOP_HEIGHT above
         the work surface and centred over the workspace. 640 x 480 like the real one.
  wrist  the hand camera `robot0_eye_in_hand` (pipeline 5's D405 on the gripper), rendered at 320 x 240 (it moves with the hand: its
         extrinsics are read at the moment of every capture).

CALIBRATION (what "calibrated" means here)
  intrinsics  from the camera's vertical field of view: fy = fx = (H/2) / tan(fovy/2), principal point at the image centre ((W-1)/2, (H-1)/2)
  extrinsics  the camera's pose in MuJoCo (cam_xpos, cam_xmat), turned from MuJoCo's camera axes (x right, y up, looks along -z) into the
              OpenCV axes pipeline 5 uses (x right, y down, looks along +z): R_cv = R_mj @ diag(1, -1, -1)
  images      MuJoCo renders bottom-up: rows are flipped so row 0 is the top (OpenCV)
  depth       the z-buffer turned into metres along the optical axis (registered to the colour image: same camera, same pixels)
  frame       everything is expressed in the ROBOT BASE frame (pipeline 5's base_link): world minus the base's position (LIBERO's Panda base
              is not rotated - checked in check_calibration)
  check       check_calibration() casts MuJoCo rays (mj_ray, independent of the renderer) through sampled pixels and compares the hit points with
              the points back-projected from the rendered depth with K, R, t: any error in fov, flips, axes, principal point or depth scale shows up
              as millimetres here.
"""
import math

import numpy as np

TOP_CAM = "birdview"
WRIST_CAM = "robot0_eye_in_hand"
TOP_W, TOP_H, TOP_FOVY = 640, 480, 55.0
TOP_HEIGHT = 0.75                       # m above the work surface (TOP_RIG = "free" only)

# TOP_RIG = "nero": the REAL rig's top camera (default since round 2)
#   extrinsics  config_snapshots/calibration/nero_eye_to_hand_calib.calib (eye-on-base, in use since 2026-10-08): topcam_link at base_link
#               (-0.37, -0.03, 0.88), pure pitch 90 deg = straight down. The Nero's workspace lies along its base's -x, LIBERO's along +x, so
#               in LIBERO's base frame (rotated 180 deg about z) the camera is at (+0.37, +0.03), 0.88 m above the work surface (the Nero's
#               base_link is at table height). Image right = +y, image down = away from the base: the same as on the rig.
#   intrinsics  the Orbbec's colour camera_info (launch/tools/grasp_report.py): fx = fy = 488.78, cx = 317.81, cy = 216.85, 640 x 480.
#               MuJoCo's fovy camera has its principal point in the middle, so a symmetric NERO_RENDER image is rendered and NERO_CROP
#               pixels cut off -> principal point (318.0, 217.0), within 0.2 px of the real one; K is computed from the render exactly.
TOP_RIG = "nero"
NERO_T_BASE = (0.37, 0.03, 0.88)
NERO_F = 488.77835083
NERO_RENDER = (643, 525)
NERO_CROP = (3, 45)
WRIST_W, WRIST_H = 320, 240


def _quat_wxyz_to_R(q):
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def intrinsics(w, h, fovy_deg):
    f = 0.5 * h / math.tan(math.radians(fovy_deg) / 2.0)
    return np.array([[f, 0.0, (w - 1) / 2.0], [0.0, f, (h - 1) / 2.0], [0.0, 0.0, 1.0]])


def base_pose(sim):
    """world -> robot base: (R_wb, p_wb) of the base in the world."""
    bid = sim.model.body_name2id("robot0_base")
    return sim.data.body_xmat[bid].reshape(3, 3).copy(), sim.data.body_xpos[bid].copy()


def to_base(sim, P_world):
    R, p = base_pose(sim)
    return (np.asarray(P_world, float).reshape(-1, 3) - p) @ R


def to_world(sim, P_base):
    R, p = base_pose(sim)
    return np.asarray(P_base, float).reshape(-1, 3) @ R.T + p


def place_top_camera(sim, surface_z, centre_xy):
    if TOP_RIG == "nero":
        return place_top_camera_nero(sim, surface_z)
    return place_top_camera_free(sim, surface_z, centre_xy)


def place_top_camera_nero(sim, surface_z):
    """the real rig's pose (see TOP_RIG) relative to LIBERO's robot base, 0.88 m above the work surface"""
    _, pb = base_pose(sim)
    cid = sim.model.camera_name2id(TOP_CAM)
    sim.model.cam_pos[cid] = np.array([pb[0] + NERO_T_BASE[0], pb[1] + NERO_T_BASE[1], surface_z + NERO_T_BASE[2]])
    sim.model.cam_quat[cid] = np.array([math.sqrt(0.5), 0.0, 0.0, math.sqrt(0.5)])
    sim.model.cam_fovy[cid] = math.degrees(2.0 * math.atan(0.5 * NERO_RENDER[1] / NERO_F))
    sim.forward()


def place_top_camera_free(sim, surface_z, centre_xy):
    """Move the `birdview` camera straight above centre_xy, TOP_HEIGHT above the surface, looking down; image right = world +y, image up = world -x
    (the robot at the top of the picture). Must be called after every env.reset() (a hard reset reloads the model)."""
    cid = sim.model.camera_name2id(TOP_CAM)
    sim.model.cam_pos[cid] = np.array([centre_xy[0], centre_xy[1], surface_z + TOP_HEIGHT])
    sim.model.cam_quat[cid] = np.array([math.sqrt(0.5), 0.0, 0.0, math.sqrt(0.5)])       # wxyz: +90 deg about z
    sim.model.cam_fovy[cid] = TOP_FOVY
    sim.forward()


def extrinsics_world(sim, cam):
    """-> (R_wc, t_wc): OpenCV camera axes in the world, camera centre in the world."""
    cid = sim.model.camera_name2id(cam)
    R_mj = sim.data.cam_xmat[cid].reshape(3, 3).copy()
    return R_mj @ np.diag([1.0, -1.0, -1.0]), sim.data.cam_xpos[cid].copy()


def depth_to_m(sim, d):
    ext = sim.model.stat.extent
    near, far = sim.model.vis.map.znear * ext, sim.model.vis.map.zfar * ext
    return near / (1.0 - d * (1.0 - near / far))


def capture(sim, cam, w, h):
    """-> dict(rgb (h,w,3) uint8 RGB, depth (h,w) float32 m, K, R (cam -> base), t (cam centre in base), cam, size)."""
    cid = sim.model.camera_name2id(cam)
    if cam == TOP_CAM and TOP_RIG == "nero":                       # the real rig's off-centre principal point: render bigger, crop
        (W, H), (ox, oy) = NERO_RENDER, NERO_CROP
        rgb, d = sim.render(camera_name=cam, width=W, height=H, depth=True)
        rgb, d = rgb[::-1][oy:oy + TOP_H, ox:ox + TOP_W].copy(), d[::-1][oy:oy + TOP_H, ox:ox + TOP_W].copy()
        K = intrinsics(W, H, float(sim.model.cam_fovy[cid]))
        K[0, 2] -= ox
        K[1, 2] -= oy
        w, h = TOP_W, TOP_H
    else:
        rgb, d = sim.render(camera_name=cam, width=w, height=h, depth=True)
        rgb, d = rgb[::-1].copy(), d[::-1].copy()
        K = intrinsics(w, h, float(sim.model.cam_fovy[cid]))
    R_wc, t_wc = extrinsics_world(sim, cam)
    R_wb, p_wb = base_pose(sim)
    return {"rgb": rgb, "depth": depth_to_m(sim, d).astype(np.float32), "K": K, "R": R_wb.T @ R_wc, "t": R_wb.T @ (t_wc - p_wb),
            "cam": cam, "size": (w, h)}


def backproject(cap, us, vs):
    """pixels -> base-frame points (all of them, no validity filter)."""
    z = cap["depth"][vs, us].astype(np.float64)
    K = cap["K"]
    pc = np.stack([(us - K[0, 2]) * z / K[0, 0], (vs - K[1, 2]) * z / K[1, 1], z], axis=1)
    return pc @ cap["R"].T + cap["t"]


def project(cap, P_base):
    q = (np.asarray(P_base, float).reshape(-1, 3) - cap["t"]) @ cap["R"]
    K = cap["K"]
    return np.stack([K[0, 0] * q[:, 0] / q[:, 2] + K[0, 2], K[1, 1] * q[:, 1] / q[:, 2] + K[1, 2]], axis=1), q[:, 2]


def check_calibration(sim, cap, n=400, seed=0, max_range=3.0):
    """Ray-cast check of one capture (see the module doc). -> dict(n, median_mm, p95_mm, max_mm, base_rotation_deg)."""
    import mujoco
    m, d = sim.model._model, sim.data._data
    rng = np.random.default_rng(seed)
    w, h = cap["size"]
    us, vs = rng.integers(0, w, n), rng.integers(0, h, n)
    P = backproject(cap, us, vs)                                    # base frame
    R_wb, p_wb = base_pose(sim)
    K = cap["K"]
    R_wc = R_wb @ cap["R"]
    c_w = R_wb @ cap["t"] + p_wb
    vis = np.array([1, 1, 1, 0, 0, 0], np.uint8)                     # robosuite: visual geoms are group 1; LIBERO's arena geoms group 0
    errs = []
    gid = np.zeros(1, np.int32)
    D = cap["depth"]
    edges = robot = 0
    for u, v, p in zip(us, vs, P):
        nb = D[max(0, v - 1):v + 2, max(0, u - 1):u + 2]
        if float(nb.max() - nb.min()) > 0.01:                       # a depth edge: one pixel spans two surfaces (not a calibration error)
            edges += 1
            continue
        ray_c = np.array([(u - K[0, 2]) / K[0, 0], (v - K[1, 2]) / K[1, 1], 1.0])
        ray_w = R_wc @ ray_c
        ray_w /= np.linalg.norm(ray_w)
        dist = mujoco.mj_ray(m, d, c_w, ray_w, vis, 1, -1, gid)
        if dist < 0 or dist > max_range or cap["depth"][v, u] > max_range:
            continue
        bname = m.body(int(m.geom_bodyid[gid[0]])).name if gid[0] >= 0 else ""
        if bname.startswith(("robot0", "gripper0", "mount0")):        # the robot's collision shapes differ from its rendered meshes
            robot += 1
            continue
        hit_b = (c_w + dist * ray_w - p_wb) @ R_wb
        errs.append(np.linalg.norm(hit_b - p))
    e = np.array(errs) * 1000.0
    rot = math.degrees(math.acos(max(-1.0, min(1.0, (np.trace(R_wb) - 1) / 2))))
    if len(e) == 0:
        return {"n": 0, "base_rotation_deg": rot}
    return {"n": int(len(e)), "edge_pixels_skipped": edges, "robot_pixels_skipped": robot, "median_mm": float(np.median(e)), "p95_mm": float(np.percentile(e, 95)),
            "max_mm": float(e.max()), "within_1mm": float((e < 1.0).mean()), "base_rotation_deg": rot}
