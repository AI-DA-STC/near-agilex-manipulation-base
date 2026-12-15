#!/usr/bin/env python3
"""p5_libero.py - PIPELINE 5 inside LIBERO: the adapter between the simulator and pipeline 5's own code.

What is pipeline 5's own code here (imported unchanged from ../pipeline5, no copy):
  GraspMolmo questions   the exact wording of core/p3_graspmolmo_node.py (grasp + place), answered by core/p3_graspmolmo_worker.py
  object mask            p5_sam2_worker.py clicked at GraspMolmo's point, the proposal picked by p5_grasp_node.choose_sam_mask
  points                 p5_grasp_node.gather_points (object + 110 px of scene around it, top camera)
  grasps                 p5_grasp_core.generate (tier 1: straight down, tilt <= 20 deg across the jaws, every check)
  place                  SAM2 at GraspMolmo's place point -> p5_grasp_node.choose_container_mask -> p5_place_core.choose_place
  release height         core/p3_mtc.py's surface rule (pads at surface + their height above the floor at the grasp + 1.5 cm), release width
                         = object + 1 cm (p3_mtc 7g)

What the adapter does (the parts that are ROS / MoveIt / the Nero on the real system):
  cameras                sim_cameras.py: the top-down RGB-D camera and the wrist camera, calibrated from the model (ray-cast checked)
  gripper                the Panda hand as pipeline 5's gripper boxes (measured from LIBERO's MJCF, PANDA_GEOM below); tcp_link <-> grip_site
  motion                 MTC's stages (pregrasp 8 cm back, straight approach, close, lift, transit, hover 6 cm, straight down, release, retreat)
                         as Cartesian waypoints for LIBERO's OSC_POSE controller (the benchmark's own controller, 20 Hz)
"""
import json
import math
import os
import re
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
P5 = os.path.join(os.path.dirname(HERE), "pipeline5")
sys.path[:0] = [HERE, P5, os.path.join(P5, "core")]
os.environ.setdefault("P5_FAST_GRASP", "1")         # pipeline 5 speed round 4: the same grasps, ~2x faster

import cv2  # noqa: E402

import p5_grasp_core as GC  # noqa: E402
import p5_gripper  # noqa: E402
import p5_place_core as PC  # noqa: E402
from p5_grasp_node import gather_points, choose_sam_mask, choose_container_mask  # noqa: E402
import sim_cameras as SC  # noqa: E402

P5_LIBERO_VERSION = "p5-libero-v1"
GRASP_PREFIX = "Point to the grasp that would accomplish the following task: "     # = core/p3_graspmolmo_node.py

# The Panda hand (LIBERO / robosuite 1.4 MJCF, measured in the grip_site frame by dev/probe2.py) in pipeline 5's gripper model.
# tcp_link here = grip_site moved TCP_BACK back along the approach (the back of the hand); +Z approach, Y = the jaw line, X = Y x Z.
TCP_BACK = 0.105
PANDA_GEOM = {
    "TIP_Z": 0.114,          # fingertips 9 mm beyond grip_site
    "FINGER_ROOT_Z": 0.074,  # the hand's underside (grip_site - 31 mm)
    "PAD_H": 0.018,          # the flat inner face near the tip (pad box 16 mm); pad middle = grip_site
    "FINGER_W_TIP": 0.016, "FINGER_W_ROOT": 0.021,
    "FINGER_T_TIP": 0.008, "FINGER_T_ROOT": 0.026,
    "BODY_Y": 0.205, "BODY_X": 0.063,
    "CAM_CX": 0.0, "CAM_CY": 0.0, "CAM_CZ": 0.0, "CAM_SX": 0.0, "CAM_SY": 0.0, "CAM_SZ": 0.0,   # the hand camera is inside the hand
    "FINGER_SEGMENTS": 6,
    "OPEN_MIN": 0.03, "OPEN_MAX": 0.08,                   # Panda: 2 x 40 mm
    "APPROACH_M": 0.08,
}
# grip_site axes -> tcp_link axes: tcp Y = site X (the jaw line), tcp Z = site Z, tcp X = -site Y
M_SITE_TO_TCP = np.array([[0.0, 1.0, 0.0], [-1.0, 0.0, 0.0], [0.0, 0.0, 1.0]])

# grasp-core settings that belong to the ROBOT (the Nero's are in p5_grasp_core.CFG): the Panda reaches farther than the Nero's 0.55 m,
# its fingers are position-controlled (1 cm opening margin instead of 2 cm: 6.6 cm cans fit the 8 cm hand)
ROBOT_CFG = {"reach_soft": 0.70, "reach_max": 0.85, "open_margin": 0.01}


def parse_instruction(text):
    """'pick up the X and place it on/in the Y' -> (X, Y) = pipeline 5's source and target prompts."""
    m = re.match(r"\s*pick up the (.+?) and place it (?:on|in|into|onto) the (.+?)\s*\.?\s*$", text.strip(), re.I)
    if not m:
        raise ValueError("not a pick-and-place instruction: %r" % text)
    return m.group(1), m.group(2)


# ------------------------------------------------------------------------------------------------ models (pipeline 5's workers)
class SpoolClient:
    """Talks to ONE running pipeline 5 worker (p3_graspmolmo_worker.py or p5_sam2_worker.py) through its spool directory, the protocol of
    core/worker_client.py; several sim processes share one worker (request ids carry the client's name)."""

    def __init__(self, spool, name):
        self.spool, self.name, self.n = spool, name, 0

    def request(self, payload, timeout=180.0):
        self.n += 1
        rid = "%s_%06d" % (self.name, self.n)
        req, res = os.path.join(self.spool, "req_%s.json" % rid), os.path.join(self.spool, "res_%s.json" % rid)
        with open(req + ".tmp", "w") as f:
            json.dump(payload, f)
        os.replace(req + ".tmp", req)
        t0 = time.time()
        while not os.path.exists(res):
            if time.time() - t0 > timeout:
                raise RuntimeError("worker in %s did not answer in %.0f s" % (self.spool, timeout))
            time.sleep(0.02)
        time.sleep(0.005)
        with open(res) as f:
            r = json.load(f)
        os.remove(res)
        return r


class Models:
    def __init__(self, spool_root, name):
        self.gm = SpoolClient(os.path.join(spool_root, "gm"), name)
        self.sam = SpoolClient(os.path.join(spool_root, "sam"), name)
        self.img_dir = os.path.join(spool_root, "img", name)
        os.makedirs(self.img_dir, exist_ok=True)

    def point(self, rgb, text):
        p = os.path.join(self.img_dir, "gm.png")
        cv2.imwrite(p, rgb[:, :, ::-1])
        r = self.gm.request({"cmd": "point", "image": p, "queries": [{"name": "q", "text": text}]})
        if not r.get("ok"):
            raise RuntimeError("GraspMolmo: %s" % r.get("error"))
        return r["results"][0]

    def segment(self, rgb, uv):
        p = os.path.join(self.img_dir, "sam.png")
        cv2.imwrite(p, rgb[:, :, ::-1])
        out = os.path.join(self.img_dir, "sam_out")
        r = self.sam.request({"cmd": "segment", "image": p, "point": [float(uv[0]), float(uv[1])], "out_dir": out})
        if not r.get("ok"):
            raise RuntimeError("SAM2: %s" % r.get("error"))
        return [cv2.imread(q, cv2.IMREAD_GRAYSCALE) for q in r["masks"]], r["scores"], r["seconds"]


# ------------------------------------------------------------------------------------------------ geometry helpers
def rotvec(R):
    """rotation matrix -> axis * angle"""
    c = max(-1.0, min(1.0, (np.trace(R) - 1.0) / 2.0))
    a = math.acos(c)
    if a < 1e-6:
        return np.zeros(3)
    if a > math.pi - 1e-4:                                           # 180 deg: axis from the diagonal
        ax = np.sqrt(np.maximum((np.diag(R) + 1.0) / 2.0, 0.0))
        i = int(np.argmax(ax))
        ax[(i + 1) % 3] = math.copysign(ax[(i + 1) % 3], R[i, (i + 1) % 3])
        ax[(i + 2) % 3] = math.copysign(ax[(i + 2) % 3], R[i, (i + 2) % 3])
        return ax / np.linalg.norm(ax) * a
    v = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]]) / (2.0 * math.sin(a))
    return v * a


def tcp_to_site(tcp, R_tcp):
    """pipeline 5's tcp_link pose (base frame) -> grip_site pose (base frame)"""
    R_site = R_tcp @ M_SITE_TO_TCP.T
    return np.asarray(tcp, float) + TCP_BACK * R_tcp[:, 2], R_site


def site_to_tcp(p_site, R_site):
    R_tcp = R_site @ M_SITE_TO_TCP
    return np.asarray(p_site, float) - TCP_BACK * R_tcp[:, 2], R_tcp


def voxel_means(P, cell=0.005):
    """pipeline 5's fusion stores each voxel's MEAN point (p5_fuse_node v2)"""
    if len(P) == 0:
        return P
    k = np.floor(P / cell).astype(np.int64)
    _, inv, cnt = np.unique(k, axis=0, return_inverse=True, return_counts=True)
    inv = inv.reshape(-1)
    S = np.zeros((len(cnt), 3))
    np.add.at(S, inv, P)
    return S / cnt[:, None]


# ------------------------------------------------------------------------------------------------ the robot (OSC_POSE)
class Arm:
    """Cartesian waypoints for LIBERO's OSC_POSE controller (delta actions, 0.05 m / 0.5 rad per unit, 20 Hz) on the grip_site."""

    def __init__(self, env, budget, recorder=None):
        self.env, self.sim = env, env.sim
        self.sid = self.sim.model.site_name2id("gripper0_grip_site")
        self.budget, self.steps, self.success_step, self.recorder = budget, 0, None, recorder
        self.grip_cmd = -1.0
        self.obs = None

    # state in the BASE frame
    def site(self):
        p = self.sim.data.site_xpos[self.sid].copy()
        R = self.sim.data.site_xmat[self.sid].reshape(3, 3).copy()
        Rb, pb = SC.base_pose(self.sim)
        return (p - pb) @ Rb, Rb.T @ R

    def width(self):
        q = self.env.env.robots[0].sim.data.qpos[self.env.env.robots[0]._ref_gripper_joint_pos_indexes]
        return float(q[0] - q[1])

    def out_of_steps(self):
        return self.steps >= self.budget

    def step(self, a):
        if self.out_of_steps():
            raise StopIteration("step budget %d used up" % self.budget)
        self.obs, r, done, info = self.env.step(a)
        self.steps += 1
        if done and self.success_step is None:
            self.success_step = self.steps
        if self.recorder is not None:
            self.recorder(self)
        return done

    def hold(self, n, grip=None):
        for _ in range(n):
            self.step(np.r_[np.zeros(6), self.grip_cmd if grip is None else grip])

    def move(self, p_tgt, R_tgt, tol=0.004, rot_tol_deg=3.0, max_steps=80, gain=1.6, vmax=1.0, settle_v=0.0015):
        """drive grip_site to (p_tgt, R_tgt) (base frame). -> (reached?, final position error m)"""
        last = None
        for _ in range(max_steps):
            p, R = self.site()
            e = p_tgt - p
            er = rotvec(R_tgt @ R.T)
            if np.linalg.norm(e) < tol and math.degrees(np.linalg.norm(er)) < rot_tol_deg:
                return True, float(np.linalg.norm(e))
            if last is not None and np.linalg.norm(p - last) < settle_v and np.linalg.norm(e) < 3 * tol:
                return True, float(np.linalg.norm(e))                       # converged as far as the controller goes
            last = p
            Rb, _ = SC.base_pose(self.sim)
            a_p = np.clip(gain * (Rb @ e) / 0.05, -vmax, vmax)
            a_r = np.clip(gain * (Rb @ er) / 0.5, -1.0, 1.0)
            self.step(np.r_[a_p, a_r, self.grip_cmd])
        p, _ = self.site()
        return False, float(np.linalg.norm(p_tgt - p))

    def line(self, p_tgt, R_tgt, step_m=0.02, tol=0.004, max_steps=80, **kw):
        """a straight line (MTC's MoveRelative stages): intermediate targets every step_m"""
        p0, _ = self.site()
        n = max(1, int(math.ceil(np.linalg.norm(p_tgt - p0) / step_m)))
        for i in range(1, n):
            self.move(p0 + (p_tgt - p0) * i / n, R_tgt, tol=max(tol, 0.012), max_steps=6, **kw)
        return self.move(p_tgt, R_tgt, tol=tol, max_steps=max_steps, **kw)

    def set_width(self, w, max_steps=25):
        """The Panda gripper's command c = finger 1's normalised target (robosuite PandaGripper: an action a moves c by -0.25 * sign(a) per
        env step, -1 opens; the width target is 0.04 * (1 + c); the fingers follow with a lag). w > 0: the narrowest command step whose
        width is >= w (1 cm steps), held until the fingers stop. w = 0: close (c -> -1, squeezing) until the fingers stop."""
        c = float(self.env.env.robots[0].gripper.current_action[0])
        if w > 0:
            c_t = min(1.0, max(-1.0, w / 0.04 - 1.0))
            if c_t >= c:                                                  # open: smallest k with c + 0.25 k >= c_t
                k, s_ = int(math.ceil((c_t - c) / 0.25 - 1e-9)), -1.0
            else:                                                         # close a little: largest k with c - 0.25 k >= c_t
                k, s_ = int(math.floor((c - c_t) / 0.25 + 1e-9)), 1.0
            for _ in range(max(0, k)):
                self.step(np.r_[np.zeros(6), s_])
            self.grip_cmd = 0.0
        else:
            self.grip_cmd = 1.0
        prev = None
        for i in range(max_steps):
            self.step(np.r_[np.zeros(6), self.grip_cmd])
            wn = self.width()
            if prev is not None and abs(wn - prev) < 3e-4 and i >= 3:
                break
            prev = wn
        return self.width()


def lowest_clear_site_z(P, xy, R_tcp, open_w, z_lo, z_hi, obj_r, hang, margin=0.01, step=0.005, obj_xy=None):
    """MoveIt's collision check at the release, from the top camera (its points block everything below them - pipeline 5's 'columns'):
    the lowest grip_site height in [z_lo, z_hi] where the hand (pipeline 5's gripper boxes, at the release opening) and the held object
    (a disc of radius obj_r hanging `hang` below the pads) are clear of every point. -> (z, blocked at z_lo?)"""
    boxes = list(p5_gripper.boxes(PANDA_GEOM, open_w).values())
    d = P[:, :2] - np.asarray(xy)[None]
    near = np.hypot(d[:, 0], d[:, 1]) < 0.20
    Q, dq = P[near], d[near]
    qx, qy = dq @ R_tcp[:2, 0] / max(1e-9, np.linalg.norm(R_tcp[:2, 0]) ** 2), dq @ R_tcp[:2, 1] / max(1e-9, np.linalg.norm(R_tcp[:2, 1]) ** 2)
    do = Q[:, :2] - np.asarray(xy if obj_xy is None else obj_xy)[None]
    in_obj = np.hypot(do[:, 0], do[:, 1]) <= obj_r + margin
    # per box: the points under its footprint; a box at site height z has its underside at z - TCP_BACK + hi_z (tcp +Z points down)
    cols = []
    for lo, hi in boxes:
        m = (qx >= lo[0] - margin) & (qx <= hi[0] + margin) & (qy >= lo[1] - margin) & (qy <= hi[1] + margin)
        cols.append((Q[m, 2].max() if m.any() else -np.inf, hi[2]))
    obj_top = Q[in_obj, 2].max() if in_obj.any() else -np.inf
    lowest_clear_site_z.last = {"obj_top": float(obj_top), "obj_r": float(obj_r), "hang": float(hang),
                                "boxes": {n: [float(t), float(h)] for n, (t, h) in zip(p5_gripper.boxes(PANDA_GEOM, open_w).keys(), cols)}}
    z = z_lo
    while z <= z_hi + 1e-9:
        tcp_z = z + TCP_BACK                                          # tcp_link is TCP_BACK above grip_site (straight down)
        ok = all(top < tcp_z - hz - margin for top, hz in cols) and obj_top < z - hang - margin
        if ok:
            return z, z > z_lo + 1e-9
        z += step
    return z_hi, True


# ------------------------------------------------------------------------------------------------ the episode
class P5Agent:
    def __init__(self, models, log=print, cfg=None):
        self.models, self.log = models, log
        self.cfg = dict(cfg or {})

    def perceive(self, arm, surface_z_world):
        """wrist look at the start pose, then the arm out of the top camera's view (pipeline 5's 'initial' pose), then the top look."""
        sim = arm.sim
        wrist = SC.capture(sim, SC.WRIST_CAM, SC.WRIST_W, SC.WRIST_H)
        p, R = arm.site()
        Rb, pb = SC.base_pose(sim)
        surf_b = surface_z_world - pb[2]
        look = np.array([self.cfg.get("look_x", 0.12), 0.0, surf_b + self.cfg.get("look_h", 0.50)])
        arm.move(look, R, tol=0.02, max_steps=40)
        top = SC.capture(sim, SC.TOP_CAM, SC.TOP_W, SC.TOP_H)
        return top, wrist, surf_b

    def fused_cloud(self, top, wrist, wrist_site):
        """both cameras -> voxel means (base frame), the hand itself removed from the wrist view (pipeline 5's P5_GRIPPER_FILTER)."""
        h, w = wrist["depth"].shape
        vs, us = np.mgrid[0:h:2, 0:w:2]
        us, vs = us.ravel(), vs.ravel()
        ok = (wrist["depth"][vs, us] > 0.05) & (wrist["depth"][vs, us] < 1.2)
        Pw = SC.backproject(wrist, us[ok], vs[ok])
        tcp, Rt = site_to_tcp(*wrist_site)
        q = (Pw - tcp) @ Rt
        hand = np.zeros(len(q), bool)
        for lo, hi in p5_gripper.boxes(PANDA_GEOM, 0.08).values():
            hand |= np.all((q >= np.array(lo) - 0.015) & (q <= np.array(hi) + 0.015), axis=1)
        Pw = Pw[~hand]
        h, w = top["depth"].shape
        vs, us = np.mgrid[0:h:2, 0:w:2]
        Pt = SC.backproject(top, us.ravel(), vs.ravel())
        return voxel_means(np.vstack([Pw, Pt]))

    def run(self, env, instruction, surface_z_world, budget, recorder=None, rep=None):
        rep = {} if rep is None else rep
        rep.update(version=P5_LIBERO_VERSION, grasp_core=GC.P5_GRASP_CORE_VERSION, place_core=PC.P5_PLACE_CORE_VERSION)
        arm = Arm(env, budget, recorder)
        self.arm = arm
        try:
            self._run(arm, instruction, surface_z_world, rep)
        except StopIteration as e:
            rep.setdefault("stage", "budget")
            rep["why"] = str(e)
        rep["steps"], rep["success_step"] = arm.steps, arm.success_step
        return rep

    def _run(self, arm, instruction, surface_z_world, rep):
        t0 = time.time()
        src, tgt = parse_instruction(instruction)
        rep.update(source_prompt=src, target_prompt=tgt)
        arm.hold(10, grip=-1.0)                                              # LIBERO's settle steps (objects drop onto the table)
        wrist_site = arm.site()
        top, wrist, table_z = self.perceive(arm, surface_z_world)
        self.top = top
        rep["table_z"] = table_z
        rep["calib_top"] = SC.check_calibration(arm.sim, top, n=100)
        rep["calib_wrist"] = SC.check_calibration(arm.sim, wrist, n=100)
        rgb, depth = top["rgb"], top["depth"]

        # --- GraspMolmo: the grasp point (pipeline 5's exact question)
        g = self.models.point(rgb, "%spick up the %s" % (GRASP_PREFIX, src))
        rep["gm_grasp"] = {k: g.get(k) for k in ("uv", "answer", "seconds")}
        self.gm_uv = g["uv"]
        if g["uv"] is None:
            rep.update(stage="graspmolmo", why="no grasp point")
            return
        uv = g["uv"]
        u, v = int(round(uv[0])), int(round(uv[1]))
        gpoint = SC.backproject(top, np.array([min(max(u, 0), SC.TOP_W - 1)]), np.array([min(max(v, 0), SC.TOP_H - 1)]))[0]

        # --- SAM2 at the point -> the whole object (pipeline 5's choice of proposal)
        masks, scores, _ = self.models.segment(rgb, uv)
        i, note = choose_sam_mask(masks, scores, uv)
        rep["mask_note"] = note
        if i is None:
            rep.update(stage="mask", why=note)
            return
        mask = masks[i]
        self.mask = mask
        obj, scene = gather_points(mask, depth, top["K"], top["R"], top["t"], uv)
        fused = self.fused_cloud(top, wrist, wrist_site)

        # --- grasps (pipeline 5's generator, Panda hand)
        cfg = dict(ROBOT_CFG, **self.cfg.get("grasp_cfg", {}))
        res = GC.generate(obj, scene, fused, gpoint, table_z, None, cfg=cfg, geom=PANDA_GEOM)
        self.res = res
        rep["grasp_summary"] = GC.summary(res, n=8)
        true_floor = res["info"].get("floor_z", table_z)
        rect0 = res["info"].get("object_rect") or {}
        obj_c = np.array([rect0.get("cx", float(np.mean(obj[:, 0]))), rect0.get("cy", float(np.mean(obj[:, 1])))])
        obj_r = 0.5 * math.hypot(rect0.get("lx", 0.05), rect0.get("ly", 0.05))
        if self.cfg.get("rim_grasp", False) and "info" in res and res["info"].get("height"):   # round 2: hollow -> the rim, always
            # (round 1: only when too wide - but GraspMolmo points AT the rim, and the width through its point is a ~60 mm chord of the
            # bowl, which 'fits': the jaws closed tangentially on the round wall and slid off)
            rr = rim_grasp(obj, scene, fused, gpoint, table_z, cfg, res, band=float(self.cfg.get("rim_band", 0.02)))
            rep["rim"] = rr["note"]
            if rr.get("res") is not None:
                res = rr["res"]
                self.res = res
                rep["grasp_summary"] = ["RIM GRASP (extension): " + rr["note"]] + GC.summary(res, n=8)
        if not res["ok"]:
            rep.update(stage="grasp", why=res["why"])
            return
        G = res["selected"][0]
        open_w = float(G["open"])
        jaw = float(G["jaw_deg"])
        floor_g = float(true_floor) if rep.get("rim") else float(res["info"]["floor_z"])   # a rim grasp: the bowl's real bottom
        rep["grasp"] = {"tcp": G["tcp"].tolist(), "jaw_deg": jaw, "tilt_deg": G["tilt_deg"], "open": open_w, "width": G["width"],
                        "floor_z": floor_g, "height": res["info"]["height"]}

        # --- GraspMolmo: the place point; SAM2 container; place core
        pq = self.models.point(rgb, "Point to the center of the %s." % tgt)
        rep["gm_place"] = {k: pq.get(k) for k in ("uv", "answer", "seconds")}
        if pq["uv"] is None:
            rep.update(stage="graspmolmo_place", why="no place point")
            return
        puv = pq["uv"]
        cm, cnote = None, "SAM2 off"
        pm, ps, _ = self.models.segment(rgb, puv)
        j, cnote = choose_container_mask(pm, ps, puv)
        cm = pm[j] if j is not None else None
        self.cmask = cm
        pcfg = dict({"release_tip": float(G["tip_mm"]) / 1000.0 + float(self.cfg.get("release_gap", 0.015))}, **self.cfg.get("place_cfg", {}))
        pr = PC.choose_place(depth, top["K"], top["R"], top["t"], puv, cm, PANDA_GEOM, open_w, jaw, cfg=pcfg)
        rep["place"] = {k: v for k, v in pr.items() if k in ("ok", "uv", "xyz", "shift_m", "jaw_deg", "hits", "floor_z", "why", "container")}
        rep["container_note"] = cnote
        self.place = pr
        if pr.get("xyz") is None:
            rep.update(stage="place", why=pr.get("why"))
            return
        if not pr.get("ok") and pr.get("xyz0") is not None and self.cfg.get("place_fallback", "molmo") == "molmo":
            pr = dict(pr, xyz=pr["xyz0"], uv=list(puv))                 # no spot fits the hand deep in the container: GraspMolmo's point,
            rep["place"]["fallback"] = "GraspMolmo's point (the release height search keeps the hand clear)"   # released higher
        rep["plan_seconds"] = round(time.time() - t0, 2)

        # --- MTC's stages as Cartesian waypoints
        tcp, R_tcp = np.asarray(G["tcp"]), np.asarray(G["R"])
        p_now, R_now = arm.site()
        flip = R_tcp @ np.diag([-1.0, -1.0, 1.0])                        # the symmetric hand: the orientation closer to the current one
        if np.linalg.norm(rotvec(flip @ M_SITE_TO_TCP.T @ R_now.T)) < np.linalg.norm(rotvec(R_tcp @ M_SITE_TO_TCP.T @ R_now.T)):
            R_tcp = flip
        p_g, R_g = tcp_to_site(tcp, R_tcp)
        z_ax = R_tcp[:, 2]
        p_pre = p_g - PANDA_GEOM["APPROACH_M"] * z_ax
        rep["stage"] = "pregrasp"
        arm.set_width(min(PANDA_GEOM["OPEN_MAX"], open_w + 0.004))
        hover = p_pre.copy()
        hover[2] = max(hover[2], p_now[2])
        arm.move(hover, R_g, tol=0.01, max_steps=60)                          # above the pregrasp, turned
        ok, e = arm.move(p_pre, R_g, tol=0.005, max_steps=50)
        rep["stage"] = "approach"
        ok, e = arm.line(p_g, R_g, step_m=0.015, tol=0.003, max_steps=40)
        rep["approach_err_mm"] = round(1000 * e, 1)
        rep["stage"] = "close"
        w_closed = arm.set_width(0.0)
        rep["closed_width_mm"] = round(1000 * w_closed, 1)
        # lift (MTC: 5-10 cm straight up)
        rep["stage"] = "lift"
        p_lift = p_g + np.array([0, 0, 0.10])
        arm.line(p_lift, R_g, step_m=0.02, tol=0.01, max_steps=40)
        held = arm.width() > 0.004
        rep["held_after_lift"] = bool(held)
        rep["width_after_lift_mm"] = round(1000 * arm.width(), 1)

        # release height (p3_mtc surface rule) and the transit height (over everything the top camera sees on the way)
        place_xyz = np.asarray(pr["xyz"], float)
        surface = float(pr.get("floor_z", place_xyz[2])) if pr.get("ok") else float(place_xyz[2])
        pad_above_floor = p_g[2] - floor_g                                    # pads = grip_site
        z_rel = surface + pad_above_floor + float(self.cfg.get("release_gap", 0.015))
        hang = pad_above_floor                                                 # the object's bottom hangs this far below the pads
        h, w = depth.shape
        vv, uu = np.mgrid[0:h:3, 0:w:3]
        P = SC.backproject(top, uu.ravel(), vv.ravel())
        a, b = p_lift[:2], place_xyz[:2]
        ab = b - a
        t_ = np.clip(((P[:, :2] - a) @ ab) / max(1e-9, ab @ ab), 0, 1)
        dseg = np.linalg.norm(P[:, :2] - (a + t_[:, None] * ab), axis=1)
        obj_xy = CellOrNone(obj)
        corridor = P[(dseg < 0.10) & ~obj_xy(P)]
        top_on_path = float(np.percentile(corridor[:, 2], 99.5)) if len(corridor) else table_z
        z_transit = max(p_lift[2], top_on_path + hang + 0.05, z_rel + 0.06)
        rep["transit"] = {"z_transit": z_transit, "top_on_path": top_on_path, "z_release": z_rel}
        R_tcp_rel = GC.jaw_frame(math.atan2(R_tcp[1, 1], R_tcp[0, 1]), 0.0)     # straight down, the grasp's yaw (P2_PLACE_YAW=grasp)
        _, R_rel = tcp_to_site(np.zeros(3), R_tcp_rel)
        # p3_mtc v9 (P5_STACK): the place solves for the OBJECT - its middle (seen from above at the grasp) goes to the place point;
        # the yaw is kept, so the hand's site is offset by the same vector as at the grasp (a rim grasp: ~ the bowl's radius)
        off = obj_c - p_g[:2]
        rep["object_offset_mm"] = [round(1000 * float(v), 1) for v in off]
        place_xyz = place_xyz.copy()
        place_xyz[:2] = place_xyz[:2] - off
        rel_open = min(open_w, G["width"] + 0.01) + 0.01
        z_clear, raised = lowest_clear_site_z(P, place_xyz[:2], R_tcp_rel, rel_open, z_rel, z_transit, obj_r, hang, obj_xy=place_xyz[:2] + off)
        rep["release_check"] = getattr(lowest_clear_site_z, "last", None)
        rep["transit"].update(z_release_clear=z_clear, release_raised_mm=round(1000 * (z_clear - z_rel), 1))
        z_rel = z_clear
        z_transit = max(z_transit, z_rel + 0.03)
        rep["stage"] = "transit"
        up = p_lift.copy()
        up[2] = z_transit
        arm.line(up, R_rel, step_m=0.03, tol=0.015, max_steps=40)
        above = np.array([place_xyz[0], place_xyz[1], z_transit])
        arm.line(above, R_rel, step_m=0.03, tol=0.01, max_steps=80)
        rep["stage"] = "place"
        hover_p = np.array([place_xyz[0], place_xyz[1], z_rel + 0.06])
        arm.line(hover_p, R_rel, step_m=0.03, tol=0.008, max_steps=40)
        arm.line(np.array([place_xyz[0], place_xyz[1], z_rel]), R_rel, step_m=0.015, tol=0.005, max_steps=40)
        rep["stage"] = "release"
        rep["c_before_release"] = float(arm.env.env.robots[0].gripper.current_action[0])
        arm.set_width(rel_open)
        rep["c_after_release"] = float(arm.env.env.robots[0].gripper.current_action[0])
        arm.hold(3)
        rep["width_after_release_mm"] = round(1000 * arm.width(), 1)
        rep["stage"] = "retreat"
        p_r, _ = arm.site()
        arm.line(p_r + np.array([0, 0, 0.10]), R_rel, step_m=0.03, tol=0.015, max_steps=30)
        rep["stage"] = "done"
        for _ in range(20):                                                   # let it settle; the benchmark's success check
            if arm.success_step is not None:
                break
            arm.hold(1)


def rim_grasp(obj, scene, fused, gpoint, table_z, cfg, res0, band=0.012, patch_r=0.025, min_dip=0.012):
    """EXTENSION (not in pipeline 5): an object wider than the hand and HOLLOW from above (its middle lies >= min_dip below its rim: a bowl)
    is pinched at its rim. Pipeline 5's own generator is run on the rim band (the top `band` of the object) within patch_r of the rim point
    nearest GraspMolmo's point, with the floor put `band` below the rim (cfg support_z): its checks still keep the inner finger clear of the
    bowl's inside (those points are neighbours now), the outer one of the table and the neighbours. -> {res or None, note}"""
    O = np.asarray(obj, float)
    floor = float(res0["info"].get("floor_z", table_z))
    O = O[O[:, 2] > floor + 0.005]
    if len(O) < 50:
        return {"res": None, "note": "too few object points"}
    rim_top = float(np.percentile(O[:, 2], 95))
    rect = res0["info"].get("object_rect") or {}
    cxy = np.array([rect.get("cx", O[:, 0].mean()), rect.get("cy", O[:, 1].mean())])
    mid = O[np.hypot(O[:, 0] - cxy[0], O[:, 1] - cxy[1]) < 0.015]
    dip = rim_top - (float(np.median(mid[:, 2])) if len(mid) >= 5 else rim_top)
    if dip < min_dip:
        return {"res": None, "note": "not hollow from above (middle %.0f mm below the top)" % (1000 * dip)}
    R_ = O[O[:, 2] > rim_top - band]
    g = np.asarray(gpoint, float)
    i = int(np.argmin(np.hypot(R_[:, 0] - g[0], R_[:, 1] - g[1])))
    rp = R_[i]
    patch = R_[np.hypot(R_[:, 0] - rp[0], R_[:, 1] - rp[1]) < patch_r]
    c2 = dict(cfg, support_z=rim_top - band)
    res = GC.generate(patch, scene, fused, rp, table_z, None, cfg=c2, geom=PANDA_GEOM)
    note = "hollow (middle %.0f mm below the rim), rim point %.0f mm from GraspMolmo's, %d rim points: %s" % (
        1000 * dip, 1000 * float(np.hypot(*(rp[:2] - g[:2]))), len(patch), "OK" if res["ok"] else res["why"][:160])
    return {"res": res, "note": note}


def CellOrNone(obj):
    if obj is None or len(obj) < 3:
        return lambda P: np.zeros(len(P), bool)
    cs = GC.CellSet(obj, 0.02)
    return cs.contains


# ------------------------------------------------------------------------------------------------ picture of the look
def look_picture(agent, rep):
    """pipeline 5's live-view picture, simplified: GraspMolmo's points, SAM2's masks, the chosen grasp and place point on the top image."""
    top = getattr(agent, "top", None)
    if top is None:
        return None
    img = top["rgb"][:, :, ::-1].copy()
    m = getattr(agent, "mask", None)
    if m is not None:
        cnts, _ = cv2.findContours((m > 0).astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        cv2.drawContours(img, cnts, -1, (0, 255, 0), 2)
    cmk = getattr(agent, "cmask", None)
    if cmk is not None:
        cnts, _ = cv2.findContours((cmk > 0).astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        cv2.drawContours(img, cnts, -1, (255, 0, 255), 2)
    for key, col in (("gm_grasp", (255, 255, 0)), ("gm_place", (0, 255, 255))):
        uv = (rep.get(key) or {}).get("uv")
        if uv:
            cv2.circle(img, (int(uv[0]), int(uv[1])), 6, col, 2)
    res = getattr(agent, "res", None)
    if res is not None and res.get("selected"):
        for s in res["selected"][:3]:
            tcp, R = np.asarray(s["tcp"]), np.asarray(s["R"])
            pad = tcp + PANDA_GEOM["TIP_Z"] * R[:, 2]
            ends = [pad + sgn * 0.5 * s["open"] * R[:, 1] for sgn in (-1, 1)]
            uvs, _ = SC.project(top, np.array(ends))
            col = (0, 200, 0) if s["rank"] == 1 else (0, 200, 200)
            cv2.line(img, tuple(int(x) for x in uvs[0]), tuple(int(x) for x in uvs[1]), col, 3)
    pl = rep.get("place") or {}
    if pl.get("uv"):
        cv2.drawMarker(img, (int(pl["uv"][0]), int(pl["uv"][1])), (255, 0, 255), cv2.MARKER_CROSS, 16, 2)
    lines = ["%s -> %s" % (rep.get("source_prompt"), rep.get("target_prompt")),
             "stage %s %s" % (rep.get("stage"), ("- " + str(rep.get("why"))[:90]) if rep.get("why") else ""),
             (rep.get("grasp_summary") or [""])[0][:100]]
    pad_img = np.zeros((18 * len(lines) + 6, img.shape[1], 3), np.uint8)
    for k, t in enumerate(lines):
        cv2.putText(pad_img, t, (5, 16 + 18 * k), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 1)
    return np.vstack([img, pad_img])
