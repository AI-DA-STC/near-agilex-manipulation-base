#!/usr/bin/env python3
"""p5_place_core.py - PIPELINE 5: move GraspMolmo's place point to where the gripper fits (no ROS in here, tested offline).

Why: GraspMolmo's "center of the basket" point sometimes lands at the basket's wall. The obstacle steps keep a 6 cm landing zone free around the
place point, so that wall was invisible to MoveIt and the gripper pushed the basket (and MTC searched long for a release pose).

How (top camera, base_link, metres):
  container  SAM2 clicked at GraspMolmo's place point (the whole basket); without it: the floor-level surface connected to the point
  floor      20th percentile height of the container = its inside floor
  candidates floor-level points of the container within shift_max of GraspMolmo's point
  fits?      at release the fingertips are release_tip above that floor and the fingers open to the grasp opening; MTC releases with the
             yaw within +-60 deg of the grasp's (P2_PLACE_YAW=grasp), so a spot fits if SOME yaw in that range is clear:
               jaw span: nothing higher than the fingertips within opening/2 + finger thickness along the jaw, finger width across it
                         (tapered: a point s above the fingertips meets only the finger parts below s)
               body:     nothing higher than the body's underside under the 165 x 55 mm body
  choice     the nearest candidate that fits (GraspMolmo's point itself if it fits); none fits -> the least blocked one, flagged
"""
import math

import numpy as np

P5_PLACE_CORE_VERSION = "p5-place-core-v5"   # v5: P5_STACK - on a raised top the place point is ITS middle; target_rect reported |   # v4: P5_PLACE_ON_TOP (stack on a raised top), P5_PLACE_MATCH (the release yaws MTC may use are the checked ones) |   # v3: the camera box where it really is (beside the gripper) | v2: camera counts
# v1

CFG = {
    "shift_max": 0.08,      # m: the place point may move this far from GraspMolmo's point
    "floor_pct": 20.0,
    "floor_band": 0.015,    # candidates: within this of the container's floor
    "release_tip": 0.010,   # fingertips this far above the floor at release
    "margin": 0.010,
    "max_hits": 3,          # depth noise
    "cand_step_px": 3,
    "max_candidates": 400,
    "yaw_step_deg": 15.0,
    "yaw_range_deg": 60.0,  # = MTC's P2_PLACE_YAW_RANGE_DEG (release yaw around the grasp's)
    # PIPELINE 5 speed 7 (v4) - both off unless env_cfg() turns them on (P5_PLACE_MATCH=1, P5_PLACE_ON_TOP=1):
    "match_band_deg": 0.0,  # > 0: a release hand yaw counts only if it AND +-this fit; the yaws found are handed to MTC (hand_yaw_windows)
    "on_top": False,        # True: a raised flat top at GraspMolmo's point (a cube, a box lid) is the place surface, not an obstacle
    "on_top_min": 0.015,    # m: that top is at least this far above the container's floor (the surface around it) ...
    "on_top_r": 0.015,      # ... the points within this radius of the point ...
    "on_top_tol": 0.008,    # ... are within this of one height ...
    "on_top_frac": 0.65,    # ... for at least this fraction (a basket's thin rim fails this) ...
    "on_top_higher": 0.10,  # ... and at most this fraction within twice the radius is higher (a floor inside something fails this)
    "on_top_shift_max": 0.02,   # m: on a top, the place point stays within this of GraspMolmo's point
}


def points_px(depth_m, K, R_bc, t_bc, us, vs):
    z = depth_m[vs, us].astype(np.float64)
    ok = np.isfinite(z) & (z > 0.05)
    us, vs, z = us[ok], vs[ok], z[ok]
    cam = np.stack([(us - K[0, 2]) * z / K[0, 0], (vs - K[1, 2]) * z / K[1, 1], z], 1)
    return cam @ np.asarray(R_bc).T + np.asarray(t_bc), us, vs


def lift_px(depth_m, K, R_bc, t_bc, uv, r=4):
    h, w = depth_m.shape
    u, v = int(round(uv[0])), int(round(uv[1]))
    vv, uu = np.mgrid[max(0, v - r):min(h, v + r + 1), max(0, u - r):min(w, u + r + 1)]
    P, _, _ = points_px(depth_m, K, R_bc, t_bc, uu.ravel(), vv.ravel())
    return None if len(P) == 0 else np.median(P, axis=0)


def fallback_container(depth_m, K, R_bc, t_bc, uv0, radius_px, band):
    """No SAM2 mask: the floor-level pixels CONNECTED to the place point (4-neighbours, height within `band` of the point's local floor)."""
    h, w = depth_m.shape
    u0, v0 = int(round(uv0[0])), int(round(uv0[1]))
    v_lo, v_hi, u_lo, u_hi = max(0, v0 - radius_px), min(h, v0 + radius_px + 1), max(0, u0 - radius_px), min(w, u0 + radius_px + 1)
    vv, uu = np.mgrid[v_lo:v_hi, u_lo:u_hi]
    Z = np.full(vv.shape, np.nan)
    P, us, vs = points_px(depth_m, K, R_bc, t_bc, uu.ravel(), vv.ravel())
    Z[vs - v_lo, us - u_lo] = P[:, 2]
    near = np.hypot(uu - u0, vv - v0) <= 10
    zf = np.nanpercentile(Z[near], 30) if np.isfinite(Z[near]).any() else np.nan
    m = np.zeros(depth_m.shape, bool)
    if not np.isfinite(zf):
        return m
    ok = np.abs(Z - zf) <= band
    seen = np.zeros(ok.shape, bool)
    s = np.argwhere(ok & near)
    if not len(s):
        return m
    stack = [tuple(s[np.argmin(np.hypot(s[:, 0] - (v0 - v_lo), s[:, 1] - (u0 - u_lo)))])]
    while stack:
        a, b = stack.pop()
        if seen[a, b] or not ok[a, b]:
            continue
        seen[a, b] = True
        for da, db in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            c, d = a + da, b + db
            if 0 <= c < ok.shape[0] and 0 <= d < ok.shape[1] and not seen[c, d] and ok[c, d]:
                stack.append((c, d))
    m[v_lo:v_hi, u_lo:u_hi] = seen
    return m


def footprint_hits(F, B, c, theta, open_w, geom, margin, z_tip=None, Cm=None):
    """Points the gripper would touch at release (or on its straight way down to it), jaw line at compass angle theta through c:
      fingers: a point s above the fingertips only ever meets the finger parts BELOW s (the parts above never come down that far), so the finger's
               width and thickness AT s count (tapered, measured) - along the jaw opening/2 + thickness, across the width; the object between the
               fingers counts too. F = points above the fingertips (z_tip given: tapered; None: the body-end sizes everywhere, conservative)
      body:    the 165 x 55 mm body vs B (points above the body's underside)."""
    j = np.array([math.cos(theta), math.sin(theta)])
    n = np.array([-j[1], j[0]])
    hits = 0
    if len(F):
        d = F[:, :2] - c[:2]
        if z_tip is None:
            wa, tb = np.full(len(F), geom["FINGER_W_ROOT"]), np.full(len(F), geom["FINGER_T_ROOT"])
        else:
            f = np.clip((F[:, 2] - z_tip) / (geom["TIP_Z"] - geom["FINGER_ROOT_Z"]), 0.0, 1.0)
            wa = geom["FINGER_W_TIP"] + f * (geom["FINGER_W_ROOT"] - geom["FINGER_W_TIP"])
            tb = geom["FINGER_T_TIP"] + f * (geom["FINGER_T_ROOT"] - geom["FINGER_T_TIP"])
        hits += int(((np.abs(d @ j) <= 0.5 * open_w + tb + margin) & (np.abs(d @ n) <= 0.5 * wa + margin)).sum())
    if len(B):
        d = B[:, :2] - c[:2]
        hits += int(((np.abs(d @ j) <= 0.5 * geom["BODY_Y"] + margin) & (np.abs(d @ n) <= 0.5 * geom["BODY_X"] + margin)).sum())
    if Cm is not None and len(Cm) and geom.get("CAM_SZ", 0) > 0:         # the wrist camera box: tcp_link x = n, y = j for a straight-down hand;
        d = Cm[:, :2] - (c[:2] + geom["CAM_CX"] * n + geom["CAM_CY"] * j)  # Cm = points above the box's underside
        hits += int(((np.abs(d @ j) <= 0.5 * geom["CAM_SY"] + margin) & (np.abs(d @ n) <= 0.5 * geom["CAM_SX"] + margin)).sum())
    return hits


def env_cfg(env=None):
    """PIPELINE 5 speed 7: the place switches from the environment (read by the grasp node at start-up)."""
    import os
    e = os.environ if env is None else env
    c = {}
    if e.get("P5_PLACE_MATCH", "0") == "1":
        c["match_band_deg"] = float(e.get("P5_PLACE_MATCH_BAND_DEG", "5"))
    if e.get("P5_STACK", "0") == "1":                            # round 9
        c["stack"], c["stack_small_m"] = True, float(e.get("P5_STACK_SMALL_M", "0.08"))
    if e.get("P5_PLACE_ON_TOP", "0") == "1":
        c["on_top"] = True
    return c


def on_top_surface(S, p0, container_floor, C):
    """PIPELINE 5 speed 7: the height of a raised flat top at GraspMolmo's point (a cube to stack on), or None (a floor, a rim, a slope)."""
    if p0 is None or len(S) == 0:
        return None
    d = np.hypot(S[:, 0] - p0[0], S[:, 1] - p0[1])
    loc = S[d <= C["on_top_r"], 2]
    if len(loc) < 15:
        return None
    z0 = float(np.median(loc))
    flat = float(np.mean(np.abs(loc - z0) <= C["on_top_tol"]))
    ring = S[d <= 2 * C["on_top_r"], 2]
    higher = float(np.mean(ring > z0 + C["on_top_tol"])) if len(ring) else 1.0
    if z0 - container_floor >= C["on_top_min"] and flat >= C["on_top_frac"] and higher <= C["on_top_higher"]:
        return z0
    return None


def choose_matched(out, order, Pc, cu, cv, dist, yaws, F, B, open_w, geom, C, z_tip, Cm, grasp_jaw_deg):
    """PIPELINE 5 speed 7 (P5_PLACE_MATCH=1): the nearest spot where some release hand yaw fits together with +-match_band_deg around it,
    with the wrist camera on EITHER side of the gripper (MTC's two hand orientations). Returns the same dict as before plus
    hand_yaw_windows: the absolute hand yaws (deg, the hand's x axis, counter-clockwise from above = MTC's hand_yaw_deg) that fit."""
    band, mx = float(C["match_band_deg"]), C["max_hits"]
    hits = lambda c, th: footprint_hits(F, B, c, math.radians(th), open_w, geom, C["margin"], z_tip, Cm)
    best = None                                                     # (the least blocked so far)
    for i in order:
        wins = []
        for side in (0.0, 180.0):                                   # side 180 = the same jaw line, camera on the other side
            for yd in yaws:
                th = yd + side
                n = hits(Pc[i], th)
                if best is None or n < best[0]:
                    best = (n, i, th)
                if n <= mx and hits(Pc[i], th - band) <= mx and hits(Pc[i], th + band) <= mx:
                    wins.append({"hand_yaw_deg": float((th + 90.0) % 360.0), "jaw_deg": float(th % 360.0), "band_deg": band,
                                 "offset_deg": float(yd - (grasp_jaw_deg or 0.0))})
                    break
        if wins:
            shift = float(dist[i])
            return dict(out, ok=True, uv=[float(cu[i]), float(cv[i])], xyz=Pc[i].tolist(), shift_m=shift, jaw_deg=float(wins[0]["jaw_deg"] % 180),
                        hits=0, hand_yaw_windows=wins,
                        why=("GraspMolmo's point fits" if shift < 0.008 else "moved %.0f mm from GraspMolmo's point to where the gripper fits" % (1000 * shift)))
    n, i, th = best
    return dict(out, ok=False, uv=[float(cu[i]), float(cv[i])], xyz=Pc[i].tolist(), shift_m=float(dist[i]), jaw_deg=float(th % 180), hits=n,
                hand_yaw_windows=[], why="no spot clears the gripper at any checked release yaw (+-%.0f deg each); using the least blocked (%d points in the way)" % (band, n))


def top_face(S, p0, top, tol, r=0.10, cell=0.005):
    """PIPELINE 5 round 9: the points of the flat top that GraspMolmo's point is on (same height, connected to the point) or None."""
    d = np.hypot(S[:, 0] - p0[0], S[:, 1] - p0[1])
    F = S[(d <= r) & (np.abs(S[:, 2] - top) <= tol)]
    if len(F) < 15:
        return None
    ij = np.floor((F[:, :2] - np.asarray(p0[:2])) / cell).astype(int)
    cells = {}
    for k, c in enumerate(map(tuple, ij)):
        cells.setdefault(c, []).append(k)
    start = min(cells, key=lambda c: c[0] * c[0] + c[1] * c[1])
    seen, todo = {start}, [start]
    while todo:
        a, b = todo.pop()
        for da in (-1, 0, 1):
            for db in (-1, 0, 1):
                n = (a + da, b + db)
                if n in cells and n not in seen:
                    seen.add(n)
                    todo.append(n)
    idx = [k for c in seen for k in cells[c]]
    return F[idx] if len(idx) >= 15 else None


def choose_place(*args, **kw):
    """round 9: _choose_place (below) + when it aimed at the middle of a small surface, its message says so."""
    r = _choose_place(*args, **kw)
    if r.get("molmo_xyz") and r.get("why"):
        r["why"] = r["why"].replace("GraspMolmo's point fits", "the middle of the surface fits").replace("from GraspMolmo's point", "from the middle")
    return r


def _choose_place(depth_m, K, R_bc, t_bc, uv0, container_mask, geom, open_w, grasp_jaw_deg=None, cfg=None, window_px=130):
    """-> dict: ok (fits), uv, xyz (base_link), shift_m, jaw_deg (a release jaw angle that fits), hits, floor_z, why/notes.
    grasp_jaw_deg: MTC releases with the yaw within +-yaw_range of the grasp's (P2_PLACE_YAW=grasp); None = any yaw."""
    C = dict(CFG, **(cfg or {}))
    out = {"version": P5_PLACE_CORE_VERSION, "uv0": [float(uv0[0]), float(uv0[1])]}
    p0 = lift_px(depth_m, K, R_bc, t_bc, uv0)
    if p0 is None:
        return dict(out, ok=False, uv=None, why="no depth at GraspMolmo's place point")
    out["xyz0"] = p0.tolist()
    h, w = depth_m.shape
    u0, v0 = int(round(uv0[0])), int(round(uv0[1]))
    vv, uu = np.mgrid[max(0, v0 - window_px):min(h, v0 + window_px + 1):2, max(0, u0 - window_px):min(w, u0 + window_px + 1):2]
    S, Su, Sv = points_px(depth_m, K, R_bc, t_bc, uu.ravel(), vv.ravel())
    cm = np.asarray(container_mask) > 0 if container_mask is not None else None
    if cm is None or cm.sum() < 50:
        cm = fallback_container(depth_m, K, R_bc, t_bc, uv0, window_px, C["floor_band"])
        out["container"] = "floor-level surface connected to the point (%d px; no SAM2 mask)" % cm.sum()
    else:
        out["container"] = "SAM2 mask (%d px)" % cm.sum()
    cv_, cu_ = np.nonzero(cm)
    if len(cu_) < 20:
        return dict(out, ok=False, uv=None, why="no container surface around the place point")
    sel = (cu_ % C["cand_step_px"] == 0) & (cv_ % C["cand_step_px"] == 0)
    Pc, cu, cv = points_px(depth_m, K, R_bc, t_bc, cu_[sel], cv_[sel])
    if len(Pc) < 10:
        return dict(out, ok=False, uv=None, why="no depth on the container")
    floor = float(np.percentile(Pc[:, 2], C["floor_pct"]))
    shift_max = C["shift_max"]
    top = on_top_surface(S, p0, floor, C) if C.get("on_top") else None
    if top is not None:                                              # PIPELINE 5 speed 7: stacking ON a raised top (a cube): its top is the floor
        out.update(on_top=True, container="ON TOP of the target: its top at z %+.3f m, %.0f mm above the surface around it" % (top, 1000 * (top - floor)))
        floor, shift_max = top, C["on_top_shift_max"]
        Pc, cu, cv = S.copy(), Su.copy(), Sv.copy()
    out["floor_z"] = floor
    if C.get("stack"):                                           # round 9: the flat surface GraspMolmo's point is on (a cube's top, a floor)
        from p5_grasp_core import min_area_rect
        v1, u1 = np.mgrid[max(0, v0 - window_px):min(h, v0 + window_px + 1), max(0, u0 - window_px):min(w, u0 + window_px + 1)]
        S1, _, _ = points_px(depth_m, K, R_bc, t_bc, u1.ravel(), v1.ravel())      # every pixel: the face direction to ~2 deg
        face = top_face(S1, p0, floor, C["on_top_tol"])
        rect = min_area_rect((face if face is not None else Pc)[:, :2])
        out["target_rect"] = rect                               # its face directions: the object's faces are lined up with them
        if face is not None and rect is not None and max(rect["lx"], rect["ly"]) <= C.get("stack_small_m", 0.08):
            out["molmo_xyz"] = [float(v) for v in p0]           # a small surface (a cube's top): aim at its MIDDLE, not near GraspMolmo's point
            p0 = np.array([rect["cx"], rect["cy"], floor])
            out["container"] = out.get("container", "") + "; aiming at the middle of this %.0f x %.0f mm surface (faces at %.0f deg)" % (
                1000 * rect["lx"], 1000 * rect["ly"], rect["yaw_deg"])
    dist = np.hypot(Pc[:, 0] - p0[0], Pc[:, 1] - p0[1])
    near = (np.abs(Pc[:, 2] - floor) <= C["floor_band"]) & (dist <= shift_max)
    Pc, cu, cv, dist = Pc[near], cu[near], cv[near], dist[near]
    if len(Pc) == 0:
        return dict(out, ok=False, uv=None, why="no floor-level container surface within %.0f cm of GraspMolmo's point" % (100 * C["shift_max"]))
    order = np.argsort(dist)
    if len(order) > C["max_candidates"]:                                 # keep the nearest ones densely, thin out the rest
        order = order[np.unique(np.round(np.linspace(0, len(order) - 1, C["max_candidates"])).astype(int))]
    z_tip = floor + C["release_tip"]
    z_body = z_tip + (geom["TIP_Z"] - geom["FINGER_ROOT_Z"])
    reach = C["shift_max"] + 0.5 * geom["BODY_Y"] + 0.03
    S = S[np.hypot(S[:, 0] - p0[0], S[:, 1] - p0[1]) <= reach]
    F, B = S[S[:, 2] > z_tip], S[S[:, 2] > z_body]
    Cm = S[S[:, 2] > z_tip + geom["TIP_Z"] - (geom["CAM_CZ"] + 0.5 * geom["CAM_SZ"])] if geom.get("CAM_SZ", 0) > 0 else None
    if grasp_jaw_deg is None:
        yaws = list(np.arange(0.0, 180.0, C["yaw_step_deg"]))
    else:
        k = int(C["yaw_range_deg"] // C["yaw_step_deg"])
        yaws = [grasp_jaw_deg] + [grasp_jaw_deg + sgn * i * C["yaw_step_deg"] for i in range(1, k + 1) for sgn in (1, -1)]
    out.update(z_tip=z_tip, z_body=z_body, yaws_tried=len(yaws), candidates=int(len(order)))
    if C.get("match_band_deg", 0) > 0:                                # PIPELINE 5 speed 7 (P5_PLACE_MATCH=1)
        return choose_matched(out, order, Pc, cu, cv, dist, yaws, F, B, open_w, geom, C, z_tip, Cm, grasp_jaw_deg)
    best = None
    for i in order:
        for yd in yaws:
            n = footprint_hits(F, B, Pc[i], math.radians(yd), open_w, geom, C["margin"], z_tip, Cm)
            if n <= C["max_hits"]:
                shift = float(dist[i])
                return dict(out, ok=True, uv=[float(cu[i]), float(cv[i])], xyz=Pc[i].tolist(), shift_m=shift, jaw_deg=float(yd % 180), hits=n,
                            why="GraspMolmo's point fits" if shift < 0.008 else "moved %.0f mm from GraspMolmo's point to where the gripper fits" % (1000 * shift))
            if best is None or n < best[0]:
                best = (n, i, yd)
    n, i, yd = best
    return dict(out, ok=False, uv=[float(cu[i]), float(cv[i])], xyz=Pc[i].tolist(), shift_m=float(dist[i]), jaw_deg=float(yd % 180), hits=n,
                why="no spot within %.0f cm clears the gripper at any release yaw tried; using the least blocked (%d points in the way)" % (
                    100 * C["shift_max"], n))


def place_disc(shape, uv, radius_px=6):
    h, w = shape
    yy, xx = np.mgrid[0:h, 0:w]
    return ((np.hypot(xx - uv[0], yy - uv[1]) <= radius_px) * 255).astype(np.uint8)
