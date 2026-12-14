#!/usr/bin/env python3
"""PIPELINE 5 round 12 (p5-support-v1): an object standing ON something (a brick, foam, a box, a plate) is grasped as the OBJECT, not with
what it stands on.

  peel()          SAM2 sometimes returns the brick + the object (or just the brick around it) as one region: the grasps then go around the
                  brick. The depth inside that region tells them apart: a flat area clearly LOWER than GraspMolmo's point (>= 25 % of the region)
                  is what the object stands on -> only the part standing above it, connected to the point, is kept as the object; its
                  height is the object's floor (the fingertips stop above it).
  near_support()  the region is the object alone, but it stands on a support that is only a little wider (foam): right around its outline
                  most points are at one level above the table -> that level is the floor (before: the table -> the fingers went down
                  beside the foam, hit it, and every grasp was rejected).
GraspMolmo's point still decides WHICH object; nothing here knows bricks or foam - only "flat, lower, under the point".
"""
import numpy as np

P5_SUPPORT_VERSION = "p5-support-v1"


def points_px(depth_m, K, R_bc, t_bc, us, vs):
    z = depth_m[vs, us].astype(np.float64)
    ok = np.isfinite(z) & (z > 0.05)
    us, vs, z = us[ok], vs[ok], z[ok]
    cam = np.stack([(us - K[0, 2]) * z / K[0, 0], (vs - K[1, 2]) * z / K[1, 1], z], 1)
    return cam @ np.asarray(R_bc).T + np.asarray(t_bc), us, vs


def flat_level(z, lo, hi, bin_m=0.004, min_count=1):
    """the most common height (4 mm bins) of z within (lo, hi) -> (level, count of points within +-4 mm of it) or (None, 0)"""
    z = np.asarray(z, float)
    s = z[(z > lo) & (z < hi)]
    if len(s) < min_count:
        return None, 0
    b = np.floor((s - s.min()) / bin_m).astype(int)
    k = np.bincount(b).argmax()
    c = s[(b >= k - 1) & (b <= k + 1)]
    lev = float(np.median(c))
    return lev, int((np.abs(z - lev) <= bin_m).sum())


def peel(mask, depth_m, K, R_bc, t_bc, uv, below=0.012, min_frac=0.25, min_px=150, above=0.006, min_obj_px=30, min_edge=0.5):
    """-> (mask (uint8 0/255), support z or None, note). The mask is returned unchanged unless it clearly contains a flat support below the point."""
    import cv2
    m = np.asarray(mask) > 0
    vs, us = np.nonzero(m)
    P, pu, pv = points_px(depth_m, K, R_bc, t_bc, us, vs)
    if len(P) < min_px:
        return mask, None, "support: not checked (%d depth pixels)" % len(P)
    near = np.hypot(pu - uv[0], pv - uv[1]) <= 4
    if near.sum() < 3:
        near = np.argsort(np.hypot(pu - uv[0], pv - uv[1]))[:9]
    zp = float(np.median(P[near, 2]))
    z = P[:, 2]
    zs, n = flat_level(z, -1e9, zp - below)
    if zs is None or n < max(min_px, min_frac * len(z)):
        return mask, None, "support: none inside SAM2's region"
    import cv2 as _cv
    edge = m & ~(_cv.erode(m.astype(np.uint8), np.ones((5, 5), np.uint8)) > 0)    # the region's outline: a support UNDER the object is its outline
    eb = edge[pv, pu]
    if eb.sum() >= 20 and float((z[eb] <= zs + 0.008).mean()) < min_edge:          # (a bowl's inner bottom is not: the rim is the outline)
        return mask, None, "support: a lower flat part inside SAM2's region, but not around its outline (%.0f %%) - region kept" % (100 * float((z[eb] <= zs + 0.008).mean()))
    keep = z > zs + above
    out = np.zeros(m.shape, np.uint8)
    out[pv[keep], pu[keep]] = 255
    nlab, lab = cv2.connectedComponents(out, connectivity=8)
    u, v = int(round(uv[0])), int(round(uv[1]))
    h, w = out.shape
    l0 = lab[min(max(v, 0), h - 1), min(max(u, 0), w - 1)]
    if l0 == 0:                                                     # the point fell on a hole: the nearest kept pixel's part
        kv, ku = np.nonzero(out)
        if len(ku) == 0:
            return mask, None, "support: found, but nothing stands above it - region kept"
        j = int(np.argmin(np.hypot(ku - u, kv - v)))
        if np.hypot(ku[j] - u, kv[j] - v) > 8:
            return mask, None, "support: found, but GraspMolmo's point is not on what stands above it - region kept"
        l0 = lab[kv[j], ku[j]]
    obj = ((lab == l0) * 255).astype(np.uint8)
    if int((obj > 0).sum()) < min_obj_px:
        return mask, None, "support: found, but the part above it is too small - region kept"
    return obj, zs, ("support: SAM2's region held what the object stands on (%.0f %% of it, %.0f mm below the point) - only the object above "
                     "it is kept (%d of %d px); its floor = that support" % (100.0 * n / len(z), 1000 * (zp - zs), int((obj > 0).sum()), int(m.sum())))


def near_support(scene_pts, obj_pts, floor, top, r0=0.003, r1=0.02, min_pts=15, min_sectors=12, bin_m=0.004):
    """the object alone in the region, standing on something only a little wider (foam): right around its outline (0.3-2 cm) a flat level
    above the floor and below the object's top that goes ALL AROUND it (>= 12 of 16 directions; a neighbour is only on one side) -> that level, else None."""
    from p5_grasp_core import CellSet
    S = np.asarray(scene_pts, float)
    O = np.asarray(obj_pts, float)
    if len(S) == 0 or len(O) == 0:
        return None
    ring = S[~CellSet(O, r0).contains(S) & CellSet(O, r1).contains(S)]
    if len(ring) < 30:
        return None
    lev, n = flat_level(ring[:, 2], floor + 0.008, top - 0.01, bin_m)
    if lev is None or n < min_pts:
        return None
    at = ring[np.abs(ring[:, 2] - lev) <= bin_m]
    c = O[:, :2].mean(0)
    sec = np.unique(((np.arctan2(at[:, 1] - c[1], at[:, 0] - c[0]) + np.pi) / (2 * np.pi) * 16).astype(int) % 16)
    return lev if len(sec) >= min_sectors else None
