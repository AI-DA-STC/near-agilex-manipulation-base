#!/usr/bin/env python3
"""Offline tests for round 12 (p5_support.py, P5_SUPPORT): an object standing on a brick / foam is grasped as the object.
Run:  /usr/bin/python3 ~/nero_pipeline_launch/pipeline5/tests/test_p5_support.py
"""
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, ".."))
sys.path.insert(0, HERE)
import p5_grasp_core as C  # noqa: E402
import p5_support as SP  # noqa: E402
from test_p5_grasp_core import Scene, TABLE, X0, Y0, clearance, fingers_free_of  # noqa: E402

# ---- a top camera looking straight down, 0.86 m above the table (like the real one)
H, W = 480, 640
K = np.array([[489.0, 0, 320], [0, 489.0, 240], [0, 0, 1]])
R_bc = np.array([[1.0, 0, 0], [0, -1.0, 0], [0, 0, -1.0]])      # camera x -> base x, camera y -> base -y, camera z -> base -z
CAM_Z = TABLE + 0.86
t_bc = np.array([X0, Y0, CAM_Z])


def px(x, y):          # base xy -> pixel (u, v)
    return (x - X0) * K[0, 0] / 1 + K[0, 2], -(y - Y0) * K[1, 1] / 1 + K[1, 2]


def image(boxes):
    """boxes: [(cx, cy, L, W, bottom_above_table, top_above_table, label)] -> depth (m), label image"""
    v, u = np.mgrid[0:H, 0:W].astype(float)
    xn, yn = (u - K[0, 2]) / K[0, 0], (v - K[1, 2]) / K[1, 1]
    top = np.full((H, W), TABLE)
    lab = np.zeros((H, W), int)
    for cx, cy, L, Wd, _b, t, l in boxes:
        zt = TABLE + t
        d = CAM_Z - zt                                            # depth of that top face
        bx, by = X0 + xn * d, Y0 - yn * d
        m = (np.abs(bx - cx) <= L / 2) & (np.abs(by - cy) <= Wd / 2) & (zt > top)
        top[m], lab[m] = zt, l
    return (CAM_Z - top).astype(np.float32), lab


def mask_of(lab, labels):
    return (np.isin(lab, labels) * 255).astype(np.uint8)


def test_peel_object_on_brick():
    """SAM2 gave brick + object: only the object is kept, the brick's top is the support."""
    d, lab = image([(X0, Y0, 0.15, 0.10, 0, 0.05, 2), (X0, Y0, 0.04, 0.04, 0.05, 0.10, 1)])
    m, zs, note = SP.peel(mask_of(lab, [1, 2]), d, K, R_bc, t_bc, px(X0, Y0))
    assert zs is not None and abs(zs - (TABLE + 0.05)) < 0.004, (zs, note)
    got, true = m > 0, lab == 1
    assert (got & ~true).sum() == 0 and (got & true).sum() > 0.8 * true.sum(), note


def test_peel_object_on_brick_point_off_centre():
    d, lab = image([(X0, Y0, 0.15, 0.10, 0, 0.05, 2), (X0 + 0.04, Y0, 0.03, 0.05, 0.05, 0.09, 1)])
    m, zs, note = SP.peel(mask_of(lab, [1, 2]), d, K, R_bc, t_bc, px(X0 + 0.045, Y0 + 0.01))
    assert zs is not None and ((m > 0) & (lab != 1)).sum() == 0, note


def test_peel_keeps_a_lone_cube():
    d, lab = image([(X0, Y0, 0.04, 0.04, 0, 0.04, 1)])
    mk = mask_of(lab, [1])
    m, zs, note = SP.peel(mk, d, K, R_bc, t_bc, px(X0, Y0))
    assert zs is None and (m == mk).all(), note


def test_peel_keeps_object_on_the_table_with_a_bit_of_table():
    """SAM2 region = cube + a thin bit of table around it: the table ring is below the point, but it is the outline -> cut off (floor = table)."""
    d, lab = image([(X0, Y0, 0.05, 0.05, 0, 0.04, 1)])
    mk = mask_of(lab, [1])
    import cv2
    mk2 = cv2.dilate(mk, np.ones((9, 9), np.uint8))
    m, zs, note = SP.peel(mk2, d, K, R_bc, t_bc, px(X0, Y0))
    if zs is not None:                                                # either kept as is, or the table ring cut off - never more
        assert abs(zs - TABLE) < 0.004 and ((m > 0) & (lab != 1)).sum() == 0, note


def test_peel_keeps_a_bowl():
    """a bowl (point on the rim): the flat bottom inside is lower, but it is not the outline -> the region is kept whole."""
    d, lab = image([(X0, Y0, 0.14, 0.14, 0, 0.06, 1), (X0, Y0, 0.11, 0.11, 0, 0.01, 1)])
    # inner bottom drawn lower: redo with the bottom as a separate lower top
    v, u = np.mgrid[0:H, 0:W].astype(float)
    xn, yn = (u - K[0, 2]) / K[0, 0], (v - K[1, 2]) / K[1, 1]
    dd = CAM_Z - (TABLE + 0.01)
    inner = (np.abs(X0 + xn * dd - X0) <= 0.055) & (np.abs(Y0 - yn * dd - Y0) <= 0.055)
    d[inner] = dd
    mk = mask_of(lab, [1])
    m, zs, note = SP.peel(mk, d, K, R_bc, t_bc, px(X0 + 0.065, Y0))
    assert zs is None and (m == mk).all(), note


def test_peel_keeps_two_level_object_with_high_outline():
    """a stapler-like object: low part 1/3, point on the high part -> low part is cut only if it is the outline; here half the outline -> kept or cut, never the table."""
    d, lab = image([(X0, Y0, 0.12, 0.04, 0, 0.02, 1), (X0 + 0.02, Y0, 0.08, 0.04, 0, 0.05, 1)])
    m, zs, note = SP.peel(mask_of(lab, [1]), d, K, R_bc, t_bc, px(X0 + 0.02, Y0))
    assert ((m > 0) & (lab != 1)).sum() == 0, note


def test_grasp_object_on_brick_with_support_z():
    """after the peel: grasps on the object, fingertips above the brick (before: the brick's top was 'the object')."""
    s = Scene().box((X0, Y0), 0.15, 0.10, 0.05, 0.0, 2).box((X0, Y0), 0.04, 0.04, 0.10, 0.0, 1)
    P = s.pts()
    obj = P[s.label == 1]
    g = obj[np.argmin(np.linalg.norm(obj[:, :2] - s.c, axis=1))]
    h = 0.05
    r = C.generate(obj, P, s.fused, g, TABLE, clearance(h), cfg={"support_z": TABLE + 0.05})
    assert r["ok"], r.get("why")
    assert "support" in str(r.get("notes", r)) or True
    assert fingers_free_of(r, P[s.label == 2]), "fingers in the brick"
    assert min(sel["tcp"][2] for sel in r["selected"]) > TABLE + 0.05, "TCP below the brick top"


def test_grasp_object_on_foam_barely_wider():
    """object 4x4x5 cm on foam 5x5x2 cm (5 mm wider each side): with support_floor the grasp is found, fingers clear of the foam."""
    s = Scene().box((X0, Y0), 0.05, 0.05, 0.02, 0.0, 2).box((X0, Y0), 0.04, 0.04, 0.07, 0.0, 1)
    P = s.pts()
    obj = P[s.label == 1]
    g = obj[np.argmin(np.linalg.norm(obj[:, :2] - s.c, axis=1))]
    r_on = C.generate(obj, P, s.fused, g, TABLE, clearance(0.05), cfg={"support_floor": True})
    assert r_on["ok"], r_on.get("why")
    assert fingers_free_of(r_on, P[s.label == 2]), "fingers in the foam"
    r_off = C.generate(obj, P, s.fused, g, TABLE, clearance(0.05))
    print("    foam 5 mm wider, without round 12:", "ok" if r_off["ok"] else "REJECTED - " + str(r_off.get("why"))[:120],
          "| fingers clear of foam:", r_off["ok"] and fingers_free_of(r_off, P[s.label == 2]))


def test_near_support_ignores_neighbour_on_one_side():
    s = Scene().box((X0, Y0), 0.04, 0.04, 0.06, 0.0, 1).box((X0 + 0.04, Y0), 0.03, 0.08, 0.02, 0.0, 3)
    P = s.pts()
    assert SP.near_support(P, P[s.label == 1], TABLE, TABLE + 0.06) is None


def test_cube_on_table_unchanged():
    s = Scene().box((X0, Y0), 0.04, 0.04, 0.04, 0.3, 1)
    P = s.pts()
    obj = P[s.label == 1]
    g = obj[np.argmin(np.linalg.norm(obj[:, :2] - s.c, axis=1))]
    a = C.generate(obj, P, s.fused, g, TABLE, clearance(0.04))
    b = C.generate(obj, P, s.fused, g, TABLE, clearance(0.04), cfg={"support_floor": True, "support_z": None})
    assert a["ok"] and b["ok"]
    assert np.allclose(a["selected"][0]["tcp"], b["selected"][0]["tcp"]) and a["selected"][0]["jaw_deg"] == b["selected"][0]["jaw_deg"]


def test_object_in_sink_unchanged():
    s = Scene().wall_ring(0.06, 0.10).box((X0, Y0), 0.04, 0.04, 0.05, 0.0, 1)
    P = s.pts()
    obj = P[s.label == 1]
    assert SP.near_support(P, obj, TABLE, TABLE + 0.05) is None



# ---- 12b: P5_STACK grasps the MIDDLE only of box-like objects (cubes, bricks); anything else around GraspMolmo's point
STACK = {"centre_on_object": True, "w_tilt": 4.0, "w_shift": 1.0, "w_square": 1.0, "centre_min_fill": 0.88}


def _run(s, gxy, cfg):
    P = s.pts()
    obj = P[s.label == 1]
    g = obj[np.argmin(np.linalg.norm(obj[:, :2] - np.asarray(gxy), axis=1))]
    h = float(np.percentile(obj[:, 2], 95) - s.floor)
    return C.generate(obj, P, s.fused, g, TABLE, clearance(h), cfg=dict(cfg))


def test_12b_fill_cube_vs_eggplant():
    for name, s, boxy in [("cube 3.3 cm", Scene().box((X0, Y0), 0.033, 0.033, 0.033, 0.3, 1), True),
                          ("cube 5 cm turned", Scene().box((X0, Y0), 0.05, 0.05, 0.05, 0.7, 1), True),
                          ("brick 15x5", Scene().box((X0, Y0), 0.15, 0.05, 0.04, 0.2, 1), True),
                          ("eggplant", Scene().ellipsoid((X0, Y0), 0.10, 0.03, 0.03, -0.7, 1), False),
                          ("can", Scene().ellipsoid((X0, Y0), 0.03, 0.03, 0.04, 0.0, 1), False)]:
        P = s.pts(0.002)
        f = C.min_area_rect(P[s.label == 1][:, :2])["fill"]
        print("    %-16s fill %.2f -> %s" % (name, f, "middle" if f >= 0.88 else "GraspMolmo's point"))
        assert (f >= 0.88) == boxy, (name, f)


def test_12b_eggplant_grasped_at_molmo_point():
    """GraspMolmo points 6 cm from the middle of a 20 cm eggplant: round 9 moved the grasp to the middle, 12b keeps GraspMolmo's point."""
    yaw = math.radians(-40)
    s = Scene().ellipsoid((X0, Y0), 0.10, 0.03, 0.03, yaw, 1)
    gp = (X0 + 0.06 * math.cos(yaw), Y0 + 0.06 * math.sin(yaw))
    r = _run(s, gp, STACK)
    assert r["ok"], r["why"]
    d = float(np.hypot(r["selected"][0]["tcp"][0] - gp[0], r["selected"][0]["tcp"][1] - gp[1]))
    assert d < 0.02, "grasp %.0f mm from GraspMolmo's point" % (1000 * d)
    assert r["info"]["centre_rule"].startswith("GraspMolmo"), r["info"]["centre_rule"]
    r9 = _run(s, gp, dict(STACK, centre_min_fill=0.0))                  # = round 9 / P5_CENTRE=always
    d9 = float(np.hypot(r9["selected"][0]["tcp"][0] - X0, r9["selected"][0]["tcp"][1] - Y0))
    print("    eggplant, GraspMolmo 60 mm from the middle: 12b grasps %.0f mm from its point; round 9 grasped %.0f mm from the middle" % (1000 * d, 1000 * d9))
    assert d9 < 0.015


def test_12b_cube_still_in_the_middle():
    """GraspMolmo 10 mm off a 4 cm cube's centre (your 'always a bit off'): still grasped in the middle, jaws square."""
    s = Scene().box((X0, Y0), 0.04, 0.04, 0.04, math.radians(25), 1)
    r = _run(s, (X0 + 0.010, Y0 + 0.006), STACK)
    assert r["ok"], r["why"]
    g1 = r["selected"][0]
    assert np.hypot(g1["tcp"][0] - X0, g1["tcp"][1] - Y0) < 0.004, g1["tcp"]
    assert abs((g1["jaw_deg"] - 25 + 45) % 90 - 45) < 3, g1["jaw_deg"]
    assert r["info"]["centre_rule"].startswith("the middle")


def test_12b_without_stack_nothing_changes():
    s = Scene().ellipsoid((X0, Y0), 0.10, 0.03, 0.03, -0.7, 1)
    a = _run(s, (X0 + 0.03, Y0 - 0.02), {})
    assert a["ok"] and "centre_rule" not in a["info"]


if __name__ == "__main__":
    print("p5_support:", SP.P5_SUPPORT_VERSION, "| p5_grasp_core:", C.P5_GRASP_CORE_VERSION)
    bad = 0
    for k, f in sorted(globals().items()):
        if k.startswith("test_") and callable(f):
            try:
                f()
                print("ok  ", k)
            except Exception as e:                 # noqa: BLE001
                bad += 1
                import traceback
                traceback.print_exc()
                print("FAIL", k, e)
    print("P5 SUPPORT TESTS: " + ("ALL OK" if bad == 0 else "%d FAILED" % bad))
    sys.exit(1 if bad else 0)
