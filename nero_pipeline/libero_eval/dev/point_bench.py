#!/usr/bin/env python3
"""RSI helper: how often does GraspMolmo (pipeline 5's exact questions) point at the RIGHT object / target, per camera setup?
Ground truth = MuJoCo's segmentation in the same camera. Dev seeds only (900000+).
  python dev/point_bench.py <spool> <suite> <tasks> <episodes> <out.json>"""
import json
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, HERE)
import p5_libero as PL  # noqa: E402
import sim_cameras as SC  # noqa: E402
import run_eval as RE  # noqa: E402

SETUPS = {                       # name: (camera, w, h, top height or None)
    "top075": (SC.TOP_CAM, 640, 480, 0.75),
    "top060": (SC.TOP_CAM, 640, 480, 0.60),
    "wrist_start": (SC.WRIST_CAM, 640, 480, None),
}


def seg_roots(sim, cam, w, h):
    seg = sim.render(camera_name=cam, width=w, height=h, segmentation=True)[::-1]
    gid = seg[:, :, 1]
    root = np.full(gid.shape, -1)
    ok = (seg[:, :, 0] == 5) & (gid >= 0)
    root[ok] = sim.model.body_rootid[sim.model.geom_bodyid[gid[ok]]]
    return root


def hit(root, uv, want, r=4):
    if uv is None:
        return False
    u, v = int(round(uv[0])), int(round(uv[1]))
    H, W = root.shape
    win = root[max(0, v - r):min(H, v + r + 1), max(0, u - r):min(W, u + r + 1)]
    return bool((win == want).any())


def main():
    from libero.libero import benchmark, get_libero_path
    from libero.libero.envs import OffScreenRenderEnv
    spool, suite, tasks, eps, out = sys.argv[1], sys.argv[2], RE.parse_range(sys.argv[3]), RE.parse_range(sys.argv[4]), sys.argv[5]
    models = PL.Models(spool, "pb_" + suite)
    ts = benchmark.get_benchmark_dict()[suite]()
    rows = []
    for tid in tasks:
        task = ts.get_task(tid)
        src, tgt = PL.parse_instruction(task.language)
        env = OffScreenRenderEnv(bddl_file_name=os.path.join(get_libero_path("bddl_files"), task.problem_folder, task.bddl_file),
                                 camera_heights=128, camera_widths=128)
        for ep in eps:
            seed = 900000 + 1000 * tid + ep
            env.seed(seed)
            np.random.seed(seed)
            env.reset()
            for _ in range(10):
                env.step(np.r_[np.zeros(6), -1.0])
            sim = env.sim
            e = env.env
            surf = float(e.table_offset[2]) if hasattr(e, "table_offset") else 0.0
            ob = e.objects_dict.get(e.obj_of_interest[0])
            tg = e.objects_dict.get(e.obj_of_interest[-1]) or e.fixtures_dict.get(e.obj_of_interest[-1])
            want_o = sim.model.body_rootid[sim.model.body_name2id(ob.root_body)]
            want_t = sim.model.body_rootid[sim.model.body_name2id(tg.root_body)]
            for name, (cam, w, h, th) in SETUPS.items():
                if th is not None:
                    SC.TOP_HEIGHT = th
                    SC.place_top_camera(sim, surf, (-0.05, 0.04))
                rgb = sim.render(camera_name=cam, width=w, height=h)[::-1].copy()
                root = seg_roots(sim, cam, w, h)
                g = models.point(rgb, "%spick up the %s" % (PL.GRASP_PREFIX, src))
                p = models.point(rgb, "Point to the center of the %s." % tgt)
                vis = bool((root == want_o).any())
                rows.append({"suite": suite, "task": tid, "ep": ep, "setup": name, "obj_visible": vis,
                             "grasp_hit": hit(root, g["uv"], want_o), "place_hit": hit(root, p["uv"], want_t),
                             "grasp_uv": g["uv"], "place_uv": p["uv"], "grasp_answer": g["answer"][:200]})
                print(json.dumps({k: rows[-1][k] for k in ("task", "ep", "setup", "obj_visible", "grasp_hit", "place_hit")}), flush=True)
                if ep == eps[0]:
                    import cv2
                    im = rgb[:, :, ::-1].copy()
                    for uv, col in ((g["uv"], (255, 255, 0)), (p["uv"], (255, 0, 255))):
                        if uv:
                            cv2.circle(im, (int(uv[0]), int(uv[1])), 7, col, 2)
                    os.makedirs(os.path.join(os.path.dirname(out), "pb_img"), exist_ok=True)
                    cv2.imwrite(os.path.join(os.path.dirname(out), "pb_img", "%s_t%d_%s.png" % (suite, tid, name)), im)
        env.close()
    json.dump(rows, open(out, "w"), indent=0)
    for name in SETUPS:
        R = [r for r in rows if r["setup"] == name]
        print("%s %s: grasp on the right object %d/%d, place on the target %d/%d, object visible %d/%d" % (
            suite, name, sum(r["grasp_hit"] for r in R), len(R), sum(r["place_hit"] for r in R), len(R), sum(r["obj_visible"] for r in R), len(R)))


if __name__ == "__main__":
    main()
