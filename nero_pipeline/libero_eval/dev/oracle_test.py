#!/usr/bin/env python3
"""Integration test without the models: GraspMolmo -> the projected ground-truth position of the object of interest, SAM2 -> MuJoCo's
instance segmentation under the point. Everything else (calibration, pipeline 5's grasp + place cores, the OSC stages) is the real path.
  python dev/oracle_test.py libero_object 0-9 0-1 [out_dir]"""
import os
import sys
import json

import numpy as np

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, HERE)
import p5_libero as PL  # noqa: E402
import sim_cameras as SC  # noqa: E402
import run_eval as RE  # noqa: E402


class OracleModels:
    def __init__(self, env):
        self.env = env

    def _seg(self):
        sim = self.env.sim
        seg = sim.render(camera_name=SC.TOP_CAM, width=SC.TOP_W, height=SC.TOP_H, segmentation=True)[::-1]
        gid = seg[:, :, 1]
        m = sim.model
        root = np.full(gid.shape, -1)
        ok = (seg[:, :, 0] == 5) & (gid >= 0)                        # mjOBJ_GEOM
        root[ok] = m.body_rootid[m.geom_bodyid[gid[ok]]]
        return root

    def point(self, rgb, text):
        e = self.env.env
        names = e.obj_of_interest
        which = names[0] if text.startswith(PL.GRASP_PREFIX) else names[-1]
        o = e.objects_dict.get(which) or e.fixtures_dict.get(which)
        bid = self.env.sim.model.body_name2id(o.root_body)
        root = self._seg()
        vs, us = np.nonzero(root == self.env.sim.model.body_rootid[bid])
        if len(us) == 0:
            return {"uv": None, "answer": "not visible", "seconds": 0}
        i = np.argmin((us - us.mean()) ** 2 + (vs - vs.mean()) ** 2)
        return {"uv": [float(us[i]), float(vs[i])], "answer": "oracle %s" % which, "seconds": 0}

    def segment(self, rgb, uv):
        root = self._seg()
        r = root[int(round(uv[1])), int(round(uv[0]))]
        m = ((root == r) * 255).astype(np.uint8)
        return [m, m, m], [0.9, 0.9, 0.9], 0.0


def main():
    from libero.libero import benchmark, get_libero_path
    from libero.libero.envs import OffScreenRenderEnv
    import cv2
    suite, tasks, eps = sys.argv[1], RE.parse_range(sys.argv[2]), RE.parse_range(sys.argv[3])
    out = sys.argv[4] if len(sys.argv) > 4 else os.path.join(HERE, "dev", "out", "oracle")
    os.makedirs(out, exist_ok=True)
    ts = benchmark.get_benchmark_dict()[suite]()
    tot = 0
    for tid in tasks:
        task = ts.get_task(tid)
        env = OffScreenRenderEnv(bddl_file_name=os.path.join(get_libero_path("bddl_files"), task.problem_folder, task.bddl_file),
                                 camera_heights=128, camera_widths=128)
        for ep in eps:
            env.seed(0)
            env.reset()
            env.set_init_state(ts.get_task_init_states(tid)[ep])
            surf0 = float(env.env.table_offset[2]) if hasattr(env.env, "table_offset") else 0.0
            SC.place_top_camera(env.sim, surf0, (-0.05, 0.04))
            agent = PL.P5Agent(OracleModels(env), cfg=json.loads(os.environ.get('P5L_CFG', '{}')))
            rec = RE.Recorder(env.sim)
            rep = agent.run(env, task.language, surf0, 600, recorder=rec)
            ok = rep.get("success_step") is not None
            tot += ok
            print(tid, ep, "OK" if ok else "FAIL", rep.get("stage"), rep.get("why", ""), rep.get("steps"), rep.get("success_step"),
                  "| approach_err", rep.get("approach_err_mm"), "closed", rep.get("closed_width_mm"), "held", rep.get("held_after_lift"),
                  "| calib top", {k: round(v, 3) for k, v in rep.get("calib_top", {}).items()}, flush=True)
            if rep.get("grasp_summary"):
                print("   ", "\n    ".join(rep["grasp_summary"][:4]))
            pic = PL.look_picture(agent, rep)
            if pic is not None:
                cv2.imwrite(os.path.join(out, "%s_t%d_e%d.png" % (suite, tid, ep)), pic)
            rec.save(os.path.join(out, "%s_t%d_e%d.mp4" % (suite, tid, ep)))
            json.dump(rep, open(os.path.join(out, "%s_t%d_e%d.json" % (suite, tid, ep)), "w"), indent=1, default=str)
        env.close()
    print("TOTAL", tot, "of", len(tasks) * len(eps))


if __name__ == "__main__":
    main()
