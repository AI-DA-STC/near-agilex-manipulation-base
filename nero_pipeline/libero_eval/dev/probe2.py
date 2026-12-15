import os, sys, numpy as np, cv2, json
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import sim_cameras as SC
from libero.libero import benchmark, get_libero_path
from libero.libero.envs import OffScreenRenderEnv
OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "out")
b = benchmark.get_benchmark_dict()
ranges = {}
for suite in ["libero_spatial", "libero_object"]:
    ts = b[suite]()
    for tid in range(10):
        t = ts.get_task(tid)
        env = OffScreenRenderEnv(bddl_file_name=os.path.join(get_libero_path("bddl_files"), t.problem_folder, t.bddl_file), camera_heights=128, camera_widths=128)
        env.seed(0); env.reset()
        sim = env.sim
        allp = []
        for k, st in enumerate(ts.get_task_init_states(tid)[:50]):
            env.set_init_state(st)
            for n, o in env.env.objects_dict.items():
                allp.append(sim.data.body_xpos[sim.model.body_name2id(o.root_body)].copy())
        for n, o in env.env.fixtures_dict.items():
            allp.append(sim.data.body_xpos[sim.model.body_name2id(o.root_body)].copy())
        allp = np.array(allp)
        ranges[f"{suite}/{tid}"] = (allp.min(0).round(3).tolist(), allp.max(0).round(3).tolist())
        if tid in (0, 4):
            env.set_init_state(ts.get_task_init_states(tid)[0])
            for _ in range(5): env.step(np.zeros(7))
            surf = 0.9 if suite == "libero_spatial" else 0.0
            SC.place_top_camera(sim, surf, (-0.05, 0.05))
            top = SC.capture(sim, SC.TOP_CAM, SC.TOP_W, SC.TOP_H)
            wr = SC.capture(sim, SC.WRIST_CAM, SC.WRIST_W, SC.WRIST_H)
            print(suite, tid, "top calib", SC.check_calibration(sim, top), "\n   wrist calib", SC.check_calibration(sim, wr))
            cv2.imwrite(f"{OUT}/{suite}_{tid}_top.png", top["rgb"][:, :, ::-1]); cv2.imwrite(f"{OUT}/{suite}_{tid}_wrist.png", wr["rgb"][:, :, ::-1])
            # gripper geometry in the eef (grip_site) frame
            if tid == 0 and suite == "libero_spatial":
                m = sim.model
                sid = m.site_name2id("gripper0_grip_site")
                Rs, ps = sim.data.site_xmat[sid].reshape(3, 3), sim.data.site_xpos[sid]
                print("grip_site world", ps, "R\n", Rs.round(3))
                print("eef obs", env.env._get_observations()["robot0_eef_pos"])
                for g in range(m.ngeom):
                    bn = m.body_id2name(m.geom_bodyid[g])
                    if bn and ("gripper0" in bn or "right_hand" in bn or "link7" in bn):
                        # geom AABB in site frame
                        R = sim.data.geom_xmat[g].reshape(3, 3); p = sim.data.geom_xpos[g]
                        if m.geom_type[g] == 7:
                            mid = m.geom_dataid[g]; adr = m.mesh_vertadr[mid]; nv = m.mesh_vertnum[mid]; V = m.mesh_vert[adr:adr + nv] @ R.T + p
                        else:
                            s = m.geom_size[g]; V = p + np.array([[i, j, k] for i in (-1, 1) for j in (-1, 1) for k in (-1, 1)]) * s[:3] @ R.T if m.geom_type[g] == 6 else p[None]
                        Q = (V - ps) @ Rs
                        print("  geom", g, m.geom_id2name(g), bn, "type", m.geom_type[g], "grp", m.geom_group[g], "lo", Q.min(0).round(4), "hi", Q.max(0).round(4))
                print("gripper qpos", env.env._get_observations()["robot0_gripper_qpos"])
        env.close()
json.dump(ranges, open(f"{OUT}/ranges.json", "w"), indent=0)
for k, v in ranges.items(): print(k, v)
