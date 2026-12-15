"""the real rig's top camera in LIBERO: K, ray-cast calibration check, and the picture with the arm at candidate look poses"""
import os, sys, numpy as np, cv2
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import sim_cameras as SC, p5_libero as PL
from libero.libero import benchmark, get_libero_path
from libero.libero.envs import OffScreenRenderEnv
OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "out"); os.makedirs(OUT, exist_ok=True)
b = benchmark.get_benchmark_dict()
for suite, tid in [("libero_spatial", 0), ("libero_spatial", 4), ("libero_object", 0), ("libero_object", 5)]:
    ts = b[suite](); t = ts.get_task(tid)
    env = OffScreenRenderEnv(bddl_file_name=os.path.join(get_libero_path("bddl_files"), t.problem_folder, t.bddl_file), camera_heights=128, camera_widths=128)
    env.seed(0); env.reset(); env.set_init_state(ts.get_task_init_states(tid)[0])
    surf = float(env.env.table_offset[2]) if hasattr(env.env, "table_offset") else 0.0
    SC.place_top_camera(env.sim, surf, None)
    arm = PL.Arm(env, 400)
    arm.hold(10, grip=-1.0)
    p, R = arm.site(); _, pb = SC.base_pose(env.sim)
    ims = []
    for lx, lh in [(None, None), (0.12, 0.50), (0.05, 0.55)]:
        if lx is not None:
            arm.move(np.array([lx, 0.0, surf - pb[2] + lh]), R, tol=0.01, max_steps=60)
        cap = SC.capture(env.sim, SC.TOP_CAM, SC.TOP_W, SC.TOP_H)
        im = cap["rgb"][:, :, ::-1].copy()
        cv2.putText(im, "%s t%d look %s site %s" % (suite, tid, lx, np.round(arm.site()[0], 2)), (5, 15), 0, 0.45, (0, 0, 255), 1)
        ims.append(im)
    print(suite, tid, "K", np.round(cap["K"], 2).tolist(), "cam in base", np.round(cap["t"], 3), "calib", SC.check_calibration(env.sim, cap, n=400))
    cv2.imwrite(os.path.join(OUT, "nero_%s_t%d.png" % (suite, tid)), np.hstack(ims))
    env.close()
