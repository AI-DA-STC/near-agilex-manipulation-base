"""oracle run of one episode with per-step logging of the grip_site, its target, the gripper's contacts and the object's true box."""
import os, sys, numpy as np
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import p5_libero as PL, sim_cameras as SC
from oracle_test import OracleModels
from libero.libero import benchmark, get_libero_path
from libero.libero.envs import OffScreenRenderEnv
import cv2
suite, tid, ep = sys.argv[1], int(sys.argv[2]), int(sys.argv[3])
ts = benchmark.get_benchmark_dict()[suite](); task = ts.get_task(tid)
env = OffScreenRenderEnv(bddl_file_name=os.path.join(get_libero_path("bddl_files"), task.problem_folder, task.bddl_file), camera_heights=128, camera_widths=128)
env.seed(0); env.reset(); env.set_init_state(ts.get_task_init_states(tid)[ep])
surf0 = float(env.env.table_offset[2]) if hasattr(env.env, "table_offset") else 0.0
SC.place_top_camera(env.sim, surf0, (-0.05, 0.04))
sim = env.sim; m = sim.model
obj = env.env.objects_dict[env.env.obj_of_interest[0]]
oroot = m.body_name2id(obj.root_body)
log = []; frames = []
orig_move = PL.Arm.move
def move(self, p_tgt, R_tgt, **kw):
    r = orig_move(self, p_tgt, R_tgt, **kw)
    p, R = self.site()
    log.append(("move", self.steps, np.round(p_tgt, 4).tolist(), np.round(p, 4).tolist(), round(1000 * np.linalg.norm(p_tgt - p), 1), r[0]))
    return r
PL.Arm.move = move
def rec(arm):
    cons = set()
    for i in range(sim.data.ncon):
        c = sim.data.contact[i]
        b1, b2 = m.body_id2name(m.geom_bodyid[c.geom1]), m.body_id2name(m.geom_bodyid[c.geom2])
        if ("gripper0" in b1 or "gripper0" in b2 or "robot0" in b1 or "robot0" in b2) and not (("robot0" in b1 or "gripper0" in b1) and ("robot0" in b2 or "gripper0" in b2)):
            cons.add((b1, b2))
    p, R = arm.site()
    if cons and arm.steps % 3 == 0:
        log.append(("contact", arm.steps, sorted(cons), np.round(p, 4).tolist(), round(arm.width() * 1000, 1)))
    if 60 < arm.steps < 260 and arm.steps % 10 == 0:
        a = sim.render(camera_name="frontview", width=320, height=320)[::-1]
        s = sim.render(camera_name="sideview", width=320, height=320)[::-1]
        f = np.hstack([a, s]).copy(); cv2.putText(f, str(arm.steps), (5, 15), 0, 0.5, (255, 0, 0), 1); frames.append(f)
agent = PL.P5Agent(OracleModels(env))
rep = agent.run(env, task.language, surf0, 400, recorder=rec)
for l in log: print(l)
G = rep.get("grasp", {})
print("grasp", G)
# object true box (all its geoms' AABBs) in base frame
pts = []
for g in range(m.ngeom):
    if m.body_rootid[m.geom_bodyid[g]] == oroot and m.geom_type[g] == 7:
        mid = m.geom_dataid[g]; a = m.mesh_vertadr[mid]; n = m.mesh_vertnum[mid]
        pts.append(m.mesh_vert[a:a + n] @ sim.data.geom_xmat[g].reshape(3, 3).T + sim.data.geom_xpos[g])
P = SC.to_base(sim, np.vstack(pts)); print("object box (base, now)", P.min(0).round(4), P.max(0).round(4))
print({k: rep.get(k) for k in ("stage", "why", "approach_err_mm", "closed_width_mm", "held_after_lift", "transit", "place")})
cv2.imwrite(os.path.join(os.path.dirname(os.path.abspath(__file__)), "out", "debug_frames.png"), np.vstack(frames[:12])[:, :, ::-1])
