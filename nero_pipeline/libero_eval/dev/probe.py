import os, numpy as np
from libero.libero import benchmark, get_libero_path
from libero.libero.envs import OffScreenRenderEnv
import robosuite; print("robosuite", robosuite.__version__)
b=benchmark.get_benchmark_dict()
for suite,tid in [("libero_spatial",0),("libero_object",0)]:
    ts=b[suite](); t=ts.get_task(tid)
    env=OffScreenRenderEnv(bddl_file_name=os.path.join(get_libero_path("bddl_files"),t.problem_folder,t.bddl_file),camera_heights=128,camera_widths=128)
    env.seed(0); env.reset(); obs=env.set_init_state(ts.get_task_init_states(tid)[0])
    sim=env.sim; m=sim.model
    print(suite, [m.camera_id2name(i) for i in range(m.ncam)])
    for i in range(m.ncam): print("  cam",m.camera_id2name(i),m.cam_pos[i],m.cam_quat[i],m.cam_fovy[i], m.cam_bodyid[i])
    print(" robot base", sim.data.get_body_xpos("robot0_base"), "eef", obs["robot0_eef_pos"], obs["robot0_eef_quat"], "grip", obs["robot0_gripper_qpos"])
    print(" objects:", list(env.env.objects_dict.keys()))
    for n,o in env.env.objects_dict.items():
        bid=sim.model.body_name2id(o.root_body); print("  ",n,np.round(sim.data.body_xpos[bid],3))
    # geom extents per object
    for n,o in env.env.objects_dict.items():
        gs=[g for g in range(m.ngeom) if m.geom_bodyid[g] in [m.body_name2id(b_) for b_ in o.bodies] ] if hasattr(o,'bodies') else []
        pts=[]
        for g in gs:
            if m.geom_type[g]==7: # mesh
                mid=m.geom_dataid[g]; adr=m.mesh_vertadr[mid]; nv=m.mesh_vertnum[mid]
                v=m.mesh_vert[adr:adr+nv]; R=sim.data.geom_xmat[g].reshape(3,3); pts.append(v@R.T+sim.data.geom_xpos[g])
            else:
                pts.append(sim.data.geom_xpos[g][None]+np.array([[-1,-1,-1],[1,1,1]])*m.geom_size[g][:3])
        if pts:
            P=np.vstack(pts); print("   extent",n,np.round(P.min(0),3),np.round(P.max(0),3),np.round(P.max(0)-P.min(0),3))
    print(" ctrl", env.env.robots[0].controller.__class__.__name__, env.env.robots[0].controller.output_max, env.env.control_freq)
    print(" table", [k for k in env.env.__dict__ if 'table' in k.lower()], getattr(env.env,'table_full_size',None), getattr(env.env,'table_offset',None))
    env.close()
