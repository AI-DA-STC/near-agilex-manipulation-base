#!/usr/bin/env python3
"""run_eval.py - pipeline 5 on LIBERO episodes (one sim process; several run side by side and share the model workers).

  python run_eval.py --run-dir runs/<name> --spool <spool> --suite libero_object --tasks 0-9 --episodes 0-99 --shard 3/8

Episodes: 0-49 start from LIBERO's official init states (init_states[ep]); 50-99 from LIBERO's own placement sampler (env.reset() with seed
100000 + 1000 * task + ep) - the benchmark ships 50 init states per task and 100 episodes were asked for. --dev uses seeds 900000+ (never the
evaluation's) for the improvement rounds.
Per episode: runs/<name>/<suite>/task<k>/ep<NNN>.json (the full report; an existing one is skipped = resumable),
  failures: ep<NNN>.mp4 (agentview | top camera | wrist camera) + ep<NNN>_look.png (GraspMolmo's points, SAM2's masks, grasp, place)
  successes: the FIRST one per task keeps its video as success_ep<NNN>.mp4 (+ look picture); the others are deleted.
"""
import argparse
import json
import os
import sys
import time
import traceback

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

MAX_STEPS = {"libero_spatial": 220, "libero_object": 280}     # the budgets LIBERO policies are evaluated with (OpenVLA's eval scripts)


def parse_range(s):
    out = []
    for part in s.split(","):
        if "-" in part:
            a, b = part.split("-")
            out += list(range(int(a), int(b) + 1))
        elif part:
            out.append(int(part))
    return out


class Recorder:
    def __init__(self, sim, every=1):
        import sim_cameras as SC
        self.SC, self.sim, self.every, self.frames, self.n = SC, sim, every, [], 0

    def __call__(self, arm=None):
        self.n += 1
        if (self.n - 1) % self.every:
            return
        import cv2
        a = self.sim.render(camera_name="agentview", width=256, height=256)[::-1]
        t = self.sim.render(camera_name=self.SC.TOP_CAM, width=320, height=240)[::-1]
        w = self.sim.render(camera_name=self.SC.WRIST_CAM, width=320, height=240)[::-1]
        t = cv2.resize(t, (341, 256))
        w = cv2.resize(w, (341, 256))
        f = np.hstack([a, t, w]).copy()
        cv2.putText(f, "step %d" % self.n, (5, 15), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 1)
        self.frames.append(f)

    def save(self, path, fps=20):
        import imageio
        if not self.frames:
            return
        imageio.mimwrite(path, self.frames, fps=fps, quality=6, macro_block_size=1)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--run-dir", required=True)
    ap.add_argument("--spool", required=True)
    ap.add_argument("--suite", required=True)
    ap.add_argument("--tasks", default="0-9")
    ap.add_argument("--episodes", default="0-99")
    ap.add_argument("--shard", default="0/1")
    ap.add_argument("--budget", type=int, default=600, help="hard step cap per episode (success within LIBERO's own budget is also reported)")
    ap.add_argument("--dev", action="store_true")
    ap.add_argument("--no-video", action="store_true")
    ap.add_argument("--cfg", default="{}", help="JSON overrides for the agent (improvement rounds)")
    a = ap.parse_args()

    from libero.libero import benchmark, get_libero_path
    from libero.libero.envs import OffScreenRenderEnv
    import p5_libero as PL
    import sim_cameras as SC
    import cv2

    k, n = (int(x) for x in a.shard.split("/"))
    jobs = [(t, e) for t in parse_range(a.tasks) for e in parse_range(a.episodes)]
    jobs = jobs[k::n]
    ts = benchmark.get_benchmark_dict()[a.suite]()
    cfg = json.loads(a.cfg)
    models = PL.Models(a.spool, "%s_s%d" % (a.suite, k))
    agent = PL.P5Agent(models, cfg=cfg)
    env, env_task = None, None
    for tid, ep in jobs:
        tdir = os.path.join(a.run_dir, a.suite, "task%d" % tid)
        os.makedirs(tdir, exist_ok=True)
        out_json = os.path.join(tdir, "ep%03d.json" % ep)
        if os.path.exists(out_json):
            continue
        task = ts.get_task(tid)
        if env_task != tid:
            if env is not None:
                env.close()
            env = OffScreenRenderEnv(bddl_file_name=os.path.join(get_libero_path("bddl_files"), task.problem_folder, task.bddl_file),
                                     camera_heights=128, camera_widths=128)
            env_task = tid
        rep = {"suite": a.suite, "task_id": tid, "episode": ep, "instruction": task.language, "dev": a.dev}
        t0 = time.time()
        try:
            if a.dev:
                seed = 900000 + 1000 * tid + ep
            elif ep >= 50:
                seed = 100000 + 1000 * tid + ep
            else:
                seed = None
            env.seed(0 if seed is None else seed)
            np.random.seed(0 if seed is None else seed)
            env.reset()
            if seed is None:
                env.set_init_state(ts.get_task_init_states(tid)[ep])
                rep["init"] = "official init_states[%d]" % ep
            else:
                rep["init"] = "LIBERO placement sampler, seed %d" % seed
            sim = env.sim
            surf0 = float(getattr(env.env, "table_offset", (0, 0, 0.0))[2]) if hasattr(env.env, "table_offset") else 0.0
            SC.place_top_camera(sim, surf0, (-0.05, 0.04))
            rec = None if a.no_video else Recorder(sim)
            agent.res = agent.mask = agent.cmask = agent.top = None
            agent.run(env, task.language, surf0, a.budget, recorder=rec, rep=rep)
        except Exception as e:                                          # noqa: BLE001
            rep.update(stage=rep.get("stage", "?"), error="%s: %s" % (type(e).__name__, e), trace=traceback.format_exc()[-1500:])
            rec = locals().get("rec")
        ss = rep.get("success_step")
        rep["success"] = ss is not None
        rep["success_within_libero_budget"] = ss is not None and ss <= MAX_STEPS.get(a.suite, 10 ** 9)
        rep["libero_budget"] = MAX_STEPS.get(a.suite)
        rep["wall_s"] = round(time.time() - t0, 1)
        pic = None
        try:
            pic = PL.look_picture(agent, rep)
        except Exception as e:                                          # noqa: BLE001
            rep["picture_error"] = str(e)
        keep_video = None
        if not rep["success"]:
            keep_video = os.path.join(tdir, "ep%03d.mp4" % ep)
            if pic is not None:
                cv2.imwrite(os.path.join(tdir, "ep%03d_look.png" % ep), pic)
        else:
            try:                                                        # the first success of the task keeps its video (any shard)
                fd = os.open(os.path.join(tdir, "success_video.claim"), os.O_CREAT | os.O_EXCL | os.O_WRONLY)
                os.write(fd, str(ep).encode())
                os.close(fd)
                keep_video = os.path.join(tdir, "success_ep%03d.mp4" % ep)
                if pic is not None:
                    cv2.imwrite(os.path.join(tdir, "success_ep%03d_look.png" % ep), pic)
            except FileExistsError:
                pass
        if keep_video and rec is not None:
            try:
                rec.save(keep_video)
                rep["video"] = os.path.basename(keep_video)
            except Exception as e:                                      # noqa: BLE001
                rep["video_error"] = str(e)
        with open(out_json + ".tmp", "w") as f:
            json.dump(rep, f, indent=1, default=lambda o: o.tolist() if hasattr(o, "tolist") else str(o))
        os.replace(out_json + ".tmp", out_json)
        print("[%s s%d] %s task %d ep %d: %s (stage %s, %s steps, %.0f s) %s" % (
            time.strftime("%H:%M:%S"), k, a.suite, tid, ep, "SUCCESS" if rep["success"] else "fail", rep.get("stage"), rep.get("steps"),
            rep["wall_s"], (rep.get("why") or rep.get("error") or "")[:120]), flush=True)
    if env is not None:
        env.close()


if __name__ == "__main__":
    main()
