#!/usr/bin/env python3
"""PIPELINE 5 episodes (p5-episodes-v1): run the same pick-and-place N times (plan + EXECUTE each time, via p5_fast_go.sh) and record every
round: wall time, time before planning, planning, execution, outcome, where and why it failed, and (asked after each round) whether the object
really ended up at the target. A failed round ends there, is recorded, and the next round starts.

    bash p5_episodes.sh "eggplant" "the middle of the basket"          10 rounds, pausing between rounds (like p5_go.sh, 10 times)
    bash p5_episodes.sh "yellow cube" "the green cube" -n 5            5 rounds
    bash p5_episodes.sh "carrot"                                       the target defaults to "plate" (as in p5_go.sh)
    bash p5_episodes.sh --no-pause --gap 20                no questions; 20 s countdown between rounds (reset the scene meanwhile)

Between rounds (default): "did it land? [y/n]", then Enter when the scene is reset and the arm is clear (q = stop). That pause is not timed.
SAFETY: the arm moves on its own in every round. p5_stop.sh must be running (checked) - SPACE stops the arm and ends that round (recorded
as 'stopped'); the runner then pauses. A round longer than --timeout is interrupted, MoveIt is told to stop, and it is recorded as 'timeout'.
Results: ~/p5_episodes/<date_time>/episodes.csv (every detail), summary.txt, logs/epNN.txt, epNN/ (everything the trial used)
v4: before every trial p5_health.sh checks that everything is up and fresh (not ok -> checked again; still not -> you decide / the run stops);
    every trial gets a CAUSE (category column, see CATEGORIES); the trial's files are kept in epNN/ (pictures, masks, grasp/place reports,
    the camera snapshot p5_replay.py reruns, the wrist points, the plan, its logs) - --no-artifacts keeps none;
    bash p5_episodes.sh --report   success rate and causes per task over ALL runs (--since 2026-12-09 for a part)
"""
import argparse
import csv
import json
import os
import queue
import re
import shutil
import signal
import statistics
import subprocess
import sys
import threading
import time

P5_EPISODES_VERSION = "p5-episodes-v4"   # v4: health check, a cause per trial, the trial's files, --report | v3: a short summary (Ep, Result, Round, Plan, MTC, Exec) |   # v2: what to pick / where to place as plain words, like p5_plan.sh / p5_go.sh
P5 = os.path.dirname(os.path.abspath(__file__)) if os.path.basename(os.path.dirname(os.path.abspath(__file__))) == "pipeline5" else \
    os.path.expanduser("~/nero_pipeline_launch/pipeline5")
FAST_ENV = {"P5_EARLY_WRIST": "1", "P5_ONE_CLIENT": "1", "P5_BG_PICTURE": "1", "P2_GRASP_FALLBACKS": "0", "P2_PLACE_YAW_RANGE_DEG": "60",
            "P5_MTC_MAX_SOLUTIONS": "3", "P5_MTC_RETRY": "1", "P5_QUICK_START": "1", "P5_FAST_PREP": "1", "P5_PLACE_MATCH": "1"}
STEP_RE = re.compile(r"^\[(\d+)\]\s+[\d.]+ s\s+(.*\S)")
TIMING_RE = re.compile(r"^\s+(\d+)\s{2}(.+?)\s{2,}([\d.]+) s")
TOTAL_RE = re.compile(r"^\s+TOTAL\s+([\d.]+) s")
MOTION_RE = re.compile(r"total motion time ([\d.]+) s")
FAIL_RE = re.compile(r"STOP:|FAILED|NOT EXECUTED|DID NOT COMPLETE|REFUSED|MTC CRASHED|NOT CONFIRMED|TIMEOUT|Timed out")   # the pipeline writes failures in capitals
HARMLESS = ("rcl_shutdown already called", "harmless")              # MTC's exit message after the plan is saved (every run)
FIELDS = ["episode", "start", "result", "at_target", "category", "failed_at", "reason", "wall_s", "before_plan_s", "plan_s", "mtc_s", "exec_s", "motion_s",
          "grasp_r_m", "health", "log", "files"]
GRASP_RE = re.compile(r"Grasp in base_link: \(([-\d.]+), ([-\d.]+), ([-\d.]+)\)")
STAGE_RE = re.compile(r"Failing stage\(s\):\s*\n\s*(?:\[[^\]]*\]\s*)?(?:\[python3-1\]\s*)?(.*)")


def classify(r, log_text=""):
    """PIPELINE 5 round 10: one cause per trial (pure, tested offline). r: a CSV row; log_text: the trial's log. -> a short label."""
    res, why, t = r.get("result", ""), r.get("reason", "") or "", log_text or ""
    if res == "executed":
        return "missed: did not end up at the target" if r.get("at_target") == "n" else "success"
    if res == "timeout":
        return "timeout"
    if res == "stopped" or "code -7" in why:
        return "stopped by you (STOP / Ctrl+C)"
    if res == "not started" or why.startswith("health"):
        return "not started: health check failed"
    if "fusion node does not answer" in why or "is start_pipeline5.sh running" in why:
        return "pipeline not ready"
    if "reach initial" in why or "start-pose move failed" in why or "start pose" in r.get("failed_at", "").lower() and "FAILED" in why:
        return "start pose not reached"
    if "NO GRASP" in why:
        return "no grasp: object out of reach" if "from the arm's base" in why else "no grasp: object too wide" if "wide" in why else "no grasp: other"
    if "MTC CRASHED" in why:
        return "MTC crashed"
    if "REFUSING to execute" in why and "turns" in why:
        return "plan refused: a joint turns too far"
    if "would be stopped by MoveIt" in why or "every solution (" in why:
        return "plan refused: obstacle on the path"
    if "REFUSED" in why:
        return "plan refused: other"
    if "Planning FAILED" in why or "PLANNING FAILED" in why:
        st = STAGE_RE.findall(t)
        st = st[-1] if st else ""
        if "p5_wrist" in st:
            return "plan: wrist-camera box in the way"
        if "p3_obst" in st:
            return "plan: top-camera box in the way"
        if "min_fraction" in st:
            return "plan: straight approach / lift blocked"
        if "no IK" in st and "pregrasp" in st:
            return "plan: grasp out of reach (no IK)"
        if "no IK" in st and "place" in st:
            return "plan: place out of reach (no IK)"
        return "plan: other" + (" (%s)" % st[:40] if st else "")
    if "code -3" in why:
        return "execute: obstacle on the path (-3)"
    if "code -4" in why:
        return "execute: gripper failed (-4)" if re.search(r"gripper[^\n]*error_code\.val = -4", t) else "execute: controller failed (-4)"
    if "never received" in why or "REJECTED" in why:
        return "execute: goal lost / rejected"
    if "no saved plan" in why:
        return "execute: no plan saved"
    return "other: " + why[:50] if why else "other"


def grasp_r(lines):
    for l in lines:
        m = GRASP_RE.search(l)
        if m:
            return "%.3f" % (float(m.group(1)) ** 2 + float(m.group(2)) ** 2) ** 0.5
    return ""


def keep_files(dest, since, home=None, log_lines=()):
    """Copy what this trial used into dest (only files written since the trial started). -> number of files, MB."""
    home = home or os.path.expanduser("~")
    p3, p5r = os.path.join(home, "p3_runs"), os.path.join(home, "p5_runs")
    cands = [os.path.join(p3, "latest", f) for f in (os.listdir(os.path.join(p3, "latest")) if os.path.isdir(os.path.join(p3, "latest")) else [])]
    cands += [os.path.join(p3, f) for f in ("p5_grasp_latest.json", "p5_place_latest.json", "p5_relay_latest.json", "p5_plan_latest.json",
                                           "p5_plan_latest.bin", "p5_plan_latest.bin.used", "p5_plan_latest.bin.refused")]
    snaps = os.path.join(p3, "p5_snaps")
    if os.path.isdir(snaps):
        cands += [os.path.join(snaps, f) for f in os.listdir(snaps)]
    cands += [os.path.join(p5r, "wrist_points_latest.npz")]
    if os.path.isdir(os.path.join(p5r, "latest")):
        cands += [os.path.join(p5r, "latest", f) for f in os.listdir(os.path.join(p5r, "latest"))]
    for l in log_lines:                                            # the go / exec logs the trial names
        m = re.search(r"(/\S+/go_logs/\S+\.txt)", l)
        if m:
            cands.append(m.group(1))
    gl = os.path.join(p3, "go_logs")
    if os.path.isdir(gl):
        cands += [os.path.join(gl, f) for f in os.listdir(gl) if f.startswith("exec_")]
    n, size = 0, 0
    for c in dict.fromkeys(cands):
        try:
            if os.path.isfile(c) and os.path.getmtime(c) >= since - 2:
                os.makedirs(dest, exist_ok=True)
                shutil.copy2(c, os.path.join(dest, os.path.basename(c)))
                n, size = n + 1, size + os.path.getsize(c)
        except OSError:
            pass
    return n, size / 1e6


def health_check(p5=None, timeout=25.0):
    """-> (ok, text). Runs p5_health.sh; a missing script or a check that cannot run counts as ok (with a note)."""
    sh = os.path.join(p5 or P5, "p5_health.sh")
    if not os.path.isfile(sh):
        return True, "no p5_health.sh (round 10 not installed) - not checked"
    try:
        r = subprocess.run(["bash", sh], capture_output=True, text=True, timeout=timeout)
    except subprocess.TimeoutExpired:
        return False, "health check took longer than %.0f s" % timeout
    lines = [l for l in r.stdout.splitlines() if l.strip()]
    if r.returncode == 3:
        return True, "health check could not run (ROS not loaded?) - not checked"
    return r.returncode == 0, (lines[-1] if lines else "no output") + ("" if r.returncode == 0 else " | " + " | ".join(l for l in lines if l.startswith("FAIL"))[:300])


class Episode:
    """Reads one round's output lines (with their arrival times) and works out what happened."""

    def __init__(self):
        self.t0 = time.time()
        self.first_step = self.exec_start = self.exec_end = None
        self.step, self.steps, self.plan_total, self.motion, self.fail = None, {}, None, None, None
        self.executed_ok = self.exec_failed = self.not_executed = False
        self.lines = []

    def feed(self, line, t=None):
        t = time.time() if t is None else t
        self.lines.append(line)
        m = STEP_RE.match(line)
        if m:
            self.step = m.group(2)
            if self.first_step is None:
                self.first_step = t
        m = TIMING_RE.match(line)
        if m:
            self.steps[m.group(2).strip()] = float(m.group(3))
        m = TOTAL_RE.match(line)
        if m:
            self.plan_total = float(m.group(1))
        m = MOTION_RE.search(line)
        if m:
            self.motion = float(m.group(1))
        if line.startswith("EXECUTING"):
            self.exec_start, self.step = t, "execute"
        if line.startswith("EXECUTED: every segment succeeded"):
            self.executed_ok, self.exec_end = True, t
        if "EXECUTION DID NOT COMPLETE" in line:
            self.exec_failed, self.exec_end = True, t
        if line.startswith("NOT EXECUTED"):
            self.not_executed = True
        if self.fail is None and not TIMING_RE.match(line) and FAIL_RE.search(line) and not any(h in line for h in HARMLESS):
            self.fail = line.strip()[:200]

    def row(self, k, rc, end, timeout=False, stopped=False):
        if self.executed_ok and rc == 0:
            result = "executed"
        elif timeout:
            result = "timeout"
        elif stopped:
            result = "stopped"
        else:
            result = "failed"
        mtc = next((v for n, v in self.steps.items() if n.startswith("MTC")), None)
        f = lambda v: "" if v is None else "%.1f" % v
        return {"episode": k, "start": time.strftime("%H:%M:%S", time.localtime(self.t0)), "result": result, "at_target": "",
                "failed_at": "" if result == "executed" else (self.step or "before step 1"),
                "reason": "" if result == "executed" else (("timeout after %.0f s" % (end - self.t0)) if timeout else
                                                           "stopped (p5_stop / Ctrl+C)" if stopped and not self.fail else (self.fail or "exit code %s" % rc)),
                "wall_s": f(end - self.t0), "before_plan_s": f(self.first_step - self.t0 if self.first_step else None), "plan_s": f(self.plan_total),
                "mtc_s": f(mtc), "exec_s": f(self.exec_end - self.exec_start if self.exec_start and self.exec_end else None), "motion_s": f(self.motion)}


def stop_running(script):
    """-> True if a p5_stop.py is running."""
    for d in os.listdir("/proc"):
        if d.isdigit():
            try:
                if b"p5_stop.py" in open("/proc/%s/cmdline" % d, "rb").read():
                    return True
            except OSError:
                pass
    return False


def moveit_stop():
    """Tell MoveIt to stop what it executes (what RViz's Stop button does) - used after a timeout during execution."""
    try:
        subprocess.run(["ros2", "topic", "pub", "--once", "/trajectory_execution_event", "std_msgs/msg/String", "{data: stop}"],
                       capture_output=True, timeout=15)
    except Exception:                                              # noqa: BLE001
        pass


def run_round(k, cmd, env, log_path, timeout, out=print):
    ep = Episode()
    q = queue.Queue()
    with open(log_path, "w") as log:
        p = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL, text=True, bufsize=1, env=env,
                             start_new_session=True)
        threading.Thread(target=lambda: [q.put((l, time.time())) for l in p.stdout] + [q.put((None, time.time()))], daemon=True).start()
        timed_out = False
        while True:
            try:
                line, t = q.get(timeout=0.5)
            except queue.Empty:
                line = t = None
                if time.time() - ep.t0 > timeout and not timed_out:
                    timed_out = True
                    out("[ep %d] TIMEOUT after %.0f s - interrupting this round%s" % (k, timeout, " and telling MoveIt to stop" if ep.exec_start and not ep.exec_end else ""))
                    try:
                        os.killpg(p.pid, signal.SIGINT)
                    except OSError:
                        pass
                    if ep.exec_start and not ep.exec_end:
                        moveit_stop()
                    threading.Timer(10.0, lambda: (os.killpg(p.pid, signal.SIGKILL) if p.poll() is None else None)).start()
                continue
            if line is None:
                break
            line = line.rstrip("\n")
            log.write(line + "\n")
            log.flush()
            ep.feed(line, t)
            out("[ep %d] %s" % (k, line))
        rc = p.wait()
    stopped = (rc in (-signal.SIGINT, 130, -signal.SIGTERM)) and not timed_out and not ep.executed_ok
    r = ep.row(k, rc, time.time(), timeout=timed_out, stopped=stopped)
    r["log"] = log_path
    r["_moved"] = ep.exec_start is not None            # the arm executed (part of) a plan
    r["grasp_r_m"] = grasp_r(ep.lines)
    r["_lines"] = ep.lines
    return r


def outcome(r):
    """success (executed, and not answered 'no') | missed (executed, but not at the target) | failed / stopped / timeout"""
    if r["result"] == "executed":
        return "missed" if r["at_target"] == "n" else "success"
    return r["result"]


def summarize(rows, task, target):
    """-> the summary text: two lines, a table (Ep, Result, Round, Plan, MTC, Exec), the mean of the successful rounds, why the others ended."""
    n = len(rows)
    ok = [r for r in rows if outcome(r) == "success"]
    asked = any(r["at_target"] in ("y", "n") for r in rows)
    cols = ("wall_s", "plan_s", "mtc_s", "exec_s")
    cell = lambda v: ("%.1f s" % float(v)) if v not in ("", None) else "-"
    lines = ["summary:", "  %s -> %s, %d round(s)" % (task, target, n),
             "  success %d/%d%s" % (len(ok), n, "" if asked else " (executed without error; not asked whether it landed)"), "",
             "  Ep  Result    Round     Plan      MTC       Exec"]
    for r in rows:
        lines.append(("  %-3s %-9s %s" % (r["episode"], outcome(r), "".join("%-10s" % cell(r[k]) for k in cols))).rstrip())
    if ok:
        mean = lambda k: [float(r[k]) for r in ok if r[k] != ""]
        lines.append(("  %-13s %s" % ("mean", "".join("%-10s" % ("%.1f s" % (sum(mean(k)) / len(mean(k))) if mean(k) else "-") for k in cols))).rstrip())
    bad = [r for r in rows if outcome(r) != "success"]
    if bad:
        lines += ["", "  why:"] + ["  %-3s %s%s" % (r["episode"], r.get("category") or outcome(r),
                                                   "" if outcome(r) == "missed" or not r["reason"] else " - " + r["reason"][:70]) for r in bad]
        cnt = {}
        for r in bad:
            c = r.get("category") or outcome(r)
            cnt[c] = cnt.get(c, 0) + 1
        lines += ["", "  causes:"] + ["  %3d  %s" % (n, c) for c, n in sorted(cnt.items(), key=lambda x: -x[1])]
    return "\n".join(lines)


def task_of(run_dir):
    """the task of a run: task.json (v4) or the summary's second line (v3)"""
    try:
        t = json.load(open(os.path.join(run_dir, "task.json")))
        return "%s -> %s" % (t["what"], t["where"])
    except (OSError, ValueError, KeyError):
        pass
    try:
        m = re.search(r"summary:\n\s+(.*?), \d+ round", open(os.path.join(run_dir, "summary.txt")).read())
        return m.group(1) if m else "?"
    except OSError:
        return "?"


def report(out_dir, since=None, out=print):
    """success rate and causes per task over all runs in out_dir (old v3 runs too: their cause is worked out from their logs)."""
    per, total = {}, {}
    for d in sorted(os.listdir(out_dir)) if os.path.isdir(out_dir) else []:
        rd = os.path.join(out_dir, d)
        f = os.path.join(rd, "episodes.csv")
        if not os.path.isfile(f) or (since and d[:8] < since.replace("-", "")):
            continue
        task = task_of(rd)
        for r in csv.DictReader(open(f)):
            if not r.get("category"):
                lp = os.path.join(rd, "logs", os.path.basename(r.get("log", "")))
                r["category"] = classify(r, open(lp, errors="replace").read() if os.path.isfile(lp) else "")
            per.setdefault(task, {}).setdefault(r["category"], 0)
            per[task][r["category"]] += 1
            total[r["category"]] = total.get(r["category"], 0) + 1
    lines = ["report%s: %d trial(s) in %s" % (" since " + since if since else "", sum(total.values()), out_dir)]
    for task, c in list(per.items()) + [("ALL TASKS", total)]:
        n, ok = sum(c.values()), c.get("success", 0)
        lines += ["", "  %s: success %d/%d (%.0f %%)" % (task, ok, n, 100.0 * ok / n if n else 0)]
        lines += ["    %3d  %s" % (k, cat) for cat, k in sorted(c.items(), key=lambda x: -x[1]) if cat != "success"]
    text = "\n".join(lines)
    out(text)
    return text


def main(argv=None, ask=input, out=print, health=None, home=None):
    ap = argparse.ArgumentParser(description="run the same pick-and-place N times and record each round")
    ap.add_argument("what", nargs="?", help='what to pick, e.g. "eggplant" (as in p5_go.sh)')
    ap.add_argument("where", nargs="?", help='where to place it, e.g. "the middle of the basket" (default: plate, as in p5_go.sh)')
    ap.add_argument("-n", type=int, default=10, help="how many rounds (default 10)")
    ap.add_argument("--task", help="the same as the first word (kept for v1)")
    ap.add_argument("--target", help="the same as the second word (kept for v1)")
    ap.add_argument("--no-pause", action="store_true", help="no questions between rounds; a --gap countdown instead")
    ap.add_argument("--gap", type=float, default=15.0, help="seconds between rounds with --no-pause")
    ap.add_argument("--timeout", type=float, default=240.0, help="seconds per round before it is interrupted")
    ap.add_argument("--out", default=os.path.expanduser("~/p5_episodes"))
    ap.add_argument("--go", default=None, help="the go script (default: p5_fast_go.sh, else p5_go.sh with the same switches)")
    ap.add_argument("--yes", action="store_true", help="skip the start confirmation (tests)")
    ap.add_argument("--no-stop-check", action="store_true", help="do not require p5_stop.sh to be running")
    ap.add_argument("--no-health", action="store_true", help="no health check before each trial")
    ap.add_argument("--no-artifacts", action="store_true", help="do not keep each trial's files in epNN/")
    ap.add_argument("--report", action="store_true", help="only print the success rate and causes per task over all runs (nothing moves)")
    ap.add_argument("--since", help="with --report: only runs from this date on, e.g. 2026-12-09")
    a = ap.parse_args(argv)
    if a.report:
        text = report(a.out, a.since, out=out)
        try:
            open(os.path.join(a.out, "report.txt"), "w").write(text + "\n")
        except OSError:
            pass
        return 0
    a.task, a.target = a.what or a.task, a.where or a.target or "plate"
    if not a.task:
        out('usage: p5_episodes.sh "<what to pick>" ["<where to place>"] [-n rounds]      e.g. p5_episodes.sh "eggplant" "the middle of the basket"')
        return 2

    go, env = a.go, dict(os.environ)
    if go is None:
        go = os.path.join(P5, "p5_fast_go.sh")
        if not os.path.isfile(go):                                 # round 7 not installed: the same switches on p5_go.sh
            go = os.path.join(P5, "p5_go.sh")
            for k, v in FAST_ENV.items():
                env.setdefault(k, v)
            out("(p5_fast_go.sh not found - install speed round 7 for the quick start of go; using p5_go.sh with the same switches)")
    if not a.no_stop_check and not stop_running("p5_stop.py"):
        out("STOP: p5_stop.sh is not running. Start it in its own terminal first (bash %s/p5_stop.sh) - SPACE must be able to stop the arm." % P5)
        return 1
    d = os.path.join(a.out, time.strftime("%Y%m%d_%H%M%S"))
    k = 1
    while os.path.exists(d):                                       # two runs in the same second: never mix their results
        k += 1
        d = os.path.join(a.out, time.strftime("%Y%m%d_%H%M%S") + "_%d" % k)
    os.makedirs(os.path.join(d, "logs"))
    json.dump({"what": a.task, "where": a.target, "version": P5_EPISODES_VERSION}, open(os.path.join(d, "task.json"), "w"))
    health = health or health_check
    out("[%s] %d round(s) of %r -> %r with %s, results in %s" % (P5_EPISODES_VERSION, a.n, a.task, a.target, os.path.basename(go), d))
    out("    before every trial: %s; each trial's files: %s" % ("a health check" if not a.no_health else "NO health check",
                                                               "kept in epNN/" if not a.no_artifacts else "not kept"))
    out("!!! The REAL arm moves by itself in EVERY round. Workspace clear, %s on the table, hand on SPACE in the p5_stop terminal." % a.task)
    if not a.yes and ask("Type GO to start: ").strip() != "GO":
        out("not started")
        return 1
    rows = []
    csv_path = os.path.join(d, "episodes.csv")
    for k in range(1, a.n + 1):
        out("\n" + "=" * 30 + " episode %d/%d " % (k, a.n) + "=" * 30)
        hnote = "not checked"
        if not a.no_health:                                        # v4: is everything up and fresh? (3 tries, 5 s apart)
            for tries in range(3):
                hok, hnote = health()
                if hok:
                    break
                out("[ep %d] health check: %s%s" % (k, hnote, " - checking again in 5 s" if tries < 2 else ""))
                if tries < 2:
                    time.sleep(5)
            out("[ep %d] health check: %s" % (k, hnote.split(" | ")[0]))
            if not hok:
                choice = "q" if a.no_pause else ask("Health check FAILED (above). Enter = check again, s = start the trial anyway, q = stop the run: ").strip().lower()
                while choice == "":
                    hok, hnote = health()
                    out("[ep %d] health check: %s" % (k, hnote))
                    choice = "s" if hok else ask("Still not ok. Enter = check again, s = start anyway, q = stop: ").strip().lower()
                if choice != "s":
                    rows.append({"episode": k, "start": time.strftime("%H:%M:%S"), "result": "not started", "at_target": "",
                                 "category": "not started: health check failed", "failed_at": "health check", "reason": "health " + hnote[:180],
                                 "wall_s": "", "before_plan_s": "", "plan_s": "", "mtc_s": "", "exec_s": "", "motion_s": "", "grasp_r_m": "",
                                 "health": hnote[:200], "log": "", "files": ""})
                    with open(csv_path, "w", newline="") as f:
                        w = csv.DictWriter(f, fieldnames=FIELDS, extrasaction="ignore")
                        w.writeheader()
                        w.writerows(rows)
                    out("run stopped before episode %d: the health check failed (%s)" % (k, hnote[:150]))
                    break
        t_round = time.time()
        r = run_round(k, ["bash", go, a.task, a.target], env, os.path.join(d, "logs", "ep%02d.txt" % k), a.timeout, out=out)
        r["health"] = hnote[:200]
        if not a.no_artifacts:
            nf, mb = keep_files(os.path.join(d, "ep%02d" % k), t_round, home=home, log_lines=r["_lines"])
            r["files"] = "ep%02d/ (%d files, %.1f MB)" % (k, nf, mb) if nf else ""
        out("[ep %d] RESULT: %s%s  (round %s s, planning %s s, execution %s s)" % (k, r["result"], (" - %s (at '%s': %s)" % (classify(r, "\n".join(r["_lines"])), r["failed_at"], r["reason"][:120])) if r["reason"] else "",
                                                                                 r["wall_s"] or "-", r["plan_s"] or "-", r["exec_s"] or "-"))
        stop_all = False
        if not a.no_pause:
            if r["_moved"]:                                        # the arm moved the object (or tried): did it get there?
                while r["at_target"] not in ("y", "n"):
                    r["at_target"] = ask("Did the %s end up in %s? [y/n] " % (a.task, a.target)).strip().lower()[:1]
            r["category"] = classify(r, "\n".join(r["_lines"]))
            rows.append(r)
            if k < a.n:
                stop_all = ask("Reset the scene (%s back on the table, arm clear), then Enter for episode %d (q = stop here): " % (a.task, k + 1)).strip().lower() == "q"
        else:
            r["category"] = classify(r, "\n".join(r["_lines"]))
            rows.append(r)
            if k < a.n:
                out("next episode in %.0f s - reset the scene now (Ctrl+C stops the runner)" % a.gap)
                time.sleep(a.gap)
        with open(csv_path, "w", newline="") as f:                 # written after every round: nothing is lost if you stop
            w = csv.DictWriter(f, fieldnames=FIELDS, extrasaction="ignore")
            w.writeheader()
            w.writerows(rows)
        if stop_all:
            out("stopped after episode %d (as asked)" % k)
            break
    summary = summarize(rows, a.task, a.target)
    open(os.path.join(d, "summary.txt"), "w").write(summary + "\n")
    out("\n" + summary + "\n\n  files: " + d)
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except KeyboardInterrupt:
        print("\nrunner stopped (Ctrl+C) - the rounds so far are in ~/p5_episodes/<latest>/episodes.csv")
        sys.exit(130)
