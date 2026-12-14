#!/usr/bin/env python3
"""PIPELINE 5 instant STOP (p5-stop-v1). Keep it running in its OWN terminal for the whole session (start it with p5_stop.sh).
ONE key press, no Enter needed:
  SPACE / ENTER  STOP: the arm stops now - MoveIt is told to stop (exactly what RViz's Stop button does), every trajectory goal is
                 cancelled (also the ones sent straight to the arm's controller, e.g. the start-pose move), and the running pipeline
                 scripts are interrupted so nothing new is sent. The control path stays OPEN: you can move the arm in RViz at once.
  h              HARD FREEZE: STOP + /control_enable false + /emergency_stop (the old stop_arm.sh). RViz cannot move the arm until 'r'.
  r              reopen the control path (/control_enable true), e.g. after a hard freeze
  q              quit this tool
Why it is instant: the publisher, the service clients and their discovery are all set up when this starts; a key press only sends.
(stop_arm.sh started 5 `ros2 service call` processes: ~1 s start-up each + finding the services = the ~3 s you saw.)
"""
import os
import select
import signal
import sys
import time

P5_STOP_VERSION = "p5-stop-v1"
ACTION_WORDS = ("follow_joint_trajectory", "execute_task_solution", "execute_trajectory", "move_action")
# the pipeline's own scripts: interrupted by STOP so they send nothing new (RViz, MoveIt, the driver and the cameras are NOT touched)
RUN_SCRIPTS = ("p5_exec_plan.py", "p3_mtc.py", "p3_mtc.launch.py", "move_to_pose_90deg.py", "p5_run.sh", "p3_go.py",
               "p5_go.sh", "p5_plan.sh", "p5_execute.sh", "p5_fast_plan.sh", "p5_replan.sh")
REDISCOVER_S = 2.0


def run_script_pids(proc="/proc", me=None):
    """-> [(pid, name)] of running pipeline scripts (by their command line), never this process."""
    me = os.getpid() if me is None else me
    out = []
    for d in os.listdir(proc):
        if not d.isdigit() or int(d) == me:
            continue
        try:
            with open(os.path.join(proc, d, "cmdline"), "rb") as f:
                args = [a.decode(errors="replace") for a in f.read().split(b"\0") if a]
        except OSError:
            continue
        if any(os.path.basename(a) == s for a in args for s in RUN_SCRIPTS) and not any("p5_stop" in a for a in args):
            out.append((int(d), next(os.path.basename(a) for a in args if os.path.basename(a) in RUN_SCRIPTS)))
    return out


class StopTool:
    """The key logic, separate from ROS (tested offline with a stand-in). `ros` provides: cancel_services() -> [names],
    publish_stop(), cancel(name), set_control(bool), emergency_stop(), spin(seconds), answers() -> {name: ok}."""

    def __init__(self, ros, log=print, kill=os.kill, find_scripts=run_script_pids, killpg=os.killpg, getpgid=os.getpgid):
        self.ros, self.log, self.kill, self.find, self.killpg, self.getpgid = ros, log, kill, find_scripts, killpg, getpgid

    def interrupt_scripts(self):
        """Ctrl+C (SIGINT) to the pipeline's scripts. A script that leads its own process group (p5_run.sh started by p3_go, p5_plan.sh /
        p5_execute.sh started from a terminal) gets it for its WHOLE group - bash itself waits for a running child before reacting.
        RViz, MoveIt, the driver and the cameras run in the start script's group, never in one of these; this tool's own group is never hit."""
        found, stopped = self.find(), []
        try:
            mine = self.getpgid(0)
        except OSError:
            mine = None
        groups = set()
        for pid, name in found:
            try:
                if self.getpgid(pid) == pid and pid != mine:
                    groups.add(pid)
            except OSError:
                pass
        for pg in sorted(groups):
            try:
                self.killpg(pg, signal.SIGINT)
            except OSError:
                pass
        for pid, name in found:
            try:
                if pid not in groups and self.getpgid(pid) not in groups:
                    self.kill(pid, signal.SIGINT)
                stopped.append(name)
            except OSError:
                pass
        return stopped

    def stop(self, hard=False):
        t0 = time.monotonic()
        self.ros.publish_stop()                                   # 1. MoveIt: stop what it executes (RViz's Stop button)
        names = self.ros.cancel_services()
        for n in names:                                           # 2. every trajectory goal, also those sent straight to the controller
            self.ros.cancel(n)
        if hard:                                                  # 3. hard: close the control path, driver holds the joints
            self.ros.set_control(False)
            self.ros.emergency_stop()
        sent_ms = 1000 * (time.monotonic() - t0)
        stopped = self.interrupt_scripts()                        # 4. the pipeline's scripts: nothing new may be sent
        what = "HARD FREEZE" if hard else "STOP"
        self.log("%s sent in %.0f ms: MoveIt told to stop, %d cancel request(s) (%s)%s; scripts interrupted: %s" % (
            what, sent_ms, len(names), ", ".join(n.split("/_action")[0] for n in names) or "no action servers found",
            "; control path CLOSED, driver holding" if hard else "", ", ".join(sorted(set(stopped))) or "none running"))
        self.ros.spin(0.5)
        ans = self.ros.answers()
        if ans:
            self.log("   answers: " + ", ".join("%s %s" % (k.split("/_action")[0], "ok" if v else "NO ANSWER") for k, v in sorted(ans.items())))
        self.log("   -> " + ("press r to reopen the control path, then use RViz" if hard else "control path OPEN: you can move the arm in RViz now"))
        return sent_ms

    def reopen(self):
        self.ros.set_control(True)
        self.ros.spin(0.5)
        self.log("control path reopened (/control_enable true): RViz can move the arm again")

    def handle(self, key):
        """-> False to quit."""
        if key in (" ", "\n", "\r"):
            self.stop(False)
        elif key in ("h", "H"):
            self.stop(True)
        elif key in ("r", "R"):
            self.reopen()
        elif key in ("q", "Q", "\x03", "\x04"):
            return False
        return True


class RosLink:
    """The real ROS side: everything created at start, so a key press only sends."""

    def __init__(self):
        import rclpy
        from action_msgs.srv import CancelGoal
        from std_msgs.msg import String
        from std_srvs.srv import Empty, SetBool
        self.rclpy, self.CancelGoal, self.String, self.Empty, self.SetBool = rclpy, CancelGoal, String, Empty, SetBool
        rclpy.init()
        self.node = rclpy.create_node("p5_stop_%d" % os.getpid())
        self.event = self.node.create_publisher(String, "/trajectory_execution_event", 100)   # what RViz's Stop button publishes
        self.ctrl = self.node.create_client(SetBool, "/control_enable")
        self.estop = self.node.create_client(Empty, "/emergency_stop")
        self.cancels, self.futures, self.t_disc = {}, {}, 0.0

    def discover(self, force=False):
        if not force and time.monotonic() - self.t_disc < REDISCOVER_S:
            return
        self.t_disc = time.monotonic()
        for name, types in self.node.get_service_names_and_types():
            if name.endswith("/_action/cancel_goal") and any(w in name for w in ACTION_WORDS) and name not in self.cancels:
                self.cancels[name] = self.node.create_client(self.CancelGoal, name)

    def cancel_services(self):
        return sorted(n for n, c in self.cancels.items() if c.service_is_ready())

    def publish_stop(self):
        self.event.publish(self.String(data="stop"))

    def cancel(self, name):
        self.futures[name] = self.cancels[name].call_async(self.CancelGoal.Request())         # empty request = cancel ALL goals

    def set_control(self, on):
        self.futures["/control_enable"] = self.ctrl.call_async(self.SetBool.Request(data=bool(on)))

    def emergency_stop(self):
        self.futures["/emergency_stop"] = self.estop.call_async(self.Empty.Request())

    def spin(self, seconds):
        t = time.monotonic()
        while time.monotonic() - t < seconds:
            self.rclpy.spin_once(self.node, timeout_sec=0.02)

    def answers(self):
        out = {k: f.done() and f.result() is not None for k, f in self.futures.items()}
        self.futures = {}
        return out

    def status(self):
        return "MoveIt stop topic: %d listener(s) | cancel targets: %s | /control_enable: %s | /emergency_stop: %s" % (
            self.event.get_subscription_count(), ", ".join(n.split("/_action")[0] for n in self.cancel_services()) or "none yet",
            "ready" if self.ctrl.service_is_ready() else "not found", "ready" if self.estop.service_is_ready() else "not found")


def keys(stdin=sys.stdin):
    """Yield single key presses (no Enter needed in a terminal); None every 0.1 s so the caller can spin."""
    if stdin.isatty():
        import termios
        import tty
        fd, old = stdin.fileno(), termios.tcgetattr(stdin.fileno())
        tty.setcbreak(fd)
        try:
            while True:
                r, _, _ = select.select([stdin], [], [], 0.1)
                yield os.read(fd, 1).decode(errors="replace") if r else None
        finally:
            termios.tcsetattr(fd, termios.TCSADRAIN, old)
    else:                                                          # tests / piped input: one key per line
        while True:
            r, _, _ = select.select([stdin], [], [], 0.1)
            if not r:
                yield None
                continue
            line = stdin.readline()
            if not line:
                return
            yield line[0] if line.strip() else "\n"


def main():
    print(f"[{P5_STOP_VERSION}] starting ...", flush=True)
    ros = RosLink()
    t = time.monotonic()
    while time.monotonic() - t < 3.0:                              # discovery happens NOW, not when you need the stop
        ros.discover(force=True)
        ros.spin(0.2)
    tool = StopTool(ros, log=lambda m: print(time.strftime("%H:%M:%S ") + m, flush=True))
    print(ros.status(), flush=True)
    print("READY.  SPACE/ENTER = STOP (RViz stays usable)   h = HARD FREEZE   r = reopen control   q = quit", flush=True)
    for k in keys():
        ros.discover()                                             # new action servers (e.g. after a restart) are picked up
        ros.spin(0.01)
        if k is not None and not tool.handle(k):
            break
    print("p5_stop: quit", flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
