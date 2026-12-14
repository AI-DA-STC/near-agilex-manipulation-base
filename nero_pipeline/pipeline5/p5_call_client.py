#!/usr/bin/env python3
"""PIPELINE 5 speed 2 (P5_ONE_CLIENT=1): ONE running Trigger-service client for p5_run.sh, instead of starting `ros2 service call` (about 1 s
of start-up plus service discovery) for every step. p5_run.sh starts it as a bash coprocess at the very beginning, so its start-up and the
discovery of the pipeline's services happen during the start-pose move.

Protocol (text lines):  stdin  <- one request per line:
                                  /p5/grasps            call it, answer when it answers
                                  /graspmolmo/place|120 the same, with its own time limit (seconds)
                                  @start /p5/wrist_obstacles   v2: send the call, answer "started" at once (other calls go on meanwhile)
                                  @wait /p5/wrist_obstacles    v2: the answer of a started call (waits for it if needed)
                                  @at_start                    v3: is the arm already at the start pose? -> "at_start yes|no|unknown ..."
                                                               (the SAME pose, joint names, topic and tolerance as move_to_pose_90deg.py,
                                                               read from that file; anything unclear -> unknown -> p5_run.sh runs the script)
                        stdout -> the SAME lines `ros2 service call <name> std_srvs/srv/Trigger` prints, then __P5_CALL_DONE__
A service that never answers (P5_CALL_TIMEOUT_S, default 300 s) or is not available (P5_CALL_WAIT_S, default 30 s) comes back as
success=False, so p5_run.sh stops exactly as it does for a failed step. It exits when stdin closes (p5_run.sh ended).
"""
import os
import sys
import time

P5_CALL_CLIENT_VERSION = "p5-call-client-v3"   # v3: @at_start (the start-pose check, without starting move_to_pose_90deg.py) | v2: per-call time limit, @start / @wait | v1: one call at a time
DONE = "__P5_CALL_DONE__"
PRECREATE = ("/graspmolmo/segment", "/p5/grasps", "/p5/place", "/target_pose/extract", "/pose_transform/transform_all",
             "/p5/wrist_obstacles", "/p5/clear_wrist_obstacles")


START_SCRIPT = os.path.expanduser(os.environ.get("P5_START_SCRIPT", "~/nero_pipeline_launch/scripts/move_to_pose_90deg.py"))


def start_pose_spec(path=START_SCRIPT, env=os.environ):
    """-> (pose name, target joint values, joint names, tolerance) exactly as move_to_pose_90deg.py would use them, read from the file
    itself (so a changed pose there is followed automatically). Raises ValueError if anything is unclear."""
    import ast
    tree = ast.parse(open(path).read())
    vals, default = {}, None
    for node in tree.body:
        if isinstance(node, ast.Assign) and len(node.targets) == 1 and isinstance(node.targets[0], ast.Name):
            name = node.targets[0].id
            if name in ("JOINT_NAMES", "POSES", "TOLERANCE_RAD"):
                vals[name] = ast.literal_eval(node.value)
            elif name == "START_POSE" and isinstance(node.value, ast.Call) and len(node.value.args) == 2:
                default = ast.literal_eval(node.value.args[1])
    if set(vals) != {"JOINT_NAMES", "POSES", "TOLERANCE_RAD"} or default is None:
        raise ValueError("could not read JOINT_NAMES / POSES / TOLERANCE_RAD / START_POSE from %s" % path)
    pose = env.get("START_POSE", default)
    if pose not in vals["POSES"]:
        raise ValueError("START_POSE=%s is not one of %s" % (pose, list(vals["POSES"])))
    target, names = [float(v) for v in vals["POSES"][pose]], list(vals["JOINT_NAMES"])
    if len(target) != len(names):
        raise ValueError("pose %s has %d values for %d joints" % (pose, len(target), len(names)))
    return pose, target, names, float(vals["TOLERANCE_RAD"])


def at_start_answer(positions, spec):
    """The script's own rule: every joint within TOLERANCE_RAD of the target (strictly less)."""
    pose, target, names, tol = spec
    err = max(abs(c - t) for c, t in zip(positions, target))
    return ("at_start yes %s (largest joint error %.4f rad < %.3f)" % (pose, err, tol) if all(abs(c - t) < tol for c, t in zip(positions, target))
            else "at_start no %s (largest joint error %.4f rad)" % (pose, err))


def failed(msg):
    """The line p5_run.sh's check reads as a failed step (same format as a real Trigger answer)."""
    return "std_srvs.srv.Trigger_Response(success=False, message=%r)" % msg


def main():
    import rclpy
    from std_srvs.srv import Trigger
    call_timeout = float(os.environ.get("P5_CALL_TIMEOUT_S", "300"))
    wait_timeout = float(os.environ.get("P5_CALL_WAIT_S", "30"))
    rclpy.init()
    node = rclpy.create_node("p5_call_client_%d" % os.getpid())
    clients = {name: node.create_client(Trigger, name) for name in PRECREATE}   # discovery starts now, during the start-pose move
    joints = {"pos": None, "t": 0.0, "names": None}                    # v3: the arm's latest joint positions (for @at_start)
    try:
        from sensor_msgs.msg import JointState
        _spec_names = start_pose_spec()[2]

        def _js(msg, names=_spec_names):
            try:
                joints["pos"] = [msg.position[msg.name.index(j)] for j in names]
                joints["t"] = time.time()
            except ValueError:
                pass                                                   # not all joints in this message (as in the script)
        node.create_subscription(JointState, os.environ.get("JOINT_STATES_TOPIC", "/control/joint_states"), _js, 10)   # the script's topic and QoS
    except Exception as e:                                             # noqa: BLE001 - no start-pose check then; the script runs as before
        joints["error"] = "%s: %s" % (type(e).__name__, e)
    print("[p5 call client] %s ready (pid %d)" % (P5_CALL_CLIENT_VERSION, os.getpid()), file=sys.stderr, flush=True)
    pending = {}                                                       # v2: name -> (future or failure text, start time)

    def client(name):
        return clients.get(name) or clients.setdefault(name, node.create_client(Trigger, name))

    def ready(name):
        c = client(name)
        if c.service_is_ready():
            return True
        print("waiting for service to become available...", flush=True)
        return c.wait_for_service(timeout_sec=wait_timeout)

    def answer(fut, name, t0, limit):
        """Wait for a future (spinning answers every other pending call too) and print the CLI's lines."""
        left = max(0.0, limit - (time.time() - t0))
        if not fut.done():
            rclpy.spin_until_future_complete(node, fut, timeout_sec=left)
        print("", flush=True)
        print("response:", flush=True)
        if fut.done() and fut.result() is not None:
            print(repr(fut.result()), flush=True)
        else:
            print(failed("p5_call_client: no answer from %s within %.0f s" % (name, time.time() - t0)), flush=True)

    for line in sys.stdin:
        req = line.strip()
        if not req:
            continue
        try:
            if req == "@at_start":
                if "error" in joints:
                    print("at_start unknown (%s)" % joints["error"], flush=True)
                else:
                    t0, wait = time.time(), float(os.environ.get("P5_AT_START_WAIT_S", "2.0"))
                    while time.time() - t0 < wait and (joints["pos"] is None or joints["t"] < t0 + 0.15):   # a reading from AFTER the question
                        rclpy.spin_once(node, timeout_sec=0.02)
                    if joints["pos"] is None or joints["t"] < t0 + 0.15:          # only readings that kept arriving after the question
                        print("at_start unknown (no joint state on %s within %.1f s)" % (os.environ.get("JOINT_STATES_TOPIC", "/control/joint_states"), wait), flush=True)
                    else:
                        try:
                            print(at_start_answer(joints["pos"], start_pose_spec()), flush=True)
                        except Exception as e:                         # noqa: BLE001
                            print("at_start unknown (%s)" % e, flush=True)
            elif req.startswith("@start "):
                name = req[7:].strip()
                if ready(name):
                    pending[name] = (client(name).call_async(Trigger.Request()), time.time())
                else:
                    pending[name] = ("p5_call_client: service %s not available within %.0f s" % (name, wait_timeout), time.time())
                print("started %s" % name, flush=True)
            elif req.startswith("@wait "):
                name = req[6:].strip()
                fut, t0 = pending.pop(name, ("p5_call_client: %s was never started" % name, time.time()))
                if isinstance(fut, str):
                    print("", flush=True)
                    print("response:", flush=True)
                    print(failed(fut), flush=True)
                else:
                    answer(fut, name, t0, call_timeout)
            else:
                name, _, limit = req.partition("|")
                limit = float(limit) if limit else call_timeout
                if not ready(name):
                    print(failed("p5_call_client: service %s not available within %.0f s" % (name, wait_timeout)), flush=True)
                else:
                    print("requester: making request: std_srvs.srv.Trigger_Request()", flush=True)
                    answer(client(name).call_async(Trigger.Request()), name, time.time(), limit)
        except Exception as e:                                       # noqa: BLE001 - reported as a failed step, never a hang
            print(failed("p5_call_client: %s: %s" % (type(e).__name__, e)), flush=True)
        print(DONE, flush=True)
    node.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
