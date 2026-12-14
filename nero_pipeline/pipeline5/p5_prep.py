#!/usr/bin/env python3
"""PIPELINE 5 speed 6 (p5-prep-v1): everything p5_precheck.sh and p3_go.py did with 8 separate `ros2` commands before step 1, in ONE
Python process (1 Dec: `real` 47.1 s vs 29.0 s in the TIMING table - ~18 s before the table's clock starts; `ros2 param get` alone 4.2 s).
  1. the GraspMolmo node runs           (was: ros2 node list)              same STOP message
  2. the grasp node's service exists    (was: ros2 service list)           same STOP message
  3. the wrist boxes are cleared        (was: ros2 service call /p5/clear_wrist_obstacles, 20 s limit)   same STOP message
  4. the prompts are set                (was: 2x ros2 param set)           one SetParameters call, both prompts, as strings
  5. ... and read back                  (was: 2x ros2 param get)           one GetParameters call; the read-back values are used
  6. real arm or simulation             (was: ros2 topic list)             /feedback/joint_states exists
Writes the result to --out (JSON); p3_go.py (P5_PREP_FILE) uses it instead of its own ros2 calls.
Exit: 0 ok | 1 STOP (the message says why, as before) | 3 this helper could not run -> p5_plan.sh runs the old pre-check instead.
"""
import argparse
import json
import os
import sys
import time

P5_PREP_VERSION = "p5-prep-v1"
NODE = "/p3_graspmolmo_node"


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--task")
    ap.add_argument("--target")
    ap.add_argument("--out", required=True)
    ap.add_argument("--start_hint", default="bash ~/nero_pipeline_launch/pipeline5/start_pipeline5.sh")
    ap.add_argument("--wait_s", type=float, default=float(os.environ.get("P5_PREP_WAIT_S", "5")))
    a = ap.parse_args(argv)
    try:
        import rclpy
        from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
        from rcl_interfaces.srv import GetParameters, SetParameters
        from std_srvs.srv import Trigger
    except Exception as e:                                         # noqa: BLE001
        print("p5_prep: cannot load ROS (%s)" % e, file=sys.stderr)
        return 3
    t0 = time.time()
    try:
        rclpy.init()
        node = rclpy.create_node("p5_prep_%d" % os.getpid())
    except Exception as e:                                         # noqa: BLE001
        print("p5_prep: cannot start a ROS node (%s)" % e, file=sys.stderr)
        return 3

    def spin(s):
        end = time.time() + s
        while time.time() < end:
            rclpy.spin_once(node, timeout_sec=0.02)

    def call(client, req, limit):
        fut = client.call_async(req)
        end = time.time() + limit
        while not fut.done() and time.time() < end:
            rclpy.spin_once(node, timeout_sec=0.02)
        return fut.result() if fut.done() else None

    def stop(msg):
        print(msg, flush=True)
        node.destroy_node()
        rclpy.shutdown()
        return 1

    def node_up():
        return any((ns.rstrip("/") + "/" + n) == NODE for n, ns in node.get_node_names_and_namespaces())

    def service_up(name):
        return any(n == name for n, _ in node.get_service_names_and_types())

    end = time.time() + a.wait_s                                   # discovery: a fresh node needs a moment to see the others
    while time.time() < end and not (node_up() and service_up("/p5/grasps") and service_up("/p5/clear_wrist_obstacles")):
        spin(0.05)
    if not node_up():                                              # 1 (same message as p5_precheck.sh)
        return stop("STOP: GraspMolmo is not running - start: %s" % a.start_hint)
    if not service_up("/p5/grasps"):                               # 2
        return stop("STOP: pipeline 5's grasp node is not running - is start_pipeline5.sh running?")
    clear = node.create_client(Trigger, "/p5/clear_wrist_obstacles")   # 3 (20 s, like `timeout 20 ros2 service call`)
    t_clear = time.time()
    res = call(clear, Trigger.Request(), 20.0) if clear.wait_for_service(timeout_sec=max(0.1, 20.0 - (time.time() - t_clear))) else None
    if res is None or not res.success:
        return stop("STOP: the fusion node does not answer - is start_pipeline5.sh running?\n%s" % (getattr(res, "message", "") or "(no answer)"))

    setc = node.create_client(SetParameters, NODE + "/set_parameters")
    getc = node.create_client(GetParameters, NODE + "/get_parameters")
    want = [(n, v) for n, v in (("source_prompt", a.task), ("target_prompt", a.target)) if v]
    if want:                                                       # 4: both prompts in one call, always as strings
        if not setc.wait_for_service(timeout_sec=10.0):
            return stop("STOP: could not set %s on %s: its parameter service does not answer\n(is start_pipeline3.sh running? the node is %s)" % (want[0][0], NODE, NODE))
        req = SetParameters.Request()
        req.parameters = [Parameter(name=n, value=ParameterValue(type=ParameterType.PARAMETER_STRING, string_value=str(v))) for n, v in want]
        r = call(setc, req, 25.0)
        if r is None or len(r.results) != len(want):
            return stop("STOP: could not set %s on %s: no answer\n(is start_pipeline3.sh running? the node is %s)" % (want[0][0], NODE, NODE))
        for (n, _), res_n in zip(want, r.results):
            if not res_n.successful:
                return stop("STOP: could not set %s on %s: %s\n(is start_pipeline3.sh running? the node is %s)" % (n, NODE, res_n.reason[:200], NODE))
    if not getc.wait_for_service(timeout_sec=10.0):                # 5: read back - the values p3_go uses, as before
        return stop("STOP: the GraspMolmo node %s does not answer (its parameter service is missing). Is start_pipeline3.sh running?" % NODE)
    g = call(getc, GetParameters.Request(names=["source_prompt", "target_prompt"]), 25.0)
    if g is None or len(g.values) != 2 or any(v.type != ParameterType.PARAMETER_STRING for v in g.values):
        return stop("STOP: the GraspMolmo node %s does not answer (no string prompts read back). Is start_pipeline3.sh running?" % NODE)
    source, target = (v.string_value.strip() for v in g.values)

    real = False                                                   # 6: the real arm's driver publishes /feedback/joint_states
    end = time.time() + 1.0
    while True:
        real = any(n == "/feedback/joint_states" for n, _ in node.get_topic_names_and_types())
        if real or time.time() > end:
            break
        spin(0.05)
    out = {"version": P5_PREP_VERSION, "time": time.time(), "task_req": a.task, "target_req": a.target, "source": source, "target": target,
           "real_arm": real, "seconds": round(time.time() - t0, 2)}
    tmp = a.out + ".tmp"
    with open(tmp, "w") as f:
        json.dump(out, f)
    os.replace(tmp, a.out)
    node.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except SystemExit:
        raise
    except Exception as e:                                         # noqa: BLE001 - never a crash that blocks a run: the old pre-check runs
        print("p5_prep: %s: %s" % (type(e).__name__, e), file=sys.stderr)
        sys.exit(3)
