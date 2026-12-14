#!/usr/bin/env python3
"""PIPELINE 5 round 10 (p5-health-v2): is everything a trial needs up and fresh? One ROS process, 1-10 s.
v2 (round 15): v1 read the list of nodes / services ONCE, a moment after starting - before ROS had found everything on a busy Jetson,
  so a different thing was "missing" every time (14 Dec). Now: it keeps looking for up to 10 s and counts everything it saw at least
  once; a camera topic is subscribed with its publisher's own reliability (big images get through); it stops as soon as all is found.
  A topic without any publisher says so ("no publisher") - that one is real. Run before every trial by
p5_episodes.py v4, or by hand:   bash p5_health.sh   (or: /usr/bin/python3 p5_health.py with ROS loaded)

  FAIL (the trial would fail - it is not started):
    MoveIt: /get_planning_scene, /check_state_validity     the arm: /arm_controller and /gripper_controller actions
    MoveIt's execute_task_solution action (without it the plan runs segment by segment - that is where 'the gripper did not open' came from)
    the pipeline 5 nodes: /p5/grasps, /p5/place, /p5/wrist_obstacles, /p5/clear_wrist_obstacles, the GraspMolmo node
    fresh data (< 2 s old): the top camera's depth + colour, the wrist camera's points, the arm's joint states
  WARN (the trial can still run): the laptop server's /health (without it GraspMolmo / SAM2 run on the Jetson - slower)
Something checked here is named differently in your launch? P5_HEALTH_IGNORE="that name" skips it (and tell me).
Exit: 0 all ok (or only WARN) | 1 something FAILs (each line says what) | 3 the check itself could not run (ROS not loaded).
--json FILE writes the result for the runner.
"""
import argparse
import json
import os
import sys
import time
import urllib.request

P5_HEALTH_VERSION = "p5-health-v2"
SERVICES = ["/get_planning_scene", "/check_state_validity", "/p5/grasps", "/p5/place", "/p5/wrist_obstacles", "/p5/clear_wrist_obstacles"]
ACTION_PREFIXES = {"/execute_task_solution": "MoveIt's execute_task_solution (MTC's capability)",
                   "/arm_controller/": "the arm controller", "/gripper_controller/": "the gripper controller"}
NODES = ["/p3_graspmolmo_node"]
TOPICS = {"/topcam/depth/image_raw": "sensor_msgs/msg/Image", "/topcam/color/image_raw": "sensor_msgs/msg/Image",
          "/camera/armcam/depth/color/points": "sensor_msgs/msg/PointCloud2", "/feedback/joint_states": "sensor_msgs/msg/JointState"}
SERVERS = [s for s in os.environ.get("P5_SERVER", "http://10.10.0.1:8765,http://192.168.10.146:8765").split(",") if s.strip()]


def judge(names_services, names_actions, names_nodes, ages, laptop, max_age=2.0, ignore=(), pubs=None):
    """pure (tested offline): what was seen -> [(level, what, detail)] with level ok | FAIL | WARN. `ignore`: parts of names not checked
    (P5_HEALTH_IGNORE="name1,name2", e.g. a topic your launch renamed)."""
    out = []
    for s in SERVICES:
        out.append(("ok" if s in names_services else "FAIL", "service " + s, "" if s in names_services else "missing - is the pipeline running?"))
    for p, what in ACTION_PREFIXES.items():
        have = any(a == p or (p.endswith("/") and a.startswith(p)) for a in names_actions)
        out.append(("ok" if have else "FAIL", what, "" if have else "action %s* missing%s" % (
            p, " - MoveIt was started without MTC's capability: restart with start_pipeline5_fast.sh" if p == "/execute_task_solution" else "")))
    for n in NODES:
        out.append(("ok" if n in names_nodes else "FAIL", "node " + n, "" if n in names_nodes else "missing"))
    for t in TOPICS:
        a = ages.get(t)
        if a is None:
            if pubs is not None and not pubs.get(t):
                out.append(("FAIL", "topic " + t, "no publisher - that camera / driver is not running"))
            else:
                out.append(("FAIL", "topic " + t, "no message within the wait" + (" (it has a publisher)" if pubs else "")))
        else:
            out.append(("ok" if a <= max_age else "FAIL", "topic " + t, "%.1f s old" % a))
    out.append(("ok" if laptop else "WARN", "laptop server /health", laptop or "no answer - GraspMolmo/SAM2 fall back to the Jetson (slower)"))
    return [r for r in out if not any(i and i in r[1] for i in ignore)]


def laptop_health(servers=SERVERS, timeout=1.5):
    for s in servers:
        try:
            with urllib.request.urlopen(s.strip().rstrip("/") + "/health", timeout=timeout) as r:
                if r.status == 200:
                    return s.strip()
        except Exception:                                          # noqa: BLE001
            continue
    return None


def done(services, actions, nodes, got):
    """everything that is checked has been seen at least once (services / actions / nodes) and every topic sent a message"""
    return (all(x in services for x in SERVICES) and all(any(a == p or (p.endswith("/") and a.startswith(p)) for a in actions) for p in ACTION_PREFIXES)
            and all(n in nodes for n in NODES) and all(t in got for t in TOPICS))


def collect(api, wait=10.0, poll=0.5, now=time.time):
    """v2: look for up to `wait` s; everything seen at least once counts (ROS discovery on a busy Jetson takes seconds and comes in bits).
    api: services(), actions(), nodes(), publishers(topic) -> [reliable?], subscribe(topic, reliable, cb), spin(timeout).
    -> (services, actions, nodes, {topic: last message time}, {topic: number of publishers seen})"""
    t0 = now()
    services, actions, nodes, last, pubs, subbed = set(), set(), set(), {}, {}, set()
    nxt = t0
    while True:
        t = now()
        if t >= nxt:
            nxt = t + poll
            services |= set(api.services())
            actions |= set(api.actions())
            nodes |= set(api.nodes())
            for tp in TOPICS:
                if tp in subbed:
                    continue
                rel = api.publishers(tp)
                pubs[tp] = max(pubs.get(tp, 0), len(rel))
                if rel:                                             # subscribe with what the publisher offers: reliable gets big images through
                    api.subscribe(tp, all(rel), lambda tp=tp: last.__setitem__(tp, now()))
                    subbed.add(tp)
            if done(services, actions, nodes, last) or t - t0 >= wait:
                break
        api.spin(0.05)
    return services, actions, nodes, last, pubs


class RosApi:
    def __init__(self, node, rclpy):
        import importlib
        from rclpy.action import get_action_names_and_types
        from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
        self.node, self.rclpy, self.imp, self.gana = node, rclpy, importlib, get_action_names_and_types
        self.Q, self.R, self.H, self.D = QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy

    def services(self):
        return [n for n, _ in self.node.get_service_names_and_types()]

    def actions(self):
        return [n for n, _ in self.gana(self.node)]

    def nodes(self):
        return [("/" + ns.strip("/") + "/" + n).replace("//", "/") for n, ns in self.node.get_node_names_and_namespaces()]

    def publishers(self, topic):
        return [i.qos_profile.reliability == self.R.RELIABLE for i in self.node.get_publishers_info_by_topic(topic)]

    def subscribe(self, topic, reliable, cb):
        pkg, _, name = TOPICS[topic].split("/")
        cls = getattr(self.imp.import_module(pkg + ".msg"), name)
        q = self.Q(depth=1, history=self.H.KEEP_LAST, durability=self.D.VOLATILE,
                   reliability=self.R.RELIABLE if reliable else self.R.BEST_EFFORT)
        self.node.create_subscription(cls, topic, lambda m: cb(), q)

    def spin(self, timeout):
        self.rclpy.spin_once(self.node, timeout_sec=timeout)


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--json")
    ap.add_argument("--wait", type=float, default=float(os.environ.get("P5_HEALTH_WAIT", "10")),
                    help="at most this many seconds of looking (stops as soon as everything is found)")
    a = ap.parse_args(argv)
    try:
        import rclpy
    except Exception as e:                                         # noqa: BLE001
        print("p5_health: cannot load ROS (%s)" % e)
        return 3
    t0 = time.time()
    rclpy.init()
    node = rclpy.create_node("p5_health_%d" % os.getpid())
    try:
        services, actions, nodes, last, pubs = collect(RosApi(node, rclpy), wait=a.wait)
    finally:
        node.destroy_node()
        rclpy.shutdown()
    ages = {t: time.time() - last[t] for t in last}
    res = judge(services, actions, nodes, ages, laptop_health(),
                ignore=[i.strip() for i in os.environ.get("P5_HEALTH_IGNORE", "").split(",") if i.strip()], pubs=pubs)
    bad = [r for r in res if r[0] == "FAIL"]
    for lvl, what, det in res:
        if lvl != "ok" or os.environ.get("P5_HEALTH_VERBOSE") == "1":
            print("%-4s %s%s" % (lvl, what, (" - " + det) if det else ""))
    print("[%s] %s in %.1f s" % (P5_HEALTH_VERSION, "HEALTH OK" if not bad else "HEALTH FAIL: " + "; ".join(w for _, w, _ in bad), time.time() - t0))
    if a.json:
        json.dump({"ok": not bad, "fail": [[w, d] for _, w, d in bad], "warn": [[w, d] for l, w, d in res if l == "WARN"], "time": time.time()},
                  open(a.json, "w"))
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
