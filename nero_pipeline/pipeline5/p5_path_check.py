#!/usr/bin/env python3
"""PIPELINE 5 round 8 (p5-path-check-v1): MoveIt's execution-time check, made at PLANNING time.

Just before MoveIt starts each segment of a plan it checks every waypoint of that segment against its planning scene. If one touches an
obstacle it refuses the segment: the execution ends with error -3 and the arm stops where it is - possibly with the object in the hand
(2 Dec 16:39, episode 1: the transit's waypoint 28/33 touched wrist box p5_wrist_39 with gripper_base, right after the lift).
Why MTC's plan had such a waypoint: MTC checks a joint interpolation only every 0.1 rad (the gripper moves up to ~5 cm in between), and
the timing step afterwards re-samples the path into NEW waypoints - a small box between two of MTC's checks can hold one of them.

This module asks move_group (/check_state_validity) about every waypoint of every arm segment of a solution, the object attached while it
is in the hand, and ignores only what MTC itself allows (the object against the gripper / itself). core/p3_mtc.py uses it when
P5_PATH_CHECK=1: the solutions are tried in the usual order (smoothest first) and the first clean one is used; if none is clean the plan
is saved REFUSED (p5_execute.sh says why and nothing moves - instead of stopping half way with the object in the hand).
If the check cannot run (no MoveIt service, an error) it says so and the plan is used unchecked, exactly as before.
"""
import math
import os
import time

P5_PATH_CHECK_VERSION = "p5-path-check-v2"   # v2 (round 14): contacts the plan itself allows (its scene diffs' collision matrix) are not refusals
ROBOT_LINK, WORLD_OBJECT, ROBOT_ATTACHED = 0, 1, 2      # moveit_msgs/ContactInformation body types
ADD, REMOVE = 0, 1                                     # moveit_msgs/CollisionObject operations
OBJECT_ID = "carrot"                                   # the object being picked (pipeline 5 keeps pipeline 2's name)


class LostAnswer(RuntimeError):
    """move_group did not answer one request in time."""


def contact_ok(b1, t1, b2, t2, obj=OBJECT_ID):
    """A contact MTC allows itself: the object against a robot link (approach, grasp, carrying) or against itself (held copy vs the
    copy still in the world while we check before execution)."""
    if b1 == obj and b2 == obj:
        return True
    if b1 == obj:
        return t2 == ROBOT_LINK
    if b2 == obj:
        return t1 == ROBOT_LINK
    return False


def bad_contacts(contacts, obj=OBJECT_ID):
    """ContactInformation list -> unique [(body, body)] MoveIt would refuse, in the order found."""
    out = []
    for c in contacts:
        if not contact_ok(c.contact_body_1, c.body_type_1, c.contact_body_2, c.body_type_2, obj):
            p = (c.contact_body_1, c.contact_body_2)
            if p not in out and p[::-1] not in out:
                out.append(p)
    return out


def acm_after(diff, acm):
    """round 14: the allowed-collision matrix after this scene (diff). A scene message that carries one carries the WHOLE matrix (MoveIt
    replaces its matrix with it, at execution too); one without leaves it as it was. -> (index {name: i}, values [[bool]], defaults {name: bool})"""
    m = getattr(diff, "allowed_collision_matrix", None)
    if m is None or not len(m.entry_names):
        return acm
    names = list(m.entry_names)
    return ({n: i for i, n in enumerate(names)}, [list(e.enabled) for e in m.entry_values],
            dict(zip(list(m.default_entry_names), list(m.default_entry_values))))


def acm_allows(acm, a, b):
    """MoveIt's rule: the pair's own entry if both names have one, else allowed if either name's default allows."""
    if acm is None:
        return False
    idx, vals, dflt = acm
    if a in idx and b in idx:
        try:
            return bool(vals[idx[a]][idx[b]])
        except IndexError:
            return False
    return bool(dflt.get(a, False) or dflt.get(b, False))


def is_arm(names):
    names = list(names)
    return bool(names) and any(n.startswith("joint") for n in names) and not any(n.startswith("gripper") for n in names)


def held_after(diff, held, obj=OBJECT_ID):
    """The object in the hand after this scene (diff): its AttachedCollisionObject (with its shapes, relative to the link) or None."""
    rs = diff.robot_state
    acos = [a for a in rs.attached_collision_objects if a.object.id == obj]
    if acos:
        a = acos[0]
        if a.object.operation == REMOVE:
            return None
        return a if (len(a.object.primitives) or len(a.object.meshes)) else held
    if any(co.id == obj and co.operation == ADD for co in diff.world.collision_objects):
        return None                                    # back in the world: released
    if len(rs.joint_state.name) and not rs.is_diff:
        return None                                    # a full robot state without it
    return held


def densify(points, step):
    """[q] -> [(label, q)]: every waypoint (label = its index), plus evenly spaced states in between when step > 0 rad (label i.5 etc.)."""
    out = []
    for i, q in enumerate(points):
        if i and step > 0:
            p = points[i - 1]
            m = max(1, math.ceil(max(abs(b - a) for a, b in zip(p, q)) / step - 1e-9))   # intervals of at most step rad
            for j in range(1, m):
                f = j / float(m)
                out.append((i - 1 + f, [a + (b - a) * f for a, b in zip(p, q)]))
        out.append((i, list(q)))
    return out


def segments(sol, obj=OBJECT_ID, step=0.0):
    """-> [(k, joint_names, [(label, q)], number of waypoints, held ACO or None)] for every arm segment of a Solution message."""
    held = held_after(sol.start_scene, None, obj)
    acm = acm_after(sol.start_scene, None)                         # round 14: what the plan allows, segment by segment
    out = []
    for k, st in enumerate(sol.sub_trajectory):
        jt = st.trajectory.joint_trajectory
        if is_arm(jt.joint_names) and len(jt.points):
            pts = [list(p.positions) for p in jt.points]
            out.append((k, list(jt.joint_names), densify(pts, step), len(pts), held, acm))
        held = held_after(st.scene_diff, held, obj)
        acm = acm_after(st.scene_diff, acm)
    return out


def first_hit(sol, check, obj=OBJECT_ID, step=0.0):
    """check(names, q, held) -> GetStateValidity response. -> (None or a dict describing the first waypoint MoveIt would refuse, calls)."""
    n, calls = len(sol.sub_trajectory), 0
    for k, names, pts, npts, held, acm in segments(sol, obj, step):
        for label, q in pts:
            r = check(names, q, held)
            calls += 1
            if r.valid:
                continue
            bad = [p for p in bad_contacts(r.contacts, obj) if not acm_allows(acm, p[0], p[1])]   # round 14: allowed by the plan = fine
            if bad:
                return {"seg": k + 1, "n": n, "wp": label, "npts": npts, "pairs": bad, "held": held is not None}, calls
    return None, calls


def describe(h):
    wp = ("%d" % h["wp"]) if float(h["wp"]).is_integer() else ("between %d and %d" % (int(h["wp"]), int(h["wp"]) + 1))
    pairs = ", ".join("%s touches %s" % p for p in h["pairs"][:3]) + (" (+%d more)" % (len(h["pairs"]) - 3) if len(h["pairs"]) > 3 else "")
    return "segment %d/%d, waypoint %s of %d: %s%s" % (h["seg"], h["n"], wp, h["npts"], pairs, " (object in the hand)" if h["held"] else "")


def choose(solutions, order, to_msg, check, log=print, step=0.0, obj=OBJECT_ID):
    """Try the solutions in this order (preferred first). -> (index to use, refusal text or None)."""
    t0, calls, hits = time.time(), 0, []
    for idx in order:
        h, c = first_hit(to_msg(solutions[idx]), check, obj, step)
        calls += c
        if h is None:
            log("PATH CHECK (%s): solution #%d is clean - MoveIt's check before each segment will pass (%d states, %.1f s)%s"
                % (P5_PATH_CHECK_VERSION, idx, calls, time.time() - t0, "" if not hits else "; used INSTEAD of #%d" % order[0]))
            return idx, None
        hits.append((idx, h))
        log("PATH CHECK: solution #%d: %s - MoveIt would stop there (error -3)%s"
            % (idx, describe(h), "; trying the next solution" if idx != order[-1] else ""))
    why = "every solution (%d) would be stopped by MoveIt's check before a segment - #%d: %s" % (len(hits), hits[0][0], describe(hits[0][1]))
    log("PATH CHECK: %s (%d states, %.1f s). The plan is saved REFUSED: nothing will move. Plan again (P5_PATH_CHECK=0 skips the check)."
        % (why, calls, time.time() - t0))
    return order[0], why


class Checker:
    """A small rclpy client of move_group's /check_state_validity, in its OWN rclpy context (core/p3_mtc.py already shut its first one
    down). Create it before planning: the connection is made while MTC plans."""

    def __init__(self, group="arm", timeout=1.0, tries=3):
        import rclpy
        from rclpy.context import Context
        from rclpy.executors import SingleThreadedExecutor
        from moveit_msgs.srv import GetStateValidity
        self.rclpy, self.group, self.timeout, self.tries, self.t0 = rclpy, group, timeout, tries, time.time()
        self.ctx = Context()
        rclpy.init(context=self.ctx)
        self.node = rclpy.create_node("p5_path_check_%d" % os.getpid(), context=self.ctx)
        self.ex = SingleThreadedExecutor(context=self.ctx)
        self.ex.add_node(self.node)
        self.cli = self.node.create_client(GetStateValidity, "/check_state_validity")
        self.Req = GetStateValidity.Request

    def ready(self, wait_s=5.0):
        if not self.cli.wait_for_service(timeout_sec=wait_s):
            return False
        while time.time() - self.t0 < 1.0:                  # a fresh client's first answer can be lost while the reply path connects
            self.ex.spin_once(timeout_sec=0.05)
        return True

    def __call__(self, names, q, held):
        req = self.Req()
        req.group_name = self.group
        req.robot_state.is_diff = True
        req.robot_state.joint_state.name = list(names)
        req.robot_state.joint_state.position = [float(x) for x in q]
        if held is not None:
            req.robot_state.attached_collision_objects = [held]
        for _ in range(self.tries):
            fut = self.cli.call_async(req)
            self.ex.spin_until_future_complete(fut, timeout_sec=self.timeout)
            if fut.done() and fut.result() is not None:
                return fut.result()
        raise LostAnswer("no answer from /check_state_validity (%d tries)" % self.tries)

    def close(self):
        for f in (self.node.destroy_node, self.ex.shutdown, lambda: self.rclpy.shutdown(context=self.ctx)):
            try:
                f()
            except Exception:                                # noqa: BLE001
                pass
