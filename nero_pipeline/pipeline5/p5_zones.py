#!/usr/bin/env python3
"""PIPELINE 5 round 11 (p5-zones-v1): the straight moves at the object and at the target stop failing on camera boxes that ARE the object / target.

The last cm of the approach (down onto the object) and of the place descend (down onto the target) are straight lines: MoveIt cannot go around
anything there. On 10 Dec they stopped 2.5 mm before the grasp and 4.6 mm into the descend. The camera boxes (p5_wrist_*, p3_obst_*) that sit
ON the object being picked or ON the landing spot (their centre inside the zone) are the object / target seen once more - the gripper and the object have to touch them.
  pick zone   = the object's box (carrot) + 2 cm around, up to 3 cm above it          -> gripper + object may touch those boxes until after the lift
  place zone  = the object's footprint + 2 cm around the place point, boxes that reach at most 1.5 cm above the measured surface (the surface's
                own measurement noise) -> gripper + object may touch those from the descend on. Anything taller there (a rim, a thing standing
                on the target, a box floating above it) stays an obstacle - and BLOCKED names it.
                The target is a hand / palm / person -> NOTHING there may be touched (a person's fingers may be higher than measured).
  table       = if the table's box reaches above the object's bottom (a too-high table box), the FINGERS may touch it until after the lift (the
                grasp step already checked the fingertips against the real depth: >= 1 mm above the real table)
Every other box stays a hard obstacle. Each plan prints what was allowed ('ZONES: ...').
When planning still fails, blocker() names what a straight move ran into ('BLOCKED: approach stops at 94 %: gripper_link1 touches ...').
"""
import os
import time

P5_ZONES_VERSION = "p5-zones-v2"   # v2: at the landing spot only SURFACE boxes (<= 1.5 cm above it); nothing at a person's hand
CAMERA_PREFIXES = ("p5_wrist_", "p3_obst_")
GRIPPER_LINKS = ["gripper_base", "gripper_link1", "gripper_link2", "gripper_flange", "tcp_link"]
FINGERS = ["gripper_link1", "gripper_link2"]


def quat_R(q):
    x, y, z, w = q
    return [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]


def compose(p1, q1, p2, q2):
    """pose1 * pose2 -> (position, quaternion)"""
    R = quat_R(q1)
    p = [p1[i] + sum(R[i][j] * p2[j] for j in range(3)) for i in range(3)]
    x1, y1, z1, w1 = q1
    x2, y2, z2, w2 = q2
    q = (w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2, w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
         w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2, w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2)
    return p, q


def box_aabb(center, q, dims):
    """a box (centre, orientation, size) -> (lo[3], hi[3]) in the world"""
    R = quat_R(q)
    h = [d / 2.0 for d in dims]
    ext = [sum(abs(R[i][j]) * h[j] for j in range(3)) for i in range(3)]
    return [center[i] - ext[i] for i in range(3)], [center[i] + ext[i] for i in range(3)]


def scene_aabbs(objects):
    """[(id, object pose (p, q), [(dims, (p, q))])] -> {id: (lo, hi)} - the union of the object's boxes"""
    out = {}
    for oid, (op, oq), prims in objects:
        lo, hi = [1e9] * 3, [-1e9] * 3
        for dims, (pp, pq) in prims:
            c, q = compose(op, oq, pp, pq)
            a, b = box_aabb(c, q, dims)
            lo, hi = [min(lo[i], a[i]) for i in range(3)], [max(hi[i], b[i]) for i in range(3)]
        if prims:
            out[oid] = (lo, hi)
    return out


def overlaps(a, b):
    return all(a[0][i] <= b[1][i] and b[0][i] <= a[1][i] for i in range(3))


def centred_in(a, zone):
    """the box's CENTRE is inside the zone (a long wall that only reaches into the zone is NOT the object / target)"""
    return all(zone[0][i] <= (a[0][i] + a[1][i]) / 2.0 <= zone[1][i] for i in range(3))


PERSON_WORDS = ("hand", "palm", "person", "human", "finger", "arm")


def is_person(target_text):
    import re as _re
    return bool(target_text) and any(_re.search(r"\b%ss?\b" % w, target_text.lower()) for w in PERSON_WORDS)


def zones(aabbs, place_xy, surface_z, obj="carrot", margin=0.02, above=0.03, table="table_surface", surface_tol=0.015, target_text=""):
    """-> {pick: [ids], place: [ids], table_fingers: bool, note: text} (pure, tested offline)"""
    o = aabbs.get(obj)
    if o is None:
        return {"pick": [], "place": [], "table_fingers": False, "note": "ZONES: no object box '%s' in MoveIt - nothing allowed" % obj}
    (lx, ly, lz), (hx, hy, hz) = o
    pick = ([lx - margin, ly - margin, lz - 0.01], [hx + margin, hy + margin, hz + above])
    half = max(hx - lx, hy - ly) / 2.0 + margin                     # any turn of the object fits in this square
    h = hz - lz
    place = None
    if place_xy is not None and surface_z is not None:
        place = ([place_xy[0] - half, place_xy[1] - half, surface_z - 0.02], [place_xy[0] + half, place_xy[1] + half, surface_z + h + above])
    cams = {i: a for i, a in aabbs.items() if i.startswith(CAMERA_PREFIXES)}
    pk = sorted(i for i, a in cams.items() if centred_in(a, pick))
    person = is_person(target_text)
    pl = sorted(i for i, a in cams.items() if place and not person and centred_in(a, place) and a[1][2] <= surface_z + surface_tol)
    taller = sorted(i for i, a in cams.items() if place and centred_in(a, place) and a[1][2] > surface_z + surface_tol)
    t = aabbs.get(table)
    tf = bool(t and t[1][2] > lz + 0.003)
    parts = ["%d camera box(es) ON the object%s" % (len(pk), " (%s)" % ", ".join(pk[:6]) if pk else ""),
             ("the target is a person (%r): nothing at the landing spot may be touched" % target_text) if person else
             "%d surface box(es) ON the landing spot%s" % (len(pl), " (%s)" % ", ".join(pl[:6]) if pl else "")]
    if taller:
        parts.append("%d taller box(es) there stay obstacles (%s)" % (len(taller), ", ".join(taller[:6])))
    if t:
        parts.append("table box top %+.3f vs object bottom %+.3f%s" % (t[1][2], lz, " -> the FINGERS may touch the table box at the grasp" if tf else ""))
    return {"pick": pk, "place": pl, "table_fingers": tf, "note": "ZONES (%s): " % P5_ZONES_VERSION + "; ".join(parts)}


def fetch(timeout=3.0):
    """MoveIt's world objects -> [(id, pose, prims)] (own rclpy context: p3_mtc's first one is shut down)"""
    import rclpy
    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor
    from moveit_msgs.msg import PlanningSceneComponents
    from moveit_msgs.srv import GetPlanningScene
    ctx = Context()
    rclpy.init(context=ctx)
    node = rclpy.create_node("p5_zones_%d" % os.getpid(), context=ctx)
    ex = SingleThreadedExecutor(context=ctx)
    ex.add_node(node)
    try:
        cli = node.create_client(GetPlanningScene, "/get_planning_scene")
        if not cli.wait_for_service(timeout_sec=timeout):
            raise RuntimeError("/get_planning_scene not available")
        t0 = time.time()
        while time.time() - t0 < 0.5:
            ex.spin_once(timeout_sec=0.05)
        req = GetPlanningScene.Request()
        req.components.components = PlanningSceneComponents.WORLD_OBJECT_GEOMETRY
        for _ in range(3):
            fut = cli.call_async(req)
            ex.spin_until_future_complete(fut, timeout_sec=timeout)
            if fut.done() and fut.result() is not None:
                break
        else:
            raise RuntimeError("no answer from /get_planning_scene")
        out = []
        for co in fut.result().scene.world.collision_objects:
            P = lambda p: ([p.position.x, p.position.y, p.position.z], (p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w or 0.0))
            op = P(co.pose)
            if op[1] == (0.0, 0.0, 0.0, 0.0):
                op = (op[0], (0.0, 0.0, 0.0, 1.0))
            prims = []
            for k, pr in enumerate(co.primitives):
                if pr.type == pr.BOX and len(pr.dimensions) >= 3 and k < len(co.primitive_poses):
                    pp = P(co.primitive_poses[k])
                    prims.append((list(pr.dimensions[:3]), (pp[0], pp[1] if pp[1] != (0.0, 0.0, 0.0, 0.0) else (0.0, 0.0, 0.0, 1.0))))
            out.append((co.id, op, prims))
        return out
    finally:
        node.destroy_node()
        ex.shutdown()
        rclpy.shutdown(context=ctx)


def blocker(task, check, names=("approach", "place descend", "lift", "retreat"), obj="carrot"):
    """After a failed plan: what did each straight move run into? check(names, q, held) -> GetStateValidity response (p5_path_check.Checker).
    -> lines like 'BLOCKED: approach stops at 94 %: gripper_link1 touches table_surface'"""
    out = []
    for n in names:
        try:
            st = task[n]
        except Exception:                                           # noqa: BLE001
            continue
        seen = set()
        for f in list(getattr(st, "failures", []) or [])[:4]:
            try:
                m = f.toMsg()
                jt = m.sub_trajectory[-1].trajectory.joint_trajectory if m.sub_trajectory else None
                if jt is None or not len(jt.points):
                    continue
                pts = [list(p.positions) for p in jt.points]
                last, prev = pts[-1], (pts[-2] if len(pts) > 1 else pts[-1])
                pairs = []
                for k in (0, 1, 2, 3):                              # the last reached point is free: look a few steps further along the same line
                    q = [a + k * (a - b) for a, b in zip(last, prev)]
                    r = check(list(jt.joint_names), q, None)
                    pairs = sorted({tuple(sorted((c.contact_body_1, c.contact_body_2))) for c in r.contacts}
                                   - {tuple(sorted((obj, l))) for l in GRIPPER_LINKS})
                    if pairs:
                        break
                key = tuple(pairs)
                if key in seen:
                    continue
                seen.add(key)
                cm = (getattr(f, "comment", "") or "").split("\n")[0][:60]
                out.append("BLOCKED: %s (%s): %s" % (n, cm or "failed", ", ".join("%s touches %s" % p for p in pairs[:4]) if pairs
                                                       else "nothing touches at the last reached point (the next step is the problem)"))
            except Exception as e:                                  # noqa: BLE001
                out.append("BLOCKED: %s - could not check (%s)" % (n, type(e).__name__))
                break
    return out
