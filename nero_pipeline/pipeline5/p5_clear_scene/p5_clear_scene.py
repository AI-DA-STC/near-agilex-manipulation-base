#!/usr/bin/env python3
"""PIPELINE 5: clear MoveIt's planning scene WITHOUT restarting the pipeline (p5-clear-scene-v1).
Removes every collision object MoveIt holds - the top-camera boxes (p3_obst_*), the wrist-camera boxes (p5_wrist_*), the object (carrot,
also when it is still attached to the gripper) and the wrist camera box (p5_wristcam) - through MoveIt's own services, then reads the scene
back and says whether it really is empty. The TABLE is kept (any object whose name contains 'table'), so MoveIt never plans through it.
The next plan rebuilds every box as usual (wrist boxes step 5, top boxes steps 2/4, object + camera box step 3).

    bash p5_clear_scene.sh            show what is there, remove it, confirm
    bash p5_clear_scene.sh --show     only show (changes nothing)
    bash p5_clear_scene.sh --keep ID  keep this object too (repeatable)

Refuses while a plan / execute is running (MTC or the arm may be using the scene); --force skips that check.
Exit: 0 cleared (or nothing to clear) | 1 not cleared / refused | 2 MoveIt not reachable.
"""
import argparse
import os
import sys
import time

P5_CLEAR_SCENE_VERSION = "p5-clear-scene-v1"
RUNNING = ("p3_mtc.py", "p5_exec_plan.py", "p5_run.sh", "p3_go.py", "move_to_pose_90deg.py")


def plan_running(proc="/proc"):
    """-> names of pipeline scripts that are running right now (a plan or an execute)."""
    found = set()
    for d in os.listdir(proc):
        if not d.isdigit() or int(d) == os.getpid():
            continue
        try:
            args = [a.decode(errors="replace") for a in open(os.path.join(proc, d, "cmdline"), "rb").read().split(b"\0") if a]
        except OSError:
            continue
        for a in args:
            if os.path.basename(a) in RUNNING:
                found.add(os.path.basename(a))
    return sorted(found)


def to_remove(world_ids, attached, keep):
    """world_ids [id], attached [(link, id)], keep: a function id -> bool. -> (world ids to remove, [(link, id)] to detach, kept ids)."""
    kept = sorted({i for i in world_ids if keep(i)} | {i for _, i in attached if keep(i)})
    det = [(l, i) for l, i in attached if not keep(i)]
    world = sorted({i for i in world_ids if not keep(i)} | {i for _, i in det})   # a detached object stays in the world: remove it there too
    return world, det, kept


class Moveit:
    def __init__(self, timeout=10.0):
        import rclpy
        from moveit_msgs.msg import AttachedCollisionObject, CollisionObject, PlanningScene, PlanningSceneComponents
        from moveit_msgs.srv import ApplyPlanningScene, GetPlanningScene
        self.rclpy, self.timeout = rclpy, timeout
        self.ACO, self.CO, self.PS, self.PSC = AttachedCollisionObject, CollisionObject, PlanningScene, PlanningSceneComponents
        self.GPS, self.APS = GetPlanningScene, ApplyPlanningScene
        rclpy.init()
        self.node = rclpy.create_node("p5_clear_scene_%d" % os.getpid())
        self.get = self.node.create_client(GetPlanningScene, "/get_planning_scene")
        self.apply = self.node.create_client(ApplyPlanningScene, "/apply_planning_scene")

    def _call(self, client, req, what):
        if not client.wait_for_service(timeout_sec=self.timeout):
            raise RuntimeError("MoveIt's %s is not available - is the pipeline (move_group) running?" % what)
        fut = client.call_async(req)
        self.rclpy.spin_until_future_complete(self.node, fut, timeout_sec=self.timeout)
        if not fut.done() or fut.result() is None:
            raise RuntimeError("no answer from MoveIt's %s within %.0f s" % (what, self.timeout))
        return fut.result()

    def read(self):
        """-> (world ids, [(link, id)] attached)"""
        req = self.GPS.Request()
        req.components.components = self.PSC.WORLD_OBJECT_NAMES | self.PSC.ROBOT_STATE_ATTACHED_OBJECTS
        sc = self._call(self.get, req, "/get_planning_scene").scene
        return [co.id for co in sc.world.collision_objects], [(a.link_name, a.object.id) for a in sc.robot_state.attached_collision_objects]

    def remove(self, world, det):
        ps = self.PS()
        ps.is_diff = ps.robot_state.is_diff = True
        for link, oid in det:
            a = self.ACO()
            a.link_name, a.object.id, a.object.operation = link, oid, self.CO.REMOVE
            ps.robot_state.attached_collision_objects.append(a)
        for oid in world:
            co = self.CO()
            co.id, co.header.frame_id, co.operation = oid, "base_link", self.CO.REMOVE
            ps.world.collision_objects.append(co)
        req = self.APS.Request()
        req.scene = ps
        return bool(self._call(self.apply, req, "/apply_planning_scene").success)

    def close(self):
        self.node.destroy_node()
        self.rclpy.shutdown()


def describe(world_ids, attached):
    groups = {}
    for i in world_ids:
        key = i.rstrip("0123456789") + "*" if i[-1:].isdigit() else i
        groups[key] = groups.get(key, 0) + 1
    w = ", ".join("%s x%d" % (k, n) if n > 1 or k.endswith("*") else k for k, n in sorted(groups.items())) or "none"
    a = ", ".join("%s (on %s)" % (i, l) for l, i in attached) or "none"
    return "world: %s | attached to the arm: %s" % (w, a)


def main(argv=None, make_moveit=Moveit, running=plan_running, out=print):
    ap = argparse.ArgumentParser(description="clear MoveIt's planning scene (the table is kept)")
    ap.add_argument("--show", action="store_true", help="only show what MoveIt holds")
    ap.add_argument("--keep", action="append", default=[], help="also keep this object id")
    ap.add_argument("--force", action="store_true", help="clear even while a plan / execute is running")
    a = ap.parse_args(argv)
    keep = lambda i: "table" in i.lower() or i in a.keep
    if not a.show and not a.force:
        busy = running()
        if busy:
            out("REFUSED: a plan or execute is running (%s). Let it finish (or stop it), then run this again." % ", ".join(busy))
            return 1
    try:
        m = make_moveit()
    except Exception as e:                                         # noqa: BLE001
        out("MoveIt not reachable: %s" % e)
        return 2
    try:
        world, attached = m.read()
        out("[%s] MoveIt holds  %s" % (P5_CLEAR_SCENE_VERSION, describe(world, attached)))
        if a.show:
            return 0
        rw, rd, kept = to_remove(world, attached, keep)
        if not rw and not rd:
            out("nothing to clear (kept: %s)" % (", ".join(kept) or "none"))
            return 0
        ok = m.remove(rw, rd)
        time.sleep(0.3)
        world2, attached2 = m.read()
        left = [i for i in world2 if not keep(i)] + [i for _, i in attached2 if not keep(i)]
        if ok and not left:
            out("CLEARED %d object(s) - confirmed: MoveIt now holds only %s" % (len(set(rw) | {i for _, i in rd}), ", ".join(kept) or "nothing"))
            return 0
        out("NOT CLEARED: MoveIt %s the removal and still holds %s" % ("accepted" if ok else "REFUSED", ", ".join(left) or "nothing else"))
        return 1
    except Exception as e:                                         # noqa: BLE001
        out("MoveIt not reachable: %s" % e)
        return 2
    finally:
        try:
            m.close()
        except Exception:                                          # noqa: BLE001
            pass


if __name__ == "__main__":
    sys.exit(main())
