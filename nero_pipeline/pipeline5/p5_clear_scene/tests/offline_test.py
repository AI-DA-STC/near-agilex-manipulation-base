#!/usr/bin/env python3
"""p5_clear_scene offline test (no ROS). python3 tests/offline_test.py   ends with: P5 CLEAR SCENE OFFLINE TESTS: ALL OK"""
import os, sys
sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))
import p5_clear_scene as C
FAILED = []
def check(n, c, x=""):
    print(("ok   " if c else "FAIL ") + n + (f"  [{x}]" if x and not c else ""))
    if not c: FAILED.append(n)

class FakeMoveit:
    """A stand-in MoveIt scene: world ids + attached (link, id). remove() behaves like MoveIt: detaching leaves the object in the world."""
    def __init__(self, world, attached, refuse=False, ignore=()):
        self.world, self.att, self.refuse, self.ignore, self.calls = set(world), list(attached), refuse, set(ignore), []
    def read(self): return sorted(self.world), list(self.att)
    def remove(self, world, det):
        self.calls.append((sorted(world), sorted(det)))
        if self.refuse: return False
        for l, i in det:
            self.att = [x for x in self.att if x[1] != i]; self.world.add(i)          # MoveIt: a detached object stays in the world
        for i in world:
            if i not in self.ignore: self.world.discard(i)
        return True
    def close(self): pass

full = (["table_surface", "carrot"] + ["p3_obst_%d" % k for k in range(11)] + ["p5_wrist_%02d" % k for k in range(80)], [("tcp_link", "p5_wristcam")])
logs = []
m = FakeMoveit(*full)
rc = C.main([], make_moveit=lambda: m, running=lambda: [], out=logs.append)
check("everything removed except the table, confirmed", rc == 0 and m.read() == (["table_surface"], []) and "CLEARED 93 object(s)" in logs[-1], logs[-1])
check("... the attached camera box detached AND removed from the world in the same request", m.calls[0][1] == [("tcp_link", "p5_wristcam")] and "p5_wristcam" in m.calls[0][0])
check("... first line shows what was there, grouped", "p5_wrist_* x80" in logs[0] and "p3_obst_* x11" in logs[0] and "p5_wristcam (on tcp_link)" in logs[0], logs[0])
m = FakeMoveit(["table_surface", "carrot"], [("tcp_link", "carrot")])
C.main([], make_moveit=lambda: m, running=lambda: [], out=lambda s: None)
check("an object still attached to the gripper (interrupted run) is removed too", m.read() == (["table_surface"], []))
m = FakeMoveit(*full); logs = []
rc = C.main(["--show"], make_moveit=lambda: m, running=lambda: ["p3_mtc.py"], out=logs.append)
check("--show: changes nothing, works even while a plan runs", rc == 0 and m.calls == [] and len(m.world) == 93)
m = FakeMoveit(*full); logs = []
rc = C.main([], make_moveit=lambda: m, running=lambda: ["p3_mtc.py"], out=logs.append)
check("a plan running: REFUSED, nothing removed", rc == 1 and m.calls == [] and "REFUSED" in logs[-1], logs[-1])
rc = C.main(["--force"], make_moveit=lambda: m, running=lambda: ["p3_mtc.py"], out=logs.append)
check("--force: clears anyway", rc == 0 and m.read() == (["table_surface"], []))
m = FakeMoveit(*full); logs = []
C.main(["--keep", "carrot"], make_moveit=lambda: m, running=lambda: [], out=logs.append)
check("--keep carrot keeps it", m.read()[0] == ["carrot", "table_surface"])
m = FakeMoveit(["table_surface"], []); logs = []
check("nothing but the table: 'nothing to clear', no request", C.main([], make_moveit=lambda: m, running=lambda: [], out=logs.append) == 0 and m.calls == [] and "nothing to clear" in logs[-1])
m = FakeMoveit(*full, refuse=True); logs = []
check("MoveIt refuses: NOT CLEARED, exit 1", C.main([], make_moveit=lambda: m, running=lambda: [], out=logs.append) == 1 and "REFUSED" in logs[-1], logs[-1])
m = FakeMoveit(*full, ignore={"p5_wrist_05"}); logs = []
check("MoveIt says ok but one is still there: NOT CLEARED, names it", C.main([], make_moveit=lambda: m, running=lambda: [], out=logs.append) == 1 and "p5_wrist_05" in logs[-1], logs[-1])
def boom(): raise RuntimeError("MoveIt's /get_planning_scene is not available")
logs = []
check("MoveIt not running: exit 2 with the reason", C.main([], make_moveit=boom, running=lambda: [], out=logs.append) == 2 and "not available" in logs[-1])
check("the table is never in the removal list (any name with 'table')", C.to_remove(["Table_Big", "x"], [], lambda i: "table" in i.lower())[0] == ["x"])
print("\nP5 CLEAR SCENE OFFLINE TESTS: " + ("ALL OK" if not FAILED else "FAILED %s" % FAILED)); sys.exit(1 if FAILED else 0)
