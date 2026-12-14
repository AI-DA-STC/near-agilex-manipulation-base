#!/usr/bin/env python3
"""PIPELINE 5 (p5-windows-v1): puts the pipeline's windows where you want them, every time.

  bash p5_windows.sh save      arrange the windows by hand once (picture window, both RViz windows, floating Image panels), then run this:
                               it remembers where each one is (~/.config/p5_windows.json)
  bash p5_windows.sh show      what it would move, and where (moves nothing)
  (start_pipeline5_fast.sh runs it by itself: 'restore --watch' moves every pipeline window to its place as soon as it appears - also a
   picture window that is opened again later)

Nothing saved yet: the picture window (look.png / 'Image Viewer') goes to the TOP RIGHT corner, 640 x 520.
Only these windows are ever touched: look.png (the picture), RViz windows, floating panels called 'Image' / 'Motion Planning Tasks'.
Needs X11 ('Ubuntu on Xorg') and wmctrl (sudo apt install wmctrl); without them it says so and does nothing.
"""
import json
import os
import re
import shutil
import subprocess
import sys
import time

P5_WINDOWS_VERSION = "p5-windows-v2"   # v2: the picture window by its process / "Image Viewer" title, RViz temp names, re-placed if it jumps back, log flushed
CONF = os.path.expanduser(os.environ.get("P5_WINDOWS_FILE", "~/.config/p5_windows.json"))
OURS = re.compile(r"^(look\.png|.*RViz.*|Image|Motion Planning Tasks|Pipeline 5)$")
PICTURE_TITLES = ("look.png", "start.png", "Image Viewer")      # v2: Ubuntu's image viewer may title it 'Image Viewer'
RECHECK_S = (1.5, 4.0, 8.0)                                       # v2: a window that jumps back right after opening is placed again


def parse_list(text):
    """wmctrl -lpG -> [{id, pid, x, y, w, h, title}]"""
    out = []
    for l in text.splitlines():
        p = l.split(None, 8)
        if len(p) >= 8:
            try:
                out.append({"id": p[0], "pid": int(p[2]), "x": int(p[3]), "y": int(p[4]), "w": int(p[5]), "h": int(p[6]),
                            "title": p[8] if len(p) > 8 else ""})
            except ValueError:
                pass
    return out


def norm_title(t):
    """'/tmp/moveit_ez8s2gh4.rviz* - RViz' -> 'moveit.rviz - RViz' (the launch makes a new temp name every start); full paths -> file name"""
    t = t.replace("*", "").strip()
    m = re.match(r"^(.*?)\s+-\s+RViz$", t)
    if m:
        name = os.path.basename(m.group(1))
        name = re.sub(r"^moveit_[A-Za-z0-9_]+\.rviz$", "moveit.rviz", name)
        return name + " - RViz"
    return t


def screen_size(text):
    """wmctrl -d -> (width, height) of the current desktop, or None"""
    for l in text.splitlines():
        if " * " in l:
            m = re.search(r"DG: (\d+)x(\d+)", l)
            if m:
                return int(m.group(1)), int(m.group(2))
    return None


def keys_of(wins, is_picture=lambda w: False):
    """the windows we manage -> {key: window}; the same title twice (two 'Image' panels) -> key 'Image#1', 'Image#2' (left to right at save,
    oldest window first at restore). The picture window: shown by the pipeline's viewer (is_picture) or titled look.png / Image Viewer."""
    by = {}
    for w in wins:
        t = norm_title(w["title"])
        if is_picture(w) or t in PICTURE_TITLES:
            t = "look.png"
        if OURS.match(t):
            by.setdefault(t, []).append(w)
    out = {}
    for t, ws in by.items():
        if len(ws) == 1:
            out[t] = ws[0]
        else:
            for k, w in enumerate(ws, 1):
                out["%s#%d" % (t, k)] = w
    return out


def default_layout(size):
    """nothing saved: the picture window at the top right (of the right-most screen), 640 x 520 (a 4:3 picture + its title bar)"""
    if not size:
        return {}
    W, H = size
    w = min(640, W)
    return {"look.png": {"x": W - w, "y": 0, "w": w, "h": int(w * 0.8125)}}


def targets(saved, size):
    t = default_layout(size)
    t.update(saved or {})
    return t


class X:
    """the real desktop (wmctrl); tests pass a stand-in"""

    def ok(self):
        if os.environ.get("XDG_SESSION_TYPE", "x11") == "wayland":
            return "this is a Wayland session - programs cannot move windows there. Log out, click the gear at the login screen, choose 'Ubuntu on Xorg'."
        if not os.environ.get("DISPLAY"):
            return "no DISPLAY (not on the Jetson's screen)"
        if not shutil.which("wmctrl"):
            return "wmctrl is missing:  sudo apt install -y wmctrl"
        return None

    def list(self):
        return parse_list(subprocess.run(["wmctrl", "-lpG"], capture_output=True, text=True).stdout)

    def is_picture(self, w):
        """the window belongs to a viewer showing the pipeline's picture (/tmp/p5_view/...)"""
        try:
            return b"p5_view" in open("/proc/%d/cmdline" % w["pid"], "rb").read()
        except (OSError, KeyError, TypeError):
            return False

    def size(self):
        return screen_size(subprocess.run(["wmctrl", "-d"], capture_output=True, text=True).stdout)

    def move(self, wid, x, y, w, h):
        subprocess.run(["wmctrl", "-i", "-r", wid, "-b", "remove,maximized_vert,maximized_horz"], capture_output=True)
        subprocess.run(["wmctrl", "-i", "-r", wid, "-e", "0,%d,%d,%d,%d" % (x, y, w, h)], capture_output=True)


def place(x, win, t, settle=0.3):
    """move one window; the frame can shift it a few pixels (window manager) -> measured once and corrected"""
    x.move(win["id"], t["x"], t["y"], t["w"], t["h"])
    time.sleep(settle)
    now = next((w for w in x.list() if w["id"] == win["id"]), None)
    if now and (abs(now["x"] - t["x"]) > 2 or abs(now["y"] - t["y"]) > 2):
        x.move(win["id"], 2 * t["x"] - now["x"], 2 * t["y"] - now["y"], t["w"], t["h"])


def restore(x, watch=False, wait=600.0, out=print, poll=1.0, saved=None):
    """move every managed window that has a place; --watch: keep doing it for new windows (until killed or `wait` s without a new one)"""
    why = x.ok()
    if why:
        out("p5_windows: not moving windows - " + why)
        return 0
    saved = load() if saved is None else saved
    t = targets(saved, x.size())
    out("p5_windows %s: placing %s" % (P5_WINDOWS_VERSION, ", ".join(sorted(t))))
    done, t0, last_new = {}, time.time(), time.time()
    is_pic = getattr(x, "is_picture", lambda w: False)
    while True:
        now = time.time()
        for k, w in keys_of(x.list(), is_pic).items():
            if k not in t:
                continue
            g = t[k]
            if w["id"] not in done:
                place(x, w, g)
                done[w["id"]] = now
                last_new = now
                out("p5_windows: %s -> %d,%d %dx%d" % (k, g["x"], g["y"], g["w"], g["h"]))
            elif now - done[w["id"]] <= RECHECK_S[-1] and (abs(w["x"] - g["x"]) > 20 or abs(w["y"] - g["y"]) > 20):
                place(x, w, g)                                    # it jumped back (the viewer centres itself once its picture loads)
                out("p5_windows: %s moved itself to %d,%d - placed again" % (k, w["x"], w["y"]))
        if not watch and (len(done) >= len(t) or time.time() - t0 > wait):
            return 0
        if watch and time.time() - last_new > wait:
            return 0
        time.sleep(poll)


def load():
    try:
        return json.load(open(CONF))
    except (OSError, ValueError):
        return {}


def save(x, out=print):
    why = x.ok()
    if why:
        out("p5_windows: cannot save - " + why)
        return 1
    k = {key: {"x": w["x"], "y": w["y"], "w": w["w"], "h": w["h"]} for key, w in
         keys_of(sorted(x.list(), key=lambda w: (w["title"], w["x"])), getattr(x, "is_picture", lambda w: False)).items()}
    if not k:
        out("p5_windows: none of the pipeline's windows is open (look.png, RViz, Image ...) - nothing saved")
        return 1
    os.makedirs(os.path.dirname(CONF), exist_ok=True)
    json.dump(k, open(CONF, "w"), indent=1)
    for key, g in sorted(k.items()):
        out("  saved  %-28s %d,%d  %dx%d" % (key, g["x"], g["y"], g["w"], g["h"]))
    out("p5_windows: saved %d window(s) in %s - every start puts them there" % (len(k), CONF))
    return 0


def main(argv=None, x=None, out=print):
    a = list(sys.argv[1:] if argv is None else argv) or ["show"]
    x = x or X()
    if a[0] == "save":
        return save(x, out)
    if a[0] == "restore":
        wait = float(a[a.index("--wait") + 1]) if "--wait" in a else 600.0
        return restore(x, watch="--watch" in a, wait=wait, out=out)
    why = x.ok()
    t = targets(load(), None if why else x.size())
    out("p5_windows %s: %s" % (P5_WINDOWS_VERSION, why or "ready"))
    for k, g in sorted(t.items()):
        out("  %-28s -> %d,%d  %dx%d%s" % (k, g["x"], g["y"], g["w"], g["h"], "" if k in load() else "  (default)"))
    return 0


if __name__ == "__main__":
    import functools
    print = functools.partial(print, flush=True)                  # v2: the start script's log shows it at once  # noqa: A001
    sys.exit(main(out=print))
