#!/usr/bin/env python3
"""PIPELINE 5 speed 5 (p5-gen-worker-v1): the grasp generator (p5_grasp_core.generate) in its OWN process, so the grasp node's camera
callbacks cannot slow it down (30 Nov 17:46: 'generate 6.5 s' inside the node, about half of that on its own). The SAME function gets the
SAME inputs (pickled) and its result comes back unchanged. If the worker is not ready, dies, errs or takes longer than P5_GEN_TIMEOUT_S
(default 60 s), generate() returns None and the node scores the grasps itself, exactly as before.
Started by p5_grasp_node.py (v6h) when P5_GRASP_WORKER=1; it inherits the node's environment (P5_FAST_GRASP ...)."""
import os
import pickle
import queue
import struct
import subprocess
import sys
import threading
import time
import traceback

P5_GEN_WORKER_VERSION = "p5-gen-worker-v1"
HERE = os.path.dirname(os.path.abspath(__file__))


def _send(f, obj):
    b = pickle.dumps(obj, protocol=4)
    f.write(struct.pack("<Q", len(b)))
    f.write(b)
    f.flush()


def _recv(f):
    h = f.read(8)
    if len(h) < 8:
        raise EOFError
    n = struct.unpack("<Q", h)[0]
    b = bytearray()
    while len(b) < n:
        chunk = f.read(n - len(b))
        if not chunk:
            raise EOFError
        b += chunk
    return pickle.loads(bytes(b))


class GenWorker:
    def __init__(self, log=print, timeout=None):
        self.log = log
        self.timeout = float(timeout or os.environ.get("P5_GEN_TIMEOUT_S", "60"))
        self.lock = threading.Lock()
        self.replies = queue.Queue()
        self.ready = threading.Event()
        self.info = None
        self.proc = subprocess.Popen([sys.executable, "-u", os.path.abspath(__file__), "--serve"], stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                     cwd=HERE, env=dict(os.environ))
        threading.Thread(target=self._reader, daemon=True).start()

    def _reader(self):
        try:
            while True:
                msg = _recv(self.proc.stdout)
                if msg[0] == "ready":
                    self.info = msg[1]
                    self.ready.set()
                else:
                    self.replies.put(msg)
        except Exception:                                          # noqa: BLE001 - EOF: the worker has gone
            self.replies.put(("gone", None))

    def alive(self):
        return self.proc.poll() is None

    def generate(self, *args, **kwargs):
        """The worker's p5_grasp_core.generate(*args, **kwargs), or None (then the caller runs it itself)."""
        with self.lock:
            if not self.alive():
                self.log("grasp worker is not running - scoring in the node (as before)")
                return None
            if not self.ready.wait(timeout=self.timeout):
                self.log("grasp worker not ready - scoring in the node (as before)")
                return None
            while not self.replies.empty():
                self.replies.get_nowait()
            try:
                _send(self.proc.stdin, ("gen", args, kwargs))
                status, payload = self.replies.get(timeout=self.timeout)
            except queue.Empty:
                self.log("grasp worker gave no answer within %.0f s - stopped; scoring in the node (as before)" % self.timeout)
                self.proc.kill()
                return None
            except Exception as e:                                 # noqa: BLE001
                self.log("grasp worker failed (%s) - scoring in the node (as before)" % e)
                return None
            if status == "ok":
                return payload
            self.log("grasp worker error - scoring in the node (as before): %s" % (payload or status))
            return None

    def stop(self):
        try:
            self.proc.stdin.close()
            self.proc.wait(timeout=5)
        except Exception:                                          # noqa: BLE001
            self.proc.kill()


def serve():
    proto_out = os.fdopen(os.dup(1), "wb")                         # the protocol keeps the real stdout ...
    os.dup2(2, 1)                                                  # ... and anything printed goes to stderr (the node's log)
    proto_in = sys.stdin.buffer
    sys.path.insert(0, HERE)
    t0 = time.time()
    import p5_grasp_core as GC
    if os.environ.get("P5_GEN_TEST_PRINT") == "1":                 # offline test: something printing must not break the protocol
        print("a stray print from the generator")
    _send(proto_out, ("ready", {"version": P5_GEN_WORKER_VERSION, "core": getattr(GC, "P5_GRASP_CORE_VERSION", "?"),
                                "fast": getattr(GC, "FAST_GRASP", False), "pid": os.getpid(), "import_s": round(time.time() - t0, 2)}))
    while True:
        try:
            msg = _recv(proto_in)
        except EOFError:
            return 0                                               # the node has gone
        try:
            if os.environ.get("P5_GEN_TEST_SLEEP"):
                time.sleep(float(os.environ["P5_GEN_TEST_SLEEP"]))
            _send(proto_out, ("ok", GC.generate(*msg[1], **msg[2])))
        except Exception:                                          # noqa: BLE001
            _send(proto_out, ("err", traceback.format_exc()[-1500:]))


if __name__ == "__main__" and "--serve" in sys.argv:
    sys.exit(serve())
