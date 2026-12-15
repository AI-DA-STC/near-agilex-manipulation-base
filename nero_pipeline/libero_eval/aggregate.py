#!/usr/bin/env python3
"""aggregate.py runs/<name> [--md out.md] - success tables from the per-episode reports of run_eval.py."""
import argparse
import collections
import glob
import json
import os


def classify(r):
    """one failure label per episode (the first thing that went wrong)"""
    if r.get("success"):
        return "success"
    if r.get("error"):
        return "error: " + r["error"].split(":")[0]
    st = r.get("stage")
    if st in ("graspmolmo", "graspmolmo_place"):
        return "GraspMolmo gave no point"
    if st == "mask":
        return "SAM2: no usable mask"
    if st == "grasp":
        return "no grasp passed the checks"
    if st == "place":
        return "no place point"
    if r.get("held_after_lift") is False:
        return "grasp missed / slipped (empty after lift)"
    if st == "budget":
        return "step cap reached"
    return "carried + released, task not satisfied"


def load(run):
    rows = collections.defaultdict(list)
    for f in glob.glob(os.path.join(run, "*", "task*", "ep*.json")):
        r = json.load(open(f))
        rows[(r["suite"], r["task_id"])].append(r)
    return rows


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("run")
    ap.add_argument("--md")
    a = ap.parse_args()
    rows = load(a.run)
    out = []
    for suite in sorted({k[0] for k in rows}):
        out.append("\n### %s\n" % suite)
        out.append("| task | instruction | episodes | success | success within LIBERO budget (%s steps) | mean steps (successes) | main failure |" %
                   next(iter(rows[(suite, k[1])] for k in rows if k[0] == suite))[0].get("libero_budget"))
        out.append("|---|---|---|---|---|---|---|")
        tot = tot_s = tot_b = 0
        fails_all = collections.Counter()
        for (s, t) in sorted(k for k in rows if k[0] == suite):
            R = rows[(s, t)]
            n, ns, nb = len(R), sum(r["success"] for r in R), sum(r.get("success_within_libero_budget", False) for r in R)
            steps = [r["success_step"] for r in R if r["success"]]
            fails = collections.Counter(classify(r) for r in R if not r["success"])
            fails_all.update(fails)
            main = ("%s (%d)" % fails.most_common(1)[0]) if fails else "-"
            out.append("| %d | %s | %d | %.1f %% (%d) | %.1f %% | %s | %s |" % (
                t, R[0]["instruction"], n, 100.0 * ns / n, ns, 100.0 * nb / n, ("%.0f" % (sum(steps) / len(steps))) if steps else "-", main))
            tot, tot_s, tot_b = tot + n, tot_s + ns, tot_b + nb
        out.append("| **all** | | **%d** | **%.1f %%** | **%.1f %%** | | |" % (tot, 100.0 * tot_s / max(1, tot), 100.0 * tot_b / max(1, tot)))
        out.append("\nfailures (%s): %s" % (suite, "; ".join("%s: %d" % kv for kv in fails_all.most_common())))
    txt = "\n".join(out)
    print(txt)
    if a.md:
        open(a.md, "w").write(txt + "\n")


if __name__ == "__main__":
    main()
