"""Improvement study (ALGO §14): parse solver logs of a bench run into per-file phase-2 timelines.

Usage: python research/imp_logs.py runs/<run_dir> [--csv out.csv]

Per file: n0, n, A_set, next0 (shortest phase-1 strip of n0+1 sets), the strip length each phase-2
progress line reports, the best length reached for the first unsolved N (final excess), the time of
the last progress event, and the time of every published N.
"""
from __future__ import annotations

import csv
import os
import re
import sys

PROG = re.compile(r"nest: phase2 N=(\d+) len=([\d.]+) \(worker (\d+)\) t=([\d.]+)")
GAIN = re.compile(r"nest: phase2 N=(\d+) by worker (\d+) \(policy (\d+), (\w+)\) at t=([\d.]+)")
P2END = re.compile(r"nest: phase2 ([\d.]+) s, workers")
KV = re.compile(r"([A-Za-z_][A-Za-z0-9_.\-]*)=(\S+)")


def parse_log(path: str) -> dict:
    prog, gains = [], []
    last = ""
    with open(path, encoding="utf-8", errors="replace") as f:
        for line in f:
            m = PROG.search(line)
            if m:
                prog.append((int(m.group(1)), float(m.group(2)), int(m.group(3)), float(m.group(4))))
            m = GAIN.search(line)
            if m:
                gains.append((int(m.group(1)), int(m.group(2)), m.group(4), float(m.group(5))))
            if line.startswith("n="):
                last = line
    kv = dict(KV.findall(last))
    n = int(kv.get("n", 0))
    n0 = int(kv.get("n0", 0))
    t_end = float(kv.get("time", 0))
    unsolved = [p for p in prog if p[0] == n + 1]
    first_len = unsolved[0][1] if unsolved else float("nan")
    best_len = min((p[1] for p in unsolved), default=float("nan"))
    t_last = max((p[3] for p in unsolved), default=float("nan"))
    t_start_unsolved = unsolved[0][3] if unsolved else float("nan")
    return {"n": n, "n0": n0, "next0": float(kv.get("next0", "nan")), "t_end": t_end,
            "first_len": first_len, "best_len": best_len, "t_last_prog": t_last,
            "t_start_unsolved": t_start_unsolved, "gains": gains, "prog": prog,
            "first_gain_src": gains[0][2] if gains else ""}


def main() -> None:
    run = sys.argv[1]
    out = os.path.join(run, "out")
    rows = []
    for f in sorted(os.listdir(out)):
        if f.endswith(".log"):
            d = parse_log(os.path.join(out, f))
            d["file"] = f[:-4] + ".json"
            rows.append(d)
    if "--csv" in sys.argv:
        dst = sys.argv[sys.argv.index("--csv") + 1]
        keys = ["file", "n", "n0", "next0", "t_end", "first_len", "best_len", "t_last_prog", "t_start_unsolved",
                "first_gain_src"]
        with open(dst, "w", newline="") as fh:
            w = csv.DictWriter(fh, fieldnames=keys, extrasaction="ignore")
            w.writeheader()
            w.writerows(rows)
    print(len(rows), "logs")


if __name__ == "__main__":
    main()
