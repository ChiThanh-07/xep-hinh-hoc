"""Improvement study (ALGO §14): compare bench runs by total WA, sets and phase-2 excess.

Usage: python research/imp_compare.py <base_run_dir> <run_dir> [<run_dir> ...] [--files-from <run_dir>]

For each run (restricted to the files common to all runs): total WA (= sum over files of L*W - n*A_set,
WA = L*W for an invalid file), total n, files with n > solver_n0 (gained), the WA delta and the set
delta against the first run, files better/worse than the first run, and the mean "excess" = best strip
length reached for the first unsolved N / 6000 - 1 (from the logs, as ALGO §13.2).
"""
from __future__ import annotations

import csv
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from imp_logs import parse_log  # noqa: E402

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def load_run(d: str) -> dict:
    if not os.path.isabs(d) and not os.path.exists(d):
        d = os.path.join(ROOT, "runs", d)
    rows = {r["file"]: r for r in csv.DictReader(open(os.path.join(d, "results.csv")))}
    for f, r in rows.items():
        log = os.path.join(d, "out", f[:-5] + ".log")
        r["_excess"] = float("nan")
        if os.path.exists(log):
            p = parse_log(log)
            if not math.isnan(p["best_len"]):
                r["_excess"] = p["best_len"] / 6000.0 - 1.0
    return {"dir": d, "rows": rows}


def wa(r: dict) -> float:
    return float(r["WA"])


def main() -> None:
    dirs = [a for a in sys.argv[1:] if not a.startswith("--")]
    runs = [load_run(d) for d in dirs]
    common = set(runs[0]["rows"])
    for r in runs[1:]:
        common &= set(r["rows"])
    common = sorted(common)
    base = runs[0]["rows"]
    print(f"{len(common)} common files")
    print(f"{'run':44s} {'total WA':>14s} {'dWA vs base':>13s} {'sum n':>6s} {'dn':>4s} {'gained':>6s} "
          f"{'better':>6s} {'worse':>5s} {'excess':>7s} {'invalid':>7s} {'max t':>6s}")
    for run in runs:
        rows = run["rows"]
        tw = sum(wa(rows[f]) for f in common)
        tn = sum(int(rows[f]["n"]) for f in common)
        dw = tw - sum(wa(base[f]) for f in common)
        dn = tn - sum(int(base[f]["n"]) for f in common)
        gained = sum(int(rows[f]["n"]) > int(rows[f].get("solver_n0") or 0) for f in common)
        better = sum(int(rows[f]["n"]) > int(base[f]["n"]) for f in common)
        worse = sum(int(rows[f]["n"]) < int(base[f]["n"]) for f in common)
        ex = [rows[f]["_excess"] for f in common if not math.isnan(rows[f]["_excess"])]
        inval = sum(rows[f]["valid"] != "True" for f in common)
        mt = max(float(rows[f]["time_s"]) for f in common)
        name = os.path.basename(run["dir"])
        print(f"{name:44s} {tw:14.6e} {dw:+13.4e} {tn:6d} {dn:+4d} {gained:6d} {better:6d} {worse:5d} "
              f"{(sum(ex) / len(ex) if ex else float('nan')):7.4f} {inval:7d} {mt:6.1f}")


if __name__ == "__main__":
    main()
