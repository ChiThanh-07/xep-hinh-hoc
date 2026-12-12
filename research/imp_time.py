"""Improvement study (ALGO §14, candidate D): what does a longer --time buy?

Usage: python research/imp_time.py <long_run_dir> <cut_seconds> [<ref_run_dir> ...]

Within the long run, every N published after `cut_seconds` (seconds since start) is a set that a run
stopped at the cut would not have had (same trajectory up to the cut: the deadline only changes the
end). Reports their count and WA value (A_set each), per file, plus the total WA / sets of the long
run against each reference run on the common files.
"""
from __future__ import annotations

import csv
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from imp_logs import parse_log  # noqa: E402

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def run_dir(d: str) -> str:
    return d if os.path.exists(d) else os.path.join(ROOT, "runs", d)


def main() -> None:
    long_dir = run_dir(sys.argv[1])
    cut = float(sys.argv[2])
    refs = [run_dir(d) for d in sys.argv[3:]]
    rows = {r["file"]: r for r in csv.DictReader(open(os.path.join(long_dir, "results.csv")))}
    late, late_wa = 0, 0.0
    for f, r in sorted(rows.items()):
        p = parse_log(os.path.join(long_dir, "out", f[:-5] + ".log"))
        g = [x for x in p["gains"] if x[3] > cut]
        if g:
            late += len(g)
            late_wa += len(g) * float(r["A_set"])
            print(f"{f}: A_set {float(r['A_set']):.0f}, n {r['n']}, gains after {cut:g} s at "
                  + ", ".join(f"N={x[0]} t={x[3]:.1f}" for x in g))
    tmax = max(float(r["time_s"]) for r in rows.values())
    print(f"gains after {cut:g} s: {late} sets, WA {-late_wa:+.4e}; max wall {tmax:.2f} s; "
          f"invalid {sum(r['valid'] != 'True' for r in rows.values())}")
    tw = sum(float(r["WA"]) for r in rows.values())
    tn = sum(int(r["n"]) for r in rows.values())
    for ref in refs:
        rr = {r["file"]: r for r in csv.DictReader(open(os.path.join(ref, "results.csv")))}
        common = [f for f in rows if f in rr]
        lw = sum(float(rows[f]["WA"]) for f in common)
        ln = sum(int(rows[f]["n"]) for f in common)
        rw = sum(float(rr[f]["WA"]) for f in common)
        rn = sum(int(rr[f]["n"]) for f in common)
        print(f"vs {os.path.basename(ref)} ({len(common)} files): sets {ln} vs {rn} ({ln - rn:+d}), "
              f"WA {lw:.4e} vs {rw:.4e} ({lw - rw:+.4e})")
    print(f"long run: {len(rows)} files, sets {tn}, total WA {tw:.4e}")


if __name__ == "__main__":
    main()
