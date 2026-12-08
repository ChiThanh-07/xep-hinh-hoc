"""Summarise gls_*.json from run_gls_batch.py: density at several times."""
import json, glob
from run_gls_batch import RUNS
print("| file | N | pieces | BLF density | after 60 s | after 300 s | final (900 s) | gain (pp) | gap violations |")
print("|---|---|---|---|---|---|---|---|---|")
g = []
for f, n in RUNS:
    try:
        r = json.load(open(f"gls_{f}_{n}_0.json"))
    except FileNotFoundError:
        print(f"| {f:03d} | {n} | missing |"); continue
    h = r["history"]
    at = lambda T: max(d for t, l, d in h if t <= T)
    gain = (r["final_density"] - r["blf_density"]) * 100; g.append((r["blf_density"], gain))
    print(f"| {f:03d} | {n} | {r['pieces']} | {r['blf_density']*100:.1f}% | {at(60)*100:.1f}% | {at(300)*100:.1f}% | {r['final_density']*100:.1f}% | {gain:+.1f} | {r['gap_violations']} |")
if g:
    import numpy as np
    print(f"\nmean gain {np.mean([x[1] for x in g]):+.1f} pp; on starts with BLF density >= 75%: {np.mean([x[1] for x in g if x[0] >= 0.75]):+.1f} pp")
