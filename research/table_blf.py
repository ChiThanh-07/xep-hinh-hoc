"""Summarise blf_results.json as markdown tables."""
import json, math, numpy as np
from common import load, set_area
R = json.load(open("blf_results.json"))
B = {b["f"]: b for b in json.load(open("bounds_simplify.json"))["bounds"]}
files = sorted({r["file"] for r in R}, key=lambda f: B[f"set_{f:06d}"]["A"])
cfgs = list(dict.fromkeys(r["config"] for r in R))
get = {(r["file"], r["config"]): r for r in R}
print("| file | A_set (mm²) | pcs/set | ub | ub_gap | " + " | ".join(cfgs) + " |")
print("|---" * (5 + len(cfgs)) + "|")
for f in files:
    b = B[f"set_{f:06d}"]
    d = load(f); npcs = sum(p["quantity"] for p in d["pieces"])
    cells = []
    for c in cfgs:
        r = get[(f, c)]
        cells.append(f"{r['n']}")
    print(f"| {f:03d} | {b['A']:.0f} | {npcs} | {b['ub']} | {b['ub_gap']} | " + " | ".join(cells) + " |")
print()
print("| config | mean n/ub_gap | mean util (n·A/LW) | mean strip density | invalid layouts | mean time/job (s) | mean #NFP |")
print("|---|---|---|---|---|---|---|")
for c in cfgs:
    rs = [get[(f, c)] for f in files]
    nub = np.mean([r["n"] / B[f"set_{r['file']:06d}"]["ub_gap"] for r in rs])
    ut = np.mean([r["util"] for r in rs]); de = np.mean([r["dens_max"] for r in rs])
    inv = sum(1 for r in rs if r["valid"] and (r["valid"][0] or r["valid"][1]))
    tm = np.mean([r["time"] for r in rs]); nn = np.mean([r["nfp_count"] for r in rs])
    print(f"| {c} | {nub:.3f} | {ut*100:.1f}% | {de*100:.1f}% | {inv} | {tm:.1f} | {nn:.0f} |")
