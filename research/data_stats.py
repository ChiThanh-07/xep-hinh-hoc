"""Dataset facts relevant to the algorithm choice. Usage: python research/data_stats.py"""
import math, numpy as np
from common import load, all_files, piece_area, set_area, poly_area

rows = []
for f in all_files():
    d = load(f)
    L, W = d["L"], d["W"]
    A = set_area(d)
    npcs = sum(p["quantity"] for p in d["pieces"])
    ntypes = len(d["pieces"])
    verts = [len(p["vertices"]) for p in d["pieces"] if "vertices" in p]
    diam = []; bbmax = []; convex_ratio = []; pa = []
    from shapely.geometry import Polygon
    for p in d["pieces"]:
        v = np.asarray(p["vertices"], float)
        c = v.mean(0)
        diam.append(2 * np.max(np.linalg.norm(v - v.mean(0), axis=1)))
        P = Polygon(v)
        convex_ratio.append(P.area / P.convex_hull.area)
        mrr = P.minimum_rotated_rectangle
        xs, ys = mrr.exterior.xy
        e = [math.hypot(xs[i+1]-xs[i], ys[i+1]-ys[i]) for i in range(2)]
        bbmax.append((max(e), min(e)))
        pa.append(P.area)
    ub = math.floor(L * W / A)
    rows.append(dict(f=f[-15:-5], A=A, npcs=npcs, ntypes=ntypes, ub=ub, pcs_ub=ub * npcs,
                     vmin=min(verts), vmax=max(verts), vmean=np.mean(verts),
                     maxlen=max(b[0] for b in bbmax), maxwid=max(b[1] for b in bbmax),
                     minconv=min(convex_ratio), meanconv=np.average(convex_ratio, weights=pa),
                     amax_frac=max(pa) / A, n_max_area=max(pa), n_min_area=min(pa)))

import statistics as st
def q(key):
    a = np.array([r[key] for r in rows], float)
    return f"{key:10s} min {a.min():12.1f}  p10 {np.percentile(a,10):12.1f}  med {np.median(a):12.1f}  p90 {np.percentile(a,90):12.1f}  max {a.max():12.1f}"
for k in ["A", "npcs", "ntypes", "ub", "pcs_ub", "vmin", "vmax", "vmean", "maxlen", "maxwid", "minconv", "meanconv", "amax_frac", "n_max_area", "n_min_area"]:
    print(q(k))
rows.sort(key=lambda r: r["A"])
print("smallest A:", [(r["f"], round(r["A"]), r["ub"]) for r in rows[:5]])
print("largest A:", [(r["f"], round(r["A"]), r["ub"]) for r in rows[-5:]])
import json
json.dump(rows, open(__file__.replace("data_stats.py", "data_stats.json"), "w"), indent=0)
