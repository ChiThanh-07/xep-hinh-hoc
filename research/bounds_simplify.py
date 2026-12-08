"""Dataset-wide facts: inflation area cost, gap-aware upper bound, outward simplification effect.
Usage: python bounds_simplify.py [n_files_for_simplify]   (multiprocessing, ~1-2 min)"""
import sys, math, json, time, numpy as np
from multiprocessing import Pool
from shapely.geometry import Polygon
from common import load, all_files
from geom import inflate, simplify_out

L, W, G = 6000, 1500, 1.0
FRACS = [0.0, 0.001, 0.0025, 0.005, 0.01, 0.02]


def file_bounds(f):
    d = load(f)
    A = Ainf = 0.0
    for p in d["pieces"]:
        P = Polygon(p["vertices"])
        a = P.area; per = P.length
        A += a * p["quantity"]
        Ainf += (a + per * G / 2 + math.pi * (G / 2) ** 2) * p["quantity"]  # exact Minkowski sum with disk r=0.5
    ub = math.floor(L * W / A)
    ub_gap = math.floor((L + G) * (W + G) / Ainf)  # inflated pieces are disjoint inside the sheet grown by 0.5
    return dict(f=f[-15:-5], A=A, Ainf=Ainf, ub=ub, ub_gap=ub_gap)


def piece_simpl(args):
    f, = args
    d = load(f)
    rows = []
    for p in d["pieces"]:
        v = np.asarray(p["vertices"], float)
        w = inflate(v, 0.505)
        Aw = Polygon(w).area
        r = dict(nv=len(v), ninf=len(w))
        for fr in FRACS[1:]:
            s = simplify_out(w, fr)
            S = Polygon(s)
            assert S.contains(Polygon(w).buffer(-1e-6)), "not a superset"
            r[f"n{fr}"] = len(s); r[f"a{fr}"] = S.area / Aw - 1
        rows.append(r)
    return rows


if __name__ == "__main__":
    files = all_files()
    with Pool(16) as pool:
        B = pool.map(file_bounds, files)
        k = int(sys.argv[1]) if len(sys.argv) > 1 else 100
        sample = files[::max(1, len(files) // k)][:k]
        t = time.time()
        R = [r for rows in pool.map(piece_simpl, [(f,) for f in sample]) for r in rows]
        ts = time.time() - t
    infl = np.array([b["Ainf"] / b["A"] - 1 for b in B])
    lost = np.array([b["ub"] - b["ub_gap"] for b in B])
    print(f"inflation area cost (exact 0.5 mm offset): mean {infl.mean()*100:.2f}%  min {infl.min()*100:.2f}%  max {infl.max()*100:.2f}%")
    print(f"ub (area) - ub_gap: mean {lost.mean():.2f}, files where gap bound is lower: {(lost>0).sum()}/1000")
    ubs = np.array([b["ub_gap"] for b in B])
    print("ub_gap distribution: min %d p10 %d med %d p90 %d max %d" % (ubs.min(), np.percentile(ubs, 10), np.median(ubs), np.percentile(ubs, 90), ubs.max()))
    print(f"\nsimplification over {len(R)} piece types from {len(sample)} files ({ts:.0f}s):")
    nv = np.array([r["nv"] for r in R]); ni = np.array([r["ninf"] for r in R])
    print(f"  original vertices mean {nv.mean():.1f} max {nv.max()}, inflated mean {ni.mean():.1f} max {ni.max()}")
    print("  max_area_increase | mean vertices | p90 vertices | max vertices | mean area incr | max area incr")
    for fr in FRACS[1:]:
        n = np.array([r[f"n{fr}"] for r in R]); a = np.array([r[f"a{fr}"] for r in R])
        print(f"  {fr*100:5.2f}% | {n.mean():6.1f} | {np.percentile(n,90):5.0f} | {n.max():4d} | {a.mean()*100:.3f}% | {a.max()*100:.3f}%")
    json.dump(dict(bounds=B, simpl=R), open("bounds_simplify.json", "w"))
