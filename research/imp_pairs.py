"""Improvement study (ALGO §14, candidate A): how much denser is a glued pair than its members?

For every piece type of the training files and r in {0, 90} (input frame; 180/270 give the same
pairs up to a half turn), the pair partner is a second copy at r + 180 (classic "pairing") or at r
(same orientation, e.g. stacked strips). Candidate offsets are the vertices of the NFP of the two
inflated shapes (touching positions), as in blf_proto.make_pair. Measures, with the shapes inflated
by 0.5 mm (each piece's half-gap halo, so pair members keep the 1 mm gap):

  aabb density  = q_area / area(axis-aligned bounding box)
  hull density  = q_area / area(convex hull)

for the single piece (best r in in4) and the best pair (2 * area over the same box/hull). Output: one
CSV row per type plus an aggregate printout.

Usage: python research/imp_pairs.py [--files N] [--csv out.csv]
"""
from __future__ import annotations

import csv
import math
import os
import sys

import numpy as np
from shapely.geometry import MultiPoint

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from blf_proto import S, NFPCache, Shapes  # noqa: E402
from common import all_files, load  # noqa: E402


def hull_area(pts: np.ndarray) -> float:
    return MultiPoint(pts).convex_hull.area


def type_rows(path: str) -> list[dict]:
    d = load(path)
    sh = Shapes(d, simpl=0.0025, canonical=False, infl=0.5)
    nfp = NFPCache(sh)
    a_set = sum(T["area"] * T["q"] for T in sh.types)
    rows = []
    for t, T in enumerate(sh.types):
        A = T["area"]
        best_single = (0.0, 0.0)   # (aabb density, hull density)
        rect = 0.0
        for r in (0, 90):
            g = sh.get(t, r)
            bb = g["wbb"]
            box = (bb[2] - bb[0]) * (bb[3] - bb[1]) / (S * S)
            hull = hull_area(g["wi"] / S)
            best_single = max(best_single, (A / box, A / hull))
            ob = g["bb"]
            rect = max(rect, A / ((ob[2] - ob[0]) * (ob[3] - ob[1])))
        best_pair = {"p180": (0.0, 0.0, 0, 0.0, 0.0), "p0": (0.0, 0.0, 0, 0.0, 0.0)}
        for r in (0, 90):
            a = sh.get(t, r)
            for kind, r2 in (("p180", (r + 180) % 360), ("p0", r)):
                b = sh.get(t, r2)
                arrs, _ = nfp.get(t, r, t, r2)
                pts = np.vstack(arrs)
                wa, wb = a["wbb"], b["wbb"]
                x0 = np.minimum(wa[0], wb[0] + pts[:, 0]); x1 = np.maximum(wa[2], wb[2] + pts[:, 0])
                y0 = np.minimum(wa[1], wb[1] + pts[:, 1]); y1 = np.maximum(wa[3], wb[3] + pts[:, 1])
                w_ = (x1 - x0) / S; h_ = (y1 - y0) / S
                ok = (h_ <= 1500.0) & (w_ <= 6000.0)
                if not ok.any():
                    continue
                box = np.where(ok, w_ * h_, np.inf)
                i = int(np.argmin(box))
                dens_box = 2 * A / box[i]
                # hull density at the box-optimal offset and the best over the 40 best box offsets
                order = np.argsort(box)[:40]
                dens_hull = 0.0
                for j in order:
                    if not ok[j]:
                        continue
                    hp = np.vstack([a["wi"], b["wi"] + pts[j]]) / S
                    dens_hull = max(dens_hull, 2 * A / hull_area(hp))
                if dens_box > best_pair[kind][0]:
                    best_pair[kind] = (dens_box, dens_hull, r, w_[i], h_[i])
                elif dens_hull > best_pair[kind][1]:
                    best_pair[kind] = (best_pair[kind][0], dens_hull, *best_pair[kind][2:])
        g0 = sh.get(t, 0)["bb"]
        rows.append({
            "file": os.path.basename(path), "type": T["id"], "q": T["q"], "nverts": len(T["v"]),
            "area": round(A, 1), "share": round(T["q"] * A / a_set, 5), "A_set": round(a_set, 1),
            "w0": round(g0[2] - g0[0], 1), "h0": round(g0[3] - g0[1], 1), "rect": round(rect, 4),
            "single_box": round(best_single[0], 4), "single_hull": round(best_single[1], 4),
            "p180_box": round(best_pair["p180"][0], 4), "p180_hull": round(best_pair["p180"][1], 4),
            "p180_r": best_pair["p180"][2], "p180_w": round(best_pair["p180"][3], 1), "p180_h": round(best_pair["p180"][4], 1),
            "p0_box": round(best_pair["p0"][0], 4), "p0_hull": round(best_pair["p0"][1], 4),
        })
    return rows


def main() -> None:
    files = all_files()
    if "--files" in sys.argv:
        k = int(sys.argv[sys.argv.index("--files") + 1])
        step = max(1, len(files) // k)
        files = files[::step][:k]
    rows = []
    for k, f in enumerate(files):
        rows.extend(type_rows(f))
        if (k + 1) % 50 == 0:
            print(f"{k + 1}/{len(files)} files", flush=True)
    if "--csv" in sys.argv:
        dst = sys.argv[sys.argv.index("--csv") + 1]
        with open(dst, "w", newline="") as fh:
            w = csv.DictWriter(fh, fieldnames=list(rows[0].keys()))
            w.writeheader()
            w.writerows(rows)
    summarize(rows)


def summarize(rows: list[dict]) -> None:
    n = len(rows)
    wsum = sum(r["share"] for r in rows)

    def wq(key, thr):   # share-weighted fraction of set area with key >= thr
        return sum(r["share"] for r in rows if r[key] >= thr) / wsum

    files = {r["file"] for r in rows}
    print(f"{len(files)} files, {n} types")
    q2 = sum(r["q"] >= 2 for r in rows)
    print(f"types with q >= 2: {q2} ({q2 / n:.1%}); files with any q >= 2: "
          f"{len({r['file'] for r in rows if r['q'] >= 2})}")
    for thr in (0.90, 0.95, 0.98):
        print(f"near-rectangular (area/AABB >= {thr}): {sum(r['rect'] >= thr for r in rows)} types, "
              f"{wq('rect', thr):.1%} of set area")
    for key in ("single_box", "p180_box", "p0_box", "single_hull", "p180_hull", "p0_hull"):
        v = np.array([r[key] for r in rows]); w = np.array([r["share"] for r in rows])
        print(f"{key:12s} share-weighted mean {np.average(v, weights=w):.4f}  median {np.median(v):.4f}")
    for kind in ("p180", "p0"):
        for base in ("box", "hull"):
            g = np.array([max(r[f"{kind}_{base}"], 0) - r[f"single_{base}"] for r in rows])
            w = np.array([r["share"] for r in rows])
            print(f"{kind} {base} gain over single: weighted mean {np.average(g, weights=w):+.4f}; "
                  f"types gain >= 0.05: {(g >= 0.05).sum()} ({w[g >= 0.05].sum() / w.sum():.1%} of area), "
                  f">= 0.10: {(g >= 0.10).sum()} ({w[g >= 0.10].sum() / w.sum():.1%} of area), "
                  f"< 0: {(g < 0).sum()}")


if __name__ == "__main__":
    main()
