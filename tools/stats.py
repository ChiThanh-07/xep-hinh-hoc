"""Dataset statistics for data/raw/train -> docs/data-report.md.

Usage:
    python tools/stats.py [--data data/raw/train] [--out docs/data-report.md]

Per file: piece types, pieces per set, A_set (shoelace / pi r^2), area upper bound
floor(L*W/A_set) and floor(rho*L*W/A_set) for rho = 0.85, 0.90.
Per polygon piece type: vertex count, convexity ratio (area / convex hull area),
min-area-rectangle fill (area / minimum rotated rectangle area), diameter of the
smallest disc centred at the area centroid (2 * max vertex distance from centroid),
minimum bounding circle diameter, orientation, validity, collinear vertices, decimals.
"""
from __future__ import annotations

import argparse
import glob
import json
import math
import os
import time
from collections import Counter

import numpy as np
import shapely

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
RHOS = (0.85, 0.90)


def _decimals(raw) -> int:
    if isinstance(raw, int):
        return 0
    s = str(raw).lower()
    mant, _, exp = s.partition("e")
    d = len(mant.split(".")[1]) if "." in mant else 0
    return max(0, d - (int(exp) if exp else 0))


def _signed_area(P: np.ndarray) -> float:
    x, y = P[:, 0], P[:, 1]
    return 0.5 * float(np.dot(x, np.roll(y, -1)) - np.dot(np.roll(x, -1), y))


def _collinear(P: np.ndarray, tol: float = 1e-9) -> int:
    a, b, c = np.roll(P, 1, axis=0), P, np.roll(P, -1, axis=0)
    cross = (b[:, 0] - a[:, 0]) * (c[:, 1] - b[:, 1]) - (b[:, 1] - a[:, 1]) * (c[:, 0] - b[:, 0])
    scale = np.hypot(*(b - a).T) * np.hypot(*(c - b).T)
    return int(np.sum(np.abs(cross) <= tol * np.maximum(scale, 1e-300)))


def dist(values) -> dict:
    v = np.asarray(values, dtype=float)
    return {"min": float(v.min()), "p10": float(np.percentile(v, 10)), "median": float(np.median(v)),
            "p90": float(np.percentile(v, 90)), "max": float(v.max())}


def collect(data_dir: str) -> dict:
    files = sorted(glob.glob(os.path.join(data_dir, "set_*.json")))
    per_file, per_piece = [], []
    sheets, keys, n_circles = Counter(), Counter(), 0
    for f in files:
        with open(f, "r", encoding="utf-8") as fh:
            raw = json.load(fh, parse_float=lambda s: s)  # keep float text to count decimals
        L, W = float(raw["L"]), float(raw["W"])
        sheets[(L, W)] += 1
        a_set, n_pieces, max_nv = 0.0, 0, 0
        for pc in raw["pieces"]:
            keys[tuple(sorted(pc))] += 1
            q = int(pc["quantity"])
            n_pieces += q
            if "radius" in pc:
                n_circles += 1
                a_set += q * math.pi * float(pc["radius"]) ** 2
                continue
            P = np.array([[float(x), float(y)] for x, y in pc["vertices"]])
            max_nv = max(max_nv, len(P))
            sa = _signed_area(P)
            area = abs(sa)
            a_set += q * area
            g = shapely.polygons(P)
            hull = shapely.convex_hull(g).area
            mrr = shapely.minimum_rotated_rectangle(g).area
            cen = np.array(shapely.centroid(g).coords[0])
            dup = int(np.sum(np.all(P == np.roll(P, -1, axis=0), axis=1)))
            per_piece.append({
                "file": os.path.basename(f), "id": pc["id"], "q": q, "nv": len(P), "area": area,
                "ccw": sa > 0, "valid": bool(shapely.is_valid(g)), "dup": dup,
                "collinear": _collinear(P),
                "decimals": max(_decimals(c) for xy in pc["vertices"] for c in xy),
                "convexity": area / hull, "mrr_fill": area / mrr,
                "diam_centroid": 2.0 * float(np.max(np.hypot(*(P - cen).T))),
                "diam_mbc": 2.0 * float(shapely.minimum_bounding_radius(g)),
                "ext_max": float(max(np.ptp(P[:, 0]), np.ptp(P[:, 1]))),
            })
        sheet = L * W
        per_file.append({"file": os.path.basename(f), "types": len(raw["pieces"]), "pieces": n_pieces, "max_nv": max_nv,
                         "a_set": a_set, "ub": math.floor(sheet / a_set),
                         **{f"ub{int(r * 100)}": math.floor(r * sheet / a_set) for r in RHOS}})
    return {"files": files, "per_file": per_file, "per_piece": per_piece, "sheets": sheets,
            "keys": keys, "n_circles": n_circles}


def _fmt(x, nd=0) -> str:
    return f"{x:,.{nd}f}" if nd else (f"{x:,.0f}" if abs(x) >= 100 else f"{x:.3g}")


def _row(name, d, nd=0) -> str:
    return f"| {name} | " + " | ".join(_fmt(d[k], nd) for k in ("min", "p10", "median", "p90", "max")) + " |"


def _hist(values) -> list[str]:
    c = Counter(values)
    lo, hi = min(c), max(c)
    width = 1 if hi - lo < 30 else 5
    out = ["| area_ub | files |", "|---|---|"]
    b = lo - lo % width
    while b <= hi:
        n = sum(v for k, v in c.items() if b <= k < b + width)
        lab = f"{b}" if width == 1 else f"{b}–{b + width - 1}"
        out.append(f"| {lab} | {n} |")
        b += width
    return out


def report(st: dict, runtime: float) -> str:
    pf, pp = st["per_file"], st["per_piece"]
    nf = len(pf)
    types, pieces = [r["types"] for r in pf], [r["pieces"] for r in pf]
    nv = [p["nv"] for p in pp]
    qty = Counter(p["q"] for p in pp)
    D = {
        "types": dist(types), "pieces": dist(pieces), "nv": dist(nv),
        "max_nv": dist([r["max_nv"] for r in pf]),
        "a_set": dist([r["a_set"] for r in pf]), "ub": dist([r["ub"] for r in pf]),
        "ub85": dist([r["ub85"] for r in pf]), "ub90": dist([r["ub90"] for r in pf]),
        "area": dist([p["area"] for p in pp]), "convexity": dist([p["convexity"] for p in pp]),
        "mrr": dist([p["mrr_fill"] for p in pp]), "dc": dist([p["diam_centroid"] for p in pp]),
        "mbc": dist([p["diam_mbc"] for p in pp]), "ext": dist([p["ext_max"] for p in pp]),
    }
    n_ccw = sum(p["ccw"] for p in pp)
    n_valid = sum(p["valid"] for p in pp)
    n_dup = sum(p["dup"] > 0 for p in pp)
    n_col = sum(p["collinear"] > 0 for p in pp)
    max_dec = max(p["decimals"] for p in pp)
    sheets = ", ".join(f"{int(L)}×{int(W)} ({n} files)" for (L, W), n in st["sheets"].items())
    big = max(pp, key=lambda p: p["diam_mbc"])

    L = ["# Data report — training set", "",
         f"Generated by `python tools/stats.py` over {nf} files in `data/raw/train/` "
         f"({len(pp)} polygon piece types, {st['n_circles']} circles; {runtime:.1f} s).", "",
         "## Per file", "",
         "| quantity | min | p10 | median | p90 | max |", "|---|---|---|---|---|---|",
         _row("piece types", D["types"]), _row("pieces per set", D["pieces"]),
         _row("max vertices of a piece in the file", D["max_nv"]),
         _row("A_set (mm²)", D["a_set"]), _row("area_ub = ⌊LW/A_set⌋", D["ub"]),
         _row("⌊0.85·LW/A_set⌋", D["ub85"]), _row("⌊0.90·LW/A_set⌋", D["ub90"]), "",
         f"Sheet: {sheets}. Quantities per piece type: "
         + ", ".join(f"{k}: {v}" for k, v in sorted(qty.items())) + ".", "",
         "## Per polygon piece type", "",
         "| quantity | min | p10 | median | p90 | max |", "|---|---|---|---|---|---|",
         _row("vertices", D["nv"]), _row("area (mm²)", D["area"]),
         _row("convexity = area / hull area", D["convexity"], 3),
         _row("min-area-rectangle fill", D["mrr"], 3),
         _row("diameter around centroid (mm)", D["dc"], 1),
         _row("min bounding circle diameter (mm)", D["mbc"], 1),
         _row("max bbox side at input pose (mm)", D["ext"], 1), "",
         f"- Orientation: {n_ccw}/{len(pp)} CCW (positive shoelace area).",
         f"- Shapely-valid (simple, no self-intersection): {n_valid}/{len(pp)}.",
         f"- Piece types with repeated consecutive vertices: {n_dup}; with collinear consecutive "
         f"vertices (relative cross < 1e-9): {n_col}.",
         f"- Max decimals in a coordinate: {max_dec}.",
         f"- Largest piece: {big['file']} `{big['id']}`, min bounding circle diameter "
         f"{big['diam_mbc']:.1f} mm, diameter around centroid {big['diam_centroid']:.1f} mm.", "",
         "## Histogram of area_ub", "", *_hist([r["ub"] for r in pf]), "",
         "## Checks against docs/SPEC.md §1 and the dataset README", ""]

    def claim(text, lo, hi, actual_lo, actual_hi):
        ok = lo <= actual_lo and actual_hi <= hi
        same = (lo, hi) == (actual_lo, actual_hi)
        verdict = "matches exactly" if same else ("within the stated range" if ok else "**contradicts**")
        return f"- {text}: stated {lo}–{hi}, observed {actual_lo}–{actual_hi} → {verdict}."

    L += [claim("Piece types per file (SPEC, README)", 6, 16, min(types), max(types)),
          claim("Pieces per set (SPEC)", 8, 40, min(pieces), max(pieces)),
          claim("Pieces per set (README)", 9, 40, min(pieces), max(pieces)),
          claim("Vertices per polygon (statement via SPEC)", 52, 75, min(nv), max(nv)),
          claim("Vertices per polygon (README)", 4, 96, min(nv), max(nv)),
          claim("Vertices per polygon (format limit)", 3, 256, min(nv), max(nv)),
          f"- Pieces fit in a circle of diameter ≤ 583 mm (SPEC): max min-bounding-circle diameter "
          f"{D['mbc']['max']:.1f} mm → {'holds' if D['mbc']['max'] <= 583 + 1e-9 else '**contradicts**'}.",
          f"  The diameter of the disc centred at the area centroid reaches {D['dc']['max']:.1f} mm, so a "
          "solver bounding pieces by a centroid-centred disc must not assume 583 mm.",
          f"- The per-file maximum vertex count ranges {int(D['max_nv']['min'])}–{int(D['max_nv']['max'])}: "
          "the statement's 52 matches its minimum, but 75 matches neither bound.",
          f"- CCW, simple polygons (SPEC): {n_ccw}/{len(pp)} CCW, {n_valid}/{len(pp)} valid → "
          f"{'holds' if n_ccw == n_valid == len(pp) else '**contradicts**'}.",
          f"- Up to 6 decimals (format): max {max_dec} → {'holds' if max_dec <= 6 else '**contradicts**'}.",
          f"- Circles: the format allows them, the training set has {st['n_circles']}; "
          "the checker and solver must still handle them.",
          f"- Input keys seen: " + "; ".join(", ".join(k) + f" ({v})" for k, v in st["keys"].items()) + ".",
          ""]
    return "\n".join(L)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--data", default=os.path.join(ROOT, "data", "raw", "train"))
    ap.add_argument("--out", default=os.path.join(ROOT, "docs", "data-report.md"))
    a = ap.parse_args(argv)
    t0 = time.perf_counter()
    st = collect(a.data)
    if not st["files"]:
        print(f"no set_*.json files in {a.data}")
        return 1
    rt = time.perf_counter() - t0
    text = report(st, rt)
    with open(a.out, "w", encoding="utf-8", newline="\n") as f:
        f.write(text)
    ub = [r["ub"] for r in st["per_file"]]
    print(f"{len(st['files'])} files, {len(st['per_piece'])} polygon types, area_ub {min(ub)}..{max(ub)}; "
          f"wrote {a.out} in {time.perf_counter() - t0:.2f} s")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
