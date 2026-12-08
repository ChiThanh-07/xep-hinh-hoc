"""Random test layouts for comparing the C++ validator (`nest --validate`) with tools/checker.py.

Used by tools/tests/test_cpp_validator.py (docs/ALGO.md §9 task 4 DoD). Every case is a
(input, output) pair plus a label. The cases cover: pairs of pieces (real training pieces and
synthetic shapes, 3..256 vertices, circles) moved to a target distance by bisection
(0, 0.5, 0.999, 1 - 2e-6, 1 - 5e-7, 1.0, 1.00005, 1.0002, 1.001, 1.01), nested pieces, pieces in a
notch, pieces touching or crossing the sheet edge (also by 5e-7, inside the checker's tolerance),
incomplete sets, non-rigid copies and other structural errors, and shelf-packed multi-set layouts
with one pair pulled to a target distance.

CLI: python tools/tests/layout_gen.py [--seed K] [--nest build/nest.exe] [--out DIR]
runs the comparison and prints the agreement counts (and writes the cases to DIR if given).
"""
from __future__ import annotations

import argparse
import json
import math
import random
import subprocess
import sys
import tempfile
from pathlib import Path

import numpy as np
import shapely
from shapely import STRtree

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tools"))
from checker import check  # noqa: E402

DATA = ROOT / "data" / "raw" / "train"
GAP_TARGETS = [0.0, 0.5, 0.999, 1 - 2e-6, 1 - 5e-7, 1.0, 1.00005, 1.0002, 1.001, 1.01]
OURS_GAP, CHECK_GAP, EPS = 1.0001, 1.0, 1e-6


# ---------------------------------------------------------------- shapes
def shoelace(P):
    x, y = P[:, 0], P[:, 1]
    return 0.5 * float(np.dot(x, np.roll(y, -1)) - np.dot(np.roll(x, -1), y))


def centroid(P):
    x, y = P[:, 0], P[:, 1]
    xn, yn = np.roll(x, -1), np.roll(y, -1)
    w = x * yn - xn * y
    a = w.sum() / 2
    return np.array([((x + xn) * w).sum() / (6 * a), ((y + yn) * w).sum() / (6 * a)])


def star_poly(rng, k, r0, r1):
    """Random star-shaped (hence simple) polygon with k vertices, radii in [r0, r1]."""
    ang = np.sort(rng.uniform(0, 2 * math.pi, k))
    ang += np.linspace(0, 1e-3, k)  # keep angles distinct
    rad = rng.uniform(r0, r1, k)
    return np.c_[rad * np.cos(ang), rad * np.sin(ang)]


def synthetic_shapes(rng):
    U = np.array([[0, 0], [100, 0], [100, 100], [80, 100], [80, 20], [20, 20], [20, 100], [0, 100]], float)
    L = np.array([[0, 0], [60, 0], [60, 20], [20, 20], [20, 80], [0, 80]], float)
    tri = np.array([[0, 0], [120, 0], [10, 7]], float)  # acute triangle
    shapes = [("U", U), ("L", L), ("tri", tri)]
    for k in (3, 5, 12, 40, 96, 256):
        shapes.append((f"star{k}", star_poly(rng, k, 20, 150)))
    return shapes


def training_shapes(max_files=40):
    files = sorted(DATA.glob("set_*.json")) if DATA.exists() else []
    files = files[:: max(1, len(files) // max_files)][:max_files]
    out = []
    for f in files:
        d = json.loads(f.read_text(encoding="utf-8"))
        for p in d["pieces"]:
            out.append((f"{f.stem}:{p['id']}", np.array(p["vertices"], float)))
    return out


# ---------------------------------------------------------------- placement helpers
def rot(P, th):
    c, s = math.cos(th), math.sin(th)
    return np.c_[c * P[:, 0] - s * P[:, 1], s * P[:, 0] + c * P[:, 1]]


def place(P, th, t):
    """Rigid copy: t + Rot(th)(P - centroid(P)), input vertex order."""
    return rot(P - centroid(P), th) + np.asarray(t, float)


def radius_of(P):
    return float(np.max(np.hypot(*(P - centroid(P)).T)))


def piece_dist(a, b):
    """Checker-style distance between two placed pieces: ('poly', Q) or ('circle', c, r)."""
    ga = shapely.polygons(a[1]) if a[0] == "poly" else shapely.points(*a[1])
    gb = shapely.polygons(b[1]) if b[0] == "poly" else shapely.points(*b[1])
    ra = a[2] if a[0] == "circle" else 0.0
    rb = b[2] if b[0] == "circle" else 0.0
    return float(shapely.distance(ga, gb)) - ra - rb


def shifted(p, v):
    if p[0] == "poly":
        return ("poly", p[1] + v)
    return ("circle", np.asarray(p[1], float) + v, p[2])


def bisect_shift(fixed, moving, u, target, s_lo, s_hi, iters=200):
    """Find s with piece_dist(fixed, moving + s u) ~= target (>= side kept). None if not bracketed."""
    f = lambda s: piece_dist(fixed, shifted(moving, s * u))  # noqa: E731
    if not (f(s_lo) < target <= f(s_hi)):
        return None
    for _ in range(iters):
        m = 0.5 * (s_lo + s_hi)
        if m in (s_lo, s_hi):
            break
        if f(m) < target:
            s_lo = m
        else:
            s_hi = m
    return s_hi


def placement(pid, piece, sid=1):
    if piece[0] == "poly":
        return {"set_id": sid, "piece_id": pid, "vertices": piece[1].tolist()}
    return {"set_id": sid, "piece_id": pid, "center": [float(piece[1][0]), float(piece[1][1])]}


def type_entry(pid, shape, q=1):
    if shape[0] == "poly":
        return {"id": pid, "quantity": q, "vertices": shape[1].tolist()}
    return {"id": pid, "quantity": q, "radius": shape[1]}


# ---------------------------------------------------------------- case builders
def pair_case(rng, sa, sb, target, name):
    """Two pieces (types A, B, q = 1) on a 4000 x 4000 sheet at distance ~target."""
    L = W = 4000.0
    centre = np.array([2000.0, 2000.0])

    def inst(shape, th, t):
        if shape[0] == "poly":
            return ("poly", place(shape[1], th, t))
        return ("circle", np.asarray(t, float), float(shape[1]))

    for _ in range(20):
        a = inst(sa, rng.uniform(0, 2 * math.pi), centre)
        b0 = inst(sb, rng.uniform(0, 2 * math.pi), centre)
        ang = rng.uniform(0, 2 * math.pi)
        u = np.array([math.cos(ang), math.sin(ang)])
        ra = radius_of(sa[1]) if sa[0] == "poly" else sa[1]
        rb = radius_of(sb[1]) if sb[0] == "poly" else sb[1]
        if target == 0.0:   # overlapping: shift into the bracket's low side
            s = rng.uniform(0, 0.3) * (ra + rb)
            b = shifted(b0, s * u)
            if piece_dist(a, b) > 0:
                continue
        else:
            s = bisect_shift(a, b0, u, target, 0.0, ra + rb + 5.0)
            if s is None:
                continue
            b = shifted(b0, s * u)
        inp = {"L": L, "W": W, "pieces": [type_entry("A", sa), type_entry("B", sb)]}
        out = {"placements": [placement("A", a), placement("B", b)]}
        return {"name": name, "input": inp, "output": out}
    return None


def nested_case(rng, big, small, name):
    """Small piece entirely inside a big one (distance 0)."""
    Pb = place(big, 0.0, (2000, 2000))
    poly = shapely.polygons(Pb)
    for _ in range(200):
        th = rng.uniform(0, 2 * math.pi)
        x, y = rng.uniform(*poly.bounds[0::2]), rng.uniform(*poly.bounds[1::2])
        Ps = place(small, th, (x, y))
        if shapely.contains(poly, shapely.polygons(Ps)):
            inp = {"L": 4000, "W": 4000, "pieces": [type_entry("big", ("poly", big)), type_entry("small", ("poly", small))]}
            out = {"placements": [placement("big", ("poly", Pb)), placement("small", ("poly", Ps))]}
            return {"name": name, "input": inp, "output": out}
    return None


def notch_case(gap, name):
    """Small square inside the pocket of a U, `gap` from the pocket wall (pocket x in [20, 80])."""
    U = np.array([[0, 0], [100, 0], [100, 100], [80, 100], [80, 20], [20, 20], [20, 100], [0, 100]], float)
    S = np.array([[0, 0], [10, 0], [10, 10], [0, 10]], float)
    Pu = U + [500, 500]
    Ps = S + [500 + 20 + gap, 500 + 50]
    inp = {"L": 2000, "W": 2000, "pieces": [type_entry("U", ("poly", U)), type_entry("S", ("poly", S))]}
    out = {"placements": [placement("U", ("poly", Pu)), placement("S", ("poly", Ps))]}
    return {"name": name, "input": inp, "output": out}


def edge_case(rng, shape, side, offset, name, L=6000.0, W=1500.0):
    """One piece pushed against a sheet edge, then moved `offset` outward (negative = inward)."""
    th = rng.uniform(0, 2 * math.pi)
    if shape[0] == "poly":
        Q = place(shape[1], th, (L / 2, W / 2))
        lo, hi = Q.min(axis=0), Q.max(axis=0)
    else:
        c = np.array([L / 2, W / 2])
        lo, hi = c - shape[1], c + shape[1]
    v = {"left": [-lo[0] - offset, 0], "right": [L - hi[0] + offset, 0],
         "bottom": [0, -lo[1] - offset], "top": [0, W - hi[1] + offset]}[side]
    v = np.array(v, float)
    piece = ("poly", Q + v) if shape[0] == "poly" else ("circle", c + v, shape[1])
    if piece[0] == "poly":  # make the extreme coordinate land exactly on the edge (+offset)
        P = piece[1].copy()
        if side == "left":
            P[:, 0] -= P[:, 0].min() + offset
        elif side == "bottom":
            P[:, 1] -= P[:, 1].min() + offset
        piece = ("poly", P)
    inp = {"L": L, "W": W, "pieces": [type_entry("A", shape)]}
    return {"name": name, "input": inp, "output": {"placements": [placement("A", piece)]}}


def shelf_case(rng, file, nsets, target, name):
    """Shelf-pack nsets of a training set with 1.0002..3 mm between boxes; optionally pull one
    neighbouring pair (same row) to `target` along x."""
    d = json.loads(file.read_text(encoding="utf-8"))
    types = [(p["id"], np.array(p["vertices"], float), p["quantity"]) for p in d["pieces"]]
    L, W = float(d["L"]), float(d["W"])
    pieces = []  # (pid, ('poly', Q), sid, row)
    x = y = rowh = 0.0
    row = 0
    for s in range(1, nsets + 1):
        for pid, P, q in types:
            for _ in range(q):
                Q = place(P, rng.choice([0.0, math.pi / 2, math.pi, 1.5 * math.pi, rng.uniform(0, 6.3)]), (0, 0))
                lo, hi = Q.min(axis=0), Q.max(axis=0)
                w, h = hi - lo
                g = rng.uniform(1.0002, 3.0)
                if x + w > L:
                    x, y, rowh, row = 0.0, y + rowh + rng.uniform(1.0002, 3.0), 0.0, row + 1
                pieces.append([pid, ("poly", Q - lo + [x, y]), s, row])
                x += w + g
                rowh = max(rowh, h)
    if y + rowh > W:
        return None
    if target is not None:
        idx = [i for i in range(1, len(pieces)) if pieces[i][3] == pieces[i - 1][3]]
        rng.shuffle(idx)
        for i in idx[:10]:
            a, b = pieces[i - 1][1], pieces[i][1]
            # move b left by t in [0, t_hi]: distance decreases from >= 1.0002 to 0
            f = lambda t: piece_dist(a, shifted(b, np.array([-t, 0.0])))  # noqa: E731
            t_hi = b[1][:, 0].min() - a[1][:, 0].min()
            if not (f(t_hi) < target <= f(0.0)):
                continue
            lo_t, hi_t = 0.0, t_hi   # f(lo_t) >= target > f(hi_t)
            for _ in range(200):
                m = 0.5 * (lo_t + hi_t)
                if m in (lo_t, hi_t):
                    break
                if f(m) >= target:
                    lo_t = m
                else:
                    hi_t = m
            pieces[i][1] = shifted(b, np.array([-lo_t, 0.0]))
            break
        else:
            return None
    inp = {"L": L, "W": W, "pieces": [{"id": pid, "quantity": q, "vertices": P.tolist()} for pid, P, q in types]}
    out = {"placements": [placement(pid, pc, s) for pid, pc, s, _ in pieces]}
    return {"name": name, "input": inp, "output": out}


def structural_cases(rng):
    S = np.array([[0, 0], [10, 0], [10, 10], [0, 10]], float)
    T = np.array([[0, 0], [30, 0], [0, 20]], float)
    inp = {"L": 1000, "W": 500, "pieces": [type_entry("S", ("poly", S), 2), type_entry("T", ("poly", T)),
                                           type_entry("C", ("circle", 7))]}

    def good(sid=1, dx=0.0):
        return [placement("S", ("poly", place(S, 0.3, (100 + dx, 100))), sid),
                placement("S", ("poly", place(S, 1.3, (130 + dx, 100))), sid),
                placement("T", ("poly", place(T, 2.0, (170 + dx, 100))), sid),
                placement("C", ("circle", np.array([220.0 + dx, 100.0]), 7.0), sid)]

    cases = []
    cases.append(("ok_one_set", good()))
    cases.append(("ok_two_sets", good(1) + good(2, 300)))
    cases.append(("ok_set_ids_7_and_-3", good(7) + good(-3, 300)))
    cases.append(("missing_piece", good()[:-1]))
    cases.append(("extra_piece", good() + [placement("T", ("poly", place(T, 0, (500, 300))))]))
    cases.append(("incomplete_second_set", good(1) + good(2, 300)[:2]))
    bad = good()
    bad[0]["vertices"][2][0] += 1e-3
    cases.append(("non_rigid_1e-3", bad))
    bad = good()
    bad[0]["vertices"] = bad[0]["vertices"][:3]
    cases.append(("wrong_vertex_count", bad))
    bad = good()
    bad[1]["vertices"] = bad[1]["vertices"][::-1]
    cases.append(("mirrored_order", bad))
    bad = good()
    bad[2]["piece_id"] = "nope"
    cases.append(("unknown_piece", bad))
    bad = good()
    bad[3]["set_id"] = 1.0
    cases.append(("float_set_id", bad))
    bad = good()
    bad[3]["vertices"] = [[0, 0], [1, 0], [1, 1]]
    cases.append(("circle_with_vertices", bad))
    cases.append(("empty", []))
    return [{"name": f"struct_{n}", "input": inp, "output": {"placements": pl}} for n, pl in cases]


def generate_cases(seed: int = 0):
    rng = np.random.default_rng(seed)
    prng = random.Random(seed)
    cases = []
    real = training_shapes()
    synth = synthetic_shapes(rng)
    polys = [("poly", P) for _, P in synth] + [("poly", P) for _, P in real]
    circles = [("circle", r) for r in (1, 5, 37, 120)]

    # pairs at target distances: real/synthetic polygons and circles
    for k in range(22):
        sa, sb = prng.choice(polys), prng.choice(polys)
        if k % 7 == 3:
            sb = prng.choice(circles)
        if k % 11 == 5:
            sa, sb = prng.choice(circles), prng.choice(circles)
        for t in GAP_TARGETS:
            c = pair_case(rng, sa, sb, t, f"pair{k}_gap{t:.7f}")
            if c:
                cases.append(c)
    # nested pieces
    big = np.array([[0, 0], [400, 0], [400, 300], [0, 300]], float)
    for k in range(6):
        small = prng.choice(polys)[1]
        if radius_of(small) < 140:
            c = nested_case(rng, big, small, f"nested{k}")
            if c:
                cases.append(c)
    cases.append(nested_case(rng, big, np.array([[0, 0], [10, 0], [5, 3]], float), "nested_tri"))
    # notch
    for g in (0.5, 0.999, 1 - 5e-7, 1.0, 1.00005, 1.0002, 1.001, 5.0):
        cases.append(notch_case(g, f"notch_gap{g}"))
    # sheet edges: touching (0), inside (-0.3), outside 5e-7 (checker tolerance), outside 1e-5, 0.3
    for k, side in enumerate(["left", "right", "bottom", "top"] * 3):
        shape = prng.choice(polys) if k % 4 != 3 else prng.choice(circles)
        for off in (0.0, -0.3, 5e-7, 1e-5, 0.3):
            cases.append(edge_case(rng, shape, side, off, f"edge{k}_{side}_{off}"))
    # shelf-packed multi-set layouts
    files = sorted(DATA.glob("set_*.json")) if DATA.exists() else []
    for k in range(min(16, len(files))):
        f = files[(k * 61) % len(files)]
        for target in (None, 0.999, 1.0, 1.001):
            for nsets in (3, 2, 1):
                c = shelf_case(rng, f, nsets, target, f"shelf_{f.stem}_n{nsets}_{target}")
                if c:
                    cases.append(c)
                    break
    cases += structural_cases(rng)
    return [c for c in cases if c is not None]


# ---------------------------------------------------------------- comparison
def min_distance(inp, out):
    """Smallest pairwise checker-style distance in the layout (inf if < 2 pieces)."""
    spec = {p["id"]: p for p in inp["pieces"]}
    items = []
    for pl in out.get("placements", []):
        s = spec.get(pl.get("piece_id"))
        if s is None:
            continue
        if "radius" in s and "center" in pl:
            items.append(("circle", np.array(pl["center"], float), float(s["radius"])))
        elif "vertices" in s and isinstance(pl.get("vertices"), list) and len(pl["vertices"]) >= 3:
            items.append(("poly", np.array(pl["vertices"], float)))
    if len(items) < 2:
        return math.inf
    boxes = []
    for it in items:
        if it[0] == "poly":
            lo, hi = it[1].min(axis=0), it[1].max(axis=0)
        else:
            lo, hi = it[1] - it[2], it[1] + it[2]
        boxes.append(shapely.box(lo[0] - 1.5, lo[1] - 1.5, hi[0] + 1.5, hi[1] + 1.5))
    tree = STRtree(boxes)
    a, b = tree.query(boxes, predicate="intersects")
    best = math.inf
    for i, j in zip(a, b):
        if i < j:
            best = min(best, piece_dist(items[i], items[j]))
    return best


def bounds_slack(inp, out):
    """min over pieces of the distance inside the sheet (negative = outside)."""
    spec = {p["id"]: p for p in inp["pieces"]}
    L, W = inp["L"], inp["W"]
    worst = math.inf
    for pl in out.get("placements", []):
        s = spec.get(pl.get("piece_id"))
        if s is None:
            continue
        if "radius" in s and "center" in pl:
            c = np.array(pl["center"], float)
            lo, hi = c - s["radius"], c + s["radius"]
        elif isinstance(pl.get("vertices"), list) and pl["vertices"]:
            V = np.array(pl["vertices"], float)
            lo, hi = V.min(axis=0), V.max(axis=0)
        else:
            continue
        worst = min(worst, lo[0], lo[1], L - hi[0], W - hi[1])
    return worst


def compare(nest: Path, cases, workdir: Path):
    """Run both validators on every case. Returns (counts, details)."""
    counts = {"agree": 0, "ours_stricter_gap": 0, "ours_stricter_bounds": 0, "disagree": 0}
    details = []
    for k, c in enumerate(cases):
        fi, fo = workdir / f"case{k}_in.json", workdir / f"case{k}_out.json"
        fi.write_text(json.dumps(c["input"]), encoding="utf-8")
        fo.write_text(json.dumps(c["output"]), encoding="utf-8")
        ref = check(c["input"], c["output"])
        run = subprocess.run([str(nest), "--validate", str(fi), str(fo)], capture_output=True, text=True)
        assert run.returncode in (0, 1), f"{c['name']}: nest exit {run.returncode}: {run.stderr}"
        ours = json.loads(run.stdout)
        assert ours["valid"] == (run.returncode == 0)
        dmin, slack = min_distance(c["input"], c["output"]), bounds_slack(c["input"], c["output"])
        if ref["valid"] == ours["valid"] and (not ref["valid"] or ref["n"] == ours["n"]):
            cls = "agree"
        elif ref["valid"] and not ours["valid"] and CHECK_GAP - EPS <= dmin < OURS_GAP and slack >= -1e-9:
            cls = "ours_stricter_gap"
        elif ref["valid"] and not ours["valid"] and -EPS <= slack < -1e-9 and dmin >= OURS_GAP:
            cls = "ours_stricter_bounds"
        else:
            cls = "disagree"
        counts[cls] += 1
        details.append({"name": c["name"], "class": cls, "checker": ref["valid"], "ours": ours["valid"],
                        "min_dist": dmin, "slack": slack, "ours_min_gap": ours["min_gap"],
                        "errors": (ref["errors"][:2], ours["errors"][:2], ours["violations"][:2])})
    return counts, details


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--nest", default=str(ROOT / "build" / "nest.exe"))
    ap.add_argument("--out", default=None, help="keep the case files in this directory")
    a = ap.parse_args(argv)
    cases = generate_cases(a.seed)
    with tempfile.TemporaryDirectory() as tmp:
        wd = Path(a.out) if a.out else Path(tmp)
        wd.mkdir(parents=True, exist_ok=True)
        counts, details = compare(Path(a.nest), cases, wd)
    print(json.dumps({"cases": len(cases), **counts}, indent=2))
    for d in details:
        if d["class"] == "disagree":
            print("DISAGREE", json.dumps(d, default=str))
    return 0 if counts["disagree"] == 0 else 1


if __name__ == "__main__":
    sys.exit(main())
