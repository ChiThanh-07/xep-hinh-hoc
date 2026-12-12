"""Improvement study (ALGO §14, candidate A): do pre-combined pair "blocks" shorten the BLF strip?

Python BLF prototype (blf_proto.py; in4 = input angle + k*90, order by area, criterion `right`,
inflation 0.505 mm, simplification 0.25 %) at a fixed N per file. Configurations:

  base       no blocks
  sel<g>     pair (two copies at r and r+180 glued at the NFP vertex with the smallest pair bbox, as
             blf_proto.make_pair) only the types whose pair bbox density beats the single piece by
             >= g (from research/imp_pairs.csv, column p180_box - single_box)
  sel<g>p    same, items ordered by single-piece area (pairs keep their members' rank)
  all        pair every type (the task-3 "+pairs" configuration)

Metric: used strip length at N; excess = length / 6000 - 1 (lower is better). The phase-1 strip
excess for N = n0 + 1 decides phase-2 gains (ALGO §13.5), so N defaults to the C++ n0 + 1 of a
bench run.

  pert<k>    (--perturb K) no blocks, area order perturbed like C++ variants 7..15 (neighbouring swaps,
             p = 0.15, seed k): the control for "is a block variant worth more than one more variant"

Usage: python research/imp_blocks.py <bench results.csv> [--gain 0.08] [--perturb K] [--files a b ...] [--out out.csv]
"""
from __future__ import annotations

import csv
import os
import random
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import blf_proto  # noqa: E402
from blf_proto import NFPCache, Shapes, make_pair, run_strip, validate  # noqa: E402
from common import TRAIN, load  # noqa: E402

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
ROTS = [0, 90, 180, 270]
_orig_build = blf_proto.build_items


def build_items_sel(sh, nfp, N, rots, order="area", pairs=False):
    """blf_proto.build_items, but `pairs` may be a set of type indices to pair (True = all)."""
    if pairs is True or pairs is False:
        return _orig_build(sh, nfp, N, rots, order, pairs)
    items = []
    for t, T in enumerate(sh.types):
        cnt = T["q"] * N
        npair = cnt // 2 if t in pairs else 0
        if npair:
            pbr = {}
            for r in rots:
                d = make_pair(sh, nfp, t, r)
                pbr[r] = [(t, 0, 0, 0), (t, 180, int(d[0]), int(d[1]))]
            for _ in range(npair):
                items.append(dict(kind=("pair", t), area=2 * T["area"], t=t, set=None, parts_by_rot=pbr, n=2))
        single = {r: [(t, 0, 0, 0)] for r in rots}
        for k in range(cnt - 2 * npair):
            items.append(dict(kind=("one", t), area=T["area"], t=t, set=k // max(1, T["q"]), parts_by_rot=single, n=1))
    if order == "area":
        items.sort(key=lambda it: (-it["area"], it["t"]))
    elif order == "piecearea":
        items.sort(key=lambda it: (-it["area"] / it["n"], it["t"]))
    return items


def build_items_pert(sh, nfp, N, rots, order="area", pairs=False):
    """No blocks; area order perturbed like C++ variants 7..15: walk the list and swap neighbouring
    items of different types with p = 0.15 (`pairs` carries the seed as ("seed", k))."""
    items = _orig_build(sh, nfp, N, rots, "area", False)
    rng = random.Random(pairs[1])
    for i in range(len(items) - 1):
        if items[i]["t"] != items[i + 1]["t"] and rng.random() < 0.15:
            items[i], items[i + 1] = items[i + 1], items[i]
    return items


def build_items_any(sh, nfp, N, rots, order="area", pairs=False):
    if isinstance(pairs, tuple):
        return build_items_pert(sh, nfp, N, rots, order, pairs)
    return build_items_sel(sh, nfp, N, rots, order, pairs)


blf_proto.build_items = build_items_any


def pair_gains(csv_path: str) -> dict:
    out = {}
    with open(csv_path) as f:
        for r in csv.DictReader(f):
            out.setdefault(r["file"], {})[r["type"]] = float(r["p180_box"]) - float(r["single_box"])
    return out


def main() -> None:
    bench = sys.argv[1]
    gain = float(sys.argv[sys.argv.index("--gain") + 1]) if "--gain" in sys.argv else 0.08
    dst = sys.argv[sys.argv.index("--out") + 1] if "--out" in sys.argv else None
    want = None
    if "--files" in sys.argv:
        i = sys.argv.index("--files") + 1
        want = []
        while i < len(sys.argv) and not sys.argv[i].startswith("--"):
            want.append(sys.argv[i]); i += 1
    rows = list(csv.DictReader(open(bench)))
    if want:
        rows = [r for r in rows if r["file"] in want]
    gains = pair_gains(os.path.join(ROOT, "research", "imp_pairs.csv"))
    tag = f"sel{gain:g}"
    npert = int(sys.argv[sys.argv.index("--perturb") + 1]) if "--perturb" in sys.argv else 0
    out = []
    for r in rows:
        f = r["file"]
        N = int(r["solver_n0"]) + 1
        d = load(os.path.join(TRAIN, f))
        sh = Shapes(d, simpl=0.0025, canonical=False)
        nfp = NFPCache(sh)
        A = sum(T["area"] * T["q"] for T in sh.types)
        sel = {t for t, T in enumerate(sh.types) if gains.get(f, {}).get(T["id"], 0.0) >= gain}
        share = sum(sh.types[t]["area"] * sh.types[t]["q"] for t in sel) / A
        res = {"file": f, "N": N, "A_set": round(A), "n_sel": len(sel), "sel_share": round(share, 4)}
        configs = [("base", "area", False), (tag, "area", sel), (tag + "p", "piecearea", sel), ("all", "area", True)]
        if npert:
            configs = [("base", "area", False)] + [(f"pert{k}", "area", ("seed", k)) for k in range(1, npert + 1)]
        for name, order, pairs in configs:
            if name != "base" and not isinstance(pairs, tuple) and pairs is not True and not pairs:
                res[name] = res["base"]
                continue
            t0 = time.time()
            lay = run_strip(sh, nfp, N, ROTS, order, pairs, "right")
            res[name] = round(lay.length(), 1)
            res[name + "_t"] = round(time.time() - t0, 1)
            if name != "base" and not name.startswith("pert"):
                bad, viol, _ = validate(lay)
                res[name + "_ok"] = int(bad == 0 and viol == 0)
        print(" ".join(f"{k}={v}" for k, v in res.items()), flush=True)
        out.append(res)
    if dst and out:
        keys = sorted({k for o in out for k in o}, key=lambda k: list(out[0].keys()).index(k) if k in out[0] else 99)
        with open(dst, "w", newline="") as fh:
            w = csv.DictWriter(fh, fieldnames=keys)
            w.writeheader()
            w.writerows(out)
    names = ["base"] + ([f"pert{k}" for k in range(1, npert + 1)] if npert else [tag, tag + "p", "all"])
    for name in names:
        ex = [o[name] / 6000 - 1 for o in out]
        print(f"{name:10s} mean excess {sum(ex) / len(ex):+.4f}  better than base on "
              f"{sum(o[name] < o['base'] - 1e-6 for o in out)}/{len(out)}, worse on {sum(o[name] > o['base'] + 1e-6 for o in out)}")


if __name__ == "__main__":
    main()
