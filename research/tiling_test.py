"""'Set cluster tiling' check: pack k sets alone in a strip (BLF), tile the block along the 6000 length:
n_tile = k * floor(6000 / l_k). Compare with joint packing n (blf_n_results.json). Usage: python tiling_test.py"""
import json, math
from multiprocessing import Pool
from common import load
from blf_proto import Shapes, NFPCache, Layout, build_items_policy

FILES = [376, 749, 575, 181, 170, 46, 119, 902, 336, 615, 754, 563]


def job(f):
    d = load(f); sh = Shapes(d, simpl=0.0025, canonical=False); nfp = NFPCache(sh)
    best = (0, None)
    for k in (1, 2, 3, 4):
        for pol, crit in (("in4", "right"), ("mix", "right"), ("in4", "left")):
            lay = Layout(sh, nfp)
            for it in build_items_policy(sh, k, pol, "area"):
                lay.place_item(it, None, crit)
            ell = lay.length() + 1.0  # 1 mm gap between consecutive blocks
            n = k * math.floor((6000 + 1.0) / ell)
            if n > best[0]:
                best = (n, (k, pol, crit, round(ell, 1)))
    return f, best


if __name__ == "__main__":
    with Pool(12) as p:
        res = p.map(job, FILES)
    joint = {}
    try:
        for r in json.load(open("blf_n_results.json")):
            joint[r["file"]] = max(joint.get(r["file"], 0), r["n"])
    except FileNotFoundError:
        pass
    print("| file | n_tile (best k, policy, crit, block length) | joint BLF portfolio n |")
    print("|---|---|---|")
    for f, (n, cfg) in res:
        print(f"| {f:03d} | {n} {cfg} | {joint.get(f, '?')} |")
