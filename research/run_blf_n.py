"""n achieved by a small BLF portfolio (largest N whose strip length <= 6000), per config and best-of.
Usage: python run_blf_n.py PROCS   -> blf_n_results.json + markdown table"""
import sys, json, time, math, random, numpy as np
from multiprocessing import Pool
from common import load, set_area
from blf_proto import Shapes, NFPCache, Layout, build_items_policy, validate

B = {b["f"]: b for b in json.load(open("bounds_simplify.json"))["bounds"]}
FILES = [376, 749, 575, 181, 170, 46, 119, 902, 336, 615, 754, 563]
rng = random.Random(7)
FILES += sorted(rng.sample([i for i in range(1000) if i not in FILES], 20))
CONFIGS = {"in4/right": ("in4", "area", "right"), "in2/right": ("in2", "area", "right"),
           "mbr4/right": ("mbr4", "area", "right"), "mix/right": ("mix", "area", "right"),
           "in4/len/right": ("in4", "length", "right"), "in4/left": ("in4", "area", "left")}


def length_for(sh, nfp, N, pol, order, crit):
    lay = Layout(sh, nfp)
    for it in build_items_policy(sh, N, pol, order):
        if not lay.place_item(it, None, crit):
            return 1e18, None
    return lay.length(), lay


def job(args):
    f, name = args
    pol, order, crit = CONFIGS[name]
    d = load(f); A = set_area(d); ubg = B[f"set_{f:06d}"]["ub_gap"]
    sh = Shapes(d, simpl=0.0025, canonical=False); nfp = NFPCache(sh)
    t0 = time.time(); L = {}
    N = max(1, round(0.76 * ubg))
    for _ in range(6):
        if N not in L:
            L[N] = length_for(sh, nfp, N, pol, order, crit)
        ell = L[N][0]
        if ell <= 6000:
            if N + 1 in L: break
            N = N + 1
        else:
            if N - 1 in L or N == 1: break
            N = N - 1
    feas = [k for k, v in L.items() if v[0] <= 6000]
    n = max(feas) if feas else 0
    v = validate(L[n][1]) if n else (0, 0, 0)
    return dict(file=f, config=name, n=n, ub=B[f"set_{f:06d}"]["ub"], ub_gap=ubg, A=A, time=time.time() - t0,
                lengths={k: round(v[0], 1) for k, v in L.items()}, valid=(v[0] == 0 and v[1] == 0))


if __name__ == "__main__":
    procs = int(sys.argv[1]) if len(sys.argv) > 1 else 16
    jobs = [(f, c) for f in FILES for c in CONFIGS]
    t0 = time.time()
    with Pool(procs) as pool:
        res = pool.map(job, jobs, chunksize=1)
    json.dump(res, open("blf_n_results.json", "w"), indent=0)
    print(f"{len(jobs)} jobs, {time.time()-t0:.0f}s wall, invalid: {sum(not r['valid'] for r in res)}")
    get = {(r["file"], r["config"]): r for r in res}
    print("| file | A_set | ub | ub_gap | " + " | ".join(CONFIGS) + " | best | best/ub_gap | util(best) |")
    print("|---" * (6 + len(CONFIGS)) + "|")
    tot = []
    for f in sorted(FILES, key=lambda f: B[f"set_{f:06d}"]["A"]):
        ns = [get[(f, c)]["n"] for c in CONFIGS]; r0 = get[(f, list(CONFIGS)[0])]
        b = max(ns); tot.append((b / r0["ub_gap"], b * r0["A"] / 9e6, ns))
        print(f"| {f:03d} | {r0['A']:.0f} | {r0['ub']} | {r0['ub_gap']} | " + " | ".join(map(str, ns)) + f" | {b} | {b/r0['ub_gap']:.3f} | {b*r0['A']/9e6*100:.1f}% |")
    t = np.array([x[2] for x in tot], float)
    print("mean n/ub_gap per config:", {c: round(float(np.mean([get[(f, c)]['n'] / get[(f, c)]['ub_gap'] for f in FILES])), 3) for c in CONFIGS})
    print(f"portfolio: mean best/ub_gap {np.mean([x[0] for x in tot]):.3f}, mean util {np.mean([x[1] for x in tot])*100:.1f}%")
