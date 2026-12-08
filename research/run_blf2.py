"""BLF experiment v2: strip density at fixed N_ref = round(0.75 * ub_gap), averaged over 3 order seeds.
Density = N_ref * A_set / (strip length * W). Writes blf2_results.json; prints markdown tables.
Usage: python run_blf2.py"""
import json, time, math, numpy as np
from multiprocessing import Pool
from common import load, set_area
from blf_proto import run_policy, validate

FILES = [376, 749, 575, 181, 170, 46, 119, 902, 336, 615, 754, 563]
SEEDS = [0, 1, 2]
CONFIGS = {  # name: (policy, order, crit, simpl)
    "in2":        ("in2", "area", "left", 0.0025),
    "in4":        ("in4", "area", "left", 0.0025),
    "in8":        ("in8", "area", "left", 0.0025),
    "in4±3°":     ("in4f", "area", "left", 0.0025),
    "mbr4":       ("mbr4", "area", "left", 0.0025),
    "hull4":      ("hull4", "area", "left", 0.0025),
    "geo(mbr4+hull4)": ("geo", "area", "left", 0.0025),
    "mix(in4+mbr4+hull4)": ("mix", "area", "left", 0.0025),
    "in4 crit=right": ("in4", "area", "right", 0.0025),
    "in4 order=set":  ("in4", "set", "left", 0.0025),
    "in4 order=len":  ("in4", "length", "left", 0.0025),
    "in4 simpl=0":    ("in4", "area", "left", 0.0),
    "in4 simpl=0.1%": ("in4", "area", "left", 0.001),
    "in4 simpl=1%":   ("in4", "area", "left", 0.01),
    "in4 simpl=2%":   ("in4", "area", "left", 0.02),
}
B = {b["f"]: b for b in json.load(open("bounds_simplify.json"))["bounds"]}


def job(args):
    f, name, seed = args
    pol, order, crit, simpl = CONFIGS[name]
    d = load(f); A = set_area(d)
    N = max(1, round(0.75 * B[f"set_{f:06d}"]["ub_gap"]))
    t = time.time()
    lay, sh, nfp = run_policy(d, N, pol, order, crit, simpl, seed)
    v = validate(lay)
    return dict(file=f, config=name, seed=seed, N=N, length=lay.length(), dens=N * A / (lay.length() * 1500),
                time=time.time() - t, nfp=nfp.ncomp, valid=(v[0] == 0 and v[1] == 0), parts=len(lay.parts))


def table(res):
    get = {}
    for r in res:
        get.setdefault((r["file"], r["config"]), []).append(r)
    files = sorted(FILES, key=lambda f: B[f"set_{f:06d}"]["A"])
    base = {f: np.mean([r["dens"] for r in get[(f, "in4")]]) for f in files}
    print("\n| config | mean density | Δ vs in4 (pp) | files better/worse than in4 | mean run time (s) | mean #NFP |")
    print("|---|---|---|---|---|---|")
    for c in CONFIGS:
        m = [np.mean([r["dens"] for r in get[(f, c)]]) for f in files]
        dlt = [m[i] - base[f] for i, f in enumerate(files)]
        tm = np.mean([r["time"] for f in files for r in get[(f, c)]]); nn = np.mean([r["nfp"] for f in files for r in get[(f, c)]])
        print(f"| {c} | {np.mean(m)*100:.2f}% | {np.mean(dlt)*100:+.2f} | {sum(x > 0.002 for x in dlt)}/{sum(x < -0.002 for x in dlt)} | {tm:.1f} | {nn:.0f} |")
    print("\nper-file density (mean of seeds), selected configs:")
    sel = ["in4", "mbr4", "hull4", "mix(in4+mbr4+hull4)", "in4 simpl=0", "in4 simpl=2%"]
    print("| file | N_ref | pieces | " + " | ".join(sel) + " | seed spread in4 (pp) |")
    print("|---" * (4 + len(sel)) + "|")
    for f in files:
        rr = get[(f, "in4")]
        sp = (max(r["dens"] for r in rr) - min(r["dens"] for r in rr)) * 100
        print(f"| {f:03d} | {rr[0]['N']} | {rr[0]['parts']} | " + " | ".join(f"{np.mean([r['dens'] for r in get[(f, c)]])*100:.1f}%" for c in sel) + f" | {sp:.1f} |")


if __name__ == "__main__":
    import sys
    if len(sys.argv) > 1 and sys.argv[1] == "--table":
        table(json.load(open("blf2_results.json")))
        sys.exit()
    jobs = [(f, c, s) for f in FILES for c in CONFIGS for s in SEEDS]
    jobs.sort(key=lambda j: -B[f"set_{j[0]:06d}"]["ub_gap"])  # big ones first
    t0 = time.time()
    with Pool(16) as pool:
        res = pool.map(job, jobs, chunksize=1)
    json.dump(res, open("blf2_results.json", "w"), indent=0)
    print(f"{len(jobs)} runs in {time.time()-t0:.0f}s wall; invalid layouts: {sum(not r['valid'] for r in res)}")
    table(res)
