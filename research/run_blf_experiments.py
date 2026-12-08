"""Batch BLF experiments: files x configurations, in parallel. Writes blf_results.json and prints a table.
Usage: python run_blf_experiments.py"""
import json, time, math, sys
from multiprocessing import Pool
from common import load
from blf_proto import solve_n

FILES = [376, 575, 181, 170, 46, 119, 336, 615, 754, 563, 749, 902]
C4 = [0, 90, 180, 270]
CONFIGS = {
    "in:0":          dict(rots=[0], canonical=False),
    "in:0,90,180,270": dict(rots=C4, canonical=False),
    "can:0":         dict(rots=[0]),
    "can:0,180":     dict(rots=[0, 180]),
    "can:4":         dict(rots=C4),
    "can:8":         dict(rots=list(range(0, 360, 45))),
    "can:12":        dict(rots=list(range(0, 360, 30))),
    "can:2+pairs":   dict(rots=[0, 180], pairs=True),
    "can:4+pairs":   dict(rots=C4, pairs=True),
    "can:4 order=set": dict(rots=C4, order="set"),
    "can:4 order=len": dict(rots=C4, order="length"),
    "can:4 crit=left": dict(rots=C4, crit="left"),
    "can:4 simpl=0":   dict(rots=C4, simpl=0.0),
    "can:4 simpl=1%":  dict(rots=C4, simpl=0.01),
}


def job(args):
    idx, name = args
    c = dict(order="area", pairs=False, simpl=0.0025, canonical=True, crit="right")
    c.update(CONFIGS[name])
    t = time.time()
    r = solve_n(load(idx), c["rots"], c["order"], c["pairs"], simpl=c["simpl"], canonical=c["canonical"], crit=c["crit"])
    r["file"] = idx; r["config"] = name
    return r


if __name__ == "__main__":
    jobs = [(f, c) for f in FILES for c in CONFIGS]
    t0 = time.time()
    with Pool(16) as pool:
        res = pool.map(job, jobs, chunksize=1)
    json.dump(res, open("blf_results.json", "w"), indent=0, default=str)
    print(f"{len(jobs)} jobs in {time.time()-t0:.0f}s wall")
