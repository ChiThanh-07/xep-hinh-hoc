"""Export random near-contact polygon pairs (inflated, optionally simplified) for collide_bench.cpp,
and time shapely's intersects on the same pairs for reference.
Usage: python make_pairs.py OUTDIR"""
import sys, os, time, math, random, numpy as np, shapely
from shapely.geometry import Polygon
from shapely import affinity
from common import load, all_files
from geom import inflate, simplify_out, rot

random.seed(1)
out = sys.argv[1]
files = all_files()
polys = []  # (full_inflated, simplified_0.25%)
for f in files[::50]:
    for p in load(f)["pieces"]:
        v = np.asarray(p["vertices"], float)
        if len(v) < 60:
            continue
        w = inflate(v, 0.505)
        polys.append((w, simplify_out(w, 0.0025)))
print("polygons with >=60 vertices:", len(polys), "mean full", np.mean([len(a) for a, b in polys]),
      "mean simplified", np.mean([len(b) for a, b in polys]))


def place(v, ang, dx, dy):
    r = rot(v - v.mean(0), ang)
    return r + np.array([dx, dy])


pairs = []
while len(pairs) < 4000:
    i, j = random.randrange(len(polys)), random.randrange(len(polys))
    a1, b1 = random.uniform(0, 360), random.uniform(0, 360)
    # place B near A so that AABBs overlap: random offset within combined half-extents
    A = place(polys[i][0], a1, 0, 0)
    ext = (np.ptp(A, 0) + np.ptp(place(polys[j][0], b1, 0, 0), 0)) / 2
    dx, dy = random.uniform(-ext[0], ext[0]), random.uniform(-ext[1], ext[1])
    pairs.append((i, a1, j, b1, dx, dy))


def write(kind):
    with open(os.path.join(out, f"pairs_{kind}.txt"), "w") as fh:
        fh.write(f"{len(pairs)}\n")
        k = 0 if kind == "full" else 1
        for i, a1, j, b1, dx, dy in pairs:
            for v in (place(polys[i][k], a1, 0, 0), place(polys[j][k], b1, dx, dy)):
                fh.write(f"{len(v)} " + " ".join(f"{x:.6f} {y:.6f}" for x, y in v) + "\n")


write("full"); write("simpl")
# shapely reference timing
for k, name in ((0, "full"), (1, "simpl")):
    G = [(Polygon(place(polys[i][k], a1, 0, 0)), Polygon(place(polys[j][k], b1, dx, dy))) for i, a1, j, b1, dx, dy in pairs]
    A = np.array([g[0] for g in G]); B = np.array([g[1] for g in G])
    t = time.perf_counter(); r = shapely.intersects(A, B); t1 = time.perf_counter() - t
    t = time.perf_counter(); [a.intersects(b) for a, b in G]; t2 = time.perf_counter() - t
    t = time.perf_counter(); shapely.intersection(A, B); t3 = time.perf_counter() - t
    t = time.perf_counter(); shapely.distance(A, B); t4 = time.perf_counter() - t
    print(f"shapely {name}: intersects vectorised {t1/len(G)*1e6:.1f} us, loop {t2/len(G)*1e6:.1f} us, "
          f"intersection(area) {t3/len(G)*1e6:.1f} us, distance {t4/len(G)*1e6:.1f} us; colliding {r.mean()*100:.0f}%")
