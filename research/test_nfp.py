"""Sanity check: t inside NFP(A,B) <=> inflated A and B+t overlap (random samples)."""
import random, numpy as np, pyclipper
from shapely.geometry import Polygon, Point
from common import load
from blf_proto import Shapes, NFPCache, S
random.seed(0)
d = load(5)
sh = Shapes(d); nfp = NFPCache(sh)
bad = tot = 0
for trial in range(30):
    ta, tb = random.randrange(len(sh.types)), random.randrange(len(sh.types))
    ra, rb = random.choice([0, 90, 180, 270]), random.choice([0, 90, 180, 270])
    arrs, bb = nfp.get(ta, ra, tb, rb)
    A = Polygon(sh.get(ta, ra)["wi"] / S); Bw = sh.get(tb, rb)["wi"] / S
    for k in range(200):
        t = np.array([random.uniform(bb[0], bb[2]), random.uniform(bb[1], bb[3])]) / S
        inside = sum(pyclipper.PointInPolygon((t * S).astype(int).tolist(), P.tolist()) != 0 for P in arrs) % 2 == 1
        ov = A.intersects(Polygon(Bw + t))
        # skip near-boundary samples
        if A.distance(Polygon(Bw + t)) < 0.01 and not ov:
            continue
        tot += 1; bad += inside != ov
print("mismatches", bad, "of", tot, "| nfp computed", nfp.ncomp, "avg ms", 1000 * nfp.tcomp / nfp.ncomp)
