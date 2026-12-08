"""Cost and size of one NFP (pyclipper Minkowski sum + interior fill) for full vs simplified inflated shapes."""
import time, random, numpy as np, pyclipper
from common import load, all_files
from geom import inflate, simplify_out, rot
random.seed(3)
shapes = []
for f in all_files()[::25]:
    for p in load(f)["pieces"]:
        v = np.asarray(p["vertices"], float)
        w = inflate(v, 0.502)
        shapes.append((w, simplify_out(w, 0.0025), simplify_out(w, 0.01)))
S = 1e4
def nfp(A, B):
    A = np.round(A * S).astype(np.int64); B = np.round(B * S).astype(np.int64)
    q = pyclipper.MinkowskiSum(A.tolist(), (-B).tolist(), True)
    pc = pyclipper.Pyclipper(); pc.AddPaths(q, pyclipper.PT_SUBJECT, True)
    pc.AddPath((A - B[0]).tolist(), pyclipper.PT_SUBJECT, True); pc.AddPath((-B + A[0]).tolist(), pyclipper.PT_SUBJECT, True)
    r = pc.Execute(pyclipper.CT_UNION, pyclipper.PFT_NONZERO, pyclipper.PFT_NONZERO)
    return sum(len(x) for x in r)
pairs = [(random.randrange(len(shapes)), random.randrange(len(shapes)), random.choice([0, 90, 180, 270]), random.choice([0, 90, 180, 270])) for _ in range(300)]
for k, name in ((0, "full"), (1, "simpl 0.25%"), (2, "simpl 1%")):
    t = time.perf_counter(); nv = []
    for i, j, a, b in pairs:
        nv.append(nfp(rot(shapes[i][k], a), rot(shapes[j][k], b)))
    dt = (time.perf_counter() - t) / len(pairs)
    print(f"{name:12s}: input verts {np.mean([len(s[k]) for s in shapes]):5.1f}, NFP verts {np.mean(nv):6.1f}, {dt*1e3:.2f} ms per NFP (pyclipper, includes Python overhead)")
