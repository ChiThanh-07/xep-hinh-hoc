"""Proof-of-concept for task 7 (research only): strip-shrink + guided local search (GLS) overlap
minimisation with a pole-based overlap proxy, in the style of sparrow (Gardeyn, Vanden Berghe &
Wauters 2025). Pure Python + shapely, so it only runs on small instances (2-4 sets); the point is
to measure how much density the separator adds on top of BLF on this data, not speed.

Usage: python gls_proto.py FILE_IDX N_SETS SECONDS [SEED]
"""
import sys, math, time, random, json
import numpy as np
import shapely
from shapely.geometry import Polygon
from common import load, set_area
from geom import inflate, simplify_out
from blf_proto import run_policy, policy_angles, validate

W = 1500.0
CELL = 100.0


def rot2(deg):
    t = math.radians(deg); c, s = math.cos(t), math.sin(t)
    return np.array([[c, -s], [s, c]])


def make_poles(poly, max_poles=10, cover=0.9, res=2.0):
    """Greedy inscribed circles (poles of inaccessibility, previous poles act as holes)."""
    P = Polygon(poly)
    x0, y0, x1, y1 = P.bounds
    xs = np.arange(x0 + res / 2, x1, res); ys = np.arange(y0 + res / 2, y1, res)
    X, Y = np.meshgrid(xs, ys); pts = shapely.points(X.ravel(), Y.ravel())
    inside = shapely.contains(P, pts)
    pts = pts[inside]; C = np.c_[shapely.get_x(pts), shapely.get_y(pts)]
    dist = shapely.distance(P.exterior, pts)
    poles = []
    covered = np.zeros(len(C), bool)
    while len(poles) < max_poles:
        d = dist.copy()
        for cx, cy, r in poles:
            d = np.minimum(d, np.hypot(C[:, 0] - cx, C[:, 1] - cy) - r)
        k = int(d.argmax())
        if d[k] <= res:
            break
        poles.append((C[k, 0], C[k, 1], d[k]))
        covered |= np.hypot(C[:, 0] - C[k, 0], C[:, 1] - C[k, 1]) <= d[k]
        if covered.mean() >= cover:
            break
    return np.array(poles)


class Problem:
    def __init__(self, d, policy="in4", simpl=0.0025):
        self.types = []
        for p in d["pieces"]:
            v = np.asarray(p["vertices"], float)
            c = np.asarray(Polygon(v).centroid.coords[0])
            w = simplify_out(inflate(v, 0.505), simpl) if simpl > 0 else inflate(v, 0.505)
            # shrink the BLF collision shape by 3 um (still a superset of the exact 0.502 mm offset) so that
            # BLF contacts (touching shapes) are not reported as collisions here
            w = inflate(w, -0.003, miter_limit=10.0)
            vl, wl = v - c, w - c
            hull = Polygon(wl).convex_hull
            self.types.append(dict(q=p["quantity"], v=vl, w=wl, c=c, poles=make_poles(wl), lam=math.sqrt(hull.area),
                                   diam=2 * np.max(np.hypot(wl[:, 0], wl[:, 1])), rots=policy_angles(v, policy)))
        self.cache = {}

    def shape(self, t, a):
        key = (t, round(a, 6))
        if key not in self.cache:
            T = self.types[t]; R = rot2(a)
            vo = T["v"] @ R.T; w = T["w"] @ R.T; pl = T["poles"].copy(); pl[:, :2] = pl[:, :2] @ R.T
            self.cache[key] = dict(w=w, ob=(vo[:, 0].min(), vo[:, 1].min(), vo[:, 0].max(), vo[:, 1].max()),
                                   wb=(w[:, 0].min(), w[:, 1].min(), w[:, 0].max(), w[:, 1].max()), poles=pl)
        return self.cache[key]


class State:
    def __init__(self, prob, types, angles, pos, Lc):
        self.pb = prob; self.t = list(types); self.a = list(angles); self.p = np.array(pos, float); self.Lc = Lc
        self.n = len(self.t)
        self.polys = [None] * self.n; self.grid = {}; self.cells = [()] * self.n
        for i in range(self.n):
            self._register(i)
        self.w = {}  # GLS weights for pairs (i<j)

    def copy(self):
        s = State.__new__(State)
        s.pb = self.pb; s.t = self.t; s.a = list(self.a); s.p = self.p.copy(); s.Lc = self.Lc; s.n = self.n
        s.polys = list(self.polys); s.grid = {k: set(v) for k, v in self.grid.items()}; s.cells = list(self.cells)
        s.w = dict(self.w)
        return s

    def _cells_for(self, wb, p):
        cx0 = int((wb[0] + p[0]) // CELL); cx1 = int((wb[2] + p[0]) // CELL)
        cy0 = int((wb[1] + p[1]) // CELL); cy1 = int((wb[3] + p[1]) // CELL)
        return [(x, y) for x in range(cx0, cx1 + 1) for y in range(cy0, cy1 + 1)]

    def _register(self, i):
        sh = self.pb.shape(self.t[i], self.a[i])
        for c in self.cells[i]:
            self.grid[c].discard(i)
        cs = self._cells_for(sh["wb"], self.p[i])
        for c in cs:
            self.grid.setdefault(c, set()).add(i)
        self.cells[i] = cs
        self.polys[i] = Polygon(sh["w"] + self.p[i])

    def set_pose(self, i, a, p):
        self.a[i] = a; self.p[i] = p; self._register(i)

    def ifp(self, t, a, Lc=None):
        ob = self.pb.shape(t, a)["ob"]; Lc = self.Lc if Lc is None else Lc
        return (-ob[0] + 1e-6, -ob[1] + 1e-6, Lc - ob[2] - 1e-6, W - ob[3] - 1e-6)

    def neighbours(self, i, sh, p):
        out = set()
        for c in self._cells_for(sh["wb"], p):
            out |= self.grid.get(c, set())
        out.discard(i)
        return list(out)

    def pair_overlap(self, ti, shi, pi, j):
        """sparrow-style pole proxy between piece (ti, shape shi at pi) and placed piece j."""
        Ti = self.pb.types[ti]; Tj = self.pb.types[self.t[j]]
        shj = self.pb.shape(self.t[j], self.a[j])
        A = shi["poles"]; B = shj["poles"]
        ca = A[:, :2] + pi; cb = B[:, :2] + self.p[j]
        dd = np.hypot(ca[:, None, 0] - cb[None, :, 0], ca[:, None, 1] - cb[None, :, 1])
        delta = A[:, None, 2] + B[None, :, 2] - dd
        eps = 0.01 * max(Ti["diam"], Tj["diam"])
        dp = np.where(delta >= eps, delta, eps * eps / (-delta + 2 * eps))
        alpha = float((dp * np.minimum(2 * A[:, None, 2], 2 * B[None, :, 2])).sum())
        return math.sqrt(alpha) * math.sqrt(Ti["lam"] * Tj["lam"])

    def eval_pose(self, i, a, p, weighted=True):
        t = self.t[i]; sh = self.pb.shape(t, a)
        nb = self.neighbours(i, sh, p)
        if not nb:
            return 0.0, []
        poly = Polygon(sh["w"] + p)
        hit = shapely.intersects(poly, [self.polys[j] for j in nb])
        js = [j for j, h in zip(nb, hit) if h]
        if not js:
            return 0.0, []
        # vectorised pole proxy over all colliding neighbours at once
        Ti = self.pb.types[t]; A = sh["poles"]; ca = A[:, :2] + p
        Bs = []; seg = []; eps = []; lam = []
        for j in js:
            Tj = self.pb.types[self.t[j]]; B = self.pb.shape(self.t[j], self.a[j])["poles"]
            Bs.append(np.c_[B[:, :2] + self.p[j], B[:, 2]]); seg.append(len(B))
            eps.append(0.01 * max(Ti["diam"], Tj["diam"])); lam.append(math.sqrt(Ti["lam"] * Tj["lam"]))
        Bc = np.vstack(Bs); owner = np.repeat(np.arange(len(js)), seg)
        dd = np.hypot(ca[:, None, 0] - Bc[None, :, 0], ca[:, None, 1] - Bc[None, :, 1])
        delta = A[:, None, 2] + Bc[None, :, 2] - dd
        e = np.asarray(eps)[owner][None, :]
        dp = np.where(delta >= e, delta, e * e / (-delta + 2 * e))
        contrib = (dp * np.minimum(2 * A[:, None, 2], 2 * Bc[None, :, 2])).sum(0)
        alpha = np.bincount(owner, weights=contrib, minlength=len(js))
        o = np.sqrt(alpha) * np.asarray(lam)
        if weighted:
            wv = np.array([self.w.get((min(i, j), max(i, j)), 1.0) for j in js])
            tot = float((o * wv).sum())
        else:
            tot = float(o.sum())
        return tot, list(zip(js, o.tolist()))

    def colliding_pairs(self):
        tree = shapely.STRtree(self.polys)
        a, b = tree.query(self.polys, predicate="intersects")
        m = a < b
        return list(zip(a[m].tolist(), b[m].tolist()))

    def total_overlap(self):
        pairs = self.colliding_pairs()
        tot = 0.0; per = {}
        for i, j in pairs:
            sh = self.pb.shape(self.t[i], self.a[i])
            o = self.pair_overlap(self.t[i], sh, self.p[i], j)
            tot += o; per[(i, j)] = o
        return tot, per


def search_position(s, i, rng, n_div=24, n_foc=24, n_refine=2):
    t = s.t[i]; T = s.pb.types[t]
    cur, _ = s.eval_pose(i, s.a[i], s.p[i])
    cands = [(cur, s.a[i], s.p[i].copy())]
    for k in range(n_div + n_foc):
        if k < n_div:
            a = rng.choice(T["rots"]); x0, y0, x1, y1 = s.ifp(t, a)
            if x0 > x1 or y0 > y1:
                continue
            p = np.array([rng.uniform(x0, x1), rng.uniform(y0, y1)])
        else:
            a = s.a[i] if rng.random() < 0.8 else rng.choice(T["rots"])
            x0, y0, x1, y1 = s.ifp(t, a)
            if x0 > x1 or y0 > y1:
                continue
            sig = 0.25 * T["diam"]
            p = np.clip(s.p[i] + np.array([rng.gauss(0, sig), rng.gauss(0, sig)]), [x0, y0], [x1, y1])
        e, _ = s.eval_pose(i, a, p)
        cands.append((e, a, p))
    cands.sort(key=lambda c: c[0])
    best = cands[0]
    if best[0] == 0.0:
        return best
    # adaptive coordinate descent on the best few (Loshchilov et al. 2011 flavour, axis-aligned)
    done = 0
    for e0, a, p in cands:
        if done >= n_refine:
            break
        if any(abs(a - b[1]) < 1e-9 and np.hypot(*(p - b[2])) < 0.05 * T["diam"] for b in cands[:0]):
            continue
        done += 1
        x0, y0, x1, y1 = s.ifp(t, a)
        step = np.array([0.05 * T["diam"], 0.05 * T["diam"]])
        e = e0; p = p.copy(); it = 0
        while step.max() > 0.05 and it < 40 and e > 0:
            improved = False
            for ax in (0, 1):
                for sg in (1, -1):
                    q = p.copy(); q[ax] = min(max(q[ax] + sg * step[ax], (x0, y0)[ax]), (x1, y1)[ax])
                    eq, _ = s.eval_pose(i, a, q); it += 1
                    if eq < e:
                        e, p = eq, q; step[ax] *= 1.5; improved = True
                        break
                else:
                    step[ax] *= 0.5
            if not improved and step.max() <= 0.05:
                break
        if e < best[0]:
            best = (e, a, p)
    return best


def separate(s, rng, kmax=3, nmax=40, deadline=None):
    s.w = {}
    z, per = s.total_overlap()
    best = s.copy(); zbest = z
    strikes = 0
    while strikes < kmax:
        no_imp = 0; improved = False
        while no_imp < nmax:
            if deadline and time.time() > deadline:
                return best, zbest
            coll = sorted({i for pr in per for i in pr})
            if not coll:
                return s, 0.0
            rng.shuffle(coll)
            for i in coll:
                e, a, p = search_position(s, i, rng)
                s.set_pose(i, a, p)
            z, per = s.total_overlap()
            omax = max(per.values()) if per else 0.0
            # GLS weight update (sparrow: Mu=2, Ml=1.2, Md=0.95; weights >= 1)
            for k in list(s.w.keys()):
                if k not in per:
                    s.w[k] = max(1.0, s.w[k] * 0.95)
            for k, o in per.items():
                s.w[k] = max(1.0, s.w.get(k, 1.0) * (1.2 + 0.8 * o / omax))
            if z < zbest * (1 - 1e-9):
                best = s.copy(); zbest = z; no_imp = 0; improved = True
                if z == 0:
                    return s, 0.0
            else:
                no_imp += 1
        strikes = 0 if improved else strikes + 1
        w = s.w; s = best.copy(); s.w = w
        z, per = s.total_overlap()
    return best, zbest


def used_length(s):
    return max(s.pb.shape(s.t[i], s.a[i])["ob"][2] + s.p[i][0] for i in range(s.n))


def main():
    idx, N, secs = int(sys.argv[1]), int(sys.argv[2]), float(sys.argv[3])
    seed = int(sys.argv[4]) if len(sys.argv) > 4 else 0
    rng = random.Random(seed)
    d = load(idx); A = set_area(d)
    t0 = time.time()
    lay, sh, nfp = run_policy(d, N, "in4")  # BLF start (exact NFP placement), same inflation
    pb = Problem(d)
    # convert BLF placements (rotation r about input origin, translation X) to centroid poses
    types, angles, pos = [], [], []
    for (t, r, X, Y) in lay.parts:
        c = pb.types[t]["c"]
        R = rot2(r)
        types.append(t); angles.append(r); pos.append(R @ c + np.array([X, Y]) / 1e3)
    L0 = lay.length()
    s = State(pb, types, angles, pos, L0)
    assert s.total_overlap()[0] == 0.0, "BLF start must be overlap free"
    best_feas = s.copy(); Lbest = used_length(s)
    hist = [(0.0, Lbest, N * A / (Lbest * W))]
    print(f"set {idx} N={N} pieces={s.n} BLF length {Lbest:.1f} density {N*A/(Lbest*W):.4f} (prep {time.time()-t0:.1f}s)", flush=True)
    r = 0.01
    t1 = time.time(); deadline = t1 + secs
    while time.time() < deadline:
        Ltry = Lbest * (1 - r)
        s = best_feas.copy(); s.Lc = Ltry
        for i in range(s.n):  # pull pieces that stick out back inside the shorter strip
            x0, y0, x1, y1 = s.ifp(s.t[i], s.a[i])
            if s.p[i][0] > x1:
                s.set_pose(i, s.a[i], np.array([x1, s.p[i][1]]))
        res, z = separate(s, rng, deadline=deadline)
        if z == 0.0:
            best_feas = res.copy(); Lbest = used_length(res)
            hist.append((time.time() - t1, Lbest, N * A / (Lbest * W)))
            print(f"  t={time.time()-t1:6.1f}s  feasible at length {Lbest:.1f}  density {N*A/(Lbest*W):.4f}  (r={r:.4f})", flush=True)
            r = min(0.02, r * 1.5)
        else:
            r = max(0.001, r / 2)
    # final exact validation on original shapes (>= 1 mm, inside)
    polys = []
    for i in range(best_feas.n):
        T = pb.types[best_feas.t[i]]
        polys.append(Polygon(T["v"] @ rot2(best_feas.a[i]).T + best_feas.p[i]))
    tree = shapely.STRtree(polys); a, b = tree.query(polys, predicate="dwithin", distance=1.0)
    viol = int((a < b).sum())
    out = dict(file=idx, N=N, pieces=s.n, blf_len=L0, blf_density=N * A / (L0 * W), final_len=Lbest,
               final_density=N * A / (Lbest * W), seconds=secs, gap_violations=viol, history=hist)
    print(json.dumps({k: v for k, v in out.items() if k != "history"}))
    with open(f"gls_{idx}_{N}_{seed}.json", "w") as fh:
        json.dump(out, fh)


if __name__ == "__main__":
    main()
