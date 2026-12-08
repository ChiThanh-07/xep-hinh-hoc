"""Constructive prototype for task 3: exact bottom-left-fill (BLF) on no-fit polygons (NFP).

Research tool only (Python + pyclipper + shapely); the C++ solver does not copy this code.

Model
- Each piece is inflated by 0.505 mm (miter joins => superset of the exact 0.5 mm offset) and then
  simplified outward (inflation only, max area increase `simpl`); two inflated shapes that do not
  overlap keep the original pieces >= 1 mm apart. Containment uses the original (uninflated) shape.
- Strip packing: width W = 1500 (y), length unbounded (x). Items are placed one by one at the
  feasible reference point with the smallest x (then y), for each allowed rotation; the rotation
  whose piece ends furthest left (min right edge, then lower y) wins.
- Feasible region for a reference point = IFP (rectangle) minus the union of NFPs of placed parts.
  It is computed in vertical strips of width STRIP mm of the reference x, left to right; a per
  (item kind, rotation) pointer skips strips already known to be full (free space only shrinks).
- NFP(A, B) = A (+) (-B) via pyclipper.MinkowskiSum plus the two translated polygons to fill the
  interior; cached per (typeA, rotA, typeB, rotB).
- Optional pair clusters: two copies of a type, one rotated 180 deg, glued at the NFP vertex that
  minimises the bounding-box area of the pair (Elkeran 2013 style pairwise clustering).

n for a configuration = the largest N (number of sets) whose strip length is <= 6000.
"""
import math, time, sys, json, random
import numpy as np
import pyclipper
import shapely
from shapely.geometry import Polygon
from geom import inflate, simplify_out, canonical_angle, rot, area as parea

S = 1e3  # clipper scale: 1 unit = 1e-3 mm
L_SHEET, W_SHEET = 6000.0, 1500.0
STRIP = 120.0


class Shapes:
    """Per piece type: original + inflated/simplified shape, per rotation (deg, absolute)."""

    def __init__(self, d, simpl=0.0025, canonical=True, infl=0.505):
        self.types = []
        for p in d["pieces"]:
            v = np.asarray(p["vertices"], float)
            c = canonical_angle(v) if canonical else 0.0
            w = inflate(v, infl)
            if simpl > 0:
                w = simplify_out(w, simpl)
            self.types.append(dict(id=p["id"], q=p["quantity"], v=v, w=w, c=c, area=abs(parea(v))))
        self.cache = {}

    def get(self, t, r):
        """(orig rotated, inflated rotated int path, bbox orig) for type t at relative rotation r."""
        key = (t, r)
        if key not in self.cache:
            T = self.types[t]
            ang = T["c"] + r
            vo = rot(T["v"], ang)
            vw = rot(T["w"], ang)
            wi = np.round(vw * S).astype(np.int64)
            self.cache[key] = dict(vo=vo, wi=wi, bb=(vo[:, 0].min(), vo[:, 1].min(), vo[:, 0].max(), vo[:, 1].max()),
                                   wbb=(wi[:, 0].min(), wi[:, 1].min(), wi[:, 0].max(), wi[:, 1].max()))
        return self.cache[key]


class NFPCache:
    def __init__(self, shapes):
        self.sh = shapes
        self.c = {}
        self.ncomp = 0
        self.tcomp = 0.0

    def get(self, ta, ra, tb, rb):
        key = (ta, ra, tb, rb)
        if key not in self.c:
            t0 = time.perf_counter()
            A = self.sh.get(ta, ra)["wi"]
            B = self.sh.get(tb, rb)["wi"]
            nB = -B
            quads = pyclipper.MinkowskiSum(A.tolist(), nB.tolist(), True)
            pc = pyclipper.Pyclipper()
            pc.AddPaths(quads, pyclipper.PT_SUBJECT, True)
            pc.AddPath((A - B[0]).tolist(), pyclipper.PT_SUBJECT, True)
            pc.AddPath((nB + A[0]).tolist(), pyclipper.PT_SUBJECT, True)
            res = pc.Execute(pyclipper.CT_UNION, pyclipper.PFT_NONZERO, pyclipper.PFT_NONZERO)
            # drop sliver holes (numerical artefacts of the quad union); a real pocket that can hold
            # another inflated piece has a much larger area than 100 mm^2
            res = pyclipper.SimplifyPolygons(res, pyclipper.PFT_NONZERO)  # split bow-ties into simple loops
            arrs = [np.asarray(p, np.int64) for p in res
                    if pyclipper.Orientation(p) or abs(pyclipper.Area(p)) > 100 * S * S]
            allp = np.vstack(arrs)
            self.c[key] = (arrs, (allp[:, 0].min(), allp[:, 1].min(), allp[:, 0].max(), allp[:, 1].max()))
            self.ncomp += 1
            self.tcomp += time.perf_counter() - t0
        return self.c[key]


def make_pair(sh, nfp, t, r):
    """Best offset d for (t at r) + (t at r+180) minimising pair bbox area; returns d in clipper ints."""
    r2 = (r + 180) % 360
    arrs, _ = nfp.get(t, r, t, r2)  # positions of part2 ref relative to part1 where they collide
    a = sh.get(t, r); b = sh.get(t, r2)
    best = None
    for P in arrs:
        if pyclipper.Orientation(P.tolist()) is False:  # hole: also a valid contact contour
            pass
        for d in P:
            bx0 = min(a["wbb"][0], b["wbb"][0] + d[0]); bx1 = max(a["wbb"][2], b["wbb"][2] + d[0])
            by0 = min(a["wbb"][1], b["wbb"][1] + d[1]); by1 = max(a["wbb"][3], b["wbb"][3] + d[1])
            if (by1 - by0) > W_SHEET * S:
                continue
            ar = float(bx1 - bx0) * float(by1 - by0)
            if best is None or ar < best[0]:
                best = (ar, d.copy())
    return best[1]


def _dist_to_loop(p, loop):
    """Distance (clipper units) from point p to the boundary of a closed loop."""
    a = np.asarray(loop, float); b = np.roll(a, -1, 0); q = np.asarray(p, float)
    ab = b - a; t = np.clip(((q - a) * ab).sum(1) / np.maximum((ab * ab).sum(1), 1e-12), 0, 1)
    c = a + ab * t[:, None]
    return float(np.sqrt(((c - q) ** 2).sum(1)).min())


class Layout:
    def __init__(self, sh, nfp, L=1e9):
        self.sh, self.nfp, self.L = sh, nfp, L
        self.parts = []  # (t, r, tx_int, ty_int)
        self.px0 = []; self.px1 = []  # inflated world x-range (ints)
        self.ptr = {}
        self.rejected = 0

    def place_item(self, item, rots, crit="right"):
        """item = list of parts [(t, dr, dx_int, dy_int)]: part rotation r+dr, offset d from item reference.
        Returns True if placed."""
        best = None
        for r in item.get("rots", rots):
            parts = [(t, (r + dr) % 360, dx, dy) for (t, dr, dx, dy) in item["parts_by_rot"][r]]
            res = self._best_for_rotation(item["kind"], r, parts)
            if res is None:
                continue
            tx, ty = res
            # criterion on original shapes
            xs1 = max(self.sh.get(t, rr)["bb"][2] + (tx + dx) / S for t, rr, dx, dy in parts)
            xs0 = min(self.sh.get(t, rr)["bb"][0] + (tx + dx) / S for t, rr, dx, dy in parts)
            ys0 = min(self.sh.get(t, rr)["bb"][1] + (ty + dy) / S for t, rr, dx, dy in parts)
            key = (round(xs1 if crit == "right" else xs0, 3), ys0)
            if best is None or key < best[0]:
                best = (key, parts, tx, ty)
        if best is None:
            return False
        _, parts, tx, ty = best
        for t, rr, dx, dy in parts:
            X, Y = tx + dx, ty + dy
            self.parts.append((t, rr, X, Y))
            wbb = self.sh.get(t, rr)["wbb"]
            self.px0.append(X + wbb[0]); self.px1.append(X + wbb[2])
        return True

    def _ifp(self, parts):
        x0 = y0 = -1e30; x1 = y1 = 1e30
        for t, rr, dx, dy in parts:
            bb = self.sh.get(t, rr)["bb"]
            x0 = max(x0, -bb[0] * S - dx); x1 = min(x1, (self.L - bb[2]) * S - dx)
            y0 = max(y0, -bb[1] * S - dy); y1 = min(y1, (W_SHEET - bb[3]) * S - dy)
        # shrink by 1 unit (1e-3 mm) to stay strictly inside after rounding
        return math.ceil(x0) + 1, math.ceil(y0) + 1, math.floor(x1) - 1, math.floor(y1) - 1

    def _best_for_rotation(self, kind, r, parts):
        ix0, iy0, ix1, iy1 = self._ifp(parts)
        if ix0 > ix1 or iy0 > iy1:
            return None
        key = (kind, r)
        k = self.ptr.get(key, int(math.floor(ix0 / (STRIP * S))))
        px0 = np.asarray(self.px0, np.int64); px1 = np.asarray(self.px1, np.int64)
        while True:
            sx0 = max(ix0, int(k * STRIP * S)); sx1 = min(ix1, int((k + 1) * STRIP * S))
            if sx0 > ix1:
                self.ptr[key] = k
                return None
            if sx0 <= sx1:
                clips = []
                for t, rr, dx, dy in parts:
                    wbb = self.sh.get(t, rr)["wbb"]
                    # placed part j collides with this part at ref x in [px0 - wbb_max - dx, px1 - wbb_min - dx]
                    if len(px0):
                        idx = np.nonzero((px0 - wbb[2] - dx <= sx1) & (px1 - wbb[0] - dx >= sx0))[0]
                    else:
                        idx = []
                    for j in idx:
                        tj, rj, X, Y = self.parts[j]
                        arrs, nbb = self.nfp.get(tj, rj, t, rr)
                        off = np.array([X - dx, Y - dy], np.int64)
                        if nbb[1] + off[1] > iy1 or nbb[3] + off[1] < iy0:
                            continue
                        for P in arrs:
                            clips.append((P + off).tolist())
                pc = pyclipper.Pyclipper()
                pc.AddPath([[sx0, iy0], [sx1, iy0], [sx1, iy1], [sx0, iy1]], pyclipper.PT_SUBJECT, True)
                if clips:
                    pc.AddPaths(clips, pyclipper.PT_CLIP, True)
                res = pc.Execute(pyclipper.CT_DIFFERENCE, pyclipper.PFT_NONZERO, pyclipper.PFT_NONZERO)
                if res:
                    pts = np.vstack([np.asarray(p, np.int64) for p in res])
                    for i in np.lexsort((pts[:, 1], pts[:, 0])):
                        # verify the candidate against every clip loop (guards against Clipper slivers)
                        p = pts[i].tolist()
                        w = 0
                        for c in clips:
                            if pyclipper.PointInPolygon(p, c) == 1 and _dist_to_loop(p, c) > 3:
                                w += 1 if pyclipper.Orientation(c) else -1
                        if w <= 0:
                            self.ptr[key] = k
                            return int(pts[i, 0]), int(pts[i, 1])
                        self.rejected += 1
            k += 1

    def length(self):
        return max(self.sh.get(t, r)["bb"][2] + X / S for t, r, X, Y in self.parts) if self.parts else 0.0

    def world_polys(self):
        out = []
        for t, r, X, Y in self.parts:
            out.append(self.sh.get(t, r)["vo"] + np.array([X / S, Y / S]))
        return out


def build_items(sh, nfp, N, rots, order="area", pairs=False):
    """Items for N sets. Each item: dict(kind, area, parts_by_rot{r: [(t, dr, dx, dy)]})."""
    items = []
    for t, T in enumerate(sh.types):
        cnt = T["q"] * N
        npair = cnt // 2 if pairs else 0
        if npair:
            pbr = {}
            for r in rots:
                d = make_pair(sh, nfp, t, r)
                pbr[r] = [(t, 0, 0, 0), (t, 180, int(d[0]), int(d[1]))]
            for k in range(npair):
                items.append(dict(kind=("pair", t), area=2 * T["area"], t=t, set=None, parts_by_rot=pbr, n=2))
        single = {r: [(t, 0, 0, 0)] for r in rots}
        for k in range(cnt - 2 * npair):
            items.append(dict(kind=("one", t), area=T["area"], t=t, set=k // max(1, T["q"]), parts_by_rot=single, n=1))
    if order == "area":
        items.sort(key=lambda it: (-it["area"], it["t"]))
    elif order == "piecearea":  # pairs ranked by single-piece area
        items.sort(key=lambda it: (-it["area"] / it["n"], it["t"]))
    elif order == "set":
        items.sort(key=lambda it: (it["set"] if it["set"] is not None else 0, -it["area"], it["t"]))
    elif order == "length":
        items.sort(key=lambda it: (-(sh.get(it["t"], 0)["bb"][2] - sh.get(it["t"], 0)["bb"][0]), it["t"]))
    elif order == "random":
        random.Random(0).shuffle(items)
    return items


def run_strip(sh, nfp, N, rots, order, pairs, crit="right", L=1e9):
    lay = Layout(sh, nfp, L)
    items = build_items(sh, nfp, N, rots, order, pairs)
    for it in items:
        if not lay.place_item(it, rots, crit):
            return None
    return lay


def validate(lay, gap=1.0):
    polys = [Polygon(p) for p in lay.world_polys()]
    bad = 0
    for p in polys:
        x0, y0, x1, y1 = p.bounds
        if x0 < -1e-9 or y0 < -1e-9 or y1 > W_SHEET + 1e-9:
            bad += 1
    tree = shapely.STRtree(polys)
    a, b = tree.query(polys, predicate="dwithin", distance=gap)
    m = a < b
    viol = int(m.sum())
    mind = min((polys[i].distance(polys[j]) for i, j in zip(a[m], b[m])), default=float("inf"))
    return bad, viol, mind


def solve_n(d, rots, order, pairs, simpl=0.0025, canonical=True, crit="right", max_runs=5, A=None):
    """Find the largest N with strip length <= 6000 (a few BLF runs). Returns dict of results."""
    sh = Shapes(d, simpl=simpl, canonical=canonical)
    nfp = NFPCache(sh)
    A = A if A is not None else sum(T["area"] * T["q"] for T in sh.types)
    ub = math.floor(L_SHEET * W_SHEET / A)
    t0 = time.time()
    lengths = {}

    def length(N):
        if N not in lengths:
            lay = run_strip(sh, nfp, N, rots, order, pairs, crit)
            lengths[N] = (lay.length(), lay)
        return lengths[N][0]

    N = max(1, int(0.8 * ub))
    runs = 0
    while runs < max_runs:
        ell = length(N); runs += 1
        if ell <= L_SHEET:
            if (N + 1) in lengths:
                break
            Nn = max(N + 1, int(N * L_SHEET / ell))
            if Nn in lengths:
                Nn = N + 1
            N = Nn
        else:
            if (N - 1) in lengths or N == 1:
                N -= 1; break
            Nn = min(N - 1, int(N * L_SHEET / ell))
            N = Nn
    feas = [k for k, (ell, _) in lengths.items() if ell <= L_SHEET]
    n = max(feas) if feas else 0
    # density of the strip packing at the largest N tried (length-normalised), a smooth metric
    dens = {k: k * A / (ell * W_SHEET) for k, (ell, _) in lengths.items()}
    best_lay = lengths[n][1] if n else None
    val = validate(best_lay) if best_lay else None
    return dict(n=n, ub=ub, util=n * A / (L_SHEET * W_SHEET), dens_max=max(dens.values()),
                lengths={k: round(v[0], 1) for k, v in lengths.items()}, time=time.time() - t0,
                nfp_count=nfp.ncomp, nfp_time=nfp.tcomp, valid=val)


# ---------------------------------------------------------------------------------------------
# Rotation-candidate policies (absolute angles in degrees, input frame) and seeded experiments.

def hull_angle(v):
    """Angle that makes the longest convex-hull edge horizontal."""
    h = np.asarray(Polygon(v).convex_hull.exterior.coords)[:-1]
    e = np.roll(h, -1, 0) - h
    i = np.hypot(e[:, 0], e[:, 1]).argmax()
    return -math.degrees(math.atan2(e[i, 1], e[i, 0]))


def dedupe(angles, tol=1.0):
    out = []
    for a in sorted(x % 360 for x in angles):
        if not any(min(abs(a - b), 360 - abs(a - b)) < tol for b in out):
            out.append(round(a, 6))
    return out


def policy_angles(v, policy):
    k4 = [0, 90, 180, 270]
    if policy == "in2": return [0, 180]
    if policy == "in4": return k4
    if policy == "in8": return list(range(0, 360, 45))
    if policy == "in4f": return dedupe([a + e for a in k4 for e in (-3, 0, 3)])
    if policy == "mbr4": c = canonical_angle(v); return dedupe([c + a for a in k4])
    if policy == "hull4": c = hull_angle(v); return dedupe([c + a for a in k4])
    if policy == "mix": return dedupe(k4 + [canonical_angle(v) + a for a in k4] + [hull_angle(v) + a for a in k4])
    if policy == "geo": return dedupe([canonical_angle(v) + a for a in k4] + [hull_angle(v) + a for a in k4])
    raise ValueError(policy)


def build_items_policy(sh, N, policy, order="area", seed=0):
    items = []
    for t, T in enumerate(sh.types):
        rots = policy_angles(T["v"], policy)
        pbr = {r: [(t, 0, 0, 0)] for r in rots}
        for k in range(T["q"] * N):
            items.append(dict(kind=("one", t), area=T["area"], t=t, set=k // T["q"], parts_by_rot=pbr, rots=rots, n=1,
                              length=np.ptp(T["v"][:, 0]) if True else 0))
    if order == "area":
        items.sort(key=lambda it: (-it["area"], it["t"]))
    elif order == "set":
        items.sort(key=lambda it: (it["set"], -it["area"], it["t"]))
    elif order == "length":
        items.sort(key=lambda it: (-max(np.ptp(sh.types[it["t"]]["v"], 0)), it["t"]))
    if seed:
        rng = random.Random(seed)
        for i in range(len(items) - 1):  # light perturbation: random adjacent swaps
            if rng.random() < 0.15:
                items[i], items[i + 1] = items[i + 1], items[i]
    return items


def run_policy(d, N, policy, order="area", crit="left", simpl=0.0025, seed=0, sh=None, nfp=None):
    sh = sh or Shapes(d, simpl=simpl, canonical=False)
    nfp = nfp or NFPCache(sh)
    lay = Layout(sh, nfp)
    for it in build_items_policy(sh, N, policy, order, seed):
        if not lay.place_item(it, None, crit):
            return None, sh, nfp
    return lay, sh, nfp
