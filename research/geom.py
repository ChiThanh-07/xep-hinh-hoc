"""Geometry helpers for the task-3 prototypes (Python/shapely/pyclipper; NOT the solver).

- canonical(): rotate a piece so its minimum-area bounding rectangle has the long side on x.
- inflate(): outward offset with miter/square joins (circumscribed => superset of the exact offset).
- simplify_out(): inflation-only greedy simplification (idea from jagua-rs, Gardeyn et al. 2025):
  remove one edge/vertex at a time with the smallest added area, never shrinking the polygon,
  rejecting self-intersections, until the next step would exceed `max_frac` of the area.
"""
import math
import numpy as np
import pyclipper
from shapely.geometry import Polygon

SCALE = 1e4  # pyclipper integer scale: 1e-4 mm


def area(v):
    x, y = v[:, 0], v[:, 1]
    return 0.5 * float(np.dot(x, np.roll(y, -1)) - np.dot(np.roll(x, -1), y))


def rot(v, deg):
    t = math.radians(deg)
    c, s = math.cos(t), math.sin(t)
    return v @ np.array([[c, s], [-s, c]])  # row-vector form of Rot(t) * p


def canonical_angle(v):
    """Angle (deg) that puts the min-area bounding rectangle's long side along x."""
    P = Polygon(v)
    xs, ys = P.minimum_rotated_rectangle.exterior.xy
    e = [(xs[i + 1] - xs[i], ys[i + 1] - ys[i]) for i in range(2)]
    ex, ey = max(e, key=lambda d: d[0] ** 2 + d[1] ** 2)
    return -math.degrees(math.atan2(ey, ex))


def inflate(v, d, miter_limit=2.0):
    """Outward offset by d using miter joins (squared beyond the limit): always a superset of the exact offset."""
    po = pyclipper.PyclipperOffset(miter_limit=miter_limit)
    po.AddPath(pyclipper.scale_to_clipper(v.tolist(), SCALE), pyclipper.JT_MITER, pyclipper.ET_CLOSEDPOLYGON)
    out = po.Execute(d * SCALE)
    assert len(out) == 1, "offset of a simple polygon should be one polygon"
    w = np.array(pyclipper.scale_from_clipper(out[0], SCALE), float)
    if area(w) < 0:
        w = w[::-1]
    return w


def _cross(o, a, b):
    return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])


def _line_inter(p1, p2, p3, p4):
    d = (p1[0] - p2[0]) * (p3[1] - p4[1]) - (p1[1] - p2[1]) * (p3[0] - p4[0])
    if abs(d) < 1e-12:
        return None
    a = p1[0] * p2[1] - p1[1] * p2[0]
    b = p3[0] * p4[1] - p3[1] * p4[0]
    return np.array([(a * (p3[0] - p4[0]) - (p1[0] - p2[0]) * b) / d,
                     (a * (p3[1] - p4[1]) - (p1[1] - p2[1]) * b) / d])


def simplify_out(v, max_frac=0.005, min_vertices=4):
    """Greedy inflation-only simplification of a CCW polygon. Returns new vertex array (superset)."""
    pts = [np.asarray(p, float) for p in v]
    A0 = abs(area(np.asarray(pts)))
    budget = max_frac * A0
    used = 0.0
    while len(pts) > min_vertices:
        n = len(pts)
        cands = []
        for i in range(n):
            a, b, c = pts[i - 1], pts[i], pts[(i + 1) % n]
            cr = _cross(a, b, c)
            if cr <= 1e-12:  # reflex or collinear vertex b: removing it adds triangle a,b,c
                cands.append((-0.5 * cr, "rm", i, None))
            else:  # convex b: remove edge (b,c) by extending (a,b) and (d,c) to their intersection q
                d = pts[(i + 2) % n]
                if _cross(b, c, d) <= 1e-12:
                    continue
                q = _line_inter(a, b, c, d)
                if q is None:
                    continue
                if np.dot(q - b, b - a) <= 0 or np.dot(q - c, c - d) <= 0:
                    continue
                cands.append((0.5 * abs(_cross(b, q, c)), "ext", i, q))
        cands.sort(key=lambda t: t[0])
        done = False
        for add, kind, i, q in cands:
            if used + add > budget:
                break
            newpts = _apply(pts, (kind, i, q, add))
            if Polygon(np.asarray(newpts)).is_valid:
                pts = newpts
                used += add
                done = True
                break
        if not done:
            break
    return np.asarray(pts)


def _apply(pts, cand):
    kind, i, q, _ = cand
    n = len(pts)
    if kind == "rm":
        return pts[:i] + pts[i + 1:]
    # replace b=pts[i], c=pts[i+1] by q
    j = (i + 1) % n
    out = []
    for k in range(n):
        if k == i:
            out.append(q)
        elif k == j:
            continue
        else:
            out.append(pts[k])
    return out
