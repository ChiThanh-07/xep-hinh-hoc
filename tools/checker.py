"""Reference checker for the fabric-nesting contest (docs/SPEC.md section 1).

Usage:
    python tools/checker.py <input.json> <output.json> [--max-errors K]

Prints {"valid", "n", "WA", "utilization", "errors"} as JSON and exits 0 when the
layout is valid, 1 otherwise. Import `check(input_dict, output_dict)` from other tools.

Rules implemented (official statement):
  1. Rigid copy, no flip. For a polygon placement Q1..Qm and input P1..Pm (same count
     and order): p = mean(P), q = mean(Q), theta = arg(sum conj(Pi - p) * (Qi - q)),
     Fi = q + Rot(theta)(Pi - p). Every |Qi - Fi| <= EPS. Later checks use F.
  2. Circles: centre = submitted "center", radius from the input.
  3. Whole shape inside [-EPS, L+EPS] x [-EPS, W+EPS].
  4. Distance between every pair of pieces >= GAP - EPS (0 when they intersect, touch
     or one contains the other). Polygon-polygon: exact GEOS distance (segment based,
     0 on intersection/containment). Circle-polygon: distance(centre, polygon region)
     - r. Circle-circle: |c1 - c2| - r1 - r2.
  5. Same set_id = one set; set_id is an integer; each set holds every piece type with
     exactly its quantity.
  6. Any error -> n = 0, WA = L*W. No placements -> valid with n = 0.
"""
from __future__ import annotations

import argparse
import json
import math
import numbers
import sys
from collections import Counter, defaultdict

import numpy as np
import shapely
from shapely import STRtree

EPS = 1e-6
GAP = 1.0
# Extra slack (mm) on the broad-phase box expansion so float rounding in box
# arithmetic can never drop a pair whose true distance is below GAP.
_BROAD_SLACK = 1e-2
DEFAULT_MAX_ERRORS = 100


def _is_number(v) -> bool:
    return isinstance(v, numbers.Real) and not isinstance(v, bool) and math.isfinite(float(v))


def _is_int(v) -> bool:
    # JSON integers only: 1.0, "1" and true are rejected (decision documented in report).
    return isinstance(v, int) and not isinstance(v, bool)


def _shoelace(P: np.ndarray) -> float:
    x, y = P[:, 0], P[:, 1]
    return 0.5 * float(np.dot(x, np.roll(y, -1)) - np.dot(np.roll(x, -1), y))


def _parse_points(raw, what: str):
    """Return (array (m,2), None) or (None, error message)."""
    if not isinstance(raw, list):
        return None, f"{what} must be a list of [x, y]"
    pts = []
    for k, p in enumerate(raw):
        if not (isinstance(p, list) and len(p) == 2 and _is_number(p[0]) and _is_number(p[1])):
            return None, f"{what}[{k}] is not a pair of finite numbers"
        pts.append((float(p[0]), float(p[1])))
    return np.array(pts, dtype=float).reshape(-1, 2), None


def _parse_input(inp) -> tuple[float, float, dict]:
    if not isinstance(inp, dict):
        raise ValueError("input must be a JSON object")
    L, W = inp.get("L"), inp.get("W")
    if not (_is_number(L) and _is_number(W)):
        raise ValueError("input L and W must be numbers")
    pieces = inp.get("pieces")
    if not isinstance(pieces, list) or not pieces:
        raise ValueError("input pieces must be a non-empty list")
    specs: dict = {}
    for k, pc in enumerate(pieces):
        pid = pc.get("id") if isinstance(pc, dict) else None
        if not isinstance(pid, str):
            raise ValueError(f"input piece #{k} has no string id")
        if pid in specs:
            raise ValueError(f"input piece id {pid!r} is duplicated")
        q = pc.get("quantity")
        if not (_is_int(q) and q >= 1):
            raise ValueError(f"input piece {pid!r}: quantity must be an integer >= 1")
        has_v, has_r = "vertices" in pc, "radius" in pc
        if has_v == has_r:
            raise ValueError(f"input piece {pid!r}: needs exactly one of vertices / radius")
        if has_r:
            r = pc["radius"]
            if not (_is_number(r) and r > 0):
                raise ValueError(f"input piece {pid!r}: radius must be a positive number")
            specs[pid] = {"kind": "circle", "r": float(r), "qty": q, "area": math.pi * float(r) ** 2}
        else:
            P, err = _parse_points(pc["vertices"], f"input piece {pid!r} vertices")
            if err:
                raise ValueError(err)
            if len(P) < 3:
                raise ValueError(f"input piece {pid!r}: fewer than 3 vertices")
            specs[pid] = {"kind": "poly", "P": P, "qty": q, "area": abs(_shoelace(P))}
    return float(L), float(W), specs


def fit_rigid(P: np.ndarray, Q: np.ndarray) -> tuple[np.ndarray, float, float]:
    """Official fit: returns (F, theta, max |Qi - Fi|)."""
    pbar = P.mean(axis=0)
    qbar = Q.mean(axis=0)
    zp = (P[:, 0] - pbar[0]) + 1j * (P[:, 1] - pbar[1])
    zq = (Q[:, 0] - qbar[0]) + 1j * (Q[:, 1] - qbar[1])
    s = np.sum(np.conj(zp) * zq)
    theta = float(np.angle(s))
    c, sn = math.cos(theta), math.sin(theta)
    px, py = P[:, 0] - pbar[0], P[:, 1] - pbar[1]
    F = np.empty_like(P)
    F[:, 0] = qbar[0] + c * px - sn * py
    F[:, 1] = qbar[1] + sn * px + c * py
    err = float(np.max(np.hypot(Q[:, 0] - F[:, 0], Q[:, 1] - F[:, 1])))
    return F, theta, err


def _label(i: int, sid, pid) -> str:
    return f"placement #{i} (set {sid!r}, piece {pid!r})"


def check(inp: dict, out: dict, max_errors: int | None = DEFAULT_MAX_ERRORS) -> dict:
    """Check a layout. Returns {"valid", "n", "WA", "utilization", "errors"}."""
    errors: list[str] = []
    try:
        L, W, specs = _parse_input(inp)
    except (ValueError, AttributeError, TypeError) as e:
        return {"valid": False, "n": 0, "WA": None, "utilization": 0.0, "errors": [f"bad input: {e}"]}
    sheet = L * W
    a_set = sum(s["qty"] * s["area"] for s in specs.values())

    def result(valid: bool, n: int) -> dict:
        errs = errors
        if max_errors is not None and len(errs) > max_errors:
            errs = errs[:max_errors] + [f"... and {len(errors) - max_errors} more errors"]
        if not valid:
            return {"valid": False, "n": 0, "WA": sheet, "utilization": 0.0, "errors": errs}
        return {"valid": True, "n": n, "WA": sheet - n * a_set,
                "utilization": n * a_set / sheet, "errors": errs}

    if not isinstance(out, dict) or not isinstance(out.get("placements"), list):
        errors.append('output must be a JSON object with a "placements" list')
        return result(False, 0)
    placements = out["placements"]
    if not placements:
        return result(True, 0)

    # ---- structure, rigid fit, sheet bounds -------------------------------------
    shapes: list = []  # per placement: None or ("poly", F) / ("circle", (cx, cy), r)
    sets: dict = defaultdict(Counter)
    for i, pl in enumerate(placements):
        shapes.append(None)
        if not isinstance(pl, dict):
            errors.append(f"placement #{i}: not a JSON object")
            continue
        sid, pid = pl.get("set_id"), pl.get("piece_id")
        lab = _label(i, sid, pid)
        sid_ok = _is_int(sid)
        if "set_id" not in pl:
            errors.append(f"{lab}: missing set_id")
        elif not sid_ok:
            errors.append(f"{lab}: set_id must be an integer, got {sid!r}")
        spec = specs.get(pid) if isinstance(pid, str) else None
        if spec is None:
            errors.append(f"{lab}: unknown piece_id {pid!r}")
            continue
        if sid_ok:
            sets[sid][pid] += 1
        if spec["kind"] == "poly":
            if "center" in pl:
                errors.append(f"{lab}: polygon piece must not have 'center'")
            if "vertices" not in pl:
                errors.append(f"{lab}: polygon piece has no 'vertices'")
                continue
            Q, err = _parse_points(pl["vertices"], f"{lab}: vertices")
            if err:
                errors.append(err)
                continue
            P = spec["P"]
            if len(Q) != len(P):
                errors.append(f"{lab}: {len(Q)} vertices, input has {len(P)}")
                continue
            F, _theta, ferr = fit_rigid(P, Q)
            if not ferr <= EPS:
                errors.append(f"{lab}: not a rigid (rotation+translation) copy of the input polygon "
                              f"in the same vertex order: max vertex deviation {ferr:.3e} > {EPS:g}")
            shapes[i] = ("poly", F)
            xmin, ymin = F.min(axis=0)
            xmax, ymax = F.max(axis=0)
        else:
            if "vertices" in pl:
                errors.append(f"{lab}: circle piece must not have 'vertices'")
            if "center" not in pl:
                errors.append(f"{lab}: circle piece has no 'center'")
                continue
            c = pl["center"]
            if not (isinstance(c, list) and len(c) == 2 and _is_number(c[0]) and _is_number(c[1])):
                errors.append(f"{lab}: center is not a pair of finite numbers")
                continue
            cx, cy, r = float(c[0]), float(c[1]), spec["r"]
            shapes[i] = ("circle", (cx, cy), r)
            xmin, ymin, xmax, ymax = cx - r, cy - r, cx + r, cy + r
        if not (xmin >= -EPS and ymin >= -EPS and xmax <= L + EPS and ymax <= W + EPS):
            errors.append(f"{lab}: outside the sheet, bbox [{xmin:.9g}, {ymin:.9g}, {xmax:.9g}, "
                          f"{ymax:.9g}] not within [0, 0, {L:g}, {W:g}] +/- {EPS:g}")

    # ---- set completeness --------------------------------------------------------
    for sid in sorted(sets):
        cnt = sets[sid]
        for pid, spec in specs.items():
            if cnt.get(pid, 0) != spec["qty"]:
                errors.append(f"set {sid}: piece {pid!r} placed {cnt.get(pid, 0)} times, "
                              f"quantity is {spec['qty']}")

    # ---- pairwise gap ------------------------------------------------------------
    _check_gaps(placements, shapes, errors)

    if errors:
        return result(False, 0)
    return result(True, len(sets))


def _check_gaps(placements, shapes, errors) -> None:
    idx = [i for i, s in enumerate(shapes) if s is not None]
    if len(idx) < 2:
        return
    geoms, boxes = [], []
    for i in idx:
        s = shapes[i]
        if s[0] == "poly":
            F = s[1]
            geoms.append(shapely.polygons(F))
            (x0, y0), (x1, y1) = F.min(axis=0), F.max(axis=0)
        else:
            (cx, cy), r = s[1], s[2]
            geoms.append(shapely.points(cx, cy))
            x0, y0, x1, y1 = cx - r, cy - r, cx + r, cy + r
        boxes.append((x0, y0, x1, y1))
    b = np.array(boxes, dtype=float)
    tree = STRtree(shapely.box(b[:, 0], b[:, 1], b[:, 2], b[:, 3]))
    pad = GAP + _BROAD_SLACK
    qboxes = shapely.box(b[:, 0] - pad, b[:, 1] - pad, b[:, 2] + pad, b[:, 3] + pad)
    a_loc, b_loc = tree.query(qboxes, predicate="intersects")
    keep = a_loc < b_loc
    a_loc, b_loc = a_loc[keep], b_loc[keep]
    if len(a_loc) == 0:
        return
    geoms = np.array(geoms, dtype=object)
    kinds = np.array([shapes[i][0] == "circle" for i in idx])
    radii = np.array([shapes[i][2] if shapes[i][0] == "circle" else 0.0 for i in idx])
    # Polygon-polygon: GEOS exact distance (0 on intersection/containment).
    # Circle-polygon: distance(centre point, polygon region) - r.
    # Circle-circle: |c1-c2| - r1 - r2 (point-point distance minus both radii).
    d = shapely.distance(geoms[a_loc], geoms[b_loc]) - radii[a_loc] - radii[b_loc]
    bad = np.nonzero(~(d >= GAP - EPS))[0]
    for k in bad:
        i, j = idx[a_loc[k]], idx[b_loc[k]]
        pi, pj = placements[i], placements[j]
        kind = {(False, False): "polygon-polygon", (True, True): "circle-circle"}.get(
            (bool(kinds[a_loc[k]]), bool(kinds[b_loc[k]])), "circle-polygon")
        errors.append(f"gap violation ({kind}): {_label(i, pi.get('set_id'), pi.get('piece_id'))} and "
                      f"{_label(j, pj.get('set_id'), pj.get('piece_id'))}: distance {d[k]:.9g} < {GAP:g}")


def _load(path: str):
    with open(path, "r", encoding="utf-8") as f:
        return json.load(f)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="Check a nesting layout against the contest rules.")
    ap.add_argument("input")
    ap.add_argument("output")
    ap.add_argument("--max-errors", type=int, default=DEFAULT_MAX_ERRORS,
                    help=f"max error messages to list (default {DEFAULT_MAX_ERRORS})")
    a = ap.parse_args(argv)
    try:
        inp, out = _load(a.input), _load(a.output)
    except (OSError, ValueError) as e:
        print(json.dumps({"valid": False, "n": 0, "WA": None, "utilization": 0.0,
                          "errors": [f"cannot read files: {e}"]}, indent=2))
        return 1
    res = check(inp, out, max_errors=a.max_errors)
    print(json.dumps(res, indent=2))
    return 0 if res["valid"] else 1


if __name__ == "__main__":
    sys.exit(main())
