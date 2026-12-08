"""Tests for tools/checker.py (rules in docs/SPEC.md section 1)."""
from __future__ import annotations

import copy
import json
import math
import re
import subprocess
import sys
import time
from pathlib import Path

import numpy as np
import pytest
import shapely

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tools"))
from checker import check  # noqa: E402

FIX = Path(__file__).resolve().parent / "fixtures"
DATA = ROOT / "data" / "raw" / "train"
SHEET = 6000.0 * 1500.0

RECT = [[0, 0], [60, 0], [60, 80], [0, 80]]
LSHAPE = [[0, 0], [60, 0], [60, 20], [20, 20], [20, 80], [0, 80]]
# U shape: pocket x in [20, 80], y in [20, 100], open at the top.
USHAPE = [[0, 0], [100, 0], [100, 100], [80, 100], [80, 20], [20, 20], [20, 100], [0, 100]]
SQ50 = [[0, 0], [50, 0], [50, 50], [0, 50]]
SQ10 = [[0, 0], [10, 0], [10, 10], [0, 10]]


def load(name):
    return json.loads((FIX / name).read_text(encoding="utf-8"))


def inp(*pieces, L=6000, W=1500):
    return {"L": L, "W": W, "pieces": list(pieces)}


def poly(pid, verts, q=1):
    return {"id": pid, "quantity": q, "vertices": verts}


def circ(pid, r, q=1):
    return {"id": pid, "quantity": q, "radius": r}


def place(P, theta_deg=0.0, t=(0.0, 0.0)):
    """Q = t + Rot(theta) P (rotation about the origin)."""
    th = math.radians(theta_deg)
    c, s = math.cos(th), math.sin(th)
    return [[t[0] + c * x - s * y, t[1] + s * x + c * y] for x, y in P]


def pl(pid, verts, sid=1):
    return {"set_id": sid, "piece_id": pid, "vertices": verts}


def pc(pid, center, sid=1):
    return {"set_id": sid, "piece_id": pid, "center": list(center)}


def out(*placements):
    return {"placements": list(placements)}


def assert_valid(res, n=None):
    assert res["valid"], res["errors"]
    assert res["errors"] == []
    if n is not None:
        assert res["n"] == n


def assert_invalid(res, *substrings):
    assert not res["valid"]
    assert res["n"] == 0 and res["utilization"] == 0.0
    assert res["errors"]
    text = "\n".join(res["errors"])
    for s in substrings:
        assert s in text, text


# ---------------------------------------------------------------- statement examples

@pytest.mark.parametrize("name,n", [("example_output_n1.json", 1), ("example_output_n2.json", 2)])
def test_statement_examples(name, n):
    res = check(load("example_input.json"), load(name))
    assert_valid(res, n)
    a_set = 2 * 4800 + math.pi * 2500
    assert res["WA"] == pytest.approx(SHEET - n * a_set, abs=1e-6)
    assert res["utilization"] == pytest.approx(n * a_set / SHEET, rel=1e-12)


def test_empty_placements_valid():
    res = check(load("example_input.json"), out())
    assert_valid(res, 0)
    assert res["WA"] == SHEET


def test_missing_placements_key():
    assert_invalid(check(load("example_input.json"), {}), "placements")


def test_invalid_layout_scores_zero():
    o = load("example_output_n1.json")
    o["placements"][2]["center"] = [100, 50]  # circle overlaps rotated rect
    res = check(load("example_input.json"), o)
    assert_invalid(res, "gap violation")
    assert res["WA"] == SHEET


def test_cli_exit_codes():
    ok = subprocess.run([sys.executable, str(ROOT / "tools" / "checker.py"),
                         str(FIX / "example_input.json"), str(FIX / "example_output_n2.json")],
                        capture_output=True, text=True)
    assert ok.returncode == 0, ok.stdout + ok.stderr
    assert json.loads(ok.stdout)["n"] == 2
    bad = subprocess.run([sys.executable, str(ROOT / "tools" / "checker.py"),
                          str(FIX / "example_input.json"), str(FIX / "example_input.json")],
                         capture_output=True, text=True)
    assert bad.returncode == 1
    assert json.loads(bad.stdout)["valid"] is False


# ---------------------------------------------------------------- rigid fit

def test_rotated_copy_passes():
    I = inp(poly("L", LSHAPE))
    assert_valid(check(I, out(pl("L", place(LSHAPE, 37.123456789, (500, 500))))), 1)


@pytest.mark.parametrize("reverse", [False, True])
def test_mirrored_polygon_fails(reverse):
    I = inp(poly("L", LSHAPE))
    Q = [[200 - x, y + 10] for x, y in LSHAPE]
    if reverse:
        Q = Q[::-1]
    assert_invalid(check(I, out(pl("L", Q))), "not a rigid")


def test_mirrored_rectangle_fails():
    I = inp(poly("R", RECT))
    Q = [[200 - x, y] for x, y in RECT]  # same region as a rect, but clockwise order
    assert_invalid(check(I, out(pl("R", Q))), "not a rigid")


@pytest.mark.parametrize("shift", [1, 2, 3])
def test_vertex_order_cyclic_shift_fails(shift):
    # LSHAPE has no rotational symmetry, so no cyclic shift equals a rotation.
    I = inp(poly("L", LSHAPE))
    Q = place(LSHAPE, 0, (100, 100))
    Q = Q[shift:] + Q[:shift]
    assert_invalid(check(I, out(pl("L", Q))), "not a rigid")


def test_rectangle_shift_by_two_is_a_rotation():
    # Shifting a rectangle's vertex list by 2 equals a 180 degree rotation: a genuine rigid copy.
    I = inp(poly("R", RECT))
    Q = place(RECT, 0, (100, 100))
    assert_valid(check(I, out(pl("R", Q[2:] + Q[:2]))), 1)


def test_vertex_order_reversed_fails():
    I = inp(poly("L", LSHAPE))
    assert_invalid(check(I, out(pl("L", place(LSHAPE, 0, (100, 100))[::-1]))), "not a rigid")


def test_vertex_moved_1e5_fails():
    I = inp(poly("R", RECT))
    Q = place(RECT, 0, (100, 100))
    Q[2][0] += 1e-5
    assert_invalid(check(I, out(pl("R", Q))), "not a rigid")


def test_vertex_moved_1e7_passes():
    I = inp(poly("R", RECT))
    Q = place(RECT, 0, (100, 100))
    Q[2][0] += 1e-7
    assert_valid(check(I, out(pl("R", Q))), 1)


def test_wrong_vertex_count_fails():
    I = inp(poly("R", RECT))
    assert_invalid(check(I, out(pl("R", place(RECT, 0, (10, 10))[:3]))), "3 vertices, input has 4")


def test_scaled_copy_fails():
    I = inp(poly("R", RECT))
    Q = [[10 + 1.001 * x, 10 + 1.001 * y] for x, y in RECT]
    assert_invalid(check(I, out(pl("R", Q))), "not a rigid")


# ---------------------------------------------------------------- sheet bounds

def test_partly_outside_sheet_fails():
    I = inp(poly("R", RECT))
    assert_invalid(check(I, out(pl("R", place(RECT, 0, (5950, 100))))), "outside the sheet")


@pytest.mark.parametrize("dx,ok", [(-1e-7, True), (-1e-5, False)])
def test_left_edge_tolerance(dx, ok):
    I = inp(poly("R", RECT))
    res = check(I, out(pl("R", place(RECT, 0, (dx, 0)))))
    if ok:
        assert_valid(res, 1)
    else:
        assert_invalid(res, "outside the sheet")


@pytest.mark.parametrize("dy,ok", [(1e-7, True), (1e-5, False)])
def test_top_edge_tolerance(dy, ok):
    I = inp(poly("R", RECT))
    res = check(I, out(pl("R", place(RECT, 0, (100, 1420 + dy)))))
    assert res["valid"] is ok


@pytest.mark.parametrize("cx,ok", [(50 - 1e-7, True), (50 - 1e-5, False), (5950 + 1e-7, True)])
def test_circle_edge_tolerance(cx, ok):
    res = check(inp(circ("C", 50)), out(pc("C", (cx, 700))))
    assert res["valid"] is ok, res["errors"]


# ---------------------------------------------------------------- gaps

def two_rects(dx_gap, theta=0.0):
    """Two R1 copies; the second is placed `dx_gap` mm beyond the first along its x axis."""
    I = inp(poly("R", RECT, q=2))
    th = math.radians(theta)
    ux = (math.cos(th), math.sin(th))
    a = place(RECT, theta, (1000, 500))
    off = 60 + dx_gap
    b = place(RECT, theta, (1000 + off * ux[0], 500 + off * ux[1]))
    return I, out(pl("R", a), pl("R", b))


@pytest.mark.parametrize("theta", [0.0, 30.0, 123.456])
def test_gap_exactly_1_passes(theta):
    assert_valid(check(*two_rects(1.0, theta)), 1)


@pytest.mark.parametrize("theta", [0.0, 30.0, 123.456])
def test_gap_0999_fails(theta):
    assert_invalid(check(*two_rects(0.999, theta)), "gap violation (polygon-polygon)")


def test_touching_fails():
    assert_invalid(check(*two_rects(0.0)), "distance 0 <")


def test_overlap_fails():
    assert_invalid(check(*two_rects(-30.0)), "gap violation")


def test_corner_to_corner_diagonal():
    I = inp(poly("R", RECT, q=2))
    a = place(RECT, 0, (0, 0))
    d = 1 / math.sqrt(2)
    ok = check(I, out(pl("R", a), pl("R", place(RECT, 0, (60 + d + 1e-9, 80 + d + 1e-9)))))
    assert_valid(ok, 1)
    bad = check(I, out(pl("R", a), pl("R", place(RECT, 0, (60 + 0.7, 80 + 0.7)))))
    assert_invalid(bad, "gap violation")


def test_crossing_without_vertex_containment_fails():
    # A plus-sign overlap: no vertex of one lies inside the other.
    I = inp(poly("A", [[0, 0], [100, 0], [100, 10], [0, 10]]), poly("B", [[0, 0], [10, 0], [10, 100], [0, 100]]))
    res = check(I, out(pl("A", place([[0, 0], [100, 0], [100, 10], [0, 10]], 0, (100, 145))),
                       pl("B", place([[0, 0], [10, 0], [10, 100], [0, 100]], 0, (145, 100)))))
    assert_invalid(res, "distance 0 <")


def test_same_set_gap_checked():
    # Both pieces in the same set (set 1) still need the 1 mm gap.
    I, o = two_rects(0.5)
    assert {p["set_id"] for p in o["placements"]} == {1}
    assert_invalid(check(I, o), "gap violation")


def test_different_sets_gap_checked():
    I = inp(poly("R", RECT))
    o = out(pl("R", place(RECT, 0, (0, 0)), sid=1), pl("R", place(RECT, 0, (60.5, 0)), sid=2))
    assert_invalid(check(I, o), "gap violation")


def pocket_layout(sq_origin):
    I = inp(poly("U", USHAPE), poly("S", SQ50))
    return I, out(pl("U", place(USHAPE, 0, (100, 100))), pl("S", place(SQ50, 0, sq_origin)))


def test_inside_concave_pocket_1mm_passes():
    # pocket walls at x = 120 and 180, floor at y = 120; square 50x50 at (125, 121): gaps 5, 5, 1
    assert_valid(check(*pocket_layout((125, 121))), 1)


def test_inside_concave_pocket_halfmm_fails():
    assert_invalid(check(*pocket_layout((125, 120.5))), "gap violation")


def test_inside_concave_pocket_side_wall_halfmm_fails():
    assert_invalid(check(*pocket_layout((120.5, 140))), "gap violation")


def test_fully_contained_polygon_fails():
    I = inp(poly("U", USHAPE), poly("T", SQ10))
    res = check(I, out(pl("U", place(USHAPE, 0, (100, 100))), pl("T", place(SQ10, 0, (105, 105)))))
    assert_invalid(res, "distance 0 <")


@pytest.mark.parametrize("x2,ok", [(151.0, True), (150.999, False), (130.0, False)])
def test_circle_circle_gap(x2, ok):
    res = check(inp(circ("C", 50, q=2)), out(pc("C", (50, 50)), pc("C", (x2, 50))))
    assert res["valid"] is ok, res["errors"]
    if not ok:
        assert_invalid(res, "circle-circle")


def test_circle_inside_circle_fails():
    I = inp(circ("C", 100), circ("D", 10))
    assert_invalid(check(I, out(pc("C", (200, 200)), pc("D", (220, 200)))), "circle-circle")


@pytest.mark.parametrize("cx,ok", [(111.0, True), (110.999, False)])
def test_circle_polygon_gap_side(cx, ok):
    I = inp(poly("R", RECT), circ("C", 50))
    res = check(I, out(pl("R", place(RECT, 0, (0, 100))), pc("C", (cx, 140))))
    assert res["valid"] is ok, res["errors"]
    if not ok:
        assert_invalid(res, "circle-polygon")


def test_circle_polygon_gap_rotated_corner():
    I = inp(poly("R", RECT), circ("C", 50))
    R = place(RECT, 30, (500, 500))
    corner = np.array(R[2])  # vertex (60, 80) rotated
    u = (corner - np.mean(R, axis=0)) / np.linalg.norm(corner - np.mean(R, axis=0))
    ok = check(I, out(pl("R", R), pc("C", tuple(corner + u * 51.0))))
    assert_valid(ok, 1)
    bad = check(I, out(pl("R", R), pc("C", tuple(corner + u * 50.999))))
    assert_invalid(bad, "circle-polygon")


def test_circle_center_inside_polygon_fails():
    I = inp(poly("U", USHAPE), circ("C", 5))
    assert_invalid(check(I, out(pl("U", place(USHAPE, 0, (100, 100))), pc("C", (110, 110)))), "circle-polygon")


def test_polygon_inside_circle_fails():
    I = inp(poly("T", SQ10), circ("C", 100))
    assert_invalid(check(I, out(pc("C", (300, 300)), pl("T", place(SQ10, 0, (330, 300))))), "circle-polygon")


def test_circle_in_pocket():
    I = inp(poly("U", USHAPE), circ("C", 20))
    # pocket x in [120, 180], floor y = 120; circle centre x = 150 -> side gaps 10, floor gap cy - 20 - 120
    assert_valid(check(I, out(pl("U", place(USHAPE, 0, (100, 100))), pc("C", (150, 141)))), 1)
    assert_invalid(check(I, out(pl("U", place(USHAPE, 0, (100, 100))), pc("C", (150, 140.5)))),
                   "circle-polygon")


# ---------------------------------------------------------------- sets & fields

def ex_out():
    return load("example_output_n2.json")


def test_incomplete_set_fails():
    o = ex_out()
    del o["placements"][5]  # set 2 loses its circle
    assert_invalid(check(load("example_input.json"), o), "set 2: piece 'C1' placed 0 times, quantity is 1")


def test_extra_piece_in_set_fails():
    o = ex_out()
    o["placements"].append(pl("R1", place(RECT, 0, (1000, 1000)), sid=1))
    assert_invalid(check(load("example_input.json"), o), "set 1: piece 'R1' placed 3 times, quantity is 2")


@pytest.mark.parametrize("sid", [1.5, "1", None, True, 1.0, [1]])
def test_non_integer_set_id_fails(sid):
    o = ex_out()
    o["placements"][0]["set_id"] = sid
    assert_invalid(check(load("example_input.json"), o), "set_id must be an integer")


def test_missing_set_id_fails():
    o = ex_out()
    del o["placements"][0]["set_id"]
    assert_invalid(check(load("example_input.json"), o), "missing set_id")


def test_arbitrary_integer_set_ids_ok():
    o = ex_out()
    for p in o["placements"]:
        p["set_id"] = {1: 7, 2: -3}[p["set_id"]]
    assert_valid(check(load("example_input.json"), o), 2)


def test_unknown_piece_id_fails():
    o = ex_out()
    o["placements"][0]["piece_id"] = "R9"
    assert_invalid(check(load("example_input.json"), o), "unknown piece_id 'R9'")


def test_vertices_for_circle_fails():
    o = ex_out()
    o["placements"][2]["vertices"] = [[210, 0], [310, 0], [310, 100]]
    assert_invalid(check(load("example_input.json"), o), "circle piece must not have 'vertices'")


def test_center_for_polygon_fails():
    o = ex_out()
    o["placements"][0]["center"] = [30, 40]
    assert_invalid(check(load("example_input.json"), o), "polygon piece must not have 'center'")


def test_polygon_without_vertices_fails():
    o = ex_out()
    o["placements"][0] = {"set_id": 1, "piece_id": "R1", "center": [30, 40]}
    assert_invalid(check(load("example_input.json"), o), "polygon piece has no 'vertices'")


def test_bad_coordinates_fail():
    o = ex_out()
    o["placements"][0]["vertices"][1] = [60, "0"]
    assert_invalid(check(load("example_input.json"), o), "not a pair of finite numbers")
    o = ex_out()
    o["placements"][2]["center"] = [float("nan"), 50]
    assert_invalid(check(load("example_input.json"), o), "center is not a pair of finite numbers")


def test_max_errors_truncates():
    I = inp(poly("R", RECT, q=1))
    o = out(*[pl("R", place(RECT, 0, (10, 10)), sid=k) for k in range(30)])  # all stacked
    res = check(I, o, max_errors=5)
    assert len(res["errors"]) == 6 and res["errors"][-1].startswith("... and ")


# ---------------------------------------------------------------- large layouts

def grid_layout(inp_dict, L, W, spacing, seed=0, max_sets=None):
    """Shelf-pack full sets of rotated pieces by their rotated bounding boxes.

    Boxes are separated by `spacing` mm along the shelf and between shelves, so every pair of
    pieces is >= spacing apart. Pieces get random rotations. Returns (output, n_sets).
    """
    rng = np.random.default_rng(seed)
    types = [p for p in inp_dict["pieces"]]
    placements, n = [], 0
    x = y = shelf_h = 0.0
    while max_sets is None or n < max_sets:
        trial, state = [], (x, y, shelf_h)
        ok = True
        items = [(p["id"], np.array(p["vertices"], float)) for p in types for _ in range(p["quantity"])]
        for pid, P in items:
            th = rng.uniform(0, 2 * math.pi)
            c, s = math.cos(th), math.sin(th)
            R = np.column_stack([c * P[:, 0] - s * P[:, 1], s * P[:, 0] + c * P[:, 1]])
            lo, hi = R.min(axis=0), R.max(axis=0)
            w, h = hi - lo
            if x + w > L:
                x, y, shelf_h = 0.0, y + shelf_h + spacing, 0.0
            if y + h > W or x + w > L:
                ok = False
                break
            Q = R - lo + np.array([x, y])
            trial.append({"set_id": n + 1, "piece_id": pid, "vertices": Q.tolist()})
            x += w + spacing
            shelf_h = max(shelf_h, h)
        if not ok:
            x, y, shelf_h = state
            break
        placements.extend(trial)
        n += 1
    return {"placements": placements}, n


def nudge_pair(o, i, j, target):
    """Translate placement j rigidly toward i so their nearest points are `target` apart."""
    A = shapely.polygons(o["placements"][i]["vertices"])
    B = shapely.polygons(o["placements"][j]["vertices"])
    line = shapely.shortest_line(B, A)
    (bx, by), (ax, ay) = line.coords
    d = math.hypot(ax - bx, ay - by)
    ux, uy = (ax - bx) / d, (ay - by) / d
    t = d - target
    o["placements"][j]["vertices"] = [[vx + t * ux, vy + t * uy] for vx, vy in o["placements"][j]["vertices"]]
    return shapely.distance(A, shapely.polygons(o["placements"][j]["vertices"]))


def _real_input():
    f = DATA / "set_000000.json"
    if not f.exists():
        pytest.skip("dataset not present")
    return json.loads(f.read_text(encoding="utf-8"))


def test_large_layout_real_pieces(capsys):
    I = _real_input()
    o, n = grid_layout(I, I["L"], I["W"], spacing=1.0)
    assert n >= 1
    t0 = time.perf_counter()
    res = check(I, o)
    dt = time.perf_counter() - t0
    assert_valid(res, n)
    with capsys.disabled():
        print(f"\n[large layout set_000000] {len(o['placements'])} pieces, n={n}, check {dt:.3f}s")
    # Nudge two shelf neighbours to a 0.5 mm gap.
    o2 = copy.deepcopy(o)
    d_new = nudge_pair(o2, 0, 1, 0.5)
    assert d_new <= 0.5 + 1e-9
    res2 = check(I, o2)
    assert_invalid(res2, "placement #0 ", "placement #1 ", "gap violation")


def test_large_layout_1500_pieces_runtime(capsys):
    I = _real_input()
    sets_needed = math.ceil(1500 / sum(p["quantity"] for p in I["pieces"]))
    big = dict(I, L=150000.0)  # longer sheet so ~1500 real pieces fit at 1 mm spacing
    o, n = grid_layout(big, big["L"], big["W"], spacing=1.0, seed=1, max_sets=sets_needed)
    assert n == sets_needed
    t0 = time.perf_counter()
    res = check(big, o)
    dt = time.perf_counter() - t0
    assert_valid(res, n)
    with capsys.disabled():
        nv = sum(len(p["vertices"]) for p in o["placements"])
        print(f"\n[perf] {len(o['placements'])} pieces, {nv} vertices, n={n}, check {dt:.3f}s")
    assert dt < 5.0


# ---------------------------------------------------------------- cross-checks

def _seg_dist_min(A, B):
    """Min distance from vertices of A to segments of B and vice versa (numpy, independent of GEOS).
    Equals the polygon distance when the two polygons neither intersect nor nest."""
    def pts_to_segs(P, S):
        a, b = S, np.roll(S, -1, axis=0)
        ab = b - a
        ap = P[:, None, :] - a[None, :, :]
        t = np.clip((ap * ab).sum(-1) / (ab * ab).sum(-1), 0.0, 1.0)
        proj = a[None] + t[..., None] * ab[None]
        return np.sqrt(((P[:, None, :] - proj) ** 2).sum(-1)).min()
    return min(pts_to_segs(A, B), pts_to_segs(B, A))


def test_geos_distance_matches_numpy_near_1mm():
    I = _real_input()
    rng = np.random.default_rng(7)
    polys = [np.array(p["vertices"], float) for p in I["pieces"]]
    for _ in range(200):
        Pa, Pb = polys[rng.integers(len(polys))], polys[rng.integers(len(polys))]
        A = np.array(place(Pa.tolist(), rng.uniform(0, 360), (0, 0)))
        B0 = np.array(place(Pb.tolist(), rng.uniform(0, 360), (0, 0)))
        # slide B along a random direction until it is just about 1 mm away from A
        ang = rng.uniform(0, 2 * math.pi)
        u = np.array([math.cos(ang), math.sin(ang)])
        lo, hi = 0.0, 2000.0
        gA = shapely.polygons(A)
        for _ in range(60):
            mid = 0.5 * (lo + hi)
            if shapely.distance(gA, shapely.polygons(B0 + mid * u)) < 1.0:
                lo = mid
            else:
                hi = mid
        B = B0 + (hi + rng.uniform(-0.01, 0.01)) * u
        dg = shapely.distance(gA, shapely.polygons(B))
        if dg > 0:
            assert abs(dg - _seg_dist_min(A, B)) < 1e-9


def test_broad_phase_finds_all_violations():
    rng = np.random.default_rng(3)
    I = inp(poly("L", LSHAPE), circ("C", 15))
    placements, geoms = [], []
    for k in range(120):
        if k % 4 == 0:
            c = rng.uniform(20, 580, 2)
            placements.append(pc("C", c, sid=k))
            geoms.append(("c", c))
        else:
            Q = np.array(place(LSHAPE, rng.uniform(0, 360), (0, 0)))
            Q += rng.uniform(100, 500, 2) - Q.mean(axis=0)
            placements.append(pl("L", Q.tolist(), sid=k))
            geoms.append(("p", shapely.polygons(Q)))
    # brute force over all pairs
    expected = set()
    for i in range(len(geoms)):
        for j in range(i + 1, len(geoms)):
            (ki, gi), (kj, gj) = geoms[i], geoms[j]
            if ki == "p" and kj == "p":
                d = shapely.distance(gi, gj)
            elif ki == "c" and kj == "c":
                d = math.hypot(*(gi - gj)) - 30
            else:
                c, g = (gi, gj) if ki == "c" else (gj, gi)
                d = shapely.distance(shapely.points(c), g) - 15
            if d < 1 - 1e-6:
                expected.add((i, j))
    res = check(I, out(*placements), max_errors=None)
    found = set()
    for e in res["errors"]:
        m = re.match(r"gap violation \(.*?\): placement #(\d+) .* placement #(\d+) ", e)
        if m:
            found.add((int(m.group(1)), int(m.group(2))))
    assert expected and found == expected  # sets are incomplete here too; only gap pairs compared
