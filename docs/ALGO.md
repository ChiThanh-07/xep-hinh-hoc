# ALGO — chosen algorithm (task 3)

Status: decided by task 3 from measurements in `research/` (raw numbers: `research/results.md`).
Read with `docs/SPEC.md` (problem, geometry model §5) — this file refines SPEC §6 and is the
implementation reference for tasks 4, 5 and 7.

## 0. Decisions at a glance

| Question | Decision | Evidence (research/results.md) |
|---|---|---|
| Collision representation | **Hybrid.** Construction uses **no-fit polygons (NFP)** built with Clipper2 Minkowski sums on a discrete rotation set; local search and the validator use **direct polygon–polygon tests** (uniform-grid broad phase, pole fail-fast, edge test filtered to the AABB-overlap box, point-in-polygon for containment). | NFP-BLF prototype: exact contact positions, 0 invalid layouts in all 732 validated prototype layouts after the NFP cleanup and candidate verification. Direct test in C++: 0.48 µs per near pair on simplified shapes. |
| Gap handling | Two inflated shapes per type: `colShape` = outward-simplified miter offset by 0.501 mm, `nfpShape` = `colShape` offset outward by 0.001 mm (miter). Pieces are feasible when `colShape`s do not intersect; the validator checks the original shapes at ≥ 1.0001 mm. | Miter/square joins are circumscribed, so the offsets are supersets of the exact 0.5 mm offset. The 0.5 mm offset costs 1.0–2.9 % of the set area (mean 1.6 %). |
| Simplification | **Inflation-only greedy simplification with a 0.25 % area budget** (jagua-rs style). No convex decomposition. | Vertices fall from 41.4 to 14.0 on average (p90 24). The C++ collision test is 3.2× faster and NFPs are 17× faster. BLF density drops 0.3 pp, which is inside the noise. 2 % costs 0.7–1 pp. |
| Rotations | **Small discrete sets, chosen per portfolio variant.** `in4` = input angle + k·90° is the main policy; `in2` = input + {0°, 180°}. Two geometric policies are insurance against rotated hidden outlines: `hull4` (longest convex-hull edge on x, + k·90°) and `mbr4` (long side of the min-area bounding rectangle on x, + k·90°). Circles use {0}. Phase 2 samples from the start variant's set; continuous fine rotation is optional (flag, task 7 decides by benchmark). | n-search on 32 files, mean n/ub_gap: in4 0.788–0.790, in2 0.773, mbr4 0.737, union of all (`mix`) 0.737. Greedy placement picks bad tilts when offered more angles (8 angles −0.2 pp, ±3° tilts −0.7 pp density). The input orientation of the training pieces is grain-aligned and cannot be recovered from geometry (MBR or dominant edge direction is within 0.5° of it for only 40 % of pieces). |
| Construction | **NFP bottom-left-fill on the joint item list of N sets (area or length descending)** in a strip of width 1500. n0 is the largest N with used length ≤ 6000. It runs as a **portfolio** of variants (rotation policy × order × placement criterion), one per thread, and keeps the best. | 32 files: best single variant n/ub_gap 0.790, portfolio of 6 variants 0.800 (utilisation 76.4 %). At fixed N, best of 45 variants gives 78.6 % strip density against 75.6 % for one. 180° pair clusters (−2 pp) and set-by-set order (−1.3 pp) are rejected. |
| Improvement | **Strip-shrink exploration + guided local search (GLS) overlap minimisation** in the style of sparrow (Gardeyn, Vanden Berghe & Wauters 2025). Target N = best+1: append one set at the right end, then shrink the strip toward 6000 while separating overlaps. On success, go to N+1. Use the pole-based overlap proxy and GLS pair weights. | Python PoC (9 instances, 72–102 pieces, 900 s): density +2.1 to +19.4 pp over BLF, 0 gap violations; +3.6 pp mean where BLF was already ≥ 75 %, still rising at the end. Set-cluster tiling never beat joint packing (12 files). |
| Threads | Phase 1 runs a portfolio of BLF variants. Phase 2 runs independent explorer workers that share the best solution. With `--threads 1` the same algorithm runs serially. | — |
| Stop | n = `ub_gap` (provable), time limit, or optional stall rule. | — |

## 1. Data facts that drive the design (1000 training files)

| Quantity | Range (p10 / median / p90) |
|---|---|
| A_set | 201 518 – 1 350 210 mm² (246 k / 420 k / 745 k) |
| pieces per set / types | 9–40 (15 / 25 / 35) / 6–16 |
| ub = ⌊L·W / A_set⌋ | 6–44 (12 / 21 / 36) |
| ub_gap (see below) | 6–43 (11 / 21 / 35); lower than ub in 361 files |
| pieces on the sheet at ub | 180–1428 (299 / 483 / 832) |
| vertices per piece | 4–96, mean 41 (the statement says 52–75; the code must accept 3–256) |
| largest piece, min-area bounding rectangle | length 326–561 mm, width 104–249 mm (≤ 583 mm diameter, so every piece fits across W at any angle) |
| area / convex-hull area | weighted mean ≈ 0.89 (pieces are mostly convex-ish, with some deep notches) |
| one set as a share of the sheet | 2.2 %–15 %, so each extra set needs that much more utilisation |
| input orientation | the longest edge lies within 1° of an axis for 42 % of pieces and within 5° for 79 % (grain-aligned patterns) |

**Gap-aware upper bound.** With exact 0.5 mm offsets, the inflated pieces are pairwise
interior-disjoint and lie inside the sheet grown by 0.5 mm on every side. So
`ub_gap = ⌊(L+1)(W+1) / Σ q·(A + 0.5·perimeter + π·0.25)⌋` is a valid upper bound and the solver
stops when it reaches it. Inflation costs 1.04–2.88 % of A_set (mean 1.61 %).

**Orchestrator correction.** `A + 0.5·perimeter + π·0.25` (Steiner) is exact only for convex
pieces; at reflex corners the true 0.5 mm offset has *less* area, so this formula can make
`ub_gap` too small and stop the solver below a feasible n. In the solver, compute the inflated
area per type from a Clipper2 **round** offset by 0.5 mm (its inscribed arcs give a lower bound
on the true offset area), use that in `ub_gap`, and never let `ub_gap` exceed `ub`. The Steiner
version in `tools/bench.py` is only a reporting metric.

## 2. Geometry model and tolerances (refines SPEC §5)

Units are mm, in double precision. Clipper2 works on int64 with scale `K = 1e4` (0.1 µm).

**Local frame.** For each type, `c` = shoelace centroid of the input polygon `P`, and
`local = P − c`. A placement is `(θ, p)`: world = `p + Rot(θ)·local`, so `p` is the world
position of the centroid. Output vertex `i` is `Q_i = p + Rot(θ)·(P_i − c)`, computed from the
original input vertices in double and printed with `%.12f`. Circles have `local` = the centre,
and the output `center = p`.

**Shapes per type** (computed once, in the local frame):

1. `orig` — the input polygon in the local frame. Used for containment, the final validator and output.
2. `colShape` — `simplifyOutward(inflateMiter(orig, 0.501), 0.0025)`. Clipper2 `InflatePaths` with
   `JoinType::Miter`, `miter_limit = 2` (beyond the limit Clipper squares the corner at distance δ
   from the vertex, which is tangent to the true arc, so the result is still a superset),
   `EndType::Polygon`, **precision 4** (the `PathsD` overload defaults to 2, a 0.01 mm grid, which
   is coarser than the safety margin, so always pass 4). If the offset returns several loops, keep
   the outer loop only (filling a closed-up inlet keeps it a superset). This shape is a superset of
   the exact 0.501 mm offset and is used by every collision test (phase 2, BLF verification).
3. `nfpShape` — `inflateMiter(colShape, +0.001)`. An outward miter offset is a superset of the exact
   dilation, so `nfpShape ⊇ colShape ⊕ disk(0.001)`. Every BLF contact (touching `nfpShape`s)
   therefore leaves ≥ 2 µm between `colShape`s, and the direct test never rejects a true BLF
   contact. Used only for NFPs in phase 1. Do not derive `colShape` from `nfpShape` by an *inward*
   miter offset: at reflex corners an inward miter is a subset of the exact erosion, so the
   superset guarantee would break by up to 0.4 µm.
4. `poles` — up to 10 inscribed circles of `colShape`. Algorithm: polylabel (Agafonkin 2016)
   with previous poles treated as holes. Stop at 10 poles, at 90 % area coverage, or when the next
   radius is < 5 % of the first. Used for fail-fast collision and the overlap proxy.
5. `diam` = 2·max‖v‖ over `colShape` vertices; `lam` = √area(convex hull of `colShape`).
6. Circle types: `nfpShape` / `colShape` are regular 32-gons that circumscribe the circle of radius
   r+0.502 / r+0.501 (vertex radius R / cos(π/32)). There is one pole (r+0.501), `R_t = {0}`, and
   the validator is analytic.

**Outward simplification** (`simplifyOutward(ring, frac)`). Greedy loop. At each step, list every
elementary operation that only adds area:
(a) remove a reflex or collinear vertex b (adds triangle a-b-c);
(b) remove a convex edge b–c whose neighbours a–b and c–d are both convex, by extending a→b and d→c
to their intersection q (q must lie beyond b on ray a→b and beyond c on ray d→c; adds triangle b-q-c).
Take the operation with the smallest added area whose result is still a simple polygon. Stop when
the next one would push the cumulative added area above `frac·area(original ring)` or when 4
vertices are left. Each accepted result is the old polygon ∪ a triangle that lies outside it, so
the result is always a superset (Gardeyn et al. 2025, jagua-rs, use the same idea).
Implementation: O(n²) per step is fine (n ≤ 256, run once per type).

**Feasibility semantics.**

* Search: a layout is feasible when no two `colShape`s intersect (touching counts as intersecting,
  which is conservative) and every `orig` lies inside the container.
* Containment is never penalised. Every sampled position is clamped into the inner-fit rectangle
  `IFP(t, θ) = [−minx(θ)+1e-7, Lc − maxx(θ)−1e-7] × [−miny(θ)+1e-7, W − maxy(θ)−1e-7]`, where
  min/max come from `orig` rotated by θ and `Lc` is the current container length.
* Final validator (original shapes, double): every pair has distance ≥ **1.0001**; every vertex
  lies in [−1e-9, L+1e-9] × [−1e-9, W+1e-9]; circles are checked analytically. By construction
  the distance is ≥ 1.002 minus Clipper rounding (~0.3 µm), so the validator should never fire.
  If it does, drop the offending sets (§6) rather than output a violation.
* The checker allows 1 − 1e-6 and [−1e-6, L+1e-6]. Printing with 12 decimals moves coordinates by
  ≤ 5e-13, and the checker's rigid fit by ~1e-10, both negligible against our margins.

## 3. Pipeline and time budget (default `--time 60`, 16 threads)

```
read JSON ─► preprocess types ─► PHASE 1: BLF portfolio ─► PHASE 2: shrink+GLS for N=best+1,+2… ─► validate ─► write
             (shapes, R_t,        (threads = variants,       (threads = explorer workers,
              poles, ub_gap)       N-search per variant)       shared incumbent)
```

| Step | Budget | Notes |
|---|---|---|
| Parse + preprocess | ≤ 0.5 s | inflate/simplify/poles per type (≤ 30 types), ub_gap |
| Phase 1 (construction) | until all variants finish or **12 s** | NFP cache shared (lazy, thread-safe) |
| Phase 2 (improvement) | until `time − 2.5 s` | stops early when N = ub_gap |
| Validation + output | ≤ 1 s (reserved 2.5 s) | validator ~0.1–0.5 s for 1400 pieces |

A watchdog checks the clock in every inner loop (at least every 10 ms). The best validated solution
is always kept, so the program can exit at any moment with a valid answer (initially the empty
layout, n = 0).

## 4. Phase 1 — NFP bottom-left-fill portfolio (task 5)

**Items.** For a target N: all pieces of N sets (q_t·N copies of each type), sorted by the variant's
order. Set labels are assigned only at output (§6).

**Kinds and NFPs.** kind = (type t, angle index a). `NFP(kA, kB)` is the set of offsets
`p_B − p_A` where `nfpShape(kB)` would overlap `nfpShape(kA)`. With A = rotated `nfpShape` of kA
and B = rotated `nfpShape` of kB, both as Path64 at scale K:

```
loops = Union( MinkowskiSum(A, −B, closed=true)   // Clipper2: union of edge quads = sum of boundaries
               ∪ (A − B[0]) ∪ (−B + A[0]) , NonZero)   // fill the interior (the quads only cover the boundary band)
loops = SimplifyPaths/Union again with NonZero         // split bow-ties into simple loops
drop hole loops with |area| < 100 mm²                  // sliver artefacts; dropping a hole only enlarges the forbidden set (safe)
```

Cache NFPs in a thread-safe map keyed by (kA, kB), computed lazily (or eagerly in parallel when
Σ_t|R_t| ≤ 64). Measured on simplified shapes: ~30 NFP vertices, 1.7 ms each in pyclipper
including Python overhead; expect ≤ 0.3 ms in C++. On unsimplified shapes they cost 30 ms each,
which is why simplification is mandatory.

**Strip-region BLF.** The container is [0, Lmax] × [0, W] with Lmax = 3·L, so the strip is
effectively unbounded. `R_t` is the angle list of type t under the variant's policy. For an item of type t, for each angle a in `R_t`:

1. `IFP` rectangle for (t, a) (above, in K units, shrunk by 1 unit).
2. The reference x-axis is cut into strips of width `S_w = 120 mm`. Start at strip `ptr[kind]`
   (initially the strip that contains IFP.x0). Free space only shrinks, so a strip that was empty
   for a kind stays empty.
3. region = `(IFP ∩ strip) − ∪_j (NFP(kind_j, kind) + p_j)` over placed parts j whose translated
   NFP bounding box meets the strip rectangle. Use a Clipper64 Difference with NonZero. Find
   candidate j quickly with x-buckets of placed parts (bucket width S_w by world `nfpShape`
   x-range).
4. If the region is empty, set `ptr[kind]++` and repeat. Otherwise sort the region vertices by
   (x, y) and take the first one that passes verification: the direct `colShape` collision test
   against grid neighbours. This is a safety net against Clipper artefacts. In the prototype,
   before the bow-tie cleanup, 1 layout in 168 contained an overlap. After the cleanup, and with a
   3 µm tolerance for rounding-level contacts, no candidate was rejected. Because
   `nfpShape = colShape ⊕ 0.001`, a true contact keeps ~2 µm of clearance in `colShape` geometry,
   so the direct test accepts it without any tolerance tuning.

Choose the angle by the criterion of the variant: `right` = minimise `p.x + maxx_orig(θ)` (the
rightmost point of the piece), `left` = minimise `p.x + minx_orig(θ)`. Break ties by lower
`p.y + miny_orig(θ)`. Commit the placement: add it to the placed list, the x-buckets and the
collision grid.

**N-search per variant.** N starts at `clamp(round(0.79·ub_gap), 1, ub_gap)` (measured mean n/ub_gap 0.79). Run BLF(N). If the
used length ℓ ≤ 6000, try N+1, otherwise N−1. Stop at the first change of sign or at ub_gap. The
result is `n_v` and every layout it built, keyed by N: `F_v` for `n_v` (feasible) and the strip
layouts with ℓ > 6000, which are phase 2 starts. Use at most 5 BLF runs per variant.

**Variants** (thread k runs variant k mod 16; deterministic list):

| # | rotation policy | order | criterion | measured n/ub_gap (32 files) |
|---|---|---|---|---|
| 0 | in4 | area desc | right | 0.788 (best or tied on 25/32 files) |
| 1 | in4 | length desc (longest MBR side) | right | 0.790 (24/32) |
| 2 | in2 | area desc | right | 0.773 (14/32) |
| 3 | in4 | area desc | left | 0.773 (14/32) |
| 4 | in2 | length desc | right | — |
| 5 | hull4 | area desc | right | — (insurance for rotated inputs) |
| 6 | mbr4 | area desc | right | 0.737 (9/32) |
| 7 | in4 | area desc, seeded perturbation | right | — |
| 8–15 | variants 0–7, with the order perturbed by the thread's seed: walk the list and swap neighbouring items of *different* types with p = 0.15 (swapping identical pieces changes nothing) | | | |

Variants differ by ±2–3 pp of density on a single file, in both directions (BLF is chaotic). The
portfolio maximum gains about +0.01·ub_gap in n over the best single variant, and +3 pp density
at fixed N. Do not offer the union of all angle policies to one greedy run. "mix" scored 0.737
because the greedy right-edge criterion then picks slightly tilted angles that break the
complementary shapes of grain-aligned pieces.

**Complexity.** Per placement: |R_t| × (≥ 1) region computations, each a Clipper difference with
~10–40 clip loops of ~30 vertices, roughly 50–200 µs. That is 0.5–2 ms per placement and
0.3–3 s per BLF run for 200–1400 pieces. The Python prototype takes 1–15 s per run.

## 5. Phase 2 — strip-shrink + GLS overlap minimisation (task 7)

Adapted from sparrow (Gardeyn, Vanden Berghe & Wauters 2025). That method turns length
minimisation into a sequence of feasibility problems and removes collisions with guided local
search (Voudouris & Tsang; for nesting see Egeblad et al. 2007 and Umetani et al. 2009).

### 5.1 State and data structures

* `Item {type, angle θ (double; usually one of R_t), p (centroid), cached world colShape ring + AABB + world poles}`.
* `Grid`: uniform cells of `cell = max(40, 0.5·median diam)` mm over [0, 3L] × [0, W]. Each cell
  holds a `vector<int>` of item ids whose `colShape` AABB touches it; a stamp array dedupes
  query results.
* `pairs`: hash map (i<j) → current overlap `o_ij` for colliding pairs, and per-item partner lists.
  Total `z = Σ o_ij`.
* `w`: hash map (i<j) → GLS weight ≥ 1 (absent means 1). Reset at the start of every `separate`.
* Container length `Lc`. Every pose is clamped into `IFP(t, θ, Lc)`.

### 5.2 Overlap proxy (sparrow, eq. 5–7)

Compute it only when the exact test says the `colShape`s collide (otherwise 0):

```
for every pole pair (a in A, b in B) in world coordinates:
    δ  = r_a + r_b − |c_a − c_b|
    ε  = 0.01 · max(diam_A, diam_B)
    δ' = δ                     if δ ≥ ε
         ε² / (−δ + 2ε)        otherwise          // continuous, > 0, so collisions in pole-free ears still count
    α += δ' · min(2 r_a, 2 r_b)
o_AB = sqrt(α) · sqrt(lam_A · lam_B)
```

### 5.3 Collision test (shared with BLF verification and the validator's broad phase)

`collide(A, B)`: (1) AABB overlap, else false. (2) Pole fail-fast: if any pole pair overlaps
(`|c_a − c_b| < r_a + r_b`), true. (3) Restrict to edges whose bounding box meets the
AABB-intersection box; test edge pairs with an orientation-based closed-segment test, early exit.
(4) No edge crossings: test whether A's first vertex is inside B or B's first vertex is inside A
(ray casting). Measured: 0.48 µs per near pair at 25 vertices and 1.5 µs at 82 vertices
(filtered), versus 12 µs naive.

### 5.4 Move: `searchPosition(i)`

1. `best` = evaluate the current pose.
2. Evaluate **32 diverse samples**: θ uniform in R_t and p uniform in IFP(t, θ, Lc).
3. Evaluate **32 focused samples**: θ = current with probability 0.8, else uniform in R_t;
   p = current + uniform([−0.5·diam, 0.5·diam]²), clamped into the IFP.
4. Keep the 3 best distinct poses (different θ, or |Δp| > 0.1·diam). Refine each with adaptive
   coordinate descent (in the spirit of Loshchilov et al. 2011): steps `sx = sy = 0.1·diam`. Try
   ±x, ±y in random order and accept the first improvement, then multiply that axis's step by 1.5
   (cap 0.5·diam). When no direction improves, halve both steps. Stop when steps < 0.01 mm, after
   60 evaluations, or when the value reaches 0. If `--free-rot` is on, also try θ ± Δθ
   (Δθ from 1° down to 0.02°).
5. Move item i to the best pose found. The current pose is a candidate, so the weighted value never
   increases.

Evaluate a pose with `Σ_j w_ij · o_ij` over grid neighbours j. Pass the current best as an upper
bound and abandon the evaluation as soon as the partial sum exceeds it.

### 5.5 `separate(state, Lc)` — GLS

```
w := {}                       // all weights 1
best := state, zbest := z(state)
strikes := 0
while strikes < Kmax (=3):
    noImp := 0; improved := false
    while noImp < Nmax (=200 exploration, 100 final squeeze):
        C := items with any collision; if C empty: return FEASIBLE(state)
        for i in shuffle(C): searchPosition(i)
        // GLS weights (sparrow Alg. 8): e_max = max o_ij over colliding pairs
        for colliding (i,j): w_ij := max(1, w_ij · (1.2 + 0.8 · o_ij / e_max))
        for other stored (i,j): w_ij := max(1, 0.95 · w_ij)
        if z(state) < zbest: best := state; zbest := z; noImp := 0; improved := true
        else noImp++
        if timeUp(): return best (infeasible)
    strikes := improved ? 0 : strikes + 1
    state := best (keep w)
return INFEASIBLE(best)
```

### 5.6 `explore(N)` — strip shrink toward L = 6000

```
F := feasible layout for N-1 sets (incumbent) ; G := F + one more set appended to the right
     (BLF of the new set's pieces in [ℓ(F)+1.002, ∞) × [0, W], the existing pieces as a wall)
     — for the first N = n0+1, worker k uses variant (k mod 16)'s phase-1 BLF layout for exactly
       n0+1 sets if its N-search produced one; otherwise it appends a set to the incumbent as above
ℓbest := used length of G (feasible as a strip packing); bestFeas := G; r := 1 %
loop until timeUp:
    if ℓbest ≤ L: publish N as solved (validate first); return
    ℓtry := max(L, ℓbest·(1−r))
    s := bestFeas; s.Lc := ℓtry; clamp every item into its IFP (items beyond ℓtry slide left)
    if separate(s, ℓtry) is feasible: bestFeas := s; ℓbest := used length(s); r := min(2 %, 1.5·r)
    else: r := max(0.1 %, r/2); fails++
        if fails ≥ 3 at r = 0.1 %: disrupt bestFeas (swap the poses of two large items of different
        types whose AABBs are similar, then separate at ℓbest to restore feasibility); fails := 0
```

`used length` = max over items of `p.x + maxx_orig(θ)`.

### 5.7 Threads, determinism, stopping

* **Workers.** T = `--threads` (default = hardware threads, capped at 16). Worker k owns its state
  and an RNG seeded with `splitmix64(seed, k, N)`. For the first N (= n0+1), each worker picks its
  start as described in §5.6. All workers explore the same N. The first worker that reaches ℓ ≤ 6000
  validates and publishes (mutex + atomic `solvedN`). Workers poll `solvedN` once per GLS
  iteration and restart on `solvedN+1` from the published layout, each appending the new set with
  its own seeded order.
* **Determinism.** `--seed` fixes every RNG. `--threads 1` plus an iteration budget (`--iters`,
  for tests) is bit-reproducible. With a time budget the result depends on how far the search
  got. That is acceptable for the contest and documented.
* **Stopping.** N = ub_gap (no better answer exists). Time = `--time − 2.5 s`. Optional
  `--stall S`: stop if ℓbest has not improved by ≥ 0.05 % for S seconds (default off; see §11,
  question 2).

### 5.8 Cost estimate

One evaluation = grid query (~6–10 neighbours) × (AABB + poles + ~0.3–0.5 µs narrow phase), so
about 2–5 µs. One move is about 64 samples + 3·60 descent evaluations ≈ 250 evaluations ≈ 1 ms.
One GLS iteration moves the colliding items (typically 10–60), so 10–60 ms. The Python PoC
reached ~4 k evaluations/s. The C++ target is ≥ 300 k/s per thread, about 100× more search per
second; task 7 must measure and report it.

## 6. Set assignment, validation, output (tasks 4/5)

* **Set ids.** For each type t, sort its placed copies by (x, y) and give copy k the set
  `k / q_t + 1`. Every set is complete by construction (the layout holds exactly N·q_t copies of
  type t).
* **Validator** (`validate()`; task 4). (1) Recompute every Q from (θ, p) and the input
  vertices. (2) Rigid-fit self-check in checker style (vertex mean + complex rotation): deviation
  ≤ 1e-9. (3) Bounds within [−1e-9, L+1e-9] × [−1e-9, W+1e-9]. (4) Grid broad phase over
  AABBs grown by 1.0001. (5) For each candidate pair, the exact polygon distance (0 if edges cross
  or one contains the other; otherwise the minimum segment–segment distance) must be ≥ 1.0001.
  Circle–polygon uses the centre-to-polygon distance minus r (0 if the centre is inside);
  circle–circle is analytic. (6) Set completeness.
* **Repair.** While violations remain, drop the set id that appears in the most violating pairs.
  This always ends with a valid layout (n may drop). Log it loudly: it means a bug.
* **Output.** `{"placements":[{"set_id", "piece_id", "vertices": [[x,y],…]} | {"set_id", "piece_id", "center": [x,y]}]}`
  with `%.12f`. Print the summary to stderr: n, ub, ub_gap, utilisation, phase-1 n0, time.

## 7. Evidence summary (details and raw tables in `research/results.md`)

* Simplification at 0.25 %: 41.4 → 14.0 vertices; area +0.16 % mean / 0.25 % max; NFP 30 → 1.7 ms;
  C++ collision 1.54 → 0.48 µs.
* BLF (Python prototype, 12 diverse files, fixed N ≈ 0.75·ub_gap, 3 order seeds): strip density
  75–78 % per variant, 78.6 % best-of-portfolio. 0 invalid layouts after NFP cleanup and candidate
  verification.
* BLF n vs ub_gap (32 files): best single variant 0.790, 6-variant portfolio **0.800** (utilisation
  76.4 %); input-orientation variants 0.800 against geometric-only 0.744.
* GLS proof of concept (Python, 900 s, 72–102 pieces): every instance improved, by +2.1 to +19.4 pp
  (mean +8.0; +3.6 where BLF ≥ 75 %); 0 gap violations on the original shapes.
* Set-cluster tiling (k sets packed alone and repeated): never better than joint packing (equal on
  4 of 12 files, worse on 8).

## 8. Expected results, risks, fallbacks

**Expected.** Phase 1 alone: utilisation ≈ 76 %, n ≈ 0.80·ub_gap. That is the measured Python
portfolio; C++ should match it, since it is the same algorithm. Phase 2 in C++ for ~45 s: the PoC
and the compute scaling (results.md §6) suggest **+3 to +5 pp**, so 79–82 % and n ≈ 0.84–0.87·ub_gap.
In sets: about +1 on the median file (one set = 4.7 % of the sheet), +1 to +2 on small-A files
(2.2–3 % per set), often +0 on the largest sets (9–15 % per set). The stretch goal after tuning is
≥ 85 %. Trouser markers in the literature reach 88–92 % (sparrow on TROUSERS: 91.7 % in 20 min,
64 pieces, no gap), but we have a 1 mm gap (−1.6 % area), 60 s and 5–20× more pieces.

| Risk | Mitigation / fallback |
|---|---|
| GLS too slow on 800–1400 pieces | Window mode: only items with x > ℓtry − 2·W may move and diverse samples are drawn from that window; the rest are static obstacles in the grid. Lower sample counts (16+16). |
| Clipper NFP artefacts (slivers, bow-ties) | Cleanup + candidate verification with the direct test + final validator. Never trust a region vertex alone. |
| Validator finds a violation | Drop sets (n−1), keep the earlier validated incumbent; the bug is logged. |
| Hidden tests: circles, 256-vertex outlines, 30 types | Circles are 32-gons in search and analytic in the validator. Simplification keeps vertex counts low. Every policy has ≤ 4 angles per type, so one policy needs at most (4·30)² = 14 400 NFPs, built lazily (~0.2 ms each in C++), and only the pairs that actually meet. |
| Rotated hidden outlines | The input orientation is the strongest prior on training data. If the hidden outlines are randomly rotated, only the geometric variants (hull4, mbr4) stay meaningful, and they are measured ~5 % worse (n/ub_gap 0.744 against 0.800). Phase 2, especially with `--free-rot`, should recover part of that. Keep the two geometric variants in the portfolio. |
| Unknown timing method / slower judge machine | `--threads` and `--time` flags; the watchdog keeps an answer ready; default 60 s ≪ 120 s. |
| Phase 2 not ready in time | Phase 1 alone is a complete, validated solver (task 5 DoD). |

## 9. Implementation briefs

### Task 4 — geometry core + strict validator (Careful)

Files: `solver/src/geom/{vec.hpp, polygon.hpp/.cpp, offset.hpp/.cpp, poles.hpp/.cpp}`,
`solver/src/collide/{collide.hpp/.cpp, grid.hpp/.cpp}`, `solver/src/validate/validate.hpp/.cpp`,
`solver/src/io/{problem.hpp/.cpp}` (problem model + JSON read/write), tests in
`solver/tests/`. Add the new sources to CMake (`nest` and `nest_tests`). No new dependencies.

```cpp
namespace geom {
struct Vec2 { double x, y; };               // + - * dot cross, norm
using Ring = std::vector<Vec2>;             // CCW, no closing duplicate
struct AABB { double x0, y0, x1, y1; };
struct Circle { Vec2 c; double r; };
double signedArea(const Ring&);
Vec2   centroid(const Ring&);               // shoelace centroid
Ring   rotated(const Ring&, double theta);  // about the origin
Ring   transformed(const Ring&, double theta, Vec2 t);   // t + Rot(theta)*v
AABB   bounds(const Ring&);
bool   isSimple(const Ring&);
bool   pointInPolygon(const Ring&, Vec2);   // ray casting; boundary may go either way (document it)
bool   segmentsIntersect(Vec2 a, Vec2 b, Vec2 c, Vec2 d);   // closed segments, collinear overlap = true
double segSegDistance(Vec2 a, Vec2 b, Vec2 c, Vec2 d);
double polygonDistance(const Ring& A, const Ring& B);       // 0 if they intersect or one contains the other
double circlePolygonDistance(Circle, const Ring&);           // 0 if overlapping or containing
Ring   inflateMiter(const Ring&, double delta, double miterLimit = 2.0); // Clipper2, precision 4, outer loop
Ring   simplifyOutward(const Ring&, double maxAreaFrac);    // §2, always a superset
std::vector<Circle> poles(const Ring&, int maxPoles = 10, double coverage = 0.9);
enum class AnglePolicy { In4, In2, Hull4, Mbr4 };
std::vector<double> policyAngles(const Ring& orig, AnglePolicy);  // §0: R_t for one variant (radians, deduped within 1°)
}
namespace collide {
struct Shape { geom::Ring ring; geom::AABB box; std::vector<geom::Circle> poles; double diam, lam; };
Shape placed(const Shape& local, double theta, geom::Vec2 p);
bool  collide(const Shape&, const Shape&);                   // §5.3
double overlapProxy(const Shape&, const Shape&);             // §5.2, call only if collide()
class Grid { public: Grid(double cell, geom::AABB area); void insert(int id, geom::AABB); void erase(int id);
             void update(int id, geom::AABB); void query(geom::AABB, std::vector<int>& out) const; };
}
namespace validate {
struct Placement { int type; double theta; geom::Vec2 p; int setId; };
struct Violation { int a, b; double dist; std::string what; };
struct Report { bool ok; double minGap; std::vector<Violation> v; };
Report check(const Problem&, const std::vector<Placement>&, double gapReq = 1.0001);
std::vector<Placement> dropViolatingSets(const Problem&, std::vector<Placement>);
}
```

Tolerances: see §2. `PieceType` (in `io/problem.hpp`) holds id, quantity, circle flag/radius,
`orig` (local frame), centroid `c`, `nfpShape`, `col` (`collide::Shape`), and the four angle lists. Problem holds L,
W, types, A_set, ub, ub_gap.

Unit tests (assert-based, in `nest_tests`):
* area/centroid on squares and L-shapes;
* rotation round-trip;
* segment intersection cases (cross, touch at an endpoint, collinear overlap, disjoint);
* `polygonDistance` against hand values (two squares 1 mm apart give exactly 1; nested gives 0;
  a notch case);
* `inflateMiter`: the result contains every point of the exact offset (sample 10 000 boundary
  points of the true offset and test containment);
* `simplifyOutward`: superset (every original vertex inside or on the result, and no result edge
  crosses the original), area increase ≤ frac, simple result, on all piece types of 20 training
  files;
* `poles` lie inside and do not overlap;
* `collide` agrees with `polygonDistance == 0` on 10 000 random near pairs of real pieces;
* the validator flags a gap of 0.9999 and passes 1.0001;
* circles.

**DoD.** All tests are green. Generate ≥ 200 random layouts (a Python script in `tools/tests/`
may build them; include near-1 mm pairs at 0.999 / 1.0 / 1.001 mm, nested pieces, and pieces
touching the sheet edge). `validate::check` and `tools/checker.py` agree on validity on every
layout, except that layouts with a gap in [1 − 1e-6, 1.0001) must be rejected by ours and
accepted by the checker. Verify with `build/nest_tests.exe` and a pytest that runs the C++
validator through a small CLI mode (`nest --validate in.json out.json`).

### Task 5 — NFP-BLF constructive + CLI (Medium)

Files: `solver/src/place/{nfp.hpp/.cpp, blf.hpp/.cpp, portfolio.hpp/.cpp}`, `solver/src/main.cpp`.

```cpp
namespace place {
struct Kind { int type; int angleIdx; };
class NfpCache { public: const Paths64& get(Kind fixed, Kind moving); };   // §4, thread-safe, lazy
struct Layout { std::vector<validate::Placement> items; double usedLength() const; };
struct BlfConfig { int policy; int order; bool critRight; uint64_t seed; };
// Place all pieces of N sets in [x0, 3L] x [0, W] after `fixed` (already placed, treated as obstacles).
std::optional<Layout> blf(const Problem&, NfpCache&, int N, const BlfConfig&, const Layout* fixed = nullptr, double x0 = 0);
struct VariantResult { int n; Layout feasible; std::map<int, Layout> strips; };  // n, layout(n), every BLF strip layout built (by N)
VariantResult searchN(const Problem&, NfpCache&, const BlfConfig&, Deadline);
}
```

* `blf` implements §4 exactly: strip regions, pointers, x-buckets, vertex order, verification
  through `collide::collide` with grid neighbours, angle choice by criterion.
* `portfolio`: T threads take variants 0..15 (§4 table) round-robin. Return the best n, prefer
  shorter `usedLength` on ties, then the lowest variant index (deterministic). Pass every
  variant's strip layouts on to phase 2 (§5.6 picks the starts).
* CLI: `nest in.json out.json [--time S=60] [--seed K=1] [--threads T=hw] [--phase1-only]
  [--iters N] [--free-rot 0|1] [--stall S=0] [--validate]`. Print the summary to stderr.
* Always validate before writing. On an exception or timeout, write the best validated layout
  (maybe empty).

**DoD.** 20 training files (include 376, 749, 563, 119, 902): every output is valid according to
`tools/checker.py`, each run takes < 10 s with `--phase1-only`, mean n/ub_gap ≥ 0.78, and the
results are recorded in a table. Test unit: an NFP of two squares equals the analytic square sum;
points on random rays agree with `collide` (as `research/test_nfp.py` does). Verify with
`tools/bench.py` once task 6 exists, or with a loop over the 20 files plus `checker.py`.

### Task 7 — improvement (Heavy)

Files: `solver/src/opt/{state.hpp/.cpp, gls.hpp/.cpp, explore.hpp/.cpp}`.

```cpp
namespace opt {
struct Params { int nDiv = 32, nFoc = 32, nRefine = 3, cdMaxEval = 60; int kMax = 3, nMaxExplore = 200, nMaxFinal = 100;
                double mU = 2.0, mL = 1.2, mD = 0.95, eps = 0.01, r0 = 0.01, rMin = 0.001, rMax = 0.02; bool freeRot = false; };
class State { /* items, grid, pair overlaps, weights, Lc, RNG */ };
bool separate(State&, const Params&, Deadline);          // §5.5, true if feasible
std::optional<place::Layout> explore(const Problem&, const place::Layout& start, int N, const Params&, uint64_t seed, Deadline, std::atomic<int>& solvedN);
place::Layout improve(const Problem&, const place::PortfolioResult&, const Params&, int threads, uint64_t seed, Deadline);  // §5.7
}
```

* Implement §5 exactly first and tune later. Each tuning change must be justified by `bench.py`
  numbers on a fixed sample of ≥ 50 files.
* Every published N goes through `validate::check` before it replaces the incumbent.
* Measure and report: evaluations/s per thread, time to n0+1, the final n distribution.

**DoD.** Bench on 100 files with default flags: 100 % valid by `tools/checker.py`; every run
≤ 60 s wall (never > 62 s); mean n strictly above task 5 on the same files; ≥ 30 % of files gain
≥ 1 set; no file loses a set (phase 1 is the floor). With `--threads 1 --iters N --seed K` two
runs produce identical output files. Verify with `tools/bench.py --sample 100`, comparing against
task 5's CSV.

## 10. References

1. J. Gardeyn, G. Vanden Berghe, T. Wauters. *An open-source heuristic to reboot 2D nesting research* (sparrow). arXiv:2509.13329, 2025 (submitted to EJOR).
2. J. Gardeyn, G. Vanden Berghe, T. Wauters. *Decoupling geometry from optimization in 2D irregular cutting and packing problems: an open-source collision detection engine* (jagua-rs). arXiv:2508.08341, 2025; software in INFORMS Journal on Computing, doi:10.1287/ijoc.2024.1025.
3. J. Egeblad, B. K. Nielsen, A. Odgaard. *Fast neighborhood search for two- and three-dimensional nesting problems.* European Journal of Operational Research 183(3):1249–1266, 2007.
4. T. Imamichi, M. Yagiura, H. Nagamochi. *An iterated local search algorithm based on nonlinear programming for the irregular strip packing problem.* Discrete Optimization 6(4):345–361, 2009.
5. S. Umetani, M. Yagiura, S. Imahori, T. Imamichi, K. Nonobe, T. Ibaraki. *Solving the irregular strip packing problem via guided local search for overlap minimization.* International Transactions in Operational Research 16(6):661–683, 2009.
6. S. C. H. Leung, Y. Lin, D. Zhang. *Extended local search algorithm based on nonlinear programming for two-dimensional irregular strip packing problem.* Computers & Operations Research 39(3):678–686, 2012.
7. E. K. Burke, R. S. R. Hellier, G. Kendall, G. Whitwell. *A new bottom-left-fill heuristic algorithm for the two-dimensional irregular packing problem.* Operations Research 54(3):587–601, 2006.
8. E. K. Burke, R. S. R. Hellier, G. Kendall, G. Whitwell. *Complete and robust no-fit polygon generation for the irregular stock cutting problem.* European Journal of Operational Research 179(1):27–49, 2007.
9. J. A. Bennell, J. F. Oliveira. *The geometry of nesting problems: a tutorial.* European Journal of Operational Research 184(2):397–415, 2008.
10. A. Elkeran. *A new approach for sheet nesting problem using guided cuckoo search and pairwise clustering.* European Journal of Operational Research 231(3):757–769, 2013.
11. A. M. Gomes, J. F. Oliveira. *Solving irregular strip packing problems by hybridising simulated annealing and linear programming.* European Journal of Operational Research 171(3):811–829, 2006.
12. I. Loshchilov, M. Schoenauer, M. Sebag. *Adaptive coordinate descent.* Proc. GECCO 2011, pp. 885–892.
13. V. Agafonkin. *polylabel: a fast algorithm for finding the pole of inaccessibility of a polygon.* Mapbox, 2016 (algorithm description).
14. A. Johnson. *Clipper2 — polygon clipping and offsetting library* (Boost Software License), used for offsets, Minkowski sums and boolean operations.
15. C. Voudouris, E. Tsang. *Guided local search and its application to the traveling salesman problem.* European Journal of Operational Research 113(2):469–499, 1999.

## 11. Orchestrator decisions (2026-12-08)

1. Input-orientation prior: accepted. Keep `hull4`/`mbr4` (and their perturbed copies) in the portfolio as insurance; revisit only if the organisers publish rotated test outlines.
2. Stall rule: task 7 implements `--stall S` and measures on the 100-file sample how many late +1 sets a stall of 10/15/20 s would lose. The default is set from that data (on if it loses no sets on the sample).
3. Threads: default = hardware threads (cap 16). `--threads 1` stays supported and benchmarked, so the default can flip once the timing method is published.

## 12. Open questions (original, kept for context)

1. **Input-orientation prior.** The best variants use the input angle (+k·90°). That is not
   per-file tuning, and the geometric variants stay in the portfolio, but if the hidden outlines
   are randomly rotated, phase 1 loses ~5 % of the sets. Accept, or spend more of the portfolio on
   geometric variants?
2. **Runtime tie-break.** The timing method is unknown. Should `--stall S` (stop when the strip
   length has not improved for S s) be on by default, for example S = 15? It saves time on files
   where n is stuck, at a small risk of missing a late +1.
3. **Threads on the judge machine.** The default `--threads` = hardware threads (cap 16). If the
   judge measures CPU time rather than wall time, `--threads 1` may rank better on ties.

## 13. Task 7 results and tuning log

### 13.1 Implementation (solver/src/opt)

* `state` — `State`: items (rotated local + world `colShape`, rotated `orig` box), uniform grid
  (`cell = max(40, 0.5·median diam)` over [0, 3L] × [0, W]), colliding pairs with their overlap
  proxy kept incrementally (per-item partner lists), symmetric GLS weight lists plus a dense weight
  array primed for the item being moved, IFP clamping, pose snapshots/restore. `Params` holds every
  §5 knob plus the tuning extensions below; `--param name=value` sets any of them from the CLI.
* `gls` — `Searcher::searchPosition` (§5.4: diverse + focused samples, top-3 distinct poses,
  adaptive coordinate descent, optional ±θ steps with `--free-rot`; evaluations abandon at the
  current upper bound) and `Searcher::separate` (§5.5, GLS weights as sparrow Alg. 8).
* `explore` — `explore()` (§5.6 strip shrink for one N) and `improve()` (§5.7 workers, shared
  `solvedN`, publish under a mutex through main's strict validator, `--stall`, per-worker
  `--iters` budget).
* `main.cpp` — phase 2 runs after phase 1 unless `--phase1-only`; a phase-2 layout replaces the
  file only when `validate::check` passes without repair and N beats the file. Extra summary keys:
  `n1 p2_evals_per_s t_first_gain p2_iters p2_time p2_stalled next0 stallS stallS_n` (S = 10, 15,
  20: when a stall rule of S s would have stopped the run, and the n it would have kept).
* Change outside opt/: `collide::overlapProxy` uses `sqrt(dx²+dy²)` instead of `std::hypot`. The
  proxy is ~100 pole pairs per colliding pair and dominated evaluations: 177 k → 402 k
  evaluations/s per worker on set_000376 (4 threads). No result of `collide()` changes.

### 13.2 Tuning log

Fixed sample: `python tools/bench.py --sample 50 --sample-seed 11 --jobs 4 -- --threads 4 --time 20`
(phase-1 baseline on it, same flags with `--phase1-only`: mean n 18.380, n/ub_gap 0.8000).
"gained" = files with n above phase 1; "excess" = mean of (best length reached for the first
unsolved N) / L − 1 over the 50 files, a continuous measure of how far the next set still is
(lower is better). No run lost a set or produced an invalid file.

| run | change (cumulative unless noted) | mean n | gained | +2 | excess | t_first_gain median | evals/s/worker |
|---|---|---|---|---|---|---|---|
| T0 | phase 1 only | 18.380 | — | — | — | — | — |
| T1 | §5 as written (defaults of the §9 `Params`) | 18.700 | 14 | 2 | 3.91 % | 3.8 s | 202 k |
| T2 | T1 + `shrinkMode=1` (sparrow-style: shift items right of a random x instead of clamping at the end) | 18.700 | 15 | 1 | 4.20 % | 7.1 s | 213 k |
| T3 | T1 + `failMode=1` (on failure keep the best infeasible state at the same length, disrupt, retry; ≤ 4 retries) | 18.720 | 15 | 2 | 4.03 % | 4.1 s | 203 k |
| T4 | T3 + `impFrac=0.01`, `nMaxExplore=nMaxFinal=50` | 18.740 | 16 | 2 | 3.85 % | 3.7 s | 219 k |
| T5 | T4 + `shareTol=0.001` (share mode) | 18.760 | 17 | 1 | 3.61 % | 4.4 s | 219 k |
| T6 | T5 + `--free-rot 1` | 18.720 | 16 | 1 | 3.80 % | 3.5 s | 186 k |
| T7 | T5 + cheaper moves (`nDiv=nFoc=16`, `nRefine=2`, `cdMaxEval=40`) | 18.740 | 16 | 2 | 3.86 % | 4.5 s | 204 k |
| T8 | T5 with `shareTol=0.0001` (follow the leader almost at once) | 18.700 | 15 | 1 | 3.45 % | 4.3 s | 205 k |
| T9 | T5 + `appendBack=600` (BLF appends the next set from len(F) − 600 mm, so it fills the ragged end) | 18.700 | 15 | 1 | 3.34 % | 3.6 s | 198 k |
| T5b | T5 repeated (same flags; threads make runs non-deterministic) | 18.760 | 17 | 2 | 3.76 % | 4.6 s | 218 k |

Reading the table:

* Noise. 14 files gain in every run; 5 marginal files (042, 405, 520, 630, 799) flip between runs,
  so differences of ±3 in total sets (±0.06 mean n) and ±0.15 pp in excess are within noise.
  T1–T9 all sit between +16 and +19 sets; no single change is a clear win on its own.
* What decides a gain is how short phase 1's strip for n0 + 1 already is: files whose first
  strip of N = n0 + 1 is < 3 % over L gain in 14–16 of 20; files at 3–5 % (19 of 50) gain in
  0–1 of 19; compression from the first feasible strip plateaus at ~2–2.5 % in 20 s.
* Defaults chosen (now the `Params` defaults): T5 = `failMode=1 impFrac=0.01 nMaxExplore=50
  nMaxFinal=50 shareTol=0.001`, the only configuration that reached +19 twice. T9's lower excess
  did not turn into sets, so `appendBack` stays off.
* ALGO §8 fallbacks tried: smaller sample counts (T7) and free rotation (T6, also 15 % fewer
  evaluations/s) do not help; window mode is not needed because separate() only moves colliding
  items and every query is local (grid), so evaluation cost does not grow with the item count.
* Share mode (`shareTol > 0`): every published improvement of the best feasible length for the
  current N is stored; a worker whose own best length is more than `shareTol` above it is
  pre-empted out of separate() at the next GLS iteration and continues from the shared layout
  (with its own RNG stream). With one worker it never fires, so `--threads 1` stays reproducible.
* Speed: `State::eval` 430–460 k evaluations/s single-threaded (unit-test micro benchmark on
  set_000376); 360–450 k/s per worker with 1 thread on a whole run; ~200–220 k/s per worker with
  16 workers on 8 physical cores (SMT and 4 concurrent bench jobs).

### 13.3 Stall rule (`--stall S`)

Measured on the tuning sample at the production budget, final defaults, no stall:
`bench.py --sample 50 --sample-seed 11 --jobs 4 -- --threads 4 --time 60` (run `stall60`): mean n
18.380 → 18.900 (+26 sets), 22/50 files gained (44 %, 3 of them ≥ +2), none lost, all valid,
max wall 57.7 s. The solver logs, for S = 10/15/20 s, when a stall rule would have fired and the
n it would have kept (`stallS`, `stallS_n`), so one run measures all three rules:

| rule | fires on | sets lost | files losing a set | mean time saved on firing files |
|---|---|---|---|---|
| `--stall 10` | 50 / 50 | 7 | 405, 573, 609, 665, 669, 799, 875 | 38.0 s |
| `--stall 15` | 50 / 50 | 6 | 573, 609, 665, 669, 799, 875 | 31.5 s |
| `--stall 20` | 48 / 50 | 1 | 799 (its N=34 came at 34.3 s after a 30 s plateau) | 22.9 s |

Late gains are common: 8 of the 22 first gains came after 20 s (24.9–34.3 s), each after a
plateau longer than 10 s. Every rule loses sets, so by §11.2 the default stays **off**
(`--stall 0`). `--stall S` works when given (checked: set_000987, `--stall 5 --time 30` stops
phase 2 at 10.4 s with `stopped by --stall`). If the judge breaks ties on run time, `--stall 20`
is the cheapest rule (−1 set in 50 files, ~23 s saved per file).

### 13.4 Reproducibility

`nest.exe set_000119.json out.json --threads 1 --iters 400 --seed 7` and
`nest.exe set_000987.json out.json --threads 1 --iters 3000 --seed 3` (the latter publishes
N = 9 > n0 = 8), each run twice with the final defaults: byte-identical outputs (`cmp`); the
second layout passes `tools/checker.py`. The `opt_explore` test group also runs `improve()` twice
with one worker and an iteration budget and requires identical results.

### 13.5 Definition-of-done run

`bench.py --sample 100 --sample-seed 3 --jobs 1 --label p2final` (default flags: 60 s, 16
threads, final defaults, no stall) against `p1base` (same sample, `--phase1-only`):

| | phase 1 (`p1base`) | phase 1 + 2 (`p2final`) |
|---|---|---|
| valid | 100 % | 100 % |
| mean n | 17.510 | **18.060** (+55 sets) |
| mean n/ub_gap | 0.8022 | 0.8301 |
| n/ub_gap min / q1 / median / q3 / max | 0.700 / 0.773 / 0.806 / 0.827 / 0.885 | 0.750 / 0.812 / 0.833 / 0.848 / 0.895 |
| files with n/ub_gap < 0.80 / 0.80–0.85 / ≥ 0.85 | 37 / 54 / 9 | 9 / 67 / 24 |
| files gaining ≥ 1 set | — | 51 (47 × +1, 4 × +2), none lost |
| wall time max / mean (bench-measured) | 2.69 s | 58.23 s / 57.55 s |

Phase 2: 206 k evaluations/s per worker (16 workers on 8 cores; ~3.3 M/s per run); time to first
gain median 4.2 s, mean 7.9 s, max 35.9 s. Gains by phase-1 excess of the first strip for
n0 + 1: < 1 %: 14/15, 1–2 %: 10/18, 2–3 %: 14/16, 3–5 %: 9/24, 5–10 %: 4/22, > 10 %: 0/5. For
the unsolved N = n + 1 the best strip is still 4.0 % (median 3.5 %) over L at the end. No file
reaches ub_gap. Stall what-if on this run (the §11.2 sample): `--stall 10` −6 sets, `15` −5,
`20` −2 (562, 875), confirming the default off.
