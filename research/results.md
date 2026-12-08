# Task 3 — raw measurements

Machine: this dev PC (16 logical cores, Windows 11), Python 3.11.9, shapely 2.1.2, pyclipper 1.4.0,
numpy 2.4.4, g++ 15.2.0 (CLion MinGW) `-O2`. All prototypes are research code in `research/`
(see the index at the end). Dataset: `data/raw/train/set_000000..999.json`.

## 1. Dataset facts (`data_stats.py`, `bounds_simplify.py`; all 1000 files)

| quantity | min | p10 | median | p90 | max |
|---|---|---|---|---|---|
| A_set (mm²) | 201 518 | 246 242 | 420 050 | 745 360 | 1 350 210 |
| pieces per set | 9 | 15 | 25 | 35 | 40 |
| piece types | 6 | 7 | 12 | 16 | 16 |
| ub = ⌊LW/A_set⌋ | 6 | 12 | 21 | 36 | 44 |
| ub_gap (gap-aware bound) | 6 | 11 | 21 | 35 | 43 |
| pieces on sheet at ub | 180 | 299 | 483 | 832 | 1428 |
| mean vertices per piece (per file) | 17.6 | 30.3 | 40.8 | 51.4 | 73.3 |
| max vertices in a file | 52 | 75 | 89 | 96 | 96 |
| longest piece, MBR length (mm) | 326 | 378 | 445 | 515 | 561 |
| widest piece, MBR width (mm) | 104 | 151 | 182 | 220 | 249 |
| area / hull area, area-weighted (per file) | 0.81 | 0.85 | 0.89 | 0.90 | 0.91 |
| largest piece / A_set | 0.04 | 0.08 | 0.13 | 0.19 | 0.40 |

* Exact 0.5 mm offset (A + 0.5·perimeter + π/4) costs **1.61 %** of A_set on average (min 1.04 %, max 2.88 %).
* `ub_gap = ⌊(L+1)(W+1) / Σ q·A_inflated⌋` < `ub` in **361 / 1000** files (mean difference 0.36 sets).
* Input orientation: the longest edge is within 1° of an axis for 42 % of pieces and within 5° for
  79 %. For the longest hull edge the figures are 43 % / 67 %. The patterns are grain-aligned.
* Smallest set: set_000376 (A = 201 518, ub 44). Largest: set_000563 (A = 1 350 210, ub 6).
  Most pieces at ub: set_000749 (34 × 42 = 1428).

## 2. Outward simplification of inflated pieces (`bounds_simplify.py`)

Sample: 1162 piece types from 100 files (every 10th file). Inflation: miter offset 0.505 mm. The
superset property was asserted on every result.

| area budget | mean vertices | p90 | max | mean area increase | max area increase |
|---|---|---|---|---|---|
| (none) | 41.4 | — | 99 | 0 | 0 |
| 0.10 % | 18.2 | 32 | 60 | 0.067 % | 0.100 % |
| **0.25 %** | **14.0** | **24** | **43** | **0.162 %** | **0.250 %** |
| 0.50 % | 11.4 | 19 | 34 | 0.321 % | 0.500 % |
| 1.00 % | 9.3 | 15 | 26 | 0.605 % | 1.000 % |
| 2.00 % | 7.7 | 12 | 20 | 1.144 % | 1.993 % |

The miter offset contains the exact (round) offset up to the Clipper integer grid: the worst point
of the true offset lay 1.4e-4 mm outside at scale 1e-4 mm. Hence the +0.002 mm margin in ALGO §2.

## 3. Collision and NFP cost

### 3.1 Polygon–polygon test (`make_pairs.py`, `cpp_bench/collide_bench.cpp`)

4000 random pairs of real inflated pieces (pieces with ≥ 60 vertices, random angles), placed so
that their AABBs overlap; 58 % of pairs collide.

| implementation | shape | verts/poly | per test | colliding | separated |
|---|---|---|---|---|---|
| C++ naive (all edge pairs) | full | 81.9 | 12.3 µs | 10.1 µs | 15.4 µs |
| C++ edges filtered to AABB-overlap box | full | 81.9 | **1.54 µs** | 2.08 µs | 0.88 µs |
| C++ naive | simplified 0.25 % | 24.6 | 1.44 µs | 1.11 µs | 1.91 µs |
| C++ filtered | simplified 0.25 % | 24.6 | **0.48 µs** | 0.54 µs | 0.32 µs |
| shapely `intersects` (vectorised) | full / simpl. | | 7.4 / 5.3 µs | | |
| shapely `intersection` (area) | full / simpl. | | 60.8 / 39.0 µs | | |
| shapely `distance` | full / simpl. | | 18.9 / 4.9 µs | | |

### 3.2 NFP via Minkowski sum (`nfp_cost.py`, pyclipper incl. Python overhead)

| shapes | input verts | NFP verts | time per NFP |
|---|---|---|---|
| full inflated | 42.0 | 82.1 | 30.0 ms |
| simplified 0.25 % | 14.3 | 29.5 | 1.74 ms |
| simplified 1 % | 9.5 | 20.0 | 1.03 ms |

Correctness (`test_nfp.py`): 0 mismatches out of 5999 random offsets between "offset inside NFP"
and shapely `intersects`.

Robustness lessons:
1. The quad union leaves sliver holes. Drop hole loops < 100 mm².
2. Some results are bow-tie loops of zero area. Pass them through `SimplifyPolygons(NonZero)`.
   Before this fix, 1 of 168 v1 jobs produced an overlapping layout.
3. Difference results contain rounding slivers whose vertices lie inside a clip NFP. Verify every
   candidate. Treat a point as "inside" only if it lies > 3 units (3 µm) from the loop boundary,
   because exact contacts land 1–2 units inside after rounding. Without that tolerance, 1300+
   contact candidates per run were wrongly rejected.

## 4. Constructive BLF prototype (`blf_proto.py`)

Exact NFP bottom-left-fill in a strip of width 1500 (see the docstring). Inflation 0.505 mm,
simplification 0.25 % unless noted. Layouts are validated with shapely (original shapes,
distance ≥ 1 mm, inside).

### 4.1 v1: n reached per configuration (`run_blf_experiments.py`, 12 files × 14 configs)

`in:` = angles relative to the input orientation. `can:` = relative to the min-area bounding
rectangle (MBR) orientation. `crit` defaults to `right`. n = largest N with strip length ≤ 6000
(≤ 5 runs). This run used the pre-fix NFP code; the one invalid layout (set 615, in:0) led to the
fixes in §3.2.

| file | A_set (mm²) | pcs/set | ub | ub_gap | in:0 | in:0,90,180,270 | can:0 | can:0,180 | can:4 | can:8 | can:12 | can:2+pairs | can:4+pairs | can:4 order=set | can:4 order=len | can:4 crit=left | can:4 simpl=0 | can:4 simpl=1% |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 376 | 201518 | 14 | 44 | 43 | 31 | 35 | 33 | 35 | 32 | 33 | 33 | 33 | 32 | 33 | 32 | 35 | 35 | 34 |
| 749 | 210782 | 34 | 42 | 41 | 33 | 36 | 34 | 35 | 36 | 36 | 36 | 34 | 34 | 35 | 35 | 36 | 36 | 36 |
| 575 | 245877 | 19 | 36 | 35 | 26 | 28 | 26 | 27 | 28 | 28 | 28 | 24 | 25 | 26 | 28 | 27 | 28 | 27 |
| 181 | 304035 | 30 | 29 | 28 | 19 | 22 | 19 | 21 | 20 | 20 | 20 | 20 | 20 | 20 | 20 | 21 | 21 | 20 |
| 170 | 374417 | 26 | 24 | 23 | 17 | 18 | 17 | 18 | 18 | 18 | 18 | 18 | 17 | 18 | 18 | 19 | 18 | 18 |
| 046 | 420034 | 34 | 21 | 21 | 14 | 16 | 15 | 16 | 16 | 16 | 16 | 16 | 15 | 15 | 16 | 16 | 16 | 16 |
| 119 | 471161 | 18 | 19 | 18 | 11 | 14 | 12 | 12 | 12 | 12 | 12 | 12 | 12 | 12 | 12 | 13 | 12 | 12 |
| 902 | 472708 | 28 | 19 | 18 | 13 | 14 | 13 | 13 | 14 | 14 | 14 | 12 | 13 | 13 | 13 | 14 | 14 | 14 |
| 336 | 568967 | 35 | 15 | 15 | 11 | 12 | 11 | 11 | 11 | 11 | 11 | 11 | 11 | 11 | 11 | 11 | 11 | 11 |
| 615 | 745307 | 28 | 12 | 11 | 8 | 9 | 8 | 8 | 8 | 8 | 8 | 8 | 8 | 8 | 8 | 9 | 8 | 8 |
| 754 | 933600 | 31 | 9 | 9 | 6 | 6 | 6 | 6 | 6 | 6 | 6 | 6 | 6 | 6 | 6 | 7 | 6 | 6 |
| 563 | 1350210 | 31 | 6 | 6 | 4 | 4 | 4 | 4 | 4 | 4 | 4 | 4 | 4 | 4 | 4 | 4 | 4 | 4 |

| config | mean n/ub_gap | mean util (n·A/LW) | mean strip density | invalid layouts | mean time/job (s) | mean #NFP |
|---|---|---|---|---|---|---|
| in:0 | 0.707 | 66.8% | 70.2% | 1 | 2.1 | 60 |
| in:0,90,180,270 | 0.777 | 73.5% | 78.2% | 0 | 8.3 | 768 |
| can:0 | 0.721 | 68.2% | 71.4% | 0 | 2.9 | 65 |
| can:0,180 | 0.743 | 70.3% | 74.9% | 0 | 5.9 | 247 |
| can:4 | 0.743 | 70.3% | 73.4% | 0 | 9.5 | 713 |
| can:8 | 0.745 | 70.5% | 73.3% | 0 | 18.0 | 1728 |
| can:12 | 0.745 | 70.5% | 73.3% | 0 | 25.7 | 3016 |
| can:2+pairs | 0.722 | 68.3% | 72.7% | 0 | 9.3 | 301 |
| can:4+pairs | 0.720 | 68.1% | 72.7% | 0 | 13.6 | 1062 |
| can:4 order=set | 0.730 | 69.0% | 72.7% | 0 | 10.8 | 1275 |
| can:4 order=len | 0.737 | 69.7% | 72.9% | 0 | 8.2 | 716 |
| can:4 crit=left | 0.775 | 73.3% | 76.6% | 0 | 10.8 | 747 |
| can:4 simpl=0 | 0.752 | 71.2% | 74.3% | 0 | 37.7 | 722 |
| can:4 simpl=1% | 0.745 | 70.5% | 73.3% | 0 | 5.6 | 724 |

### 4.2 v2: strip density at fixed N (`run_blf2.py`; 12 files × 15 configs × 3 order seeds = 540 runs, 0 invalid)

N_ref = round(0.75·ub_gap). Density = N_ref·A_set / (used length · 1500). `crit=left` unless noted.
Policies: in2 = {0, 180}, in4 = input + k·90, in8 = k·45, in4±3° = k·90 ± {0, 3}, mbr4 / hull4 =
MBR or longest-hull-edge alignment + k·90, geo = mbr4 ∪ hull4, mix = in4 ∪ mbr4 ∪ hull4. Order
seeds 1–2 swap adjacent items with p = 0.15. They rarely change anything, because neighbours are
usually identical pieces; seed spread is ≤ 0.7 pp.

| config | mean density | Δ vs in4 (pp) | files better/worse than in4 | mean run time (s) | mean #NFP |
|---|---|---|---|---|---|
| in2 | 75.94% | +0.36 | 6/3 | 2.6 | 243 |
| in4 | 75.58% | +0.00 | 0/0 | 6.2 | 718 |
| in8 | 75.35% | -0.23 | 6/5 | 15.5 | 2432 |
| in4±3° | 74.88% | -0.70 | 4/7 | 26.5 | 4397 |
| mbr4 | 75.94% | +0.36 | 6/4 | 6.0 | 714 |
| hull4 | 75.69% | +0.10 | 6/6 | 6.2 | 700 |
| geo(mbr4+hull4) | 75.80% | +0.22 | 7/5 | 7.0 | 860 |
| mix(in4+mbr4+hull4) | 76.05% | +0.46 | 7/3 | 11.7 | 1709 |
| in4 crit=right | 77.39% | +1.80 | 9/2 | 5.1 | 707 |
| in4 order=set | 74.33% | -1.25 | 3/9 | 8.5 | 1447 |
| in4 order=len | 76.54% | +0.96 | 6/5 | 6.3 | 669 |
| in4 simpl=0 | 75.88% | +0.30 | 6/4 | 35.4 | 715 |
| in4 simpl=0.1% | 75.73% | +0.15 | 4/4 | 8.4 | 713 |
| in4 simpl=1% | 75.30% | -0.28 | 3/6 | 3.9 | 702 |
| in4 simpl=2% | 74.88% | -0.70 | 3/8 | 3.5 | 715 |

per-file density (mean of seeds), selected configs:
| file | N_ref | pieces | in4 | mbr4 | hull4 | mix(in4+mbr4+hull4) | in4 simpl=0 | in4 simpl=2% | seed spread in4 (pp) |
|---|---|---|---|---|---|---|---|---|---|
| 376 | 32 | 448 | 78.2% | 79.6% | 79.6% | 79.2% | 78.5% | 78.4% | 0.4 |
| 749 | 31 | 1054 | 83.2% | 84.7% | 84.3% | 83.9% | 83.3% | 81.5% | 0.0 |
| 575 | 26 | 494 | 74.5% | 74.6% | 74.7% | 74.5% | 74.0% | 74.7% | 0.0 |
| 181 | 21 | 630 | 73.4% | 73.1% | 72.8% | 72.3% | 72.7% | 71.9% | 0.6 |
| 170 | 17 | 442 | 80.9% | 80.1% | 80.2% | 80.9% | 80.6% | 79.5% | 0.0 |
| 046 | 16 | 544 | 74.6% | 78.1% | 77.3% | 76.5% | 76.4% | 76.1% | 0.1 |
| 119 | 14 | 252 | 70.7% | 68.4% | 68.4% | 72.4% | 71.3% | 68.7% | 0.0 |
| 902 | 14 | 392 | 72.0% | 74.5% | 74.5% | 73.5% | 72.1% | 73.3% | 0.0 |
| 336 | 11 | 385 | 76.1% | 76.5% | 75.5% | 78.5% | 76.8% | 74.5% | 0.5 |
| 615 | 8 | 224 | 77.3% | 77.2% | 76.8% | 76.7% | 78.5% | 75.3% | 0.0 |
| 754 | 7 | 217 | 75.6% | 72.9% | 72.6% | 73.4% | 76.0% | 74.7% | 0.3 |
| 563 | 4 | 124 | 70.5% | 71.6% | 71.5% | 71.0% | 70.3% | 70.0% | 0.7 |

Best of the 45 runs per file (15 configs × 3 seeds): **mean density 78.64 %**, against 75.58 %
for in4/left alone. Variant choice moves single files by ±2–3 pp in both directions, so a
portfolio pays off.

## 5. BLF portfolio: n reached vs bounds (`run_blf_n.py`; 32 files = 12 diverse + 20 random, 6 variants)

n = the largest N whose BLF strip length is ≤ 6000 (N-search of up to 6 runs from round(0.76·ub_gap)).
192 jobs took 453 s wall on 6 processes (mean 13.7 s per job in Python, max 115.6 s for the
`mix` policy on the largest file). 0 invalid layouts.

| file | A_set | ub | ub_gap | in4/right | in2/right | mbr4/right | mix/right | in4/len/right | in4/left | best | best/ub_gap | util(best) |
|---|---|---|---|---|---|---|---|---|---|---|---|
| 376 | 201518 | 44 | 43 | 35 | 35 | 32 | 34 | 36 | 34 | 36 | 0.837 | 80.6% |
| 749 | 210782 | 42 | 41 | 36 | 35 | 36 | 36 | 35 | 35 | 36 | 0.878 | 84.3% |
| 335 | 229214 | 39 | 38 | 32 | 33 | 31 | 31 | 32 | 30 | 33 | 0.868 | 84.0% |
| 097 | 243454 | 36 | 36 | 32 | 31 | 31 | 31 | 31 | 31 | 32 | 0.889 | 86.6% |
| 575 | 245877 | 36 | 35 | 28 | 27 | 28 | 27 | 28 | 27 | 28 | 0.800 | 76.5% |
| 450 | 247489 | 36 | 35 | 28 | 26 | 26 | 26 | 28 | 25 | 28 | 0.800 | 77.0% |
| 075 | 264864 | 33 | 33 | 27 | 26 | 25 | 26 | 26 | 26 | 27 | 0.818 | 79.5% |
| 675 | 297446 | 30 | 29 | 23 | 21 | 19 | 19 | 23 | 22 | 23 | 0.793 | 76.0% |
| 181 | 304035 | 29 | 28 | 22 | 21 | 20 | 20 | 22 | 21 | 22 | 0.786 | 74.3% |
| 089 | 365590 | 24 | 24 | 19 | 19 | 19 | 18 | 19 | 19 | 19 | 0.792 | 77.2% |
| 170 | 374417 | 24 | 23 | 18 | 18 | 18 | 18 | 19 | 19 | 19 | 0.826 | 79.0% |
| 554 | 378223 | 23 | 23 | 19 | 17 | 16 | 16 | 18 | 18 | 19 | 0.826 | 79.8% |
| 604 | 379764 | 23 | 23 | 18 | 17 | 15 | 15 | 17 | 17 | 18 | 0.783 | 76.0% |
| 050 | 382177 | 23 | 23 | 17 | 17 | 16 | 16 | 17 | 18 | 18 | 0.783 | 76.4% |
| 060 | 400956 | 22 | 22 | 18 | 17 | 16 | 16 | 18 | 18 | 18 | 0.818 | 80.2% |
| 982 | 409072 | 22 | 21 | 17 | 17 | 17 | 17 | 17 | 17 | 17 | 0.810 | 77.3% |
| 046 | 420034 | 21 | 21 | 16 | 16 | 16 | 15 | 16 | 15 | 16 | 0.762 | 74.7% |
| 943 | 445085 | 20 | 19 | 15 | 15 | 14 | 15 | 16 | 15 | 16 | 0.842 | 79.1% |
| 851 | 451135 | 19 | 19 | 15 | 15 | 15 | 14 | 15 | 15 | 15 | 0.789 | 75.2% |
| 119 | 471161 | 19 | 18 | 14 | 13 | 12 | 12 | 14 | 13 | 14 | 0.778 | 73.3% |
| 902 | 472708 | 19 | 18 | 14 | 14 | 14 | 13 | 14 | 13 | 14 | 0.778 | 73.5% |
| 038 | 500085 | 17 | 17 | 14 | 13 | 13 | 13 | 14 | 14 | 14 | 0.824 | 77.8% |
| 410 | 500942 | 17 | 17 | 14 | 14 | 13 | 13 | 14 | 13 | 14 | 0.824 | 77.9% |
| 156 | 550645 | 16 | 16 | 12 | 12 | 11 | 11 | 12 | 12 | 12 | 0.750 | 73.4% |
| 525 | 554028 | 16 | 16 | 12 | 11 | 11 | 11 | 12 | 12 | 12 | 0.750 | 73.9% |
| 336 | 568967 | 15 | 15 | 12 | 12 | 11 | 11 | 12 | 11 | 12 | 0.800 | 75.9% |
| 380 | 608114 | 14 | 14 | 11 | 10 | 9 | 9 | 11 | 10 | 11 | 0.786 | 74.3% |
| 434 | 693014 | 12 | 12 | 9 | 10 | 8 | 9 | 9 | 10 | 10 | 0.833 | 77.0% |
| 615 | 745307 | 12 | 11 | 9 | 9 | 8 | 8 | 9 | 9 | 9 | 0.818 | 74.5% |
| 223 | 766656 | 11 | 11 | 8 | 8 | 8 | 8 | 8 | 8 | 8 | 0.727 | 68.1% |
| 754 | 933600 | 9 | 9 | 6 | 7 | 6 | 6 | 7 | 7 | 7 | 0.778 | 72.6% |
| 563 | 1350210 | 6 | 6 | 4 | 4 | 4 | 4 | 4 | 4 | 4 | 0.667 | 60.0% |

* Mean n/ub_gap per variant: in4/right **0.788**, in4/len/right **0.790**, in2/right 0.773,
  in4/left 0.773, mbr4/right 0.737, mix/right 0.737.
* Portfolio (best of 6): mean n/ub_gap **0.800**, mean utilisation **76.4 %**.
* Wins (best or tied, out of 32): in4/right 25, in4/len/right 24, in2/right 14, in4/left 14,
  mbr4/right 9, mix/right 4. Unique bests: in4/right 4, in4/len 2, in2 1, in4/left 1.
* Input-orientation variants, best of 4: 0.800. Geometric-only variants (mbr4, mix), best of 2:
  0.744. If hidden outlines were randomly rotated, greedy construction would lose ~5 % of the sets.
* Neither geometric frame recovers the input orientation. The MBR long side is within 0.5° of an
  input axis for 40 % of pieces; the length-weighted dominant edge direction also for 39 %.


## 6. GLS proof of concept (`gls_proto.py`, `run_gls_batch.py`)

This is a strip-shrink plus GLS separator in pure Python (shapely + numpy), following ALGO §5 with
reduced counts: 24 + 24 samples, 2 refinements, Nmax 40, Kmax 3. It starts from the NFP-BLF layout
(in4 / left) of N sets. Runs used 900 s each, 9 processes in parallel, seed 0. Density =
N·A_set / (used length · 1500). Instances are small (72–102 pieces) because Python is slow, at
about 4 k pose evaluations/s. Profile: 145–175 k evaluations per 40 s, dominated by the pole
proxy and shapely `intersects`. The final layouts were validated on the original shapes
(distance ≥ 1 mm, inside): 0 violations.

| file | N | pieces | BLF density | after 60 s | after 300 s | final (900 s) | gain (pp) | gap violations |
|---|---|---|---|---|---|---|---|---|
| 376 | 6 | 84 | 77.1% | 80.7% | 80.7% | 82.4% | +5.2 | 0 |
| 749 | 3 | 102 | 76.9% | 78.9% | 80.5% | 81.3% | +4.4 | 0 |
| 575 | 4 | 76 | 58.2% | 73.0% | 76.0% | 77.6% | +19.4 | 0 |
| 181 | 3 | 90 | 63.7% | 70.8% | 73.8% | 75.1% | +11.4 | 0 |
| 170 | 3 | 78 | 78.3% | 79.1% | 80.3% | 81.1% | +2.8 | 0 |
| 046 | 3 | 102 | 71.8% | 78.3% | 78.3% | 79.7% | +7.8 | 0 |
| 119 | 4 | 72 | 64.5% | 74.2% | 75.7% | 77.3% | +12.8 | 0 |
| 615 | 3 | 84 | 77.1% | 77.9% | 78.5% | 79.3% | +2.1 | 0 |
| 563 | 3 | 93 | 68.9% | 72.1% | 73.6% | 75.1% | +6.2 | 0 |

mean gain +8.0 pp; on starts with BLF density >= 75%: +3.6 pp

* The separator works on this data. Every instance improved and density was still rising at
  900 s on all of them.
* The gain is large when BLF was weak (short strips with few pieces: +11 to +19 pp) and +2 to
  +5 pp when BLF was already ≥ 75 %. Full-size phase 1 layouts are at ~76 %, so the second
  figure is the relevant one.
* Compute scaling: C++ is expected at ≥ 300 k evaluations/s per thread (§3.1 cost × ~10 neighbours),
  about 100× the prototype. 16 workers × ~45 s on a 5–10× larger instance give each worker about
  the same per-piece effort as one 900 s Python run here. Expect roughly +3 to +5 pp over the
  phase 1 layout.


## 7. "Set cluster" tiling vs joint packing (`tiling_test.py`)

Pack k ∈ {1..4} sets alone by BLF (in4/right, mix/right, in4/left), tile the block along the
length with a 1 mm gap, n_tile = k·⌊6001 / (block length + 1)⌋, and take the best over k and
variants. Compare with the joint BLF portfolio n of §5.

| file | n_tile (best k, policy, crit, block length) | joint BLF portfolio n |
|---|---|---|
| 376 | 33 (3, 'in4', 'right', 535.7) | 36 |
| 749 | 33 (3, 'in4', 'right', 540.9) | 36 |
| 575 | 27 (3, 'in4', 'right', 662.2) | 28 |
| 181 | 20 (4, 'in4', 'right', 1120.1) | 22 |
| 170 | 18 (3, 'in4', 'right', 957.7) | 19 |
| 046 | 16 (1, 'mix', 'right', 373.1) | 16 |
| 119 | 12 (1, 'in4', 'left', 493.5) | 14 |
| 902 | 14 (2, 'in4', 'right', 852.6) | 14 |
| 336 | 12 (3, 'in4', 'right', 1486.0) | 12 |
| 615 | 9 (3, 'in4', 'right', 1992.6) | 9 |
| 754 | 6 (1, 'in4', 'right', 913.8) | 7 |
| 563 | 4 (1, 'in4', 'right', 1232.4) | 4 |

Tiling never beats joint packing: equal on 4 files, worse on 8 (by up to 3 sets). Rejected.


## 8. File index (research/)

| file | purpose |
|---|---|
| `common.py` | dataset loading, areas |
| `geom.py` | MBR angle, miter inflation (pyclipper), outward simplification |
| `data_stats.py` → `data_stats.json` | per-file statistics (§1) |
| `bounds_simplify.py` → `bounds_simplify.json` | inflation cost, ub_gap, simplification table (§1, §2) |
| `make_pairs.py`, `cpp_bench/collide_bench.cpp` | collision cost (§3.1). Regenerate the 18 MB pair files with `python make_pairs.py cpp_bench`, build with `g++ -O2 -std=c++17 cpp_bench/collide_bench.cpp`, run `collide_bench cpp_bench/pairs_full.txt cpp_bench/pairs_simpl.txt` |
| `nfp_cost.py`, `test_nfp.py` | NFP cost and correctness (§3.2) |
| `blf_proto.py` | NFP bottom-left-fill prototype (strip regions, rotation policies) |
| `run_blf_experiments.py` → `blf_results.json`, `table_blf.py` → `blf_v1_table.md` | §4.1 |
| `run_blf2.py` → `blf2_results.json`, `blf_v2_table.md` | §4.2 |
| `run_blf_n.py` → `blf_n_results.json`, `blf_n.out` | §5 |
| `gls_proto.py`, `run_gls_batch.py` → `gls_*.json`, `gls_*.log`, `gls_batch.out`; `gls_summary.py` → `gls_summary.md` | §6 |
| `tiling_test.py` → `tiling.md` | §7 |
| `try1.py`, `plot_set.py`, `plot_layout.py` | one-off run / plotting helpers |
