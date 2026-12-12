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
| `imp_logs.py` | §9: parse a bench run's solver logs into phase-2 timelines (progress, gains, final excess) |
| `imp_compare.py` | §9: compare bench runs by total WA, sets, gained files and final excess |
| `imp_pairs.py` → `imp_pairs.csv`, `imp_pairs.out` | §9.2: pair-block density per piece type (all 1000 files) |
| `imp_blocks.py` → `imp_blocks_sample50.{csv,out}`, `imp_blocks_pert_sample50.{csv,out}` | §9.3: Python BLF with pair blocks / perturbed orders at N = n0 + 1 |


## 9. Improvement study (ALGO §14), 2026-12-12

Tuning sample = `bench.py --sample 50 --sample-seed 11 --jobs 4 -- --threads 4 --time 20` (ALGO
§13.2). Binaries: `runs/bin/s14base` (HEAD), `runs/bin/s14proto` (+ `restartStall`, `restartMode`,
`appendStart` params, default off), `runs/bin/s14proto2` (+ `--variants V`, default 16). With
default flags both prototypes write byte-identical outputs to `s14base` (`--threads 1 --iters 3000
--seed 3` on set_000987 and `--iters 400 --seed 7` on set_000119, `cmp`). WA = L·W − n·A_set per
file; all deltas below are computed from `results.csv` with `imp_compare.py`. "excess" = best strip
length reached for the first unsolved N / 6000 − 1, mean over files (from the logs). The Python
prototypes ran concurrently with some bench runs (one core of sixteen).

### 9.1 Where the WA is (`runs/20261208-221345_full1000`, 60 s, 4 threads; `imp_logs.py`)

Quartiles of A_set, 250 files each:

| A_set quartile | sum WA | mean n | mean util | phase-2 sets (WA) | median next0 excess | median final excess | median idle at end | gains after 30 s / 45 s |
|---|---|---|---|---|---|---|---|---|
| 201 518–304 035 | 4.23e8 | 29.2 | 0.812 | 154 (3.92e7) | 2.03 % | 2.16 % | 42.9 s | 9 / 2 |
| 304 305–420 034 | 4.56e8 | 20.0 | 0.797 | 141 (5.08e7) | 2.54 % | 2.91 % | 37.8 s | 8 / 2 |
| 420 066–568 967 | 4.71e8 | 14.7 | 0.791 | 129 (6.27e7) | 3.52 % | 4.32 % | 37.9 s | 15 / 3 |
| 569 496–1 350 210 | 5.21e8 | 9.6 | 0.768 | 79 (6.04e7) | 5.34 % | 5.52 % | 32.5 s | 14 / 7 |

* One set is worth A_set of WA: 253 k / 363 k / 488 k / 746 k mean per quartile, so a set on a
  top-quartile file is worth 3× a set on a bottom-quartile file. Total WA 1.871e9; +1 set on every
  file would be −4.63e8.
* "idle at end" = run end − last progress event (≥ 0.05 % length improvement) for the unsolved N:
  median 38.2 s, mean 34.6 s of ~57 s; 77 % of files idle > 20 s, 62 % > 30 s.
* Gains (published N) per 5 s window, count (WA): 0–5 s 222 (9.48e7), 5–10 110 (4.25e7), 10–15 54
  (2.04e7), 15–20 29 (1.31e7), 20–25 20 (9.27e6), 25–30 22 (1.04e7), 30–35 15 (7.47e6), 35–40 11
  (4.80e6), 40–45 6 (2.68e6), 45–50 7 (3.71e6), 50–55 4 (2.16e6), 55–57.5 3 (1.77e6).
* Plateau before a gain (time since the previous progress event of that N, ignoring the last
  second): > 5 s for 120 of 503 gains, > 10 s for 64, > 20 s for 24.
* Gains by start: 344 from a phase-1 strip of n0 + 1, 159 from an appended set.
* Gains by phase-1 next0 excess (shortest phase-1 strip of n0 + 1): < 1 %: 150/174 files, 1–2 %:
  115/169, 2–3 %: 97/176, 3–5 %: 76/241, 5–10 %: 27/204 (mean A_set 592 k), > 10 %: 3/36 (mean
  A_set 800 k).

### 9.2 Candidate A — pair-block densities (`imp_pairs.py`, all 1000 files, 11 593 types)

Pieces inflated by 0.5 mm; pair = two copies at r and r + 180° (or r and r) glued at the NFP vertex
with the smallest pair bounding box; single = best of r ∈ {0°, 90°}; weights = share of the set area.

| measure | single | pair r/r+180 | pair r/r |
|---|---|---|---|
| area / AABB, weighted mean | 0.700 | 0.718 | 0.678 |
| area / convex hull, weighted mean | 0.877 | 0.849 | 0.792 |

* Types with q ≥ 2: 71.8 % (every file has some); with N sets every type has ≥ N copies anyway.
* Near-rectangular (area / AABB ≥ 0.95): 2 639 types but only 4.5 % of the set area (narrow strips).
* AABB gain of the 180° pair ≥ 0.05: 18.7 % of set area; ≥ 0.08: 10.5 % (median file 7.3 %, 171
  files 0 %); ≥ 0.10: 8.1 %; ≥ 0.15: 0.3 %. In convex-hull terms the pair is less compact than the
  single piece for 83 % of types: pairing removes bounding-box waste that BLF already fills with other
  pieces.

### 9.3 Candidate A — Python BLF at N = n0 + 1 (`imp_blocks.py`, the 50 tuning files)

in4, area order, criterion right; N = n0 + 1 of `s14_base20a`; strip excess = length / 6000 − 1.
`sel0.08` pairs only the types with an AABB gain ≥ 0.08; `sel0.08p` orders by single-piece area;
`all` pairs every type (task-3 configuration); `pert1..3` = no blocks, area order perturbed like
C++ variants 7–15 (neighbouring swaps, p = 0.15), the control. All 150 block layouts valid.

| configuration | mean excess | better / worse than base (of 50) |
|---|---|---|
| base | 4.66 % | — |
| sel0.08 | 5.59 % | 10 / 29 |
| sel0.08p | 5.57 % | 8 / 31 |
| all | 8.61 % | 6 / 44 |
| pert1 / pert2 / pert3 | 4.71 / 4.42 / 4.68 % | 23/22, 16/7, 2/4 |

Value as an extra portfolio member (best-of per file, mean excess; A_set-weighted in brackets):

| portfolio | best-of excess |
|---|---|
| base | 4.66 % (5.34 %) |
| base + all | 4.28 % (4.78 %) |
| base + sel0.08 | 4.40 % (5.14 %) |
| base + pert1 | 4.11 % (4.71 %) |
| base + pert2 | 4.31 % (4.81 %) |
| base + sel0.08, sel0.08p, all | 4.00 % (4.56 %) |
| base + pert1, pert2, pert3 | 3.97 % (4.52 %) |

Blocks make a single BLF run worse, and as extra portfolio members they are worth what any random
order perturbation is worth. The C++ best-of-16 next0 on the same files is 3.70 %.

### 9.4 Candidates B and C — 20 s runs on the tuning sample

| run | change | total WA | ΔWA vs base20a | sets | gained | excess |
|---|---|---|---|---|---|---|
| `20261212-165327_s14_base20a` | defaults | 9.7491e7 | 0 | 939 | 17 | 3.61 % |
| `20261212-171930_s14_base20b` | defaults (repeat) | 9.8001e7 | +5.09e5 | 937 | 17 | 3.59 % |
| `20261208-195152_t5_share` | defaults (ALGO T5) | 9.7700e7 | +2.09e5 | 938 | 17 | 3.61 % |
| `20261208-201241_t5b_repeat` | defaults (T5b) | 9.7712e7 | +2.21e5 | 938 | 17 | 3.76 % |
| `20261212-170006_s14_startsort` | `startSort=1` (workers start from the 4 shortest n0+1 strips) | 9.7585e7 | +9.3e4 | 938 | 18 | 3.79 % |
| `20261212-170359_s14_rs5m0` | `restartStall=5 restartMode=0` (71 restarts) | 9.8215e7 | +7.24e5 | 936 | 16 | 3.67 % |
| `20261212-170752_s14_rs5m1` | `restartStall=5 restartMode=1` (70 restarts) | 9.7879e7 | +3.88e5 | 937 | 16 | 3.59 % |
| `20261208-200841_t9_append` | `appendBack=600` (ALGO T9) | 9.8942e7 | +1.45e6 | 935 | 15 | 3.34 % |
| `20261212-171144_s14_ins` | `appendBack=100000` (new set BLF from x = 0 into the holes) | 9.7921e7 | +4.30e5 | 937 | 17 | 3.71 % |
| `20261212-171537_s14_ins_as2` | `appendBack=100000 appendStart=2` (2 of 4 workers start n0+1 that way) | 9.7733e7 | +2.41e5 | 937 | 16 | 3.46 % |

Five runs with default flags (with base20c, §9.7) span 936–939 sets and 9.749e7–9.855e7 WA. Every variant lies
inside that band or above it (T9); none beats the best default run (only E does, §9.7). Start of the appended layout
for N > n0 + 1 (first progress line of that N, 18 common (file, N)): append at the end 7.25 %
excess, insertion from x = 0 7.21 %; best reached 4.29 % vs 4.54 %.

### 9.5 Candidate B at the production budget (60 s, tuning sample)

| run | change | total WA | sets | gained | excess |
|---|---|---|---|---|---|
| `20261208-202028_stall60` | defaults | 9.4741e7 | 945 | 22 | 3.67 % |
| `20261208-221345_full1000` (same 50 files) | defaults | 9.5491e7 | 942 | 21 | 3.59 % |
| `20261212-175238_s14_rs15_t60` | `restartStall=15 restartMode=0` | 9.4958e7 | 943 | 21 | 3.73 % |

91 restarts, on all 50 files. 2 of the 24 gains came after a restart of the same N (set_000463
N = 11 at 26.8 s, after a restart at 19.6 s; set_000669 N = 8 at 55.6 s, restart at 35.1 s).
Per-file differences against both references: +1 on set_000463 (A_set 674 k, 11 vs 10 / 10), −1 on
set_000609 (23 / 23 → 22); the rest (573, 665, 756, 799, 875) also differ between the two
references.

### 9.6 Candidate D — `--time 100` (`imp_time.py`)

| run | files | sets | total WA | sets published after 57.5 s | max wall |
|---|---|---|---|---|---|
| `20261212-172328_s14_t100` | tuning 50 | 946 | 9.4998e7 | 2 (set_000609 N = 23 at 62.4 s, set_000644 N = 36 at 57.6 s), WA −5.26e5 | 97.63 s |
| 60 s references (stall60 / full1000) | tuning 50 | 945 / 942 | 9.4741e7 / 9.5491e7 | — | 57.7 s |
| `20261212-174442_s14_weak_t100` | weak 10 | 103 | 2.4695e7 | 0 | 97.60 s |
| `20261212-174936_s14_weak_t60` | weak 10 | 104 | 2.4144e7 | — | 57.62 s |
| full1000 (same 10 files) | weak 10 | 102 | 2.5286e7 | — | 57.6 s |

Within the 100 s run, the excess of the next N (n at 57.5 s + 1) fell from 3.56 % at 57.5 s to
3.27 % at 97.5 s (21 of 50 files still improving by ≥ 0.05 %); weak ten 4.11 % (60 s run) vs
3.34 % (100 s run). full1000 for comparison: 25 sets published in 37.5–57.5 s (WA −1.26e7 over
1000 files).

### 9.7 E — larger phase-1 portfolio (`--variants 32`, 20 s, tuning sample)

Variants 16–31 are perturbed copies of 0–7 with their own seeds (`runs/bin/s14proto2`).

| run | change | total WA | sets | Σ n0 | next0 excess | phase 1 median / max |
|---|---|---|---|---|---|---|
| `20261212-165327_s14_base20a` | defaults (16 variants) | 9.7491e7 | 939 | 919 | 3.70 % | 2.4 / 7.5 s |
| `20261212-180520_s14_v32` | `--variants 32` | 9.8774e7 | 935 | 921 | 3.67 % | 3.8 / 12.0 s (cap) |
| `20261212-180912_s14_v32s` | `--variants 32 --param startSort=1` | 9.7082e7 | 939 | 921 | 3.67 % | — |
| `20261212-181317_s14_v32s_b` | `--variants 32 --param startSort=1` (repeat) | 9.7089e7 | 939 | 921 | 3.67 % | — |
| `20261212-181710_s14_base20c` | defaults (repeat) | 9.8553e7 | 936 | 919 | 3.70 % | — |

n0 rose on 2 files (set_000541 29 → 30, set_000551 21 → 22), both of which phase 2 reaches from 16
variants anyway; next0 moved by 0.03 pp. Five default 20 s runs (base20a/b/c, T5, T5b) span
9.749e7–9.855e7 (mean 9.789e7, 936–939 sets); both `v32s` runs are below all of them (9.708e7).

Start diversity on single files (n per run; "default" = the 8 runs with default flags at 20, 60 and
100 s: base20a/b/c, T5, T5b, stall60, full1000, s14_t100):

| file (A_set) | default runs | runs that start some workers elsewhere |
|---|---|---|
| set_000463 (674 k) | 10 in all 8 (also at 100 s) | 11 in startsort, rs5m1, ins_as2, rs15_t60, v32s, v32s_b; 10 in rs5m0, ins, v32 |
| set_000194 (238 k) | 29 in 7 of 8 (30 at 100 s) | 30 in ins_as2, v32s, v32s_b; 29 in the others |

### 9.8 E — confirmation runs (fresh samples, 60 s)

| run | sample | change | sets | total WA | ΔWA |
|---|---|---|---|---|---|
| `20261212-182140_s14_s12_base20` | `--sample-seed 12`, 20 s | defaults | 964 | 9.4402e7 | — |
| `20261212-182532_s14_s12_v32s` | `--sample-seed 12`, 20 s | `--variants 32 --param startSort=1` | 964 | 9.4282e7 | −1.20e5 |
| `20261212-184210_s14_s13_base20` | `--sample-seed 13`, 20 s | defaults | 925 | 9.7088e7 | — |
| `20261212-184602_s14_s13_v32s` | `--sample-seed 13`, 20 s | `--variants 32 --param startSort=1` | 925 | 9.6979e7 | −1.10e5 |
| `20261212-182925_s14_v32s_t60` | tuning, 60 s | `--variants 32 --param startSort=1` | 945 | 9.4387e7 | −3.54e5 vs stall60, −1.10e6 vs full1000 |

set_000463 = 11 and set_000194 = 30 again in the 60 s run. Seed 12: 2 files better / 2 worse;
seed 13: 1 / 1.
