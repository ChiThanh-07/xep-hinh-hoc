# Results on the 1000 training files (task 8)

## Setup

| Item | Value |
|---|---|
| Machine | AMD Ryzen 7 4800H with Radeon Graphics, 8 cores / 16 threads, Windows 11 |
| Build | `scripts/build.ps1`, MinGW g++ C++17, `CMAKE_CXX_FLAGS_RELEASE = -O2` |
| Commit | `022afa6` |
| Date | 2026-12-08 22:13 (full run start) / 2026-12-09 02:15 (phase-1 run start) |
| Run A `full1000` | `python tools/bench.py --all --jobs 4 --label full1000 -- --threads 4` (default solver flags otherwise) → `runs/20261208-221345_full1000` |
| Run B `full1000_p1` | `python tools/bench.py --all --jobs 8 --label full1000_p1 -- --threads 2 --phase1-only` → `runs/20261209-021502_full1000_p1` |

The runs were sequential (no overlap). Every output was validated by `tools/checker.py` inside `bench.py`.

## Headline

| Run | Files | % valid | Mean n | Median n | Mean n/ub_gap | Mean util | Total WA | Mean time | Max time | Timeouts |
|---|---|---|---|---|---|---|---|---|---|---|
| A full (phase 1 + 2) | 1000 | 100.0% | 18.374 | 17 | 0.8261 | 0.7921 | 1.87142e+09 | 57.56 s | 57.73 s | 0 |
| B phase 1 only | 1000 | 100.0% | 17.871 | 16 | 0.8015 | 0.7684 | 2.08448e+09 | 5.11 s | 12.50 s | 0 |

Comparison (`bench.compare`, A vs B): A gained on 468 files, lost on 0, same on 532; total n delta +503.

**Invalid files: none. Timeouts: none** (both runs).

## Distribution (run A)

n/ub_gap histogram, 0.05 bins:

| n/ub_gap | Files |
|---|---|
| 0.70–0.75 | 3 |
| 0.75–0.80 | 157 |
| 0.80–0.85 | 614 |
| 0.85–0.90 | 211 |
| 0.90–0.95 | 15 |

- Files at n = ub_gap: **0**.
- Phase 2 gain (solver_n − solver_n0): 0 sets on 532 files, 1 set on 437, 2+ sets on 31; never negative.
- Time to first gain (`solver_t_first_gain`, 468 files that gained): median 5.52 s, p90 28.18 s.

## Ten weakest files by n/ub_gap (run A)

| File | n | ub_gap | Util | Note |
|---|---|---|---|---|
| set_000115 | 5 | 7 | 0.696 | Few large sets (A_set ≈ 1.25e6); phase 2 found no gain. |
| set_000659 | 5 | 7 | 0.680 | Same profile as 115; lowest utilisation of the ten; no gain. |
| set_000835 | 11 | 15 | 0.722 | Mid-size sets; no gain from phase 2. |
| set_000084 | 15 | 20 | 0.735 | Phase 2 gained 1 set at 2.3 s, then stalled. |
| set_000093 | 9 | 12 | 0.727 | No gain. |
| set_000122 | 6 | 8 | 0.730 | Large sets (A_set ≈ 1.09e6); no gain. |
| set_000156 | 12 | 16 | 0.734 | No gain. |
| set_000222 | 9 | 12 | 0.733 | No gain. |
| set_000339 | 24 | 32 | 0.732 | Many small sets; phase 2 gained 1 at 6.2 s. |
| set_000383 | 6 | 8 | 0.701 | Large sets; no gain. |

Eight of the ten got no phase-2 gain; the small-n ones (5–6 sets) lose most in ratio from a single missing set.

## Example layouts (run A)

High — set_000130, n = 38, ub_gap = 41 (0.927), util 0.886:

![set_000130](img/full1000_high_set_000130.svg)

Median — set_000279, n = 19, ub_gap = 23 (0.826), util 0.802:

![set_000279](img/full1000_median_set_000279.svg)

Low — set_000115, n = 5, ub_gap = 7 (0.714), util 0.696:

![set_000115](img/full1000_low_set_000115.svg)
