// Phase 1: N-search per BLF variant and the variant portfolio over threads (docs/ALGO.md §4).
#pragma once

#include <cstdint>
#include <map>
#include <string>
#include <vector>

#include "io/problem.hpp"
#include "place/blf.hpp"
#include "place/deadline.hpp"
#include "place/nfp.hpp"

namespace place {

constexpr int kNumVariants = 16;
constexpr int kMaxRuns = 5;          // BLF runs per variant once a feasible N is known
constexpr int kMaxRunsNoFeasible = 12;
constexpr double kStartFrac = 0.79;  // N-search start: round(0.79 * ub_gap)

struct VariantResult {
    int n = 0;                          // largest N whose BLF length <= L (0: none found)
    Layout feasible;                    // layout for n (set ids assigned)
    std::map<int, Layout> strips;       // every BLF layout built, by N (phase 2 starts: N > n)
    int runs = 0;
    bool cut = false;                   // the deadline stopped the search
};

// §4 N-search: start at clamp(round(0.79 ub_gap), 1, ub_gap); feasible (length <= L) moves up,
// infeasible moves down (with a proportional jump N*L/length when it is further than one step);
// stops at the first sign change, at ub_gap, or after kMaxRuns runs (kMaxRunsNoFeasible while no
// feasible N is known).
VariantResult searchN(const io::Problem&, NfpCache&, const BlfConfig&, Deadline, BlfStats* stats = nullptr);

// Variant k of the §4 table (k in [0, 16)); `seed` drives the order perturbation of 7..15.
BlfConfig variantConfig(int k, uint64_t seed);

struct VariantOutcome {
    int variant = -1;
    BlfConfig cfg;
    VariantResult res;
    BlfStats stats;
    double seconds = 0.0;
    bool ran = false;
    std::string error;   // exception text, if the variant threw
};

struct PortfolioResult {
    int n = 0;
    int bestVariant = -1;
    Layout best;                          // layout of n (set ids assigned), empty when n = 0
    std::vector<VariantOutcome> variants; // indexed by variant
    BlfStats stats;                       // summed over variants
};

// Runs variants 0..numVariants-1 on `threads` threads (work queue in index order). Best = max n,
// then shorter usedLength, then lower variant index (deterministic for a given seed whenever
// every variant finishes before the deadline).
PortfolioResult runPortfolio(const io::Problem&, NfpCache&, int threads, uint64_t seed, Deadline,
                             int numVariants = kNumVariants);

}  // namespace place
