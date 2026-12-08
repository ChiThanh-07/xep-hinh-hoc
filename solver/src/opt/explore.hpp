// Phase 2 driver (docs/ALGO.md §5.6, §5.7): strip-shrink exploration for a target N, and the
// worker pool that raises N one set at a time from the phase-1 incumbent.
#pragma once

#include <chrono>
#include <functional>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "io/problem.hpp"
#include "opt/gls.hpp"
#include "opt/state.hpp"
#include "place/deadline.hpp"
#include "place/nfp.hpp"
#include "place/portfolio.hpp"
#include "validate/validate.hpp"

namespace opt {

struct ExploreStats {
    SepStats sep;
    long long shrinkOk = 0, shrinkFail = 0, disrupts = 0, disruptOk = 0, adopted = 0;
};

struct ExploreHooks {
    std::function<void(const State&, double)> onFeasible;   // each new (shorter) feasible layout and its length
    // Polled before every shrink attempt: true (and a layout of the same N, its policy and length)
    // when the worker should continue from that layout instead (share mode).
    std::function<bool(std::vector<validate::Placement>&, int&, double&)> adopt;
    int debug = -1;                           // >= 0: print one stderr line per separate() (worker id)
};

// ALGO §5.6 for one N. `start` must be collision-free in colShape geometry inside [0, 3L] x [0, W]
// (a BLF strip layout). Shrinks the container toward L while separate() keeps the layout
// collision-free. Returns the placements (set ids 0) as soon as the used length is <= L, nullopt
// when stopped (deadline, iteration budget, abort). The state's policy decides the sampled angles.
std::optional<std::vector<validate::Placement>> explore(State&, const std::vector<validate::Placement>& start,
                                                         const Params&, Rng&, Control&, const ExploreHooks&,
                                                         ExploreStats*);

struct ImproveConfig {
    Params params;
    int threads = 1;
    uint64_t seed = 1;
    place::Deadline dl;
    long long iters = 0;      // GLS iteration budget per worker (0: unlimited); for reproducible tests
    double stall = 0.0;       // stop when the best strip length has not improved by >= 0.05 % for this long (0: off)
    std::chrono::steady_clock::time_point t0 = std::chrono::steady_clock::now();   // times are relative to it
    bool verbose = true;      // one stderr line per published N
};

// Validates and writes a layout of N sets (set ids unassigned). True when it is now on disk.
using PublishFn = std::function<bool(const std::vector<validate::Placement>&, int N)>;

struct ImproveResult {
    int n = 0;                       // sets of the last layout phase 2 published (portfolio n if none)
    int workers = 0;
    long long evals = 0, iters = 0, moves = 0, sepCalls = 0, sepFeasible = 0, disrupts = 0;
    double workerSeconds = 0.0;      // summed over workers
    double tStart = 0.0, tEnd = 0.0; // seconds since t0
    std::vector<std::pair<double, int>> gains;   // (seconds since t0, N) for every published N
    std::vector<double> progress;    // seconds since t0 of every global progress event (stall rule)
    bool stalled = false;
    std::string error;               // first worker exception, if any
};

// §5.7: `threads` workers explore N = solvedN + 1 from the incumbent; the first to reach length <= L
// publishes (through `publish`, under a mutex) and every worker restarts on the next N.
// For the first N = n0 + 1, worker k starts from variant (k mod 16)'s phase-1 strip of n0 + 1 sets
// when there is one, otherwise from the incumbent with one set appended by BLF.
ImproveResult improve(const io::Problem&, place::NfpCache&, const place::PortfolioResult&, const ImproveConfig&,
                      const PublishFn&);

}  // namespace opt
