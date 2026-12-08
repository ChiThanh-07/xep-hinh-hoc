// Guided local search overlap minimisation (docs/ALGO.md §5.4, §5.5): searchPosition moves one
// item to the pose of least weighted overlap among random samples refined by adaptive coordinate
// descent; separate() repeats it over the colliding items with GLS pair weights until the layout
// is collision-free, or gives up after kMax strikes and leaves the best (least overlap) state.
#pragma once

#include <functional>

#include "opt/state.hpp"
#include "place/deadline.hpp"

namespace opt {

// Stopping control shared by separate() and explore(). Every check reads the clock; callers poll
// at least once per item move (~1 ms), well under the 10 ms watchdog requirement.
struct Control {
    place::Deadline dl;
    long long* iters = nullptr;          // remaining GLS iteration budget (--iters); nullptr: unlimited
    std::function<bool()> abort;         // e.g. another worker solved this N, or a global stop
    std::function<bool()> preempt;       // polled once per GLS iteration: end separate() early (Stopped)
                                         // without stopping the caller (share mode); not part of stop()
    bool stop() const {
        if (iters && *iters <= 0) return true;
        if (abort && abort()) return true;
        return dl.expired();
    }
};

struct SepStats {
    long long iters = 0;    // GLS iterations (one pass over the colliding items)
    long long moves = 0;    // searchPosition calls
    long long calls = 0;    // separate() calls
    long long feasible = 0; // of which ended collision-free
};

enum class SepResult { Feasible, Infeasible, Stopped };

class Searcher {
public:
    Searcher(State& s, const Params& p, Rng& rng) : s_(s), P_(p), rng_(rng) {}
    // ALGO §5.4: move item i to the best pose found (never increases its weighted overlap).
    void searchPosition(int i);
    // ALGO §5.5. Feasible: the state is collision-free. Infeasible / Stopped: the state is the
    // best (least total overlap) state seen. Weights are cleared at the start.
    SepResult separate(int nMax, Control&, SepStats*);

private:
    struct Cand {
        double v = 0.0;
        const RotShape* rs = nullptr;
        geom::Vec2 p;
    };
    void offer(const Cand& c, double diam);
    double worstTop() const;
    void refine(int i, Cand& c);

    State& s_;
    const Params& P_;
    Rng& rng_;
    Cand top_[8];
    int nTop_ = 0;
    RotShape rot_[16];      // free-rotation scratch shapes (candidates + trial)
    int nextRot_ = 0;
    std::vector<int> order_;
    std::vector<Pose> best_;
};

}  // namespace opt
