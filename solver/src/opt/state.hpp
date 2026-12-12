// Phase-2 state (docs/ALGO.md §5.1): items with rotated local and world colShapes, a uniform grid,
// the colliding pairs with their overlap proxy (§5.2), GLS pair weights and the container length Lc.
// Every pose is kept inside IFP(t, theta, Lc) (containment is never penalised). Not thread-safe:
// one State per worker thread.
#pragma once

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "collide/collide.hpp"
#include "collide/grid.hpp"
#include "geom/vec.hpp"
#include "io/problem.hpp"
#include "validate/validate.hpp"

namespace opt {

// Tuning knobs of phase 2 (ALGO §5.4-§5.6, §9 task 7). eps is the proxy's epsilon factor
// (0.01 * max diam), fixed inside collide::overlapProxy.
struct Params {
    int nDiv = 32, nFoc = 32, nRefine = 3, cdMaxEval = 60;
    int kMax = 3, nMaxExplore = 50, nMaxFinal = 50;   // §5 says 200 / 100; tuned (ALGO §13.2, T4)
    double mU = 2.0, mL = 1.2, mD = 0.95, eps = 0.01, r0 = 0.01, rMin = 0.001, rMax = 0.02;
    bool freeRot = false;
    // Extensions (tuning; see ALGO §13). The defaults are the tuned configuration T5 of ALGO §13.2;
    // §5 as written is nMaxExplore=200 nMaxFinal=100 failMode=0 impFrac=0 shareTol=0.
    int shrinkMode = 0;        // 0: clamp items beyond the new length (§5.6); 1: shift items right of a random split
    double focusFrac = 0.5;    // focused samples: p = current + U(+-focusFrac * diam)^2
    double cdStep0 = 0.1;      // CD initial step (fraction of diam)
    double cdMinStep = 0.01;   // CD stops when both steps are below this (mm)
    double appendBack = -1.0;  // appending a set: x0 = max(0, len(F) - appendBack); < 0: len(F) + 1.002 (§5.6)
    int failMode = 1;          // 0: on failure shrink less from the last feasible layout (§5.6);
                               // 1: keep the failed attempt's best infeasible state, disrupt it, retry at the same length
    int maxContFails = 4;      // failMode 1: retries at one length before falling back with r / 2
    int startSort = 0;         // first N: 0 = worker k takes variant k mod 16's strip (§5.6); 1 = strips by length
    int startTop = 0;          // startSort 1: > 0 = every worker takes one of the startTop shortest strips
    double impFrac = 0.01;     // separate(): an iteration counts as an improvement only if z < zbest (1 - impFrac)
    int maxSepIters = 0;       // separate(): give up after this many GLS iterations (0: no cap)
    double shareTol = 0.001;   // > 0: a worker whose best length exceeds the global best of the same N by more
                               // than this fraction continues from the global best layout (0: independent workers)
    // Study prototypes (ALGO §14), default off.
    double restartStall = 0.0; // > 0: when the best length of the current N has not improved by >= 0.05 % for
                               // this many seconds, every worker restarts N from a new start layout (an epoch)
    int restartMode = 0;       // restart start: 0 = next phase-1 strips of n0+1 by length, else the incumbent
                               // with one set re-appended (new seed); 1 = a fresh BLF of all N sets
                               // (variant (k + epoch*T) mod 16, new seed)
    int appendStart = 0;       // > 0: the last appendStart workers start N = n0+1 from the incumbent with one set
                               // appended (see appendBack) instead of a phase-1 strip
};

// Set one Params field from "name=value" (tuning flag --param). False on an unknown name or value.
bool setParam(Params&, const std::string& kv);

// Small, fast, deterministic RNG (splitmix64 stream).
struct Rng {
    uint64_t s;
    explicit Rng(uint64_t seed = 1) : s(seed) {}
    uint64_t next() {
        uint64_t z = (s += 0x9E3779B97F4A7C15ULL);
        z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ULL;
        z = (z ^ (z >> 27)) * 0x94D049BB133111EBULL;
        return z ^ (z >> 31);
    }
    double uni() { return static_cast<double>(next() >> 11) * (1.0 / 9007199254740992.0); }
    double uni(double a, double b) { return a + (b - a) * uni(); }
    int below(int n) { return n <= 1 ? 0 : static_cast<int>(next() % static_cast<uint64_t>(n)); }
};

// splitmix64 of a combination of values (worker seeds: mix(seed, k, N)).
uint64_t mixSeed(uint64_t a, uint64_t b = 0, uint64_t c = 0);

// colShape of a type rotated by theta about its centroid, and the bounds of the rotated orig.
struct RotShape {
    int type = -1;
    double theta = 0.0;
    collide::Shape local;    // ring, poles, box relative to the centroid; diam, lam
    geom::AABB obox{};       // bounds of Rot(theta) * orig (circle: [-r, r]^2)
};
// Same arithmetic as place::makeKindInfo (collide::placed at the origin), so a BLF layout loads
// without colShape collisions.
void makeRot(const io::Problem&, int type, double theta, RotShape& out);

struct Item {
    RotShape rs;
    geom::Vec2 p;
    collide::Shape world;    // rs.local translated by p
};

struct Pose {
    double theta = 0.0;
    geom::Vec2 p;
};

class State {
public:
    // policy: geom::AnglePolicy whose angle list R_t the moves sample from.
    State(const io::Problem&, int policy);

    const io::Problem& problem() const { return pr_; }
    int policy() const { return policy_; }
    void setPolicy(int policy);   // rebuilds the angle tables (call before load)
    // R_t: rotated shapes of the policy's angles for `type` (stable references).
    const std::vector<RotShape>& angles(int type) const { return table_[type]; }
    // Rotated shape for (type, theta): a table entry when theta is one, else computed into `tmp`.
    const RotShape& rot(int type, double theta, RotShape& tmp) const;

    // Replace all items; container length Lc. Every item must lie in the strip [0, 3L] x [0, W].
    void load(const std::vector<validate::Placement>&, double Lc);
    int size() const { return static_cast<int>(items_.size()); }
    const Item& item(int i) const { return items_[i]; }
    double Lc() const { return Lc_; }
    // Set the container length and clamp every item into its IFP (items beyond it slide left).
    void setLc(double Lc);
    // shrinkMode 1: Lc -= delta; every item whose centroid lies right of xSplit moves left by delta
    // (then clamped into its IFP).
    void shrinkAt(double xSplit, double delta);

    // IFP(t, theta, Lc) of a rotated shape; false when it is empty.
    bool ifp(const RotShape&, geom::AABB& out) const;
    geom::Vec2 clampIfp(const RotShape&, geom::Vec2 p) const;

    // Weighted overlap of item i placed at (rs, p) against every other item: sum w_ij * o_ij.
    // Returns as soon as the partial sum reaches `ub` (then the value is >= ub, not exact).
    // Requires beginMove(i) (the weights of i's pairs are primed into a dense array).
    double eval(int i, const RotShape& rs, geom::Vec2 p, double ub);
    void beginMove(int i);
    void endMove(int i);
    // Move item i (updates the grid and the colliding pairs). rs may alias item(i).rs.
    void move(int i, const RotShape& rs, geom::Vec2 p);

    bool colliding(int i) const { return !coll_[i].empty(); }
    void collidingItems(std::vector<int>& out) const;
    long long pairCount() const { return pairs_; }
    double overlap() const;          // z = sum over colliding pairs of o_ij (recomputed)
    double maxPairOverlap() const;   // e_max

    // GLS (ALGO §5.5, sparrow Alg. 8): colliding pairs w *= mL + (mU - mL) o / e_max (>= 1),
    // other stored weights w = max(1, mD w) (dropped at 1).
    void clearWeights();
    void updateWeights(double mL, double mU, double mD);
    double weight(int i, int j) const;

    void poses(std::vector<Pose>&) const;
    void restore(const std::vector<Pose>&);   // moves only the items whose pose differs
    double usedLength() const;                // max p.x + obox.x1
    std::vector<validate::Placement> placements() const;   // setId 0

    long long evals = 0;   // eval() calls

private:
    struct Pair { int j; double o; };
    struct WPair { int j; double w; };
    void translateInto(collide::Shape& dst, const collide::Shape& local, geom::Vec2 p) const;
    void dropPairs(int i);
    void addPairs(int i);
    double* wfind(int i, int j);

    const io::Problem& pr_;
    int policy_ = 0;
    std::vector<std::vector<RotShape>> table_;
    double Lc_ = 0.0;
    std::vector<Item> items_;
    std::unique_ptr<collide::Grid> grid_;
    std::vector<std::vector<Pair>> coll_;
    long long pairs_ = 0;
    std::vector<std::vector<WPair>> w_;     // symmetric: (i, j) stored in w_[i] and w_[j]
    std::vector<double> wDense_;            // weights of the item being moved, 1 elsewhere
    collide::Shape cand_;
    std::vector<int> near_;
    double cell_ = 40.0;
};

}  // namespace opt
