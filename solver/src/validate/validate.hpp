// Strict final validator and repair (docs/ALGO.md §6). Stricter than tools/checker.py:
// gap >= 1.0001 (checker 1 - 1e-6), bounds +-1e-9 (checker +-1e-6), rigid fit <= 1e-9 (1e-6).
#pragma once

#include <string>
#include <vector>

#include "geom/vec.hpp"
#include "io/problem.hpp"

namespace validate {

constexpr double kGapReq = 1.0001;
constexpr double kBoundsTol = 1e-9;
constexpr double kRigidTol = 1e-9;

struct Placement {
    int type = -1;
    double theta = 0.0;
    geom::Vec2 p;        // world position of the type's centroid c (circle: the centre)
    int setId = 0;
};

// what: "gap" (a, b = placement indices, dist = exact distance), "bounds" / "rigid" / "type" /
// "nonfinite" (a = placement, b = -1), "set" (a = first placement of the set, b = -1,
// dist = placed count of the offending type).
struct Violation {
    int a = -1, b = -1;
    double dist = 0.0;
    std::string what;
};

struct Report {
    bool ok = true;
    double minGap = 0.0;          // smallest computed pair distance (+inf if no pair was near)
    std::vector<Violation> v;
    int sets = 0;                 // distinct set ids
};

struct RigidFit {
    double theta = 0.0;
    geom::Vec2 pbar, qbar;        // vertex means of P and Q
    double dev = 0.0;             // max |Q_i - F_i|
};
// Checker-style fit of Q onto P: theta = arg sum conj(P_i - pbar) (Q_i - qbar),
// F_i = qbar + Rot(theta) (P_i - pbar).
RigidFit fitRigid(const geom::Ring& P, const geom::Ring& Q);

// (1) recompute Q from (theta, p) and the input vertices (rounded as printed), (2) rigid-fit
// self-check, (3) bounds, (4) grid broad phase over boxes grown by gapReq, (5) exact distance
// >= gapReq per candidate pair (polygon/circle analytic), (6) set completeness.
Report check(const io::Problem&, const std::vector<Placement>&, double gapReq = kGapReq);

// Repeatedly drops the set id involved in the most violations until check() passes. Logs every
// drop to stderr (it means a bug upstream). Always ends with a valid (possibly empty) layout.
std::vector<Placement> dropViolatingSets(const io::Problem&, std::vector<Placement>, double gapReq = kGapReq);

}  // namespace validate
