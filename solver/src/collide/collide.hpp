// Narrow-phase collision test and overlap proxy (docs/ALGO.md §5.2, §5.3).
#pragma once

#include <vector>

#include "geom/vec.hpp"

namespace collide {

struct Shape {
    geom::Ring ring;                   // CCW
    geom::AABB box{};
    std::vector<geom::Circle> poles;   // disjoint circles inside ring
    double diam = 0.0;                 // 2 * max |v| over the local-frame ring (rotation invariant)
    double lam = 0.0;                  // sqrt(area(convex hull of ring))
};

// Build a local-frame shape (ring around the origin): box, poles, diam, lam.
Shape makeShape(const geom::Ring& localRing, bool withPoles = true);
// World shape: p + Rot(theta) * local (ring, box, pole centres); diam and lam copied.
Shape placed(const Shape& local, double theta, geom::Vec2 p);

// True when the closed regions intersect (touching counts). Steps: AABB, pole fail-fast,
// edge pairs filtered to the AABB-intersection box (closed segment test), then containment of
// one first vertex in the other polygon.
bool collide(const Shape& A, const Shape& B);

// Overlap proxy (sparrow eq. 5-7), > 0. Call only when collide(A, B) is true.
double overlapProxy(const Shape& A, const Shape& B);

}  // namespace collide
