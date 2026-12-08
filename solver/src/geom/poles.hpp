// Inscribed "pole" circles of a polygon (docs/ALGO.md §2 item 4): polylabel (Agafonkin 2016)
// repeated with the previous poles treated as holes.
#pragma once

#include <vector>

#include "geom/vec.hpp"

namespace geom {

// Up to maxPoles disjoint circles inside the ring (CCW, simple). Stops at maxPoles, when the
// poles cover `coverage` of the ring's area, or when the next radius is < 5 % of the first.
// Every pole satisfies: centre inside the ring, boundaryDistance(centre) >= r, and
// |c_i - c_j| >= r_i + r_j (a small safety margin is subtracted from each radius).
std::vector<Circle> poles(const Ring&, int maxPoles = 10, double coverage = 0.9);

}  // namespace geom
