// Safe outward offsets and outward-only simplification (docs/ALGO.md §2).
#pragma once

#include "geom/vec.hpp"

namespace geom {

// Clipper2 integer grid used by every offset: precision 4 decimals (K = 1e4, 0.1 um).
constexpr int kClipperPrecision = 4;
// Rounding compensation added to every outward offset. Clipper2 rounds to the 1e-4 grid three
// times on the way (input vertices, the offset edge end points, and the union's intersection
// points at concave joins), each moving a point by <= 0.71e-4. Measured on training pieces, the
// computed offset sat up to 1.97e-4 inside the exact one at shallow reflex corners. Offsetting by
// delta + 5e-4 keeps the result a strict superset of the exact delta-offset with ~3e-4 to spare.
constexpr double kOffsetRoundingComp = 5e-4;

// Outward miter offset by delta > 0 (Clipper2 InflatePaths, JoinType::Miter, EndType::Polygon,
// precision 4). Beyond miterLimit Clipper squares the corner at distance delta from the vertex
// (tangent to the true arc). Keeps the outer loop only (filling closed-up inlets), returns CCW.
// Contract: result ⊇ {x : dist(x, ring) <= delta}. Input may be CW or CCW.
Ring inflateMiter(const Ring&, double delta, double miterLimit = 2.0);

// Greedy outward-only simplification (§2): each step removes a reflex/collinear vertex or a
// convex edge (by extending its neighbours) with the smallest added area, keeping the ring
// simple, until the cumulative added area would exceed maxAreaFrac * area or 4 vertices remain.
// Each step adds a triangle lying outside the current polygon, so the result is a superset.
// The result is re-verified at the end (simple, contains every input vertex, no proper edge
// crossing); if that ever fails, the (CCW) input is returned unchanged.
Ring simplifyOutward(const Ring&, double maxAreaFrac);

// Regular n-gon (CCW, centred at c) whose inscribed circle has radius r: vertex radius
// r / cos(pi/n), so it contains the disk of radius r.
Ring circumscribedPolygon(Vec2 c, double r, int n = 32);

// Lower bound on the area of the exact delta-offset (for ub_gap, ALGO §1 correction): Clipper2
// round offset by delta - 5e-4 (inscribed arcs), net area of all loops.
double offsetAreaLowerBound(const Ring&, double delta);

}  // namespace geom
