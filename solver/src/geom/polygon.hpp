// Polygon primitives: area, centroid, transforms, predicates and exact distances
// (docs/ALGO.md §2, §5.3, §6, §9 task 4). All functions are pure and thread-safe.
#pragma once

#include <vector>

#include "geom/vec.hpp"

namespace geom {

double signedArea(const Ring&);              // > 0 for CCW
double perimeter(const Ring&);
Vec2   centroid(const Ring&);                // shoelace centroid; requires signedArea != 0
Ring   rotated(const Ring&, double theta);   // Rot(theta)*v, about the origin
Ring   transformed(const Ring&, double theta, Vec2 t);  // t + Rot(theta)*v
AABB   bounds(const Ring&);                  // empty ring -> {+inf, +inf, -inf, -inf}
void   makeCCW(Ring&);                       // reverse if signedArea < 0

// True when the ring has >= 3 vertices, no zero-length edge, no two non-adjacent edges that
// touch or cross, and no adjacent edges that fold back onto each other. O(n^2).
bool isSimple(const Ring&);

// Crossing-number (ray casting) test with the half-open rule: an edge counts when
// (y_i > p.y) != (y_j > p.y) and p lies strictly left of the edge's crossing point.
//
// BOUNDARY BEHAVIOUR: for a point exactly on the boundary the answer is unspecified
// (true or false, depending on which edge and on rounding). Interior points are true and
// exterior points are false. Every caller in this code base first decides boundary contact
// with the closed segment test (segmentsIntersect), and calls pointInPolygon only after it
// has established that the boundaries do not touch, so a boundary point never reaches it in
// a way that changes a result: polygonDistance / collide return "touching" before asking,
// and circlePolygonDistance gets distance 0 from the edges for a centre on the boundary
// either way.
bool pointInPolygon(const Ring&, Vec2);

// Closed segments [a,b] and [c,d] share at least one point. Collinear overlap and touching at an
// endpoint are true. Degenerate (zero-length) segments are handled as points.
bool segmentsIntersect(Vec2 a, Vec2 b, Vec2 c, Vec2 d);
// Proper crossing: the segments cross at a single point interior to both (strict signs).
bool segmentsCrossProper(Vec2 a, Vec2 b, Vec2 c, Vec2 d);
// Proper crossing where every endpoint is more than tol away from the other segment's line
// (ignores rounding-level "crossings" of collinear or nearly collinear segments).
bool segmentsCrossBeyond(Vec2 a, Vec2 b, Vec2 c, Vec2 d, double tol);

double pointSegDistance(Vec2 p, Vec2 a, Vec2 b);
double segSegDistance(Vec2 a, Vec2 b, Vec2 c, Vec2 d);      // 0 when they intersect
// Distance from p to the ring's boundary (unsigned).
double boundaryDistance(const Ring&, Vec2 p);

// Exact distance between the closed polygon regions: 0 if the boundaries touch/cross or one
// contains the other, otherwise the minimum segment-segment distance. O(n*m).
double polygonDistance(const Ring& A, const Ring& B);
// Same value as polygonDistance when the true distance is < cutoff; otherwise some value
// >= cutoff (edges farther than cutoff from the other polygon's box are skipped).
double polygonDistanceBelow(const Ring& A, const Ring& B, double cutoff);
// max(0, distance(centre, polygon region) - r): 0 if the circle overlaps, touches or contains
// the polygon, or the polygon contains the centre.
double circlePolygonDistance(Circle, const Ring&);
double circleCircleDistance(Circle, Circle);                  // max(0, |c1-c2| - r1 - r2)

// Convex hull (Andrew's monotone chain), CCW, collinear points dropped.
Ring convexHull(Ring pts);

// Rotation policies (§0, §4): In4 = {0, 90, 180, 270} deg relative to the input orientation,
// In2 = {0, 180}, Hull4 = longest convex-hull edge on +x then +k*90, Mbr4 = long side of the
// minimum-area bounding rectangle on +x then +k*90. Radians in [0, 2*pi), first entry is the
// policy's primary angle, entries closer than 1 degree (circularly) to an earlier one dropped.
enum class AnglePolicy { In4 = 0, In2 = 1, Hull4 = 2, Mbr4 = 3 };
std::vector<double> policyAngles(const Ring& orig, AnglePolicy);

}  // namespace geom
