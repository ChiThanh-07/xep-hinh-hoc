#include "collide/collide.hpp"

#include <algorithm>
#include <cmath>

#include "geom/polygon.hpp"
#include "geom/poles.hpp"

namespace collide {

using geom::AABB;
using geom::Ring;
using geom::Vec2;

Shape makeShape(const Ring& localRing, bool withPoles) {
    Shape s;
    s.ring = localRing;
    geom::makeCCW(s.ring);
    s.box = geom::bounds(s.ring);
    double r2 = 0.0;
    for (const Vec2& v : s.ring) r2 = std::fmax(r2, geom::norm2(v));
    s.diam = 2.0 * std::sqrt(r2);
    s.lam = std::sqrt(std::fabs(geom::signedArea(geom::convexHull(s.ring))));
    if (withPoles) s.poles = geom::poles(s.ring);
    return s;
}

Shape placed(const Shape& local, double theta, Vec2 p) {
    Shape s;
    const double c = std::cos(theta), sn = std::sin(theta);
    s.ring.resize(local.ring.size());
    for (size_t i = 0; i < local.ring.size(); ++i) s.ring[i] = p + geom::rotate(local.ring[i], c, sn);
    s.box = geom::bounds(s.ring);
    s.poles.resize(local.poles.size());
    for (size_t i = 0; i < local.poles.size(); ++i)
        s.poles[i] = {p + geom::rotate(local.poles[i].c, c, sn), local.poles[i].r};
    s.diam = local.diam;
    s.lam = local.lam;
    return s;
}

bool collide(const Shape& A, const Shape& B) {
    // (1) AABB
    if (!geom::overlaps(A.box, B.box)) return false;
    // (2) pole fail-fast: poles lie inside their rings, so overlapping poles mean overlap.
    for (const geom::Circle& a : A.poles)
        for (const geom::Circle& b : B.poles) {
            const double rr = a.r + b.r;
            if (geom::norm2(a.c - b.c) < rr * rr) return true;
        }
    // (3) edges whose bounding box meets the AABB-intersection box
    const AABB ix = geom::intersection(A.box, B.box);
    thread_local std::vector<int> eb;
    thread_local std::vector<AABB> bb;
    eb.clear();
    bb.clear();
    const int na = static_cast<int>(A.ring.size()), nb = static_cast<int>(B.ring.size());
    for (int j = 0; j < nb; ++j) {
        const Vec2 c = B.ring[j], d = B.ring[j + 1 == nb ? 0 : j + 1];
        const AABB e{std::fmin(c.x, d.x), std::fmin(c.y, d.y), std::fmax(c.x, d.x), std::fmax(c.y, d.y)};
        if (geom::overlaps(e, ix)) { eb.push_back(j); bb.push_back(e); }
    }
    if (!eb.empty()) {
        for (int i = 0; i < na; ++i) {
            const Vec2 a = A.ring[i], b = A.ring[i + 1 == na ? 0 : i + 1];
            const AABB e{std::fmin(a.x, b.x), std::fmin(a.y, b.y), std::fmax(a.x, b.x), std::fmax(a.y, b.y)};
            if (!geom::overlaps(e, ix)) continue;
            for (size_t k = 0; k < eb.size(); ++k) {
                if (!geom::overlaps(e, bb[k])) continue;
                const int j = eb[k];
                if (geom::segmentsIntersect(a, b, B.ring[j], B.ring[j + 1 == nb ? 0 : j + 1])) return true;
            }
        }
    }
    // (4) no boundary contact: containment
    if (na == 0 || nb == 0) return false;
    return geom::pointInPolygon(B.ring, A.ring[0]) || geom::pointInPolygon(A.ring, B.ring[0]);
}

double overlapProxy(const Shape& A, const Shape& B) {
    const double eps = 0.01 * std::fmax(A.diam, B.diam);
    double alpha = 0.0;
    for (const geom::Circle& a : A.poles)
        for (const geom::Circle& b : B.poles) {
            // sqrt instead of std::hypot (geom::norm): ~10x cheaper, and the coordinates are far
            // from overflow; this loop dominates phase-2 evaluations.
            const double delta = a.r + b.r - std::sqrt(geom::norm2(a.c - b.c));
            const double dp = (delta >= eps) ? delta : eps * eps / (-delta + 2.0 * eps);
            alpha += dp * std::fmin(2.0 * a.r, 2.0 * b.r);
        }
    if (!(alpha > 0.0)) alpha = 1e-12;  // shapes without poles: keep the proxy positive
    return std::sqrt(alpha) * std::sqrt(A.lam * B.lam);
}

}  // namespace collide
