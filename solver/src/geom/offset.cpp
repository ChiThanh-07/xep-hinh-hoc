#include "geom/offset.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>

#include "clipper2/clipper.h"
#include "geom/polygon.hpp"

namespace geom {

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kVerifyTol = 1e-9;   // mm; rounding-level contacts are not crossings

Clipper2Lib::PathsD toPaths(const Ring& r) {
    Clipper2Lib::PathD p;
    p.reserve(r.size());
    for (const Vec2& v : r) p.emplace_back(v.x, v.y);
    return {p};
}

Ring toRing(const Clipper2Lib::PathD& p) {
    Ring r;
    r.reserve(p.size());
    for (const auto& v : p) r.push_back({v.x, v.y});
    return r;
}

// Remove consecutive duplicate vertices (including last == first).
void dedupe(Ring& r) {
    Ring out;
    out.reserve(r.size());
    for (const Vec2& v : r)
        if (out.empty() || out.back() != v) out.push_back(v);
    while (out.size() > 1 && out.back() == out.front()) out.pop_back();
    r.swap(out);
}

struct Cand {
    double area;
    bool ext;   // false: remove vertex i; true: replace edge (i, i+1) by apex q
    int i;
    Vec2 q;
};

bool lineIntersection(Vec2 a, Vec2 b, Vec2 c, Vec2 d, Vec2& out) {
    // Lines a->b and c->d (here: d->c reversed is the same line).
    const Vec2 r = b - a, s = d - c;
    const double den = cross(r, s);
    if (den == 0.0) return false;
    const double t = cross(c - a, s) / den;
    out = {a.x + r.x * t, a.y + r.y * t};
    return std::isfinite(out.x) && std::isfinite(out.y);
}

// Closed-triangle containment, any orientation.
bool inClosedTriangle(Vec2 p, Vec2 a, Vec2 b, Vec2 c) {
    const double s = orient(a, b, c);
    if (s == 0.0) return false;  // degenerate triangle adds no area; the edge tests cover it
    const double d1 = orient(a, b, p), d2 = orient(b, c, p), d3 = orient(c, a, p);
    if (s > 0) return d1 >= 0 && d2 >= 0 && d3 >= 0;
    return d1 <= 0 && d2 <= 0 && d3 <= 0;
}

// Check that the new edges of ring r (edges starting at the listed indices) do not touch any
// non-adjacent edge, do not fold back onto an adjacent edge, and that no vertex other than the
// listed corner indices lies inside the closed added triangle (ta, tb, tc).
bool localValid(const Ring& r, const int* newEdges, int nNew, const int* corners, int nCorners,
                Vec2 ta, Vec2 tb, Vec2 tc) {
    const int n = static_cast<int>(r.size());
    for (int k = 0; k < nNew; ++k) {
        const int e = newEdges[k];
        const Vec2 a = r[e], b = r[(e + 1) % n];
        if (a == b) return false;
        for (int f = 0; f < n; ++f) {
            if (f == e) continue;
            const Vec2 c = r[f], d = r[(f + 1) % n];
            if (f == (e + 1) % n) {          // shares b
                if (cross(a - b, d - b) == 0.0 && dot(a - b, d - b) > 0.0) return false;
                continue;
            }
            if ((f + 1) % n == e) {          // shares a
                if (cross(b - a, c - a) == 0.0 && dot(b - a, c - a) > 0.0) return false;
                continue;
            }
            if (segmentsIntersect(a, b, c, d)) return false;
        }
    }
    for (int v = 0; v < n; ++v) {
        bool corner = false;
        for (int k = 0; k < nCorners; ++k) corner = corner || (corners[k] == v);
        if (corner) continue;
        if (inClosedTriangle(r[v], ta, tb, tc)) return false;
    }
    return true;
}

bool verifySuperset(const Ring& orig, const Ring& res) {
    if (!isSimple(res)) return false;
    if (signedArea(res) < signedArea(orig) - 1e-9 * std::fabs(signedArea(orig))) return false;
    for (const Vec2& v : orig)
        if (!pointInPolygon(res, v) && boundaryDistance(res, v) > kVerifyTol) return false;
    const size_t n = orig.size(), m = res.size();
    for (size_t i = 0; i < m; ++i)
        for (size_t j = 0; j < n; ++j)
            if (segmentsCrossBeyond(res[i], res[(i + 1) % m], orig[j], orig[(j + 1) % n], kVerifyTol)) return false;
    return true;
}

}  // namespace

Ring inflateMiter(const Ring& ring, double delta, double miterLimit) {
    Ring in = ring;
    dedupe(in);
    makeCCW(in);
    if (in.size() < 3 || !(delta > 0.0)) return in;
    const Clipper2Lib::PathsD out = Clipper2Lib::InflatePaths(
        toPaths(in), delta + kOffsetRoundingComp, Clipper2Lib::JoinType::Miter,
        Clipper2Lib::EndType::Polygon, miterLimit, kClipperPrecision);
    // Outer loop = the loop with the largest |area| (holes are inside it, so they are smaller).
    double best = -1.0;
    Ring res;
    for (const auto& p : out) {
        Ring r = toRing(p);
        const double a = std::fabs(signedArea(r));
        if (a > best) { best = a; res.swap(r); }
    }
    dedupe(res);
    makeCCW(res);
    return res;
}

Ring simplifyOutward(const Ring& ring, double maxAreaFrac) {
    Ring orig = ring;
    dedupe(orig);
    makeCCW(orig);
    Ring pts = orig;
    const double budget = maxAreaFrac * std::fabs(signedArea(orig));
    double used = 0.0;
    std::vector<Cand> cands;
    Ring next;
    while (pts.size() > 4) {
        const int n = static_cast<int>(pts.size());
        cands.clear();
        for (int i = 0; i < n; ++i) {
            const Vec2 a = pts[(i + n - 1) % n], b = pts[i], c = pts[(i + 1) % n];
            const double cr = orient(a, b, c);
            if (cr < 0.0 || (cr == 0.0 && dot(b - a, c - b) > 0.0)) {
                // reflex or straight-through collinear vertex b: removing it adds triangle a-b-c
                cands.push_back({-0.5 * cr, false, i, {}});
            } else if (cr > 0.0) {
                // convex b; edge b-c removable if c is convex too
                const Vec2 d = pts[(i + 2) % n];
                if (!(orient(b, c, d) > 0.0)) continue;
                Vec2 q;
                if (!lineIntersection(a, b, d, c, q)) continue;
                if (!(dot(q - b, b - a) > 0.0) || !(dot(q - c, c - d) > 0.0)) continue;
                const double add = 0.5 * std::fabs(orient(b, q, c));
                cands.push_back({add, true, i, q});
            }
        }
        std::sort(cands.begin(), cands.end(), [](const Cand& x, const Cand& y) {
            return x.area < y.area || (x.area == y.area && x.i < y.i);
        });
        bool accepted = false;
        for (const Cand& cd : cands) {
            if (used + cd.area > budget) break;
            const int i = cd.i;
            const Vec2 a = pts[(i + n - 1) % n], b = pts[i], c = pts[(i + 1) % n];
            next.clear();
            if (!cd.ext) {
                // new ring without b; new edge a->c starts at index of a in the new ring
                for (int k = 0; k < n; ++k)
                    if (k != i) next.push_back(pts[k]);
                const int ia = (i + n - 1) % n;
                const int na = ia < i ? ia : ia - 1;          // index of a after removal
                const int ic = (na + 1) % (n - 1);            // index of c
                const int edges[1] = {na};
                const int corners[2] = {na, ic};
                if (!localValid(next, edges, 1, corners, 2, a, b, c)) continue;
            } else {
                // replace b (index i) by q and drop c (index i+1)
                const int j = (i + 1) % n;
                for (int k = 0; k < n; ++k) {
                    if (k == i) next.push_back(cd.q);
                    else if (k != j) next.push_back(pts[k]);
                }
                const int iq = (j == 0) ? i - 1 : i;          // index of q in the new ring
                const int m = n - 1;
                const int edges[2] = {(iq + m - 1) % m, iq};  // a->q and q->d
                const int corners[1] = {iq};
                if (!localValid(next, edges, 2, corners, 1, b, cd.q, c)) continue;
            }
            pts.swap(next);
            used += cd.area;
            accepted = true;
            break;
        }
        if (!accepted) break;
    }
    if (pts.size() != orig.size() && !verifySuperset(orig, pts)) {
        std::fprintf(stderr, "nest: warning: simplifyOutward verification failed, keeping the unsimplified ring\n");
        return orig;
    }
    return pts;
}

Ring circumscribedPolygon(Vec2 c, double r, int n) {
    const double R = r / std::cos(kPi / n);
    Ring out(n);
    for (int k = 0; k < n; ++k) {
        const double t = 2 * kPi * k / n;
        out[k] = {c.x + R * std::cos(t), c.y + R * std::sin(t)};
    }
    return out;
}

double offsetAreaLowerBound(const Ring& ring, double delta) {
    Ring in = ring;
    dedupe(in);
    makeCCW(in);
    const double d = delta - kOffsetRoundingComp;
    if (in.size() < 3) return 0.0;
    if (!(d > 0.0)) return std::fabs(signedArea(in));
    const Clipper2Lib::PathsD out = Clipper2Lib::InflatePaths(
        toPaths(in), d, Clipper2Lib::JoinType::Round, Clipper2Lib::EndType::Polygon, 2.0,
        kClipperPrecision);
    double a = 0.0;
    for (const auto& p : out) a += signedArea(toRing(p));
    return std::fabs(a);
}

}  // namespace geom
