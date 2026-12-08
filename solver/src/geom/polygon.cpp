#include "geom/polygon.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace geom {

namespace {

constexpr double kInf = std::numeric_limits<double>::infinity();
constexpr double kPi = 3.14159265358979323846;

inline double sgn(double v) { return (v > 0.0) - (v < 0.0); }

// p is collinear with [a,b] (caller checked); true if p lies within the segment's box.
inline bool onSegmentBox(Vec2 a, Vec2 b, Vec2 p) {
    return std::fmin(a.x, b.x) <= p.x && p.x <= std::fmax(a.x, b.x) &&
           std::fmin(a.y, b.y) <= p.y && p.y <= std::fmax(a.y, b.y);
}

inline AABB segBox(Vec2 a, Vec2 b) {
    return {std::fmin(a.x, b.x), std::fmin(a.y, b.y), std::fmax(a.x, b.x), std::fmax(a.y, b.y)};
}

inline double pointSegDist2(Vec2 p, Vec2 a, Vec2 b) {
    const Vec2 ab = b - a;
    const double l2 = norm2(ab);
    if (l2 == 0.0) return norm2(p - a);
    double t = dot(p - a, ab) / l2;
    t = t < 0.0 ? 0.0 : (t > 1.0 ? 1.0 : t);
    const Vec2 q{a.x + ab.x * t, a.y + ab.y * t};
    return norm2(p - q);
}

// Squared distance of two segments that are known not to intersect.
inline double disjointSegDist2(Vec2 a, Vec2 b, Vec2 c, Vec2 d) {
    return std::fmin(std::fmin(pointSegDist2(a, c, d), pointSegDist2(b, c, d)),
                     std::fmin(pointSegDist2(c, a, b), pointSegDist2(d, a, b)));
}

inline double boxDist2(const AABB& a, const AABB& b) {
    const double dx = std::fmax(0.0, std::fmax(a.x0 - b.x1, b.x0 - a.x1));
    const double dy = std::fmax(0.0, std::fmax(a.y0 - b.y1, b.y0 - a.y1));
    return dx * dx + dy * dy;
}

double polygonDistanceImpl(const Ring& A, const Ring& B, double cutoff) {
    if (A.empty() || B.empty()) return kInf;
    const AABB ba = bounds(A), bb = bounds(B);
    const double bd = boxDistance(ba, bb);
    if (bd >= cutoff) return bd;
    const AABB fa = std::isinf(cutoff) ? AABB{-kInf, -kInf, kInf, kInf} : grown(bb, cutoff);
    const AABB fb = std::isinf(cutoff) ? AABB{-kInf, -kInf, kInf, kInf} : grown(ba, cutoff);
    thread_local std::vector<int> ea, eb;
    thread_local std::vector<AABB> boxA, boxB;
    ea.clear(); eb.clear(); boxA.clear(); boxB.clear();
    const int na = static_cast<int>(A.size()), nb = static_cast<int>(B.size());
    for (int i = 0; i < na; ++i) {
        const AABB e = segBox(A[i], A[(i + 1) % na]);
        if (overlaps(e, fa)) { ea.push_back(i); boxA.push_back(e); }
    }
    for (int j = 0; j < nb; ++j) {
        const AABB e = segBox(B[j], B[(j + 1) % nb]);
        if (overlaps(e, fb)) { eb.push_back(j); boxB.push_back(e); }
    }
    // (1) boundary contact
    for (size_t p = 0; p < ea.size(); ++p) {
        const Vec2 a = A[ea[p]], b = A[(ea[p] + 1) % na];
        for (size_t q = 0; q < eb.size(); ++q) {
            if (!overlaps(boxA[p], boxB[q])) continue;
            if (segmentsIntersect(a, b, B[eb[q]], B[(eb[q] + 1) % nb])) return 0.0;
        }
    }
    // (2) containment (boundaries are disjoint here, so no vertex is on the other boundary)
    if (pointInPolygon(B, A[0]) || pointInPolygon(A, B[0])) return 0.0;
    // (3) minimum segment distance
    double best2 = kInf;
    for (size_t p = 0; p < ea.size(); ++p) {
        const Vec2 a = A[ea[p]], b = A[(ea[p] + 1) % na];
        for (size_t q = 0; q < eb.size(); ++q) {
            if (boxDist2(boxA[p], boxB[q]) >= best2) continue;
            const double d2 = disjointSegDist2(a, b, B[eb[q]], B[(eb[q] + 1) % nb]);
            if (d2 < best2) best2 = d2;
        }
    }
    if (std::isinf(best2)) return std::isinf(cutoff) ? kInf : cutoff;
    return std::sqrt(best2);
}

}  // namespace

double signedArea(const Ring& r) {
    const size_t n = r.size();
    if (n < 3) return 0.0;
    double s = 0.0;
    for (size_t i = 0, j = n - 1; i < n; j = i++) s += r[j].x * r[i].y - r[i].x * r[j].y;
    return 0.5 * s;
}

double perimeter(const Ring& r) {
    const size_t n = r.size();
    if (n < 2) return 0.0;
    double s = 0.0;
    for (size_t i = 0, j = n - 1; i < n; j = i++) s += norm(r[i] - r[j]);
    return s;
}

Vec2 centroid(const Ring& r) {
    // Shoelace centroid, computed relative to the first vertex to limit cancellation.
    const size_t n = r.size();
    if (n == 0) return {};
    const Vec2 o = r[0];
    double a2 = 0.0, cx = 0.0, cy = 0.0;
    for (size_t i = 0; i < n; ++i) {
        const Vec2 p = r[i] - o, q = r[(i + 1) % n] - o;
        const double w = p.x * q.y - q.x * p.y;
        a2 += w;
        cx += (p.x + q.x) * w;
        cy += (p.y + q.y) * w;
    }
    if (a2 == 0.0) return o;
    return {o.x + cx / (3.0 * a2), o.y + cy / (3.0 * a2)};
}

Ring rotated(const Ring& r, double theta) {
    const double c = std::cos(theta), s = std::sin(theta);
    Ring out(r.size());
    for (size_t i = 0; i < r.size(); ++i) out[i] = rotate(r[i], c, s);
    return out;
}

Ring transformed(const Ring& r, double theta, Vec2 t) {
    const double c = std::cos(theta), s = std::sin(theta);
    Ring out(r.size());
    for (size_t i = 0; i < r.size(); ++i) out[i] = t + rotate(r[i], c, s);
    return out;
}

AABB bounds(const Ring& r) {
    AABB b{kInf, kInf, -kInf, -kInf};
    for (const Vec2& p : r) {
        b.x0 = std::fmin(b.x0, p.x); b.y0 = std::fmin(b.y0, p.y);
        b.x1 = std::fmax(b.x1, p.x); b.y1 = std::fmax(b.y1, p.y);
    }
    return b;
}

void makeCCW(Ring& r) {
    if (signedArea(r) < 0.0) std::reverse(r.begin(), r.end());
}

bool isSimple(const Ring& r) {
    const size_t n = r.size();
    if (n < 3) return false;
    for (size_t i = 0; i < n; ++i)
        if (r[i] == r[(i + 1) % n]) return false;
    for (size_t i = 0; i < n; ++i) {
        const Vec2 a = r[i], b = r[(i + 1) % n];
        for (size_t j = i + 1; j < n; ++j) {
            const Vec2 c = r[j], d = r[(j + 1) % n];
            const bool nextAdj = (j == i + 1);
            const bool prevAdj = (i == 0 && j == n - 1);
            if (nextAdj || prevAdj) {
                // shared vertex v; u = other end of edge i, w = other end of edge j
                Vec2 v, u, w;
                if (nextAdj) { v = b; u = a; w = d; } else { v = a; u = b; w = c; }
                // Two segments sharing an endpoint meet elsewhere only if they are collinear and
                // fold back onto each other.
                if (cross(u - v, w - v) == 0.0 && dot(u - v, w - v) > 0.0) return false;
                continue;
            }
            if (segmentsIntersect(a, b, c, d)) return false;
        }
    }
    return signedArea(r) != 0.0;
}

bool pointInPolygon(const Ring& r, Vec2 p) {
    bool in = false;
    const size_t n = r.size();
    for (size_t i = 0, j = n - 1; i < n; j = i++) {
        const Vec2 a = r[i], b = r[j];
        if ((a.y > p.y) != (b.y > p.y)) {
            const double x = a.x + (p.y - a.y) * (b.x - a.x) / (b.y - a.y);
            if (p.x < x) in = !in;
        }
    }
    return in;
}

bool segmentsIntersect(Vec2 a, Vec2 b, Vec2 c, Vec2 d) {
    const double d1 = orient(c, d, a), d2 = orient(c, d, b);
    const double d3 = orient(a, b, c), d4 = orient(a, b, d);
    if (sgn(d1) * sgn(d2) < 0 && sgn(d3) * sgn(d4) < 0) return true;
    if (d1 == 0.0 && onSegmentBox(c, d, a)) return true;
    if (d2 == 0.0 && onSegmentBox(c, d, b)) return true;
    if (d3 == 0.0 && onSegmentBox(a, b, c)) return true;
    if (d4 == 0.0 && onSegmentBox(a, b, d)) return true;
    return false;
}

bool segmentsCrossProper(Vec2 a, Vec2 b, Vec2 c, Vec2 d) {
    const double d1 = orient(c, d, a), d2 = orient(c, d, b);
    const double d3 = orient(a, b, c), d4 = orient(a, b, d);
    return sgn(d1) * sgn(d2) < 0 && sgn(d3) * sgn(d4) < 0;
}

bool segmentsCrossBeyond(Vec2 a, Vec2 b, Vec2 c, Vec2 d, double tol) {
    const double lcd = norm(d - c), lab = norm(b - a);
    if (lcd == 0.0 || lab == 0.0) return false;
    const double d1 = orient(c, d, a) / lcd, d2 = orient(c, d, b) / lcd;
    const double d3 = orient(a, b, c) / lab, d4 = orient(a, b, d) / lab;
    return ((d1 > tol && d2 < -tol) || (d1 < -tol && d2 > tol)) &&
           ((d3 > tol && d4 < -tol) || (d3 < -tol && d4 > tol));
}

double pointSegDistance(Vec2 p, Vec2 a, Vec2 b) { return std::sqrt(pointSegDist2(p, a, b)); }

double segSegDistance(Vec2 a, Vec2 b, Vec2 c, Vec2 d) {
    if (segmentsIntersect(a, b, c, d)) return 0.0;
    return std::sqrt(disjointSegDist2(a, b, c, d));
}

double boundaryDistance(const Ring& r, Vec2 p) {
    const size_t n = r.size();
    if (n == 0) return kInf;
    double best = kInf;
    for (size_t i = 0, j = n - 1; i < n; j = i++) best = std::fmin(best, pointSegDist2(p, r[j], r[i]));
    return std::sqrt(best);
}

double polygonDistance(const Ring& A, const Ring& B) { return polygonDistanceImpl(A, B, kInf); }

double polygonDistanceBelow(const Ring& A, const Ring& B, double cutoff) {
    return polygonDistanceImpl(A, B, cutoff);
}

double circlePolygonDistance(Circle c, const Ring& r) {
    if (r.empty()) return kInf;
    const double d = boundaryDistance(r, c.c);
    if (d == 0.0) return 0.0;
    if (pointInPolygon(r, c.c)) return 0.0;  // centre strictly inside (d > 0)
    return std::fmax(0.0, d - c.r);
}

double circleCircleDistance(Circle a, Circle b) { return std::fmax(0.0, norm(a.c - b.c) - a.r - b.r); }

Ring convexHull(Ring pts) {
    std::sort(pts.begin(), pts.end(), [](Vec2 a, Vec2 b) { return a.x < b.x || (a.x == b.x && a.y < b.y); });
    pts.erase(std::unique(pts.begin(), pts.end()), pts.end());
    if (pts.size() < 3) return pts;
    Ring h(2 * pts.size());
    size_t k = 0;
    for (size_t i = 0; i < pts.size(); ++i) {
        while (k >= 2 && orient(h[k - 2], h[k - 1], pts[i]) <= 0.0) --k;
        h[k++] = pts[i];
    }
    for (size_t i = pts.size() - 1, t = k + 1; i-- > 0;) {
        while (k >= t && orient(h[k - 2], h[k - 1], pts[i]) <= 0.0) --k;
        h[k++] = pts[i];
    }
    h.resize(k - 1);
    return h;
}

std::vector<double> policyAngles(const Ring& orig, AnglePolicy policy) {
    double base = 0.0;
    int count = 4;
    if (policy == AnglePolicy::In2) count = 2;
    if (policy == AnglePolicy::Hull4 || policy == AnglePolicy::Mbr4) {
        const Ring h = convexHull(orig);
        if (h.size() >= 3) {
            const size_t n = h.size();
            if (policy == AnglePolicy::Hull4) {
                double bestLen = -1.0;
                for (size_t i = 0; i < n; ++i) {
                    const Vec2 e = h[(i + 1) % n] - h[i];
                    const double l = norm2(e);
                    if (l > bestLen) { bestLen = l; base = -std::atan2(e.y, e.x); }
                }
            } else {
                double bestArea = kInf;
                for (size_t i = 0; i < n; ++i) {
                    const Vec2 e = h[(i + 1) % n] - h[i];
                    if (norm2(e) == 0.0) continue;
                    const double th = -std::atan2(e.y, e.x);
                    const AABB b = bounds(rotated(h, th));
                    const double w = b.x1 - b.x0, ht = b.y1 - b.y0, area = w * ht;
                    if (area < bestArea) { bestArea = area; base = (ht > w) ? th + kPi / 2 : th; }
                }
            }
        }
    }
    std::vector<double> out;
    const double step = (count == 2) ? kPi : kPi / 2;
    const double tol = kPi / 180.0;
    for (int k = 0; k < count; ++k) {
        double a = std::fmod(base + k * step, 2 * kPi);
        if (a < 0) a += 2 * kPi;
        if (a >= 2 * kPi) a = 0.0;
        bool dup = false;
        for (double b : out) {
            double d = std::fabs(a - b);
            d = std::fmin(d, 2 * kPi - d);
            if (d < tol) { dup = true; break; }
        }
        if (!dup) out.push_back(a);
    }
    return out;
}

}  // namespace geom
