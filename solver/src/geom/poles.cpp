#include "geom/poles.hpp"

#include <algorithm>
#include <cmath>
#include <queue>

#include "geom/polygon.hpp"

namespace geom {

namespace {

constexpr double kPi = 3.14159265358979323846;

struct Cell {
    Vec2 c;
    double h;    // half size
    double d;    // f(c)
    double max;  // upper bound of f inside the cell: d + h*sqrt(2)
};

struct CellLess {
    bool operator()(const Cell& a, const Cell& b) const { return a.max < b.max; }
};

// Distance-to-free-space function: signed distance to the ring boundary (positive inside),
// capped by the distance to every existing pole circle. 1-Lipschitz.
double freeDist(const Ring& r, const std::vector<Circle>& holes, Vec2 p) {
    double d = boundaryDistance(r, p);
    if (!pointInPolygon(r, p)) d = -d;
    for (const Circle& h : holes) d = std::fmin(d, norm(p - h.c) - h.r);
    return d;
}

Cell makeCell(const Ring& r, const std::vector<Circle>& holes, Vec2 c, double h) {
    const double d = freeDist(r, holes, c);
    return {c, h, d, d + h * std::sqrt(2.0)};
}

}  // namespace

std::vector<Circle> poles(const Ring& ring, int maxPoles, double coverage) {
    std::vector<Circle> out;
    if (ring.size() < 3 || maxPoles <= 0) return out;
    const double area = std::fabs(signedArea(ring));
    const AABB b = bounds(ring);
    const double w = b.x1 - b.x0, ht = b.y1 - b.y0;
    const double size = std::fmin(w, ht);
    if (!(size > 0.0) || !(area > 0.0)) return out;
    const double precision = std::clamp(0.01 * size, 0.005, 1.0);
    const double margin = 1e-6 + 1e-9 * std::fmax(w, ht);
    double covered = 0.0, first = 0.0;

    while (static_cast<int>(out.size()) < maxPoles && covered < coverage * area) {
        std::priority_queue<Cell, std::vector<Cell>, CellLess> q;
        const double h = size / 2;
        for (double x = b.x0; x < b.x1; x += size)
            for (double y = b.y0; y < b.y1; y += size)
                q.push(makeCell(ring, out, {x + h, y + h}, h));
        Cell best = makeCell(ring, out, centroid(ring), 0.0);
        const Cell mid = makeCell(ring, out, {b.x0 + w / 2, b.y0 + ht / 2}, 0.0);
        if (mid.d > best.d) best = mid;
        int guard = 0;
        while (!q.empty() && guard < 200000) {
            ++guard;
            const Cell c = q.top();
            q.pop();
            if (c.d > best.d) best = c;
            if (c.max - best.d <= precision) continue;
            const double hh = c.h / 2;
            q.push(makeCell(ring, out, {c.c.x - hh, c.c.y - hh}, hh));
            q.push(makeCell(ring, out, {c.c.x + hh, c.c.y - hh}, hh));
            q.push(makeCell(ring, out, {c.c.x - hh, c.c.y + hh}, hh));
            q.push(makeCell(ring, out, {c.c.x + hh, c.c.y + hh}, hh));
        }
        const double r = best.d - margin;
        if (!(r > 0.0)) break;
        if (out.empty()) first = r;
        else if (r < 0.05 * first) break;
        out.push_back({best.c, r});
        covered += kPi * r * r;
    }
    return out;
}

}  // namespace geom
