#include "validate/validate.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>
#include <map>

#include "collide/grid.hpp"
#include "geom/polygon.hpp"

namespace validate {

using geom::AABB;
using geom::Ring;
using geom::Vec2;

RigidFit fitRigid(const Ring& P, const Ring& Q) {
    RigidFit f;
    const size_t n = P.size();
    if (n == 0 || Q.size() != n) {
        f.dev = std::numeric_limits<double>::infinity();
        return f;
    }
    for (size_t i = 0; i < n; ++i) { f.pbar += P[i]; f.qbar += Q[i]; }
    f.pbar = f.pbar * (1.0 / n);
    f.qbar = f.qbar * (1.0 / n);
    // s = sum conj(zp) * zq
    double sr = 0.0, si = 0.0;
    for (size_t i = 0; i < n; ++i) {
        const Vec2 a = P[i] - f.pbar, b = Q[i] - f.qbar;
        sr += a.x * b.x + a.y * b.y;
        si += a.x * b.y - a.y * b.x;
    }
    f.theta = std::atan2(si, sr);
    const double c = std::cos(f.theta), s = std::sin(f.theta);
    double dev = 0.0;
    for (size_t i = 0; i < n; ++i) {
        const Vec2 F = f.qbar + geom::rotate(P[i] - f.pbar, c, s);
        dev = std::fmax(dev, geom::norm(Q[i] - F));
    }
    f.dev = (dev == dev) ? dev : std::numeric_limits<double>::infinity();
    return f;
}

Report check(const io::Problem& pr, const std::vector<Placement>& pls, double gapReq) {
    Report rep;
    rep.minGap = std::numeric_limits<double>::infinity();
    const int n = static_cast<int>(pls.size());
    const int nt = static_cast<int>(pr.types.size());
    std::vector<Ring> Q(n);
    std::vector<geom::Circle> C(n);
    std::vector<AABB> box(n);
    std::vector<char> good(n, 0), circ(n, 0);
    auto add = [&](int a, int b, double d, const char* what) { rep.v.push_back({a, b, d, what}); };

    // (1)-(3) per placement
    for (int i = 0; i < n; ++i) {
        const Placement& pl = pls[i];
        if (pl.type < 0 || pl.type >= nt) { add(i, -1, 0.0, "type"); continue; }
        if (!std::isfinite(pl.theta) || !std::isfinite(pl.p.x) || !std::isfinite(pl.p.y)) {
            add(i, -1, 0.0, "nonfinite");
            continue;
        }
        const io::PieceType& t = pr.types[pl.type];
        if (t.isCircle) {
            const Vec2 c = io::outputVertices(t, pl.theta, pl.p)[0];
            C[i] = {c, t.radius};
            box[i] = {c.x - t.radius, c.y - t.radius, c.x + t.radius, c.y + t.radius};
            circ[i] = 1;
        } else {
            Q[i] = io::outputVertices(t, pl.theta, pl.p);
            const RigidFit f = fitRigid(t.P, Q[i]);
            if (!(f.dev <= kRigidTol)) add(i, -1, f.dev, "rigid");
            box[i] = geom::bounds(Q[i]);
        }
        const AABB& b = box[i];
        if (!(b.x0 >= -kBoundsTol && b.y0 >= -kBoundsTol && b.x1 <= pr.L + kBoundsTol && b.y1 <= pr.W + kBoundsTol))
            add(i, -1, 0.0, "bounds");
        good[i] = 1;
    }

    // (6) set completeness
    std::map<int, std::vector<int>> counts;
    std::map<int, int> first;
    for (int i = 0; i < n; ++i) {
        auto& cnt = counts[pls[i].setId];
        if (cnt.empty()) { cnt.assign(nt, 0); first[pls[i].setId] = i; }
        if (pls[i].type >= 0 && pls[i].type < nt) ++cnt[pls[i].type];
    }
    rep.sets = static_cast<int>(counts.size());
    for (const auto& kv : counts)
        for (int t = 0; t < nt; ++t)
            if (kv.second[t] != pr.types[t].quantity) add(first[kv.first], -1, kv.second[t], "set");

    // (4) broad phase: boxes grown by gapReq/2 + slack overlap whenever the true distance < gapReq
    std::vector<double> sizes;
    for (int i = 0; i < n; ++i)
        if (good[i]) sizes.push_back(std::fmax(box[i].x1 - box[i].x0, box[i].y1 - box[i].y0));
    if (sizes.size() >= 2) {
        std::nth_element(sizes.begin(), sizes.begin() + sizes.size() / 2, sizes.end());
        const double cell = std::fmax(40.0, sizes[sizes.size() / 2]);
        const double h = 0.5 * gapReq + 1e-3;
        collide::Grid grid(cell, {0.0, 0.0, pr.L, pr.W});
        for (int i = 0; i < n; ++i)
            if (good[i]) grid.insert(i, geom::grown(box[i], h));
        std::vector<int> near;
        const double cutoff = gapReq + 1.0;
        for (int i = 0; i < n; ++i) {
            if (!good[i]) continue;
            grid.query(geom::grown(box[i], h), near);
            std::sort(near.begin(), near.end());
            for (int j : near) {
                if (j <= i) continue;
                // (5) exact distance on the original shapes
                double d;
                if (circ[i] && circ[j]) d = geom::circleCircleDistance(C[i], C[j]);
                else if (circ[i]) d = geom::circlePolygonDistance(C[i], Q[j]);
                else if (circ[j]) d = geom::circlePolygonDistance(C[j], Q[i]);
                else d = geom::polygonDistanceBelow(Q[i], Q[j], cutoff);
                if (d < rep.minGap) rep.minGap = d;
                if (!(d >= gapReq)) add(i, j, d, "gap");
            }
        }
    }
    rep.ok = rep.v.empty();
    return rep;
}

std::vector<Placement> dropViolatingSets(const io::Problem& pr, std::vector<Placement> pls, double gapReq) {
    for (;;) {
        const Report r = check(pr, pls, gapReq);
        if (r.ok) return pls;
        std::map<int, int> score;
        for (const Violation& v : r.v) {
            const int sa = (v.a >= 0) ? pls[v.a].setId : 0;
            if (v.a >= 0) ++score[sa];
            if (v.b >= 0 && (v.a < 0 || pls[v.b].setId != sa)) ++score[pls[v.b].setId];
        }
        if (score.empty()) {   // cannot happen: every violation names a placement
            std::fprintf(stderr, "nest: VALIDATOR: unattributable violations, dropping every set\n");
            return {};
        }
        int worst = score.begin()->first, best = -1;
        for (const auto& kv : score)
            if (kv.second >= best) { best = kv.second; worst = kv.first; }
        std::fprintf(stderr,
                     "nest: VALIDATOR BUG: %zu violation(s) (first: %s between #%d and #%d, dist %.9g); "
                     "dropping set %d (%d violation(s))\n",
                     r.v.size(), r.v[0].what.c_str(), r.v[0].a, r.v[0].b, r.v[0].dist, worst, best);
        pls.erase(std::remove_if(pls.begin(), pls.end(), [&](const Placement& p) { return p.setId == worst; }),
                  pls.end());
    }
}

}  // namespace validate
