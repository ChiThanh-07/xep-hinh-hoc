// Micro-benchmark for task 3 (not part of the solver): cost of one polygon-polygon
// collision test in C++ on real inflated pieces, full (~82 vertices) vs simplified (~25).
// Build: g++ -O2 -std=c++17 collide_bench.cpp -o collide_bench
// Run:   collide_bench pairs_full.txt pairs_simpl.txt
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <vector>

struct P { double x, y; };
struct Poly { std::vector<P> v; double x0, y0, x1, y1; };

static Poly mk(std::vector<P> v) {
    Poly p; p.v = std::move(v);
    p.x0 = p.y0 = 1e300; p.x1 = p.y1 = -1e300;
    for (auto& q : p.v) { p.x0 = std::min(p.x0, q.x); p.x1 = std::max(p.x1, q.x); p.y0 = std::min(p.y0, q.y); p.y1 = std::max(p.y1, q.y); }
    return p;
}

static inline double cross(P o, P a, P b) { return (a.x - o.x) * (b.y - o.y) - (a.y - o.y) * (b.x - o.x); }

static inline bool segInter(P a, P b, P c, P d) {  // proper or touching intersection
    double d1 = cross(c, d, a), d2 = cross(c, d, b), d3 = cross(a, b, c), d4 = cross(a, b, d);
    if (((d1 > 0) != (d2 > 0) || d1 == 0 || d2 == 0) && ((d3 > 0) != (d4 > 0) || d3 == 0 || d4 == 0)) {
        if (d1 == 0 && d2 == 0) {  // collinear: bbox overlap
            return std::max(std::min(a.x, b.x), std::min(c.x, d.x)) <= std::min(std::max(a.x, b.x), std::max(c.x, d.x)) &&
                   std::max(std::min(a.y, b.y), std::min(c.y, d.y)) <= std::min(std::max(a.y, b.y), std::max(c.y, d.y));
        }
        return true;
    }
    return false;
}

static bool pip(const Poly& p, P q) {  // ray casting
    bool in = false;
    size_t n = p.v.size();
    for (size_t i = 0, j = n - 1; i < n; j = i++) {
        const P& a = p.v[i]; const P& b = p.v[j];
        if ((a.y > q.y) != (b.y > q.y) && q.x < (b.x - a.x) * (q.y - a.y) / (b.y - a.y) + a.x) in = !in;
    }
    return in;
}

// Variant 1: AABB, then all edge pairs (no filtering), then containment.
static bool collideNaive(const Poly& A, const Poly& B) {
    if (A.x1 < B.x0 || B.x1 < A.x0 || A.y1 < B.y0 || B.y1 < A.y0) return false;
    size_t n = A.v.size(), m = B.v.size();
    for (size_t i = 0; i < n; ++i) {
        P a = A.v[i], b = A.v[(i + 1) % n];
        for (size_t j = 0; j < m; ++j)
            if (segInter(a, b, B.v[j], B.v[(j + 1) % m])) return true;
    }
    return pip(B, A.v[0]) || pip(A, B.v[0]);
}

// Variant 2: only edges whose bbox meets the AABB-overlap box take part (cheap filter).
static bool collideFiltered(const Poly& A, const Poly& B, std::vector<int>& ea, std::vector<int>& eb) {
    double x0 = std::max(A.x0, B.x0), x1 = std::min(A.x1, B.x1), y0 = std::max(A.y0, B.y0), y1 = std::min(A.y1, B.y1);
    if (x0 > x1 || y0 > y1) return false;
    ea.clear(); eb.clear();
    auto collect = [&](const Poly& p, std::vector<int>& e) {
        size_t n = p.v.size();
        for (size_t i = 0; i < n; ++i) {
            P a = p.v[i], b = p.v[(i + 1) % n];
            if (std::max(a.x, b.x) < x0 || std::min(a.x, b.x) > x1 || std::max(a.y, b.y) < y0 || std::min(a.y, b.y) > y1) continue;
            e.push_back((int)i);
        }
    };
    collect(A, ea); collect(B, eb);
    size_t n = A.v.size(), m = B.v.size();
    for (int i : ea) {
        P a = A.v[i], b = A.v[(i + 1) % n];
        double ax0 = std::min(a.x, b.x), ax1 = std::max(a.x, b.x), ay0 = std::min(a.y, b.y), ay1 = std::max(a.y, b.y);
        for (int j : eb) {
            P c = B.v[j], d = B.v[(j + 1) % m];
            if (std::max(c.x, d.x) < ax0 || std::min(c.x, d.x) > ax1 || std::max(c.y, d.y) < ay0 || std::min(c.y, d.y) > ay1) continue;
            if (segInter(a, b, c, d)) return true;
        }
    }
    return pip(B, A.v[0]) || pip(A, B.v[0]);
}

static std::vector<std::pair<Poly, Poly>> load(const char* fn) {
    std::ifstream in(fn);
    int n; in >> n;
    std::vector<std::pair<Poly, Poly>> r;
    for (int k = 0; k < n; ++k) {
        Poly ps[2];
        for (auto& p : ps) {
            int m; in >> m; std::vector<P> v(m);
            for (auto& q : v) in >> q.x >> q.y;
            p = mk(std::move(v));
        }
        r.push_back({ps[0], ps[1]});
    }
    return r;
}

int main(int argc, char** argv) {
    for (int f = 1; f < argc; ++f) {
        auto pairs = load(argv[f]);
        double nv = 0; for (auto& pr : pairs) nv += pr.first.v.size() + pr.second.v.size();
        std::vector<int> ea, eb;
        int reps = 200;
        for (int variant = 0; variant < 2; ++variant) {
            long hits = 0, hitsColl = 0;
            auto t0 = std::chrono::steady_clock::now();
            for (int r = 0; r < reps; ++r)
                for (auto& pr : pairs) hits += variant == 0 ? collideNaive(pr.first, pr.second) : collideFiltered(pr.first, pr.second, ea, eb);
            double dt = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
            // time separately on colliding and non-colliding pairs
            std::vector<std::pair<Poly, Poly>> yes, no;
            for (auto& pr : pairs) (collideNaive(pr.first, pr.second) ? yes : no).push_back(pr);
            auto timeSet = [&](std::vector<std::pair<Poly, Poly>>& s) {
                auto t = std::chrono::steady_clock::now();
                long h = 0;
                for (int r = 0; r < reps; ++r) for (auto& pr : s) h += variant == 0 ? collideNaive(pr.first, pr.second) : collideFiltered(pr.first, pr.second, ea, eb);
                hitsColl += h;
                return std::chrono::duration<double>(std::chrono::steady_clock::now() - t).count() / (reps * (double)s.size()) * 1e9;
            };
            double tyes = timeSet(yes), tno = timeSet(no);
            std::printf("%s %s: mean verts/poly %.1f, %.0f ns/test overall, %.0f ns colliding (%zu), %.0f ns separated (%zu)\n",
                        argv[f], variant == 0 ? "naive   " : "filtered", nv / (2 * pairs.size()),
                        dt / (reps * (double)pairs.size()) * 1e9, tyes, yes.size(), tno, no.size());
            std::printf("  (checksum %ld %ld)\n", hits, hitsColl);
        }
    }
}
