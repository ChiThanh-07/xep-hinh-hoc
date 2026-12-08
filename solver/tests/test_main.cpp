// nest_tests: assert-based unit tests for the geometry core, collision, validator and I/O
// (docs/ALGO.md §9 task 4), and the NFP / BLF / portfolio of phase 1 (task 5). No framework: groups count passed/failed checks.
// Training-data tests read data/raw/train relative to NEST_ROOT (set by CMake) and are skipped
// with a note when the data is absent.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <functional>
#include <random>
#include <string>
#include <vector>

#include "collide/collide.hpp"
#include "collide/grid.hpp"
#include "geom/offset.hpp"
#include "geom/poles.hpp"
#include "geom/polygon.hpp"
#include "io/layout.hpp"
#include "io/problem.hpp"
#include "opt/explore.hpp"
#include "opt/gls.hpp"
#include "opt/state.hpp"
#include "place/blf.hpp"
#include "place/nfp.hpp"
#include "place/portfolio.hpp"
#include "validate/validate.hpp"

#ifndef NEST_ROOT
#define NEST_ROOT "."
#endif

using geom::AABB;
using geom::Circle;
using geom::Ring;
using geom::Vec2;

namespace {

constexpr double kPi = 3.14159265358979323846;

struct Group {
    std::string name;
    long pass = 0, fail = 0;
};
std::vector<Group> groups;
Group* cur = nullptr;

void check(bool ok, const char* expr, const char* file, int line) {
    if (ok) { ++cur->pass; return; }
    ++cur->fail;
    if (cur->fail <= 20) std::fprintf(stderr, "FAIL [%s] %s:%d: %s\n", cur->name.c_str(), file, line, expr);
}
#define CHECK(cond) check(static_cast<bool>(cond), #cond, __FILE__, __LINE__)
#define CHECK_NEAR(a, b, tol) check(std::fabs((a) - (b)) <= (tol), #a " ~= " #b, __FILE__, __LINE__)

void runGroup(const char* name, const std::function<void()>& fn) {
    groups.push_back({name});
    cur = &groups.back();
    const auto t0 = std::chrono::steady_clock::now();
    fn();
    const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    std::printf("%-22s %7ld passed %4ld failed  (%.0f ms)\n", name, cur->pass, cur->fail, ms);
    std::fflush(stdout);
}

std::string dataFile(int k) {
    char buf[64];
    std::snprintf(buf, sizeof buf, "/data/raw/train/set_%06d.json", k);
    return std::string(NEST_ROOT) + buf;
}

bool haveData() { return std::ifstream(dataFile(0)).good(); }

// Twenty training files spread over the dataset (includes the ALGO task-5 files 119, 376, 563, 749, 902).
const std::vector<int> kFiles20 = {0, 46, 119, 170, 181, 250, 300, 376, 420, 500,
                                   563, 575, 615, 650, 700, 749, 800, 881, 902, 999};

io::Problem loadTrain(int k) { return io::readProblem(dataFile(k)); }

Ring sq(double x0, double y0, double s) { return {{x0, y0}, {x0 + s, y0}, {x0 + s, y0 + s}, {x0, y0 + s}}; }
Ring rect(double x0, double y0, double x1, double y1) { return {{x0, y0}, {x1, y0}, {x1, y1}, {x0, y1}}; }
const Ring kL = {{0, 0}, {60, 0}, {60, 20}, {20, 20}, {20, 80}, {0, 80}};
const Ring kU = {{0, 0}, {100, 0}, {100, 100}, {80, 100}, {80, 20}, {20, 20}, {20, 100}, {0, 100}};

Ring star(int k, double r0, double r1) {
    Ring r;
    for (int i = 0; i < 2 * k; ++i) {
        const double t = kPi * i / k, rr = (i % 2) ? r1 : r0;
        r.push_back({rr * std::cos(t), rr * std::sin(t)});
    }
    return r;
}

// Points at distance <= delta from the CCW ring: edge points pushed out along the outward
// normal, and points on full circles of radius delta around vertices. Includes the true offset
// boundary.
std::vector<Vec2> offsetSamples(const Ring& r, double delta, int count, std::mt19937_64& rng) {
    std::uniform_real_distribution<double> U(0.0, 1.0);
    std::vector<Vec2> out;
    const int n = static_cast<int>(r.size());
    for (int s = 0; s < count; ++s) {
        const int i = static_cast<int>(U(rng) * n) % n;
        const Vec2 a = r[i], b = r[(i + 1) % n];
        if (s % 2 == 0) {
            const Vec2 e = b - a;
            const double l = geom::norm(e);
            if (l == 0) continue;
            const Vec2 nrm{e.y / l, -e.x / l};
            out.push_back(a + e * U(rng) + nrm * delta);
        } else {
            const double t = 2 * kPi * U(rng);
            out.push_back(a + Vec2{std::cos(t), std::sin(t)} * delta);
        }
    }
    return out;
}

// ------------------------------------------------------------------------------------------
void testAreaCentroid() {
    const Ring s = rect(0, 0, 2, 3);
    CHECK(geom::signedArea(s) == 6.0);
    Ring cw(s.rbegin(), s.rend());
    CHECK(geom::signedArea(cw) == -6.0);
    const Vec2 c = geom::centroid(s);
    CHECK_NEAR(c.x, 1.0, 1e-12);
    CHECK_NEAR(c.y, 1.5, 1e-12);
    const Vec2 ccw = geom::centroid(cw);
    CHECK_NEAR(ccw.x, 1.0, 1e-12);
    CHECK_NEAR(ccw.y, 1.5, 1e-12);
    CHECK(geom::signedArea(kL) == 2400.0);
    const Vec2 cl = geom::centroid(kL);
    CHECK_NEAR(cl.x, 20.0, 1e-12);
    CHECK_NEAR(cl.y, 30.0, 1e-12);
    CHECK_NEAR(geom::perimeter(kL), 280.0, 1e-12);
    Ring t = geom::transformed(kL, 0.7, {1000, -3});
    const Vec2 ct = geom::centroid(t), expect = Vec2{1000, -3} + geom::rotate(Vec2{20, 30}, 0.7);
    CHECK_NEAR(ct.x, expect.x, 1e-9);
    CHECK_NEAR(ct.y, expect.y, 1e-9);
    CHECK_NEAR(geom::signedArea(t), 2400.0, 1e-8);
    Ring m = cw;
    geom::makeCCW(m);
    CHECK(geom::signedArea(m) == 6.0);
    const AABB b = geom::bounds(kL);
    CHECK(b.x0 == 0 && b.y0 == 0 && b.x1 == 60 && b.y1 == 80);
    CHECK(geom::isSimple(kL));
    CHECK(geom::isSimple(kU));
    CHECK(!geom::isSimple(Ring{{0, 0}, {10, 10}, {10, 0}, {0, 10}}));        // bow-tie
    CHECK(!geom::isSimple(Ring{{0, 0}, {10, 0}, {10, 0}, {0, 10}}));         // duplicate vertex
    CHECK(!geom::isSimple(Ring{{0, 0}, {10, 0}, {5, 0}, {5, 5}}));           // fold-back
    CHECK(!geom::isSimple(Ring{{0, 0}, {1, 1}, {2, 2}}));                    // zero area
}

void testRotation() {
    std::mt19937_64 rng(1);
    std::uniform_real_distribution<double> U(-10, 10);
    const Ring r = star(7, 50, 20);
    for (int k = 0; k < 50; ++k) {
        const double th = U(rng);
        const Ring back = geom::rotated(geom::rotated(r, th), -th);
        double err = 0;
        for (size_t i = 0; i < r.size(); ++i) err = std::fmax(err, geom::norm(back[i] - r[i]));
        CHECK(err < 1e-12);
        CHECK_NEAR(geom::signedArea(geom::rotated(r, th)), geom::signedArea(r), 1e-9);
        const Vec2 t{U(rng), U(rng)};
        const Ring tr = geom::transformed(r, th, t);
        const Ring rt = geom::rotated(r, th);
        double e2 = 0;
        for (size_t i = 0; i < r.size(); ++i) e2 = std::fmax(e2, geom::norm(tr[i] - (rt[i] + t)));
        CHECK(e2 < 1e-12);
    }
    const Vec2 q = geom::rotate(Vec2{1, 0}, kPi / 2);
    CHECK_NEAR(q.x, 0.0, 1e-15);
    CHECK_NEAR(q.y, 1.0, 1e-15);
}

void testSegments() {
    CHECK(geom::segmentsIntersect({0, 0}, {2, 2}, {0, 2}, {2, 0}));        // cross
    CHECK(geom::segmentsIntersect({0, 0}, {1, 0}, {1, 0}, {2, 1}));        // shared endpoint
    CHECK(geom::segmentsIntersect({0, 0}, {2, 0}, {1, 0}, {1, 5}));        // T touch
    CHECK(geom::segmentsIntersect({0, 0}, {2, 0}, {1, 0}, {3, 0}));        // collinear overlap
    CHECK(geom::segmentsIntersect({0, 0}, {2, 0}, {2, 0}, {3, 0}));        // collinear end touch
    CHECK(!geom::segmentsIntersect({0, 0}, {1, 0}, {2, 0}, {3, 0}));       // collinear disjoint
    CHECK(!geom::segmentsIntersect({0, 0}, {2, 0}, {0, 1}, {2, 1}));       // parallel
    CHECK(!geom::segmentsIntersect({0, 0}, {1, 1}, {3, 0}, {2, 1}));       // disjoint
    CHECK(!geom::segmentsIntersect({0, 0}, {2, 0}, {1, 1e-9}, {1, 5}));    // just above
    CHECK(geom::segmentsIntersect({1, 1}, {1, 1}, {0, 0}, {2, 2}));        // point on segment
    CHECK(geom::segmentsCrossProper({0, 0}, {2, 2}, {0, 2}, {2, 0}));
    CHECK(!geom::segmentsCrossProper({0, 0}, {1, 0}, {1, 0}, {2, 1}));
    CHECK(!geom::segmentsCrossProper({0, 0}, {2, 0}, {1, 0}, {3, 0}));
    CHECK(geom::segmentsCrossBeyond({0, 0}, {2, 2}, {0, 2}, {2, 0}, 1e-9));
    CHECK(!geom::segmentsCrossBeyond({0, 0}, {2, 0}, {1, -1e-12}, {3, 1e-12}, 1e-9));
    CHECK(geom::segSegDistance({0, 0}, {2, 0}, {0, 1}, {2, 1}) == 1.0);
    CHECK(geom::segSegDistance({0, 0}, {2, 2}, {0, 2}, {2, 0}) == 0.0);
    CHECK_NEAR(geom::segSegDistance({0, 0}, {1, 0}, {4, 4}, {5, 4}), 5.0, 1e-12);
    CHECK_NEAR(geom::pointSegDistance({1, 3}, {0, 0}, {2, 0}), 3.0, 1e-15);
    CHECK_NEAR(geom::pointSegDistance({5, 4}, {0, 0}, {2, 0}), 5.0, 1e-15);
}

void testPointInPolygon() {
    CHECK(geom::pointInPolygon(kU, {10, 50}));
    CHECK(geom::pointInPolygon(kU, {50, 10}));
    CHECK(!geom::pointInPolygon(kU, {50, 50}));   // inside the pocket = outside the polygon
    CHECK(!geom::pointInPolygon(kU, {-1, 50}));
    CHECK(!geom::pointInPolygon(kU, {50, 101}));
    CHECK(geom::pointInPolygon(kL, {10, 70}));
    CHECK(!geom::pointInPolygon(kL, {40, 40}));
    // Vertex rays: a horizontal ray through vertices must still count correctly.
    const Ring d = {{0, -10}, {10, 0}, {0, 10}, {-10, 0}};
    CHECK(geom::pointInPolygon(d, {-5, 0}));
    CHECK(!geom::pointInPolygon(d, {-15, 0}));
    CHECK(!geom::pointInPolygon(d, {15, 0}));
    // Boundary points: documented as unspecified; callers decide contact via segment tests.
    // The derived distances are 0 regardless of which way pointInPolygon goes:
    CHECK(geom::circlePolygonDistance({{0, 50}, 3}, kU) == 0.0);      // centre on the boundary
    CHECK(geom::polygonDistance(sq(100, 0, 10), sq(110, 0, 10)) == 0.0);  // shared edge
}

void testPolygonDistance() {
    CHECK(geom::polygonDistance(sq(0, 0, 10), sq(11, 0, 10)) == 1.0);
    CHECK(geom::polygonDistance(sq(0, 0, 10), sq(0, 11, 10)) == 1.0);
    CHECK_NEAR(geom::polygonDistance(sq(0, 0, 10), sq(13, 14, 10)), 5.0, 1e-12);
    CHECK(geom::polygonDistance(sq(0, 0, 100), sq(40, 40, 10)) == 0.0);   // nested
    CHECK(geom::polygonDistance(sq(40, 40, 10), sq(0, 0, 100)) == 0.0);   // nested, other order
    CHECK(geom::polygonDistance(sq(0, 0, 10), sq(5, 5, 10)) == 0.0);      // overlap
    CHECK(geom::polygonDistance(sq(0, 0, 10), sq(10, 10, 10)) == 0.0);    // corner touch
    CHECK(geom::polygonDistance(kU, sq(30, 30, 10)) == 10.0);             // in the notch
    CHECK(geom::polygonDistance(kU, rect(21, 50, 30, 60)) == 1.0);        // notch, 1 mm from the wall
    CHECK_NEAR(geom::polygonDistance(kU, rect(21, 101, 79, 110)), std::sqrt(2.0), 1e-15);  // lid: corner to corner
    CHECK(geom::polygonDistance(kU, rect(10, 101, 79, 110)) == 1.0);      // lid over an arm
    CHECK(geom::polygonDistance(kU, rect(20.5, 50, 30, 60)) == 0.5);
    // polygonDistanceBelow agrees with polygonDistance below the cutoff
    std::mt19937_64 rng(7);
    std::uniform_real_distribution<double> U(-60, 160), A(0, 2 * kPi);
    const Ring s = star(5, 30, 12);
    for (int k = 0; k < 2000; ++k) {
        const Ring b = geom::transformed(s, A(rng), {U(rng), U(rng)});
        const double d = geom::polygonDistance(kU, b), db = geom::polygonDistanceBelow(kU, b, 3.0);
        if (d < 3.0) CHECK(d == db);
        else CHECK(db >= 3.0);
    }
    // circles
    CHECK(geom::circlePolygonDistance({{0, 0}, 5}, rect(6, -1, 10, 1)) == 1.0);
    CHECK(geom::circlePolygonDistance({{50, 50}, 5}, sq(0, 0, 100)) == 0.0);       // inside
    CHECK(geom::circlePolygonDistance({{50, 50}, 100}, sq(40, 40, 10)) == 0.0);    // contains
    CHECK(geom::circlePolygonDistance({{50, 50}, 25}, kU) == 5.0);                 // in the notch
    CHECK(geom::circleCircleDistance({{0, 0}, 5}, {{10, 0}, 4}) == 1.0);
    CHECK(geom::circleCircleDistance({{0, 0}, 5}, {{3, 0}, 4}) == 0.0);
}

void testInflate() {
    std::mt19937_64 rng(11);
    const double delta = 0.501;
    long samples = 0, outside = 0;
    double minMargin = 1e9;
    auto run = [&](const Ring& shape, int count) {
        Ring r = shape;
        geom::makeCCW(r);
        const Ring inf = geom::inflateMiter(r, delta);
        CHECK(geom::isSimple(inf));
        CHECK(geom::signedArea(inf) > geom::signedArea(r));
        for (const Vec2& p : offsetSamples(r, delta, count, rng)) {
            ++samples;
            if (!geom::pointInPolygon(inf, p)) { ++outside; continue; }
            minMargin = std::fmin(minMargin, geom::boundaryDistance(inf, p));
        }
    };
    run(sq(0, 0, 10), 10000);
    run(kL, 10000);
    run(kU, 10000);
    run(star(9, 80, 25), 10000);
    run(Ring{{0, 0}, {100, 0}, {0, 3}}, 10000);               // 1.7 deg spike: squared corner
    run(Ring{{0, 0}, {100, 0}, {100, 0.2}, {0, 30}}, 10000);   // near-straight and acute joins
    Ring cw(kU.rbegin(), kU.rend());
    run(cw, 10000);                                            // CW input
    if (haveData()) {
        for (int f : kFiles20) {
            const io::Problem pr = io::readProblem(dataFile(f), false);
            for (const io::PieceType& t : pr.types) run(t.orig, 2000);
        }
    }
    CHECK(outside == 0);
    CHECK(minMargin > 1e-4);   // rounding compensation 5e-4 minus <= ~2.2e-4 of Clipper rounding
    std::printf("    inflateMiter: %ld samples within 0.501 mm, %ld outside, min margin %.2e mm\n", samples,
                outside, minMargin);

    // colShape (inflate + simplify) and nfpShape chain on real pieces; circles.
    if (haveData()) {
        long n2 = 0, bad2 = 0, n3 = 0, bad3 = 0;
        for (int f : {0, 119, 376, 563, 749}) {
            const io::Problem pr = loadTrain(f);
            for (const io::PieceType& t : pr.types) {
                for (const Vec2& p : offsetSamples(t.orig, delta, 3000, rng)) {
                    ++n2;
                    if (!geom::pointInPolygon(t.col.ring, p)) ++bad2;
                }
                for (const Vec2& p : offsetSamples(t.col.ring, 0.001, 3000, rng)) {
                    ++n3;
                    if (!geom::pointInPolygon(t.nfpShape, p)) ++bad3;
                }
            }
        }
        CHECK(bad2 == 0);
        CHECK(bad3 == 0);
        std::printf("    colShape ⊇ 0.501-offset: %ld/%ld inside; nfpShape ⊇ colShape⊕0.001: %ld/%ld inside\n",
                    n2 - bad2, n2, n3 - bad3, n3);
    }
    const io::Problem pc = io::parseProblem(R"({"L":100,"W":100,"pieces":[{"id":"c","quantity":1,"radius":7}]})");
    const io::PieceType& c = pc.types[0];
    for (int k = 0; k < 10000; ++k) {
        const double t = 2 * kPi * k / 10000.0;
        CHECK(geom::pointInPolygon(c.col.ring, Vec2{std::cos(t), std::sin(t)} * (7 + 0.501)));
        CHECK(geom::pointInPolygon(c.nfpShape, Vec2{std::cos(t), std::sin(t)} * (7 + 0.502)));
    }
}

void testSimplify() {
    if (!haveData()) { std::printf("    (training data absent: skipped)\n"); return; }
    std::mt19937_64 rng(3);
    std::uniform_real_distribution<double> U(0, 1);
    long types = 0, before = 0, after = 0, interior = 0, badInterior = 0;
    double worstFrac = 0;
    for (int f : kFiles20) {
        const io::Problem pr = io::readProblem(dataFile(f), false);
        for (const io::PieceType& t : pr.types) {
            for (int pass = 0; pass < 2; ++pass) {
                const Ring src = pass == 0 ? geom::inflateMiter(t.orig, 0.501) : t.orig;
                const Ring s = geom::simplifyOutward(src, 0.0025);
                ++types;
                before += static_cast<long>(src.size());
                after += static_cast<long>(s.size());
                CHECK(geom::isSimple(s));
                CHECK(s.size() <= src.size());
                CHECK(s.size() >= 4 || s.size() == src.size());
                const double a0 = geom::signedArea(src), a1 = geom::signedArea(s);
                CHECK(a1 >= a0 - 1e-9 * a0);
                CHECK(a1 - a0 <= 0.0025 * a0 + 1e-9 * a0);
                worstFrac = std::fmax(worstFrac, (a1 - a0) / a0);
                bool vin = true;
                for (const Vec2& v : src) vin = vin && (geom::pointInPolygon(s, v) || geom::boundaryDistance(s, v) <= 1e-9);
                CHECK(vin);
                bool cross = false;
                for (size_t i = 0; i < s.size() && !cross; ++i)
                    for (size_t j = 0; j < src.size() && !cross; ++j)
                        cross = geom::segmentsCrossBeyond(s[i], s[(i + 1) % s.size()], src[j],
                                                          src[(j + 1) % src.size()], 1e-9);
                CHECK(!cross);
                // random interior points of src must be inside s
                const AABB b = geom::bounds(src);
                for (int k = 0; k < 300; ++k) {
                    const Vec2 p{b.x0 + (b.x1 - b.x0) * U(rng), b.y0 + (b.y1 - b.y0) * U(rng)};
                    if (!geom::pointInPolygon(src, p) || geom::boundaryDistance(src, p) < 1e-9) continue;
                    ++interior;
                    if (!geom::pointInPolygon(s, p) && geom::boundaryDistance(s, p) > 1e-9) ++badInterior;
                }
            }
        }
    }
    CHECK(badInterior == 0);
    std::printf("    %ld rings from 20 files: vertices %.1f -> %.1f on average, max area increase %.4f %%, "
                "%ld/%ld interior samples kept\n",
                types, double(before) / types, double(after) / types, 100 * worstFrac, interior - badInterior,
                interior);
}

void testPoles() {
    if (!haveData()) { std::printf("    (training data absent: skipped)\n"); return; }
    long types = 0, poles = 0;
    double cover = 0;
    for (int f : kFiles20) {
        const io::Problem pr = loadTrain(f);
        for (const io::PieceType& t : pr.types) {
            const auto& P = t.col.poles;
            ++types;
            poles += static_cast<long>(P.size());
            CHECK(!P.empty() && P.size() <= 10);
            double a = 0;
            for (size_t i = 0; i < P.size(); ++i) {
                CHECK(P[i].r > 0);
                CHECK(geom::pointInPolygon(t.col.ring, P[i].c));
                CHECK(geom::boundaryDistance(t.col.ring, P[i].c) >= P[i].r);
                for (size_t j = 0; j < i; ++j) CHECK(geom::norm(P[i].c - P[j].c) >= P[i].r + P[j].r);
                if (i > 0) CHECK(P[i].r >= 0.05 * P[0].r);
                a += kPi * P[i].r * P[i].r;
            }
            cover += a / geom::signedArea(t.col.ring);
        }
    }
    // synthetic: a square has one big pole at its centre
    const auto ps = geom::poles(sq(-5, -5, 10));
    CHECK(!ps.empty());
    CHECK(geom::norm(ps[0].c) < 0.1);
    CHECK(ps[0].r > 4.9 && ps[0].r <= 5.0);
    std::printf("    %ld types: %.1f poles per type, %.0f %% area covered on average\n", types,
                double(poles) / types, 100 * cover / types);
}

void testCollide() {
    if (!haveData()) { std::printf("    (training data absent: skipped)\n"); return; }
    std::vector<io::PieceType> all;
    for (int f : {0, 119, 376, 563, 749, 902}) {
        io::Problem pr = loadTrain(f);
        for (auto& t : pr.types) all.push_back(std::move(t));
    }
    std::mt19937_64 rng(5);
    std::uniform_real_distribution<double> U(0, 1);
    const int N = 10000;
    std::vector<std::pair<collide::Shape, collide::Shape>> pairs, origPairs;
    for (int k = 0; k < N; ++k) {
        const io::PieceType& a = all[static_cast<size_t>(U(rng) * all.size()) % all.size()];
        const io::PieceType& b = all[static_cast<size_t>(U(rng) * all.size()) % all.size()];
        const double ang = 2 * kPi * U(rng), dist = 0.55 * (a.col.diam + b.col.diam) * U(rng);
        const Vec2 pb{dist * std::cos(ang), dist * std::sin(ang)};
        const double ta = 2 * kPi * U(rng), tb = 2 * kPi * U(rng);
        pairs.emplace_back(collide::placed(a.col, ta, {0, 0}), collide::placed(b.col, tb, pb));
        origPairs.emplace_back(collide::placed(collide::makeShape(a.orig, false), ta, {0, 0}),
                               collide::placed(collide::makeShape(b.orig, false), tb, pb));
    }
    long mism = 0, hits = 0, near = 0;
    for (const auto& pr : pairs) {
        const bool c = collide::collide(pr.first, pr.second);
        const bool z = geom::polygonDistance(pr.first.ring, pr.second.ring) == 0.0;
        if (c != z) ++mism;
        hits += c;
        near += geom::overlaps(pr.first.box, pr.second.box);
        if (c) CHECK(collide::overlapProxy(pr.first, pr.second) > 0.0);
    }
    for (const auto& pr : origPairs) {
        const bool c = collide::collide(pr.first, pr.second);
        if (c != (geom::polygonDistance(pr.first.ring, pr.second.ring) == 0.0)) ++mism;
    }
    CHECK(mism == 0);
    // timing on the AABB-overlapping (near) pairs
    std::vector<const std::pair<collide::Shape, collide::Shape>*> nearPairs;
    for (const auto& pr : pairs)
        if (geom::overlaps(pr.first.box, pr.second.box)) nearPairs.push_back(&pr);
    const int reps = 20;
    long sink = 0;
    const auto t0 = std::chrono::steady_clock::now();
    for (int r = 0; r < reps; ++r)
        for (const auto* pr : nearPairs) sink += collide::collide(pr->first, pr->second);
    const double us = std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0).count() /
                      (double(reps) * nearPairs.size());
    double vsum = 0;
    for (const auto& pr : pairs) vsum += pr.first.ring.size();
    std::printf("    %d pairs (+%d on orig shapes): %ld colliding, %ld AABB-near, %ld mismatches; "
                "collide() %.2f us per near pair (colShape mean %.1f vertices) [%ld]\n",
                N, N, hits, near, mism, us, vsum / N, sink % 2);
}

void testGrid() {
    std::mt19937_64 rng(9);
    std::uniform_real_distribution<double> U(-100, 1100), S(0, 80);
    collide::Grid g(40, {0, 0, 1000, 500});
    std::vector<AABB> boxes;
    for (int i = 0; i < 400; ++i) {
        const double x = U(rng), y = U(rng) * 0.5;
        boxes.push_back({x, y, x + S(rng), y + S(rng)});
        g.insert(i, boxes.back());
    }
    for (int i = 0; i < 400; i += 3) g.erase(i);
    for (int i = 1; i < 400; i += 3) {
        const double x = U(rng), y = U(rng) * 0.5;
        boxes[i] = {x, y, x + S(rng), y + S(rng)};
        g.update(i, boxes[i]);
    }
    std::vector<int> out;
    long bad = 0;
    for (int q = 0; q < 500; ++q) {
        const double x = U(rng), y = U(rng) * 0.5;
        const AABB qb{x, y, x + S(rng), y + S(rng)};
        g.query(qb, out);
        std::vector<int> expect;
        for (int i = 0; i < 400; ++i)
            if (i % 3 != 0 && geom::overlaps(boxes[i], qb)) expect.push_back(i);
        std::sort(out.begin(), out.end());
        if (out != expect) ++bad;
    }
    CHECK(bad == 0);
    CHECK(!g.contains(0) && g.contains(1));
}

// Two 10 mm squares A, B (q = 1 each) and a circle C (r = 5, q = 1) on a 1000 x 500 sheet.
const char* kSmall =
    R"({"L":1000,"W":500,"pieces":[{"id":"A","quantity":1,"vertices":[[0,0],[10,0],[10,10],[0,10]]},)"
    R"({"id":"B","quantity":1,"vertices":[[0,0],[10,0],[10,10],[0,10]]},{"id":"C","quantity":1,"radius":5}]})";

void testValidator() {
    const io::Problem pr = io::parseProblem(kSmall);
    using validate::Placement;
    auto layout = [](double gapAB, double gapBC) {
        // A centred at (100,100); B to its right; C to the right of B; all set 1.
        return std::vector<Placement>{{0, 0.0, {100, 100}, 1},
                                      {1, 0.0, {100 + 10 + gapAB, 100}, 1},
                                      {2, 0.0, {100 + 10 + gapAB + 5 + 5 + gapBC, 100}, 1}};
    };
    auto r = validate::check(pr, layout(2, 2));
    CHECK(r.ok && r.sets == 1);
    CHECK(std::isinf(r.minGap));   // no pair is within the broad-phase reach (~1.002 mm)
    r = validate::check(pr, layout(1.001, 2));
    CHECK(r.ok);
    CHECK_NEAR(r.minGap, 1.001, 1e-9);
    CHECK(!validate::check(pr, layout(0.9999, 2)).ok);
    CHECK(!validate::check(pr, layout(1.0, 2)).ok);
    CHECK(!validate::check(pr, layout(1.0001 - 1e-9, 2)).ok);
    CHECK(validate::check(pr, layout(1.0001 + 1e-9, 2)).ok);
    CHECK(!validate::check(pr, layout(2, 0.9999)).ok);                 // circle-polygon
    CHECK(validate::check(pr, layout(2, 1.0001 + 1e-9)).ok);
    r = validate::check(pr, layout(0.9999, 2));
    CHECK(r.v.size() == 1 && r.v[0].what == "gap" && r.v[0].a == 0 && r.v[0].b == 1);
    CHECK_NEAR(r.v[0].dist, 0.9999, 1e-9);
    // rotated pair at 45 degrees, corner to edge
    {
        std::vector<Placement> L = {{0, 0.0, {100, 100}, 1}, {1, kPi / 4, {105 + 5 * std::sqrt(2.0) + 1.0002, 100}, 1},
                                    {2, 0.0, {300, 300}, 1}};
        CHECK(validate::check(pr, L).ok);
        L[1].p.x -= 0.0002;
        CHECK(!validate::check(pr, L).ok);
    }
    // nested: B inside A is impossible for equal squares; use a big type
    {
        const io::Problem pn = io::parseProblem(
            R"({"L":1000,"W":500,"pieces":[{"id":"big","quantity":1,"vertices":[[0,0],[100,0],[100,100],[0,100]]},)"
            R"({"id":"small","quantity":1,"vertices":[[0,0],[10,0],[10,10],[0,10]]}]})");
        auto rn = validate::check(pn, {{0, 0.0, {200, 200}, 1}, {1, 0.3, {200, 200}, 1}});
        CHECK(!rn.ok && rn.v[0].dist == 0.0);
    }
    // circle-circle
    {
        const io::Problem pc = io::parseProblem(
            R"({"L":1000,"W":500,"pieces":[{"id":"c","quantity":2,"radius":5}]})");
        CHECK(validate::check(pc, {{0, 0, {100, 100}, 1}, {0, 0, {111.0002, 100}, 1}}).ok);
        CHECK(!validate::check(pc, {{0, 0, {100, 100}, 1}, {0, 0, {110.9999, 100}, 1}}).ok);
        CHECK(!validate::check(pc, {{0, 0, {100, 100}, 1}, {0, 0, {104, 100}, 1}}).ok);
        CHECK(validate::check(pc, {{0, 0, {5, 5}, 1}, {0, 0, {995, 495}, 1}}).ok);         // touching corners
        CHECK(!validate::check(pc, {{0, 0, {5 - 1e-8, 5}, 1}, {0, 0, {995, 495}, 1}}).ok);
    }
    // bounds: touching every edge is fine, 1e-8 outside is not
    {
        std::vector<Placement> L = {{0, 0.0, {5, 5}, 1}, {1, 0.0, {995, 495}, 1}, {2, 0.0, {5, 495}, 1}};
        CHECK(validate::check(pr, L).ok);
        L[0].p.x = 5 - 1e-8;
        r = validate::check(pr, L);
        CHECK(!r.ok && r.v.size() == 1 && r.v[0].what == "bounds");
        L[0].p.x = 5;
        L[1].p.y = 495 + 1e-8;
        CHECK(!validate::check(pr, L).ok);
    }
    // set completeness, bad type, non-finite
    {
        std::vector<Placement> L = layout(5, 5);
        L.push_back({0, 0.0, {500, 300}, 2});
        r = validate::check(pr, L);
        CHECK(!r.ok && r.sets == 2);
        bool setViol = false;
        for (const auto& v : r.v) setViol = setViol || v.what == "set";
        CHECK(setViol);
        L.back().type = 7;
        CHECK(!validate::check(pr, L).ok);
        L.back() = {0, std::nan(""), {500, 300}, 1};
        CHECK(!validate::check(pr, L).ok);
        CHECK(validate::check(pr, {}).ok);   // empty layout is valid
    }
    // dropViolatingSets: 3 sets, set 2's A overlaps set 3's B
    {
        std::vector<Placement> L;
        for (int s = 1; s <= 3; ++s) {
            const double y = 100.0 * s;
            L.push_back({0, 0.0, {100, y}, s});
            L.push_back({1, 0.0, {200, y}, s});
            L.push_back({2, 0.0, {300, y}, s});
        }
        L[3].p = {200, 300.5};
        CHECK(!validate::check(pr, L).ok);
        const auto fixed = validate::dropViolatingSets(pr, L);
        const auto rf = validate::check(pr, fixed);
        CHECK(rf.ok && rf.sets == 2 && fixed.size() == 6);
        // a layout where every set is broken ends empty, never invalid
        std::vector<Placement> bad = {{0, 0.0, {100, 100}, 1}, {0, 0.0, {100, 100}, 2}};
        CHECK(validate::dropViolatingSets(pr, bad).empty());
    }
    // fitRigid
    {
        const Ring P = kL;
        const Ring Q = geom::transformed(P, 1.234, {500, 600});
        const auto f = validate::fitRigid(P, Q);
        CHECK(f.dev < 1e-11);
        CHECK_NEAR(f.theta, 1.234, 1e-12);
        Ring Q2 = Q;
        Q2[2].x += 1e-3;
        CHECK(validate::fitRigid(P, Q2).dev > 1e-4);
    }
    // real pieces in a loose grid are valid
    if (haveData()) {
        const io::Problem p0 = loadTrain(376);
        double D = 0;   // pitch: twice the largest centroid-to-vertex radius + 1.0002
        for (const auto& t : p0.types)
            for (const Vec2& v : t.orig) D = std::fmax(D, 2 * geom::norm(v));
        D += 1.0002;
        std::vector<Placement> L;
        double x = D / 2, y = D / 2;
        int set = 1;
        for (int s = 0; s < 2; ++s, ++set)
            for (size_t t = 0; t < p0.types.size(); ++t)
                for (int q = 0; q < p0.types[t].quantity; ++q) {
                    L.push_back({static_cast<int>(t), 0.37 * (t + q), {x, y}, set});
                    x += D;
                    if (x > 6000 - D / 2) { x = D / 2; y += D; }
                }
        io::Problem big = p0;   // enlarge the sheet height in a copy so every row fits
        big.W = y + D / 2;
        CHECK(validate::check(big, L).ok);
    }
}

void testIo() {
    const io::Problem pr = io::parseProblem(kSmall);
    CHECK(pr.types.size() == 3 && pr.perSet == 3);
    CHECK(pr.types[2].isCircle && pr.types[2].radius == 5);
    CHECK(pr.ub == static_cast<long long>(std::floor(1000.0 * 500 / (200 + 25 * kPi))));
    CHECK(pr.ubGap <= pr.ub && pr.ubGap >= 1);
    CHECK(io::fmt12(1.0 / 3) == "0.333333333333");
    CHECK(io::round12(1.0 / 3) == 0.333333333333);
    // outputVertices = p + Rot(theta)(P - c), from the input vertices
    const io::PieceType& A = pr.types[0];
    const Ring q = io::outputVertices(A, kPi / 2, {100, 200});
    CHECK(q.size() == 4);
    CHECK_NEAR(q[0].x, 105.0, 1e-12);   // P0 - c = (-5,-5) -> rotated (5,-5)
    CHECK_NEAR(q[0].y, 195.0, 1e-12);
    // write -> parse round trip recovers the same placements
    std::vector<validate::Placement> L = {{0, 0.3, {100, 100}, 1}, {1, 2.0, {150, 100}, 1}, {2, 0.0, {200.25, 100}, 1}};
    const std::string js = io::layoutJson(pr, L);
    const io::LayoutRead lr = io::parseLayout(pr, js);
    CHECK(lr.errors.empty());
    CHECK(lr.placements.size() == 3);
    CHECK(lr.maxRigidDev < 1e-11);
    for (size_t i = 0; i < L.size() && i < lr.placements.size(); ++i) {
        const Ring a = io::outputVertices(pr.types[L[i].type], L[i].theta, L[i].p);
        const Ring b = io::outputVertices(pr.types[lr.placements[i].type], lr.placements[i].theta, lr.placements[i].p);
        double e = 0;
        for (size_t k = 0; k < a.size(); ++k) e = std::fmax(e, geom::norm(a[k] - b[k]));
        CHECK(e < 1e-11);
        CHECK(lr.placements[i].setId == 1);
    }
    CHECK(io::layoutJson(pr, {}) == "{\"placements\":[]}\n");
    // structural errors
    CHECK(!io::parseLayout(pr, R"({"placements":[{"set_id":1,"piece_id":"Z","center":[1,1]}]})").errors.empty());
    CHECK(!io::parseLayout(pr, R"({"placements":[{"set_id":1.0,"piece_id":"C","center":[50,50]}]})").errors.empty());
    CHECK(!io::parseLayout(pr, R"({"placements":[{"set_id":1,"piece_id":"A","vertices":[[0,0],[10,0],[10,10]]}]})").errors.empty());
    CHECK(!io::parseLayout(pr, R"({"placements":[{"set_id":1,"piece_id":"A","vertices":[[0,0],[10,0],[10,10.01],[0,10]]}]})").errors.empty());
    CHECK(io::parseLayout(pr, R"({"placements":[{"set_id":1,"piece_id":"C","center":[50,50]}]})").errors.empty());
    CHECK(!io::parseLayout(pr, R"({"nope":1})").errors.empty());
    // input errors
    bool threw = false;
    try { io::parseProblem(R"({"L":10,"W":10,"pieces":[{"id":"x","quantity":0,"radius":1}]})"); }
    catch (const io::InputError&) { threw = true; }
    CHECK(threw);
    threw = false;
    try { io::parseProblem(R"({"L":10,"W":10,"pieces":[{"id":"x","quantity":1,"vertices":[[0,0],[1,0]]}]})"); }
    catch (const io::InputError&) { threw = true; }
    CHECK(threw);
    // CW input polygon: orig is CCW, output keeps the input vertex order
    const io::Problem pw = io::parseProblem(
        R"({"L":100,"W":100,"pieces":[{"id":"w","quantity":1,"vertices":[[0,0],[0,10],[10,10],[10,0]]}]})");
    CHECK(geom::signedArea(pw.types[0].orig) > 0);
    const Ring qw = io::outputVertices(pw.types[0], 0.0, {5, 5});
    CHECK(qw[1].x == 0.0 && qw[1].y == 10.0);
    // offset areas and bounds on training data
    if (haveData()) {
        for (int f : {0, 749}) {
            const io::Problem p = loadTrain(f);
            for (const auto& t : p.types) {
                CHECK(t.offsetArea > t.area);
                CHECK(t.offsetArea <= t.area + 0.5 * t.perimeter + kPi * 0.25 + 1e-6);
            }
            CHECK(p.ubGap <= p.ub && p.ubGap >= 1);
        }
    }
}

void testAngles() {
    const Ring r = rect(-50, -10, 50, 10);
    const auto in4 = geom::policyAngles(r, geom::AnglePolicy::In4);
    CHECK(in4.size() == 4 && in4[0] == 0.0);
    CHECK_NEAR(in4[1], kPi / 2, 1e-15);
    const auto in2 = geom::policyAngles(r, geom::AnglePolicy::In2);
    CHECK(in2.size() == 2);
    CHECK_NEAR(in2[1], kPi, 1e-15);
    const Ring rr = geom::rotated(r, 0.5);   // rotated 0.5 rad; long side must return to x
    for (auto pol : {geom::AnglePolicy::Hull4, geom::AnglePolicy::Mbr4}) {
        const auto a = geom::policyAngles(rr, pol);
        CHECK(a.size() == 4);
        for (double x : a) CHECK(x >= 0 && x < 2 * kPi);
        const AABB b = geom::bounds(geom::rotated(rr, a[0]));
        CHECK_NEAR(b.x1 - b.x0, 100.0, 1e-9);
        CHECK_NEAR(b.y1 - b.y0, 20.0, 1e-9);
    }
    const io::Problem pc = io::parseProblem(R"({"L":100,"W":100,"pieces":[{"id":"c","quantity":1,"radius":7}]})");
    for (const auto& a : pc.types[0].angles) CHECK(a.size() == 1 && a[0] == 0.0);
}

void testValidatorTiming() {
    if (!haveData()) { std::printf("    (training data absent: skipped)\n"); return; }
    // 42 sets of set_000749 (34 pieces each, 1428 pieces = ub) shelf-packed with 1.0005 mm between
    // bounding boxes: every neighbour is a broad-phase candidate, every distance is >= 1.0005.
    io::Problem pr = io::readProblem(dataFile(749), false);
    std::vector<validate::Placement> L;
    const double gap = 1.0005;
    double x = 0, y = 0, rowH = 0, maxX = 0;
    const double rowLen = 6000;
    for (int s = 1; s <= 42; ++s)
        for (size_t t = 0; t < pr.types.size(); ++t)
            for (int q = 0; q < pr.types[t].quantity; ++q) {
                const double th = (q % 2) ? kPi : 0.0;
                const AABB b = geom::bounds(geom::rotated(pr.types[t].orig, th));
                if (x + (b.x1 - b.x0) > rowLen) { x = 0; y += rowH + gap; rowH = 0; }
                L.push_back({static_cast<int>(t), th, {x - b.x0, y - b.y0}, s});
                x += (b.x1 - b.x0) + gap;
                maxX = std::fmax(maxX, x);
                rowH = std::fmax(rowH, b.y1 - b.y0);
            }
    pr.L = maxX + 1;
    pr.W = y + rowH + 1;
    const auto t0 = std::chrono::steady_clock::now();
    const auto r = validate::check(pr, L);
    const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    CHECK(r.ok);
    CHECK(r.minGap >= gap - 1e-9 && r.minGap < 2.0);
    std::printf("    validate::check on %zu pieces (sheet %.0f x %.0f): %.1f ms, min gap %.6f, %d sets\n", L.size(),
                pr.L, pr.W, ms, r.minGap, r.sets);
}

// ------------------------------------------------------------------------------------------
// Task 5: NFP and BLF (docs/ALGO.md §4).

using place::Path64;
using place::Paths64;
using place::Point64;

Path64 ipath(const Ring& r) { return place::toPath64(r); }

double loopsArea(const Paths64& ps) {
    double a = 0;
    for (const Path64& p : ps) a += Clipper2Lib::Area(p);
    return a / (place::kScale * place::kScale);
}

// NonZero winding of the loops at p (outer loops +1, holes -1).
int winding(const Paths64& loops, Point64 p) {
    int w = 0;
    for (const Path64& l : loops)
        if (Clipper2Lib::PointInPolygon(p, l) == Clipper2Lib::PointInPolygonResult::IsInside)
            w += Clipper2Lib::IsPositive(l) ? 1 : -1;
    return w;
}

// Distance (mm) from p to the loops' boundary.
double loopsBoundaryDist(const Paths64& loops, Vec2 p) {
    double d = 1e300;
    for (const Path64& l : loops)
        for (size_t i = 0; i < l.size(); ++i) {
            const Point64& a = l[i];
            const Point64& b = l[(i + 1) % l.size()];
            d = std::fmin(d, geom::pointSegDistance(p, {a.x / place::kScale, a.y / place::kScale},
                                                    {b.x / place::kScale, b.y / place::kScale}));
        }
    return d;
}

Ring mmRing(const Path64& p) {
    Ring r;
    for (const Point64& q : p) r.push_back({q.x / place::kScale, q.y / place::kScale});
    return r;
}

void testNfp() {
    // Two squares: NFP(A, B) = [-b, a]^2 for A = [0,a]^2, B = [0,b]^2 (offsets of B overlapping A).
    for (auto [a, b] : {std::pair<double, double>{10, 4}, {3.5, 7.25}, {100, 100}}) {
        for (int full = 0; full < 2; ++full) {
            const place::Nfp f = full ? place::computeNfpFull(ipath(sq(0, 0, a)), ipath(sq(0, 0, b)))
                                      : place::computeNfp(ipath(sq(0, 0, a)), ipath(sq(0, 0, b)));
            CHECK(f.loops.size() == 1);
            CHECK_NEAR(loopsArea(f.loops), (a + b) * (a + b), 1e-6);
            CHECK(f.box.x0 == std::llround(-b * place::kScale) && f.box.x1 == std::llround(a * place::kScale));
            CHECK(f.box.y0 == std::llround(-b * place::kScale) && f.box.y1 == std::llround(a * place::kScale));
        }
    }
    // Shifted square B = [2,2+b]^2: the NFP shifts by -2 (reference point is B's origin).
    {
        const place::Nfp f = place::computeNfp(ipath(sq(0, 0, 10)), ipath(sq(2, 2, 4)));
        CHECK(f.box.x0 == std::llround(-6 * place::kScale) && f.box.x1 == std::llround(8 * place::kScale));
    }
    // L, U and a closed cavity: staged union equals the single full quad union. A 30 mm square
    // fits in the 60 x 60 cavity but not through its 10 mm slot: the NFP has a true hole
    // d in [20, 50]^2 (area 900 mm^2).
    {
        const Ring cav = {{0, 0}, {100, 0}, {100, 100}, {55, 100}, {55, 80}, {80, 80},
                          {80, 20}, {20, 20}, {20, 80}, {45, 80}, {45, 100}, {0, 100}};
        const Ring smallSq = sq(0, 0, 30);
        for (const Ring* A : {&kU, &cav})
            for (const Ring* B : {&kL, &smallSq, &kU}) {
                const place::Nfp r = place::computeNfp(ipath(*A), ipath(*B));
                const place::Nfp f = place::computeNfpFull(ipath(*A), ipath(*B));
                CHECK_NEAR(loopsArea(r.loops), loopsArea(f.loops), 1e-3);
                CHECK(r.loops.size() == f.loops.size());
            }
        const place::Nfp h = place::computeNfp(ipath(cav), ipath(smallSq));
        CHECK(h.loops.size() == 2);
        CHECK_NEAR(loopsArea(h.loops), 130.0 * 130.0 - 900.0, 1e-3);
        CHECK(winding(h.loops, Point64(std::llround(35 * place::kScale), std::llround(35 * place::kScale))) == 0);
        CHECK(winding(h.loops, Point64(std::llround(35 * place::kScale), std::llround(55 * place::kScale))) == 1);
    }
    if (!haveData()) { std::printf("    (training data absent: skipped)\n"); return; }
    // Training kinds: staged vs single-union NFP (area, winding), NFP vs collide() on random rays, and
    // NFP boundary points keep the colShapes apart.
    std::mt19937_64 rng(11);
    std::uniform_real_distribution<double> U(0, 1);
    long pairs = 0, areaBad = 0, windBad = 0, rayBad = 0, raySamples = 0, contactBad = 0, contacts = 0;
    double msRed = 0, msFull = 0;
    for (int fidx : {0, 119, 376, 563, 749, 902}) {
        const io::Problem pr = loadTrain(fidx);
        const place::Kinds kinds(pr);
        for (int it = 0; it < 40; ++it) {
            const int ka = static_cast<int>(U(rng) * kinds.count()) % kinds.count();
            const int kb = static_cast<int>(U(rng) * kinds.count()) % kinds.count();
            const place::KindInfo& A = kinds[ka];
            const place::KindInfo& B = kinds[kb];
            auto t0 = std::chrono::steady_clock::now();
            const place::Nfp r = place::computeNfp(A.nfp, B.nfp);
            auto t1 = std::chrono::steady_clock::now();
            const place::Nfp f = place::computeNfpFull(A.nfp, B.nfp);
            auto t2 = std::chrono::steady_clock::now();
            msRed += std::chrono::duration<double, std::milli>(t1 - t0).count();
            msFull += std::chrono::duration<double, std::milli>(t2 - t1).count();
            ++pairs;
            const double ar = loopsArea(Clipper2Lib::Union(r.loops, Clipper2Lib::FillRule::NonZero)),
                         af = loopsArea(Clipper2Lib::Union(f.loops, Clipper2Lib::FillRule::NonZero));
            if (std::fabs(ar - af) > 1e-6 * af + 0.1) {
                ++areaBad;
                if (areaBad <= 5)
                    std::fprintf(stderr, "    file %d kinds %d/%d: area staged %.6f full %.6f, loops %zu/%zu\n", fidx,
                                 ka, kb, ar, af, r.loops.size(), f.loops.size());
            }
            const collide::Shape sa = collide::makeShape(mmRing(A.nfp), false);
            const collide::Shape sb = collide::makeShape(mmRing(B.nfp), false);
            // random rays from the origin (always inside: the shapes overlap at d = 0)
            for (int ray = 0; ray < 8; ++ray) {
                const double ang = 2 * kPi * U(rng);
                const double rmax = 0.6 * (A.col.diam + B.col.diam) + 2;
                for (int s = 0; s < 40; ++s) {
                    const double rr = rmax * (s + U(rng)) / 40;
                    const Vec2 d{rr * std::cos(ang), rr * std::sin(ang)};
                    const Point64 pi(std::llround(d.x * place::kScale), std::llround(d.y * place::kScale));
                    const Vec2 dq{pi.x / place::kScale, pi.y / place::kScale};
                    if (loopsBoundaryDist(r.loops, dq) < 1e-3 || loopsBoundaryDist(f.loops, dq) < 1e-3) continue;
                    const bool inR = winding(r.loops, pi) != 0, inF = winding(f.loops, pi) != 0;
                    const bool col = collide::collide(sa, collide::placed(sb, 0.0, dq));
                    ++raySamples;
                    windBad += inR != inF;
                    rayBad += inR != col;
                }
            }
            // every NFP vertex is a touching position of the nfpShapes: colShapes must be apart
            const collide::Shape ca = A.col;
            for (const Path64& l : r.loops)
                for (size_t i = 0; i < l.size(); i += 3) {
                    const Vec2 d{l[i].x / place::kScale, l[i].y / place::kScale};
                    ++contacts;
                    contactBad += collide::collide(ca, collide::placed(B.col, 0.0, d));
                }
        }
    }
    CHECK(areaBad == 0);
    CHECK(windBad == 0);
    CHECK(rayBad == 0);
    CHECK(contactBad == 0);
    std::printf("    %ld kind pairs: area mismatches %ld; %ld ray samples, %ld staged/full and %ld NFP/collide "
                "mismatches; %ld contact vertices, %ld colShape collisions; NFP %.3f ms (full union %.3f ms)\n",
                pairs, areaBad, raySamples, windBad, rayBad, contacts, contactBad, msRed / pairs, msFull / pairs);
}

void testBlf() {
    if (!haveData()) { std::printf("    (training data absent: skipped)\n"); return; }
    const io::Problem pr = loadTrain(376);
    const place::Kinds kinds(pr);
    place::NfpCache cache(kinds);
    const place::BlfConfig cfg = place::variantConfig(0, 1);
    place::BlfStats st;
    const auto lay = place::blf(pr, cache, 5, cfg, nullptr, 0.0, place::Deadline::never(), &st);
    CHECK(lay.has_value());
    if (!lay) return;
    CHECK(static_cast<long long>(lay->items.size()) == 5 * pr.perSet);
    CHECK(lay->length > 0 && lay->length <= 3 * pr.L);
    CHECK_NEAR(place::usedLength(pr, lay->items), lay->length, 1e-9);
    io::Problem strip = pr;
    strip.L = 3 * pr.L;   // a strip layout is valid inside [0, 3L] x [0, W]
    validate::Report rep = validate::check(strip, lay->items);
    CHECK(rep.ok);
    CHECK(rep.sets == 5);
    CHECK(rep.minGap >= 1.0001);
    CHECK(st.rejected == 0);
    // the first item sits at the bottom-left corner of the strip
    // append one more set right of the layout: fixed parts are kept and respected
    const double x0 = lay->length + 1.002;
    const auto lay2 = place::blf(pr, cache, 1, cfg, &*lay, x0);
    CHECK(lay2.has_value());
    if (lay2) {
        CHECK(static_cast<long long>(lay2->items.size()) == 6 * pr.perSet);
        for (size_t i = 0; i < lay->items.size(); ++i) CHECK(lay2->items[i].p == lay->items[i].p);
        double minx = 1e300;
        for (size_t i = lay->items.size(); i < lay2->items.size(); ++i) {
            const auto& it = lay2->items[i];
            const AABB b = geom::bounds(geom::rotated(pr.types[it.type].orig, it.theta));
            minx = std::fmin(minx, it.p.x + b.x0);
        }
        CHECK(minx >= x0 - 1e-6);
        const validate::Report r2 = validate::check(strip, lay2->items);
        CHECK(r2.ok && r2.sets == 6);
    }
    // item order: perturbation keeps the multiset and changes the sequence
    auto o0 = place::itemOrder(pr, 3, place::variantConfig(0, 1));
    auto o7 = place::itemOrder(pr, 3, place::variantConfig(7, 1));
    CHECK(o0 != o7);
    std::sort(o0.begin(), o0.end());
    std::sort(o7.begin(), o7.end());
    CHECK(o0 == o7);
    CHECK(place::itemOrder(pr, 3, place::variantConfig(9, 1)) == place::itemOrder(pr, 3, place::variantConfig(9, 1)));
    CHECK(place::itemOrder(pr, 3, place::variantConfig(9, 1)) != place::itemOrder(pr, 3, place::variantConfig(9, 2)));
    // N-search of one variant: feasible layout of n sets fits the sheet and validates
    const place::VariantResult vr = place::searchN(pr, cache, cfg, place::Deadline::never());
    CHECK(vr.n >= 1 && vr.n <= pr.ubGap);
    CHECK(vr.feasible.length <= pr.L);
    CHECK(vr.strips.count(vr.n) == 1);
    CHECK(vr.n == pr.ubGap || vr.strips.count(vr.n + 1) == 1);   // the sign change was observed
    if (vr.strips.count(vr.n + 1)) CHECK(vr.strips.at(vr.n + 1).length > pr.L);
    const validate::Report r3 = validate::check(pr, vr.feasible.items);
    CHECK(r3.ok && r3.sets == vr.n);
    // portfolio: deterministic across thread counts
    const io::Problem p2 = loadTrain(119);
    const place::Kinds k2(p2);
    place::NfpCache c1(k2), c4(k2);
    const auto a = place::runPortfolio(p2, c1, 1, 7, place::Deadline::never(), 4);
    const auto b = place::runPortfolio(p2, c4, 4, 7, place::Deadline::never(), 4);
    CHECK(a.n == b.n && a.bestVariant == b.bestVariant && a.n >= 1);
    CHECK(a.best.items.size() == b.best.items.size());
    bool same = a.best.items.size() == b.best.items.size();
    for (size_t i = 0; same && i < a.best.items.size(); ++i)
        same = a.best.items[i].p == b.best.items[i].p && a.best.items[i].theta == b.best.items[i].theta &&
               a.best.items[i].setId == b.best.items[i].setId;
    CHECK(same);
    for (int v = 0; v < 4; ++v) CHECK(a.variants[v].res.n == b.variants[v].res.n);
    CHECK(validate::check(p2, a.best.items).ok);
    // an expired deadline yields no layout (and no crash)
    place::Deadline past = place::Deadline::in(-1.0);
    CHECK(!place::blf(pr, cache, 2, cfg, nullptr, 0.0, past).has_value());
    const auto cut = place::runPortfolio(pr, cache, 2, 1, past, 4);
    CHECK(cut.n == 0 && cut.best.items.empty());
    std::printf("    BLF 5 sets of set_000376: %lld placements, %.1f us each; searchN n=%d in %d runs; "
                "portfolio(4 variants) on set_000119 n=%d variant=%d\n",
                st.placements, 1e6 * st.seconds / std::max(1LL, st.placements), vr.n, vr.runs, a.n, a.bestVariant);
}


// ---------------------------------------------------------------- phase 2 (task 7)

// Brute-force colliding pairs of a state, for checking the incremental bookkeeping.
long long brutePairs(const opt::State& s, double* z) {
    long long n = 0;
    double sum = 0;
    for (int i = 0; i < s.size(); ++i)
        for (int j = i + 1; j < s.size(); ++j)
            if (collide::collide(s.item(i).world, s.item(j).world)) {
                ++n;
                sum += collide::overlapProxy(s.item(i).world, s.item(j).world);
            }
    if (z) *z = sum;
    return n;
}

bool insideContainer(const opt::State& s) {
    for (int i = 0; i < s.size(); ++i) {
        const auto& it = s.item(i);
        const AABB& b = it.rs.obox;
        if (it.p.x + b.x0 < 0 || it.p.y + b.y0 < 0 || it.p.x + b.x1 > s.Lc() || it.p.y + b.y1 > s.problem().W) return false;
    }
    return true;
}

const char* kTwoSquares =
    R"({"L":100,"W":50,"pieces":[{"id":"a","quantity":2,"vertices":[[0,0],[40,0],[40,40],[0,40]]}]})";

void testOptState() {
    const io::Problem pr = io::parseProblem(kTwoSquares);
    opt::State s(pr, 0);
    CHECK(s.angles(0).size() == 4);
    // two overlapping squares
    s.load({{0, 0.0, {30, 25}, 0}, {0, 0.0, {21, 25}, 0}}, 100.0);
    CHECK(s.pairCount() == 1);
    CHECK(s.colliding(0) && s.colliding(1));
    double z;
    CHECK(brutePairs(s, &z) == 1);
    CHECK_NEAR(s.overlap(), z, 1e-9 * z);
    CHECK(s.overlap() > 0);
    // eval of the current pose with unit weights equals the pair proxy
    s.beginMove(0);
    CHECK_NEAR(s.eval(0, s.item(0).rs, s.item(0).p, 1e300), z, 1e-9 * z);
    // a free pose evaluates to 0
    CHECK(s.eval(0, s.item(0).rs, {78, 25}, 1e300) == 0.0);
    s.endMove(0);
    s.move(0, s.item(0).rs, {78, 25});
    CHECK(s.pairCount() == 0 && !s.colliding(0) && !s.colliding(1));
    CHECK_NEAR(s.usedLength(), 98.0, 1e-9);
    // IFP clamping when the container shrinks
    s.setLc(90.0);
    CHECK(insideContainer(s));
    CHECK_NEAR(s.item(0).p.x, 70.0, 1e-6);
    // GLS weights: grow on colliding pairs, decay to 1 and vanish otherwise
    s.load({{0, 0.0, {30, 25}, 0}, {0, 0.0, {50, 25}, 0}}, 100.0);
    s.updateWeights(1.2, 2.0, 0.95);
    CHECK_NEAR(s.weight(0, 1), 2.0, 1e-12);   // o / e_max = 1 -> factor mU
    CHECK(s.weight(1, 0) == s.weight(0, 1));
    s.move(1, s.item(1).rs, {75, 25});
    for (int k = 0; k < 20; ++k) s.updateWeights(1.2, 2.0, 0.95);
    CHECK(s.weight(0, 1) == 1.0);
    // restore() returns to stored poses; rotations keep the bookkeeping exact
    std::vector<opt::Pose> ps;
    s.poses(ps);
    s.move(0, s.angles(0)[1], {60, 20});
    s.restore(ps);
    CHECK(s.item(0).p == ps[0].p && s.item(0).rs.theta == ps[0].theta);
    CHECK(s.pairCount() == brutePairs(s, nullptr));
    // random moves on a real file: incremental pairs == brute force, overlap sums agree
    if (haveData()) {
        const io::Problem p2 = loadTrain(376);
        const place::Kinds kinds(p2);
        place::NfpCache cache(kinds);
        const auto lay = place::blf(p2, cache, 3, place::variantConfig(0, 1));
        CHECK(lay.has_value());
        if (!lay) return;
        opt::State t(p2, 0);
        t.load(lay->items, 3 * p2.L);
        CHECK(t.pairCount() == 0);   // a BLF layout loads collision-free
        CHECK_NEAR(t.usedLength(), lay->length, 1e-9);
        opt::Rng rng(5);
        for (int k = 0; k < 300; ++k) {
            const int i = rng.below(t.size());
            const auto& R = t.angles(t.item(i).rs.type);
            const opt::RotShape& rs = R[rng.below(static_cast<int>(R.size()))];
            const Vec2 q = t.clampIfp(rs, {t.item(i).p.x + rng.uni(-60, 60), t.item(i).p.y + rng.uni(-60, 60)});
            t.move(i, rs, q);
        }
        double zb;
        CHECK(t.pairCount() == brutePairs(t, &zb));
        CHECK(t.pairCount() > 0);
        CHECK_NEAR(t.overlap(), zb, 1e-9 * zb);
        CHECK(insideContainer(t));
        // placements round trip through load
        opt::State u(p2, 0);
        u.load(t.placements(), t.Lc());
        CHECK(u.pairCount() == t.pairCount());
        // evaluation speed (single thread): random nearby poses, no upper bound
        const auto te = std::chrono::steady_clock::now();
        const long long e0 = t.evals;
        double acc = 0;
        for (int k = 0; k < 200000; ++k) {
            const int i = rng.below(t.size());
            t.beginMove(i);
            const Vec2 q = t.clampIfp(t.item(i).rs, {t.item(i).p.x + rng.uni(-40, 40), t.item(i).p.y + rng.uni(-40, 40)});
            acc += t.eval(i, t.item(i).rs, q, 1e300);
            t.endMove(i);
        }
        const double sec = std::chrono::duration<double>(std::chrono::steady_clock::now() - te).count();
        CHECK(t.evals - e0 == 200000 && acc > 0);
        std::printf("    State::eval on set_000376 (3 sets, %d items): %.0f evals/s (single thread, no bound)\n", t.size(),
                    200000 / sec);
    }
}

void testOptSeparate() {
    const io::Problem pr = io::parseProblem(kTwoSquares);
    opt::Params P;
    // feasible: two overlapping squares in a 100 x 50 container get separated
    {
        opt::State s(pr, 0);
        s.load({{0, 0.0, {30, 25}, 0}, {0, 0.0, {50, 25}, 0}}, 100.0);
        opt::Rng rng(1);
        opt::Searcher srch(s, P, rng);
        opt::Control ctl;
        opt::SepStats st;
        CHECK(srch.separate(P.nMaxExplore, ctl, &st) == opt::SepResult::Feasible);
        CHECK(s.pairCount() == 0 && brutePairs(s, nullptr) == 0);
        CHECK(insideContainer(s));
        CHECK(st.calls == 1 && st.feasible == 1);
        // the strict validator agrees (colShapes apart => originals >= 1.002 mm apart)
        std::vector<validate::Placement> pl = s.placements();
        pl[0].setId = 1;
        pl[1].setId = 1;
        io::Problem box = pr;
        box.L = s.Lc();
        CHECK(validate::check(box, pl).ok);
    }
    // infeasible: 41 mm wide colShapes cannot be apart in a 60 x 50 container
    {
        opt::State s(pr, 0);
        s.load({{0, 0.0, {25, 25}, 0}, {0, 0.0, {35, 25}, 0}}, 60.0);
        opt::Rng rng(2);
        opt::Params Q = P;
        Q.nMaxExplore = 20;
        opt::Searcher srch(s, Q, rng);
        opt::Control ctl;
        opt::SepStats st;
        const double z0 = s.overlap();
        CHECK(srch.separate(Q.nMaxExplore, ctl, &st) == opt::SepResult::Infeasible);
        CHECK(s.pairCount() == 1);
        CHECK(insideContainer(s));
        CHECK(s.overlap() <= z0);                // the best state is kept, never worse than the start
        CHECK(st.iters >= Q.kMax * Q.nMaxExplore);
        // searchPosition never increases the item's weighted overlap
        for (int k = 0; k < 20; ++k) {
            s.beginMove(0);
            const double before = s.eval(0, s.item(0).rs, s.item(0).p, 1e300);
            s.endMove(0);
            srch.searchPosition(0);
            s.beginMove(0);
            const double after = s.eval(0, s.item(0).rs, s.item(0).p, 1e300);
            s.endMove(0);
            CHECK(after <= before);
        }
    }
    // a stop request ends separate() with the best state
    {
        opt::State s(pr, 0);
        s.load({{0, 0.0, {25, 25}, 0}, {0, 0.0, {35, 25}, 0}}, 60.0);
        opt::Rng rng(3);
        opt::Searcher srch(s, P, rng);
        long long budget = 5;
        opt::Control ctl;
        ctl.iters = &budget;
        opt::SepStats st;
        CHECK(srch.separate(P.nMaxExplore, ctl, &st) == opt::SepResult::Stopped);
        CHECK(st.iters == 5 && budget == 0);
        opt::Control past;
        past.dl = place::Deadline::in(-1.0);
        CHECK(srch.separate(P.nMaxExplore, past, nullptr) == opt::SepResult::Stopped);
    }
    // free rotation: still separates, angles leave the table
    {
        opt::State s(pr, 0);
        s.load({{0, 0.0, {30, 25}, 0}, {0, 0.0, {50, 25}, 0}}, 100.0);
        opt::Rng rng(4);
        opt::Params F = P;
        F.freeRot = true;
        opt::Searcher srch(s, F, rng);
        opt::Control ctl;
        CHECK(srch.separate(F.nMaxExplore, ctl, nullptr) == opt::SepResult::Feasible);
        CHECK(brutePairs(s, nullptr) == 0 && insideContainer(s));
    }
}

void testOptExplore() {
    if (!haveData()) { std::printf("    (training data absent: skipped)\n"); return; }
    const io::Problem pr = loadTrain(119);
    const place::Kinds kinds(pr);
    place::NfpCache cache(kinds);
    const place::PortfolioResult p1 = place::runPortfolio(pr, cache, 1, 1, place::Deadline::never(), 2);
    CHECK(p1.n >= 1);
    // explore from the phase-1 strip of n+1 sets (or the incumbent + 1 set), fixed iteration budget
    std::vector<validate::Placement> start;
    for (const auto& v : p1.variants)
        if (start.empty() && v.res.strips.count(p1.n + 1)) start = v.res.strips.at(p1.n + 1).items;
    CHECK(!start.empty());
    if (start.empty()) return;
    auto runOnce = [&](uint64_t seed, long long iters, opt::ExploreStats* st) {
        opt::State s(pr, 0);
        opt::Rng rng(seed);
        opt::Params P;
        long long left = iters;
        opt::Control ctl;
        ctl.iters = &left;
        std::vector<double> lens;
        opt::ExploreHooks hooks;
        hooks.onFeasible = [&](const opt::State&, double l) { lens.push_back(l); };
        auto lay = opt::explore(s, start, P, rng, ctl, hooks, st);
        // feasible lengths only shrink
        for (size_t k = 1; k < lens.size(); ++k) CHECK(lens[k] < lens[k - 1] + 1e-9);
        if (lay) {
            CHECK(place::usedLength(pr, *lay) <= pr.L);
            place::assignSets(pr, *lay);
            const validate::Report rep = validate::check(pr, *lay);
            CHECK(rep.ok && rep.sets == p1.n + 1);
        }
        return std::make_pair(lay, lens);
    };
    opt::ExploreStats st;
    const auto a = runOnce(9, 60, &st);
    const auto b = runOnce(9, 60, nullptr);
    CHECK(a.second == b.second);                       // same seed and budget: same trajectory
    CHECK(a.first.has_value() == b.first.has_value());
    if (a.first && b.first) {
        bool same = a.first->size() == b.first->size();
        for (size_t i = 0; same && i < a.first->size(); ++i)
            same = (*a.first)[i].p == (*b.first)[i].p && (*a.first)[i].theta == (*b.first)[i].theta;
        CHECK(same);
    }
    CHECK(st.sep.iters >= 1);
    // improve(): one worker, iteration budget, reproducible, never below phase 1, every publish validated
    auto runImprove = [&](std::vector<std::vector<validate::Placement>>* pubs) {
        opt::ImproveConfig ic;
        ic.threads = 1;
        ic.seed = 3;
        ic.iters = 150;
        ic.verbose = false;
        return opt::improve(pr, cache, p1, ic, [&](const std::vector<validate::Placement>& items, int N) {
            std::vector<validate::Placement> v = items;
            place::assignSets(pr, v);
            const validate::Report rep = validate::check(pr, v);
            CHECK(rep.ok && rep.sets == N);
            pubs->push_back(v);
            return rep.ok;
        });
    };
    std::vector<std::vector<validate::Placement>> pa, pb;
    const auto ra = runImprove(&pa);
    const auto rb = runImprove(&pb);
    CHECK(ra.n >= p1.n && ra.n == rb.n);
    CHECK(ra.iters == rb.iters && ra.evals == rb.evals);
    CHECK(pa.size() == pb.size());
    for (size_t k = 0; k < pa.size() && k < pb.size(); ++k) {
        bool same = pa[k].size() == pb[k].size();
        for (size_t i = 0; same && i < pa[k].size(); ++i) same = pa[k][i].p == pb[k][i].p && pa[k][i].theta == pb[k][i].theta;
        CHECK(same);
    }
    std::printf("    explore set_000119 N=%d from %.1f: %zu feasible lengths, last %.1f, %lld GLS iters; "
                "improve(1 worker, 150 iters) n=%d (phase 1 %d), %lld evals\n",
                p1.n + 1, a.second.empty() ? 0.0 : a.second.front(), a.second.size(),
                a.second.empty() ? 0.0 : a.second.back(), st.sep.iters, ra.n, p1.n, ra.evals);
}

}  // namespace

int main() {
    if (!haveData()) std::printf("note: %s not found; training-data tests are skipped\n", dataFile(0).c_str());
    runGroup("area_centroid", testAreaCentroid);
    runGroup("rotation", testRotation);
    runGroup("segments", testSegments);
    runGroup("point_in_polygon", testPointInPolygon);
    runGroup("polygon_distance", testPolygonDistance);
    runGroup("inflate_miter", testInflate);
    runGroup("simplify_outward", testSimplify);
    runGroup("poles", testPoles);
    runGroup("collide", testCollide);
    runGroup("grid", testGrid);
    runGroup("validator", testValidator);
    runGroup("io", testIo);
    runGroup("policy_angles", testAngles);
    runGroup("validator_timing", testValidatorTiming);
    runGroup("nfp", testNfp);
    runGroup("blf", testBlf);
    runGroup("opt_state", testOptState);
    runGroup("opt_separate", testOptSeparate);
    runGroup("opt_explore", testOptExplore);
    long pass = 0, fail = 0;
    for (const Group& g : groups) { pass += g.pass; fail += g.fail; }
    std::printf("nest_tests: %ld checks passed, %ld failed\n", pass, fail);
    return fail ? 1 : 0;
}
