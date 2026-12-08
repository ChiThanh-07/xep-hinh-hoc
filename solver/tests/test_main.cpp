// nest_tests: assert-based unit tests for the geometry core, collision, validator and I/O
// (docs/ALGO.md §9 task 4). No framework: groups count passed/failed checks.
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
    long pass = 0, fail = 0;
    for (const Group& g : groups) { pass += g.pass; fail += g.fail; }
    std::printf("nest_tests: %ld checks passed, %ld failed\n", pass, fail);
    return fail ? 1 : 0;
}
