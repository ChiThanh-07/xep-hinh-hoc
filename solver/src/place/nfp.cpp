#include "place/nfp.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <thread>

#include "geom/polygon.hpp"

namespace place {

namespace {

IBox boxOf(const Paths64& ps) {
    IBox b{INT64_MAX, INT64_MAX, INT64_MIN, INT64_MIN};
    for (const Path64& p : ps)
        for (const Point64& q : p) {
            b.x0 = std::min(b.x0, q.x);
            b.y0 = std::min(b.y0, q.y);
            b.x1 = std::max(b.x1, q.x);
            b.y1 = std::max(b.y1, q.y);
        }
    if (b.x0 > b.x1) b = IBox{};
    return b;
}

bool sameAngle(double a, double b) {
    double d = std::fabs(a - b);
    d = std::fmin(d, std::fabs(d - 2 * M_PI));
    return d < 1e-12;
}

// The two translated polygons that fill the interior of the sum (the edge quads cover only the
// boundary band dA (+) d(-B)).
Paths64 fillParts(const Path64& A, const Path64& B, const Path64& negB) {
    Paths64 parts;
    Path64 a2(A.size()), b2(negB.size());
    for (size_t i = 0; i < A.size(); ++i) a2[i] = Point64(A[i].x - B[0].x, A[i].y - B[0].y);
    for (size_t i = 0; i < negB.size(); ++i) b2[i] = Point64(negB[i].x + A[0].x, negB[i].y + A[0].y);
    parts.push_back(std::move(a2));
    parts.push_back(std::move(b2));
    return parts;
}

// Every edge quad e_A (+) e_C of the boundary sum, positively oriented (zero-area quads skipped):
// Clipper2's Minkowski construction without its internal union.
Paths64 edgeQuads(const Path64& A, const Path64& C, size_t i0, size_t i1) {
    const size_t n = A.size(), m = C.size();
    Paths64 out;
    out.reserve((i1 - i0) * m);
    for (size_t i = i0; i < i1; ++i)
        for (size_t j = 0; j < m; ++j) {
            const Point64 &a0 = A[i], &a1 = A[(i + 1) % n], &c0 = C[j], &c1 = C[(j + 1) % m];
            Path64 q{Point64(a0.x + c0.x, a0.y + c0.y), Point64(a1.x + c0.x, a1.y + c0.y),
                     Point64(a1.x + c1.x, a1.y + c1.y), Point64(a0.x + c1.x, a0.y + c1.y)};
            const double ar = Clipper2Lib::Area(q);
            if (ar == 0) continue;
            if (ar < 0) std::reverse(q.begin(), q.end());
            out.push_back(std::move(q));
        }
    return out;
}

// Second NonZero union (splits bow-ties into simple loops), then hole loops with
// |area| < kHoleDropArea are dropped (dropping a hole only enlarges the forbidden set).
Nfp finishNfp(const Paths64& u0) {
    Nfp out;
    Paths64 u = Clipper2Lib::Union(u0, Clipper2Lib::FillRule::NonZero);
    const double minHole = kHoleDropArea * kScale * kScale;
    for (Path64& p : u) {
        const double a = Clipper2Lib::Area(p);
        if (a > 0 || -a >= minHole) out.loops.push_back(std::move(p));
    }
    out.box = boxOf(out.loops);
    return out;
}

}  // namespace

Path64 toPath64(const geom::Ring& r) {
    Path64 p;
    p.reserve(r.size());
    for (const geom::Vec2& v : r) p.emplace_back(std::llround(v.x * kScale), std::llround(v.y * kScale));
    return p;
}

Kinds::Kinds(const io::Problem& pr) {
    const int nt = static_cast<int>(pr.types.size());
    first_.resize(nt);
    angles_.resize(nt);
    policy_.assign(nt, std::vector<std::vector<int>>(4));
    for (int t = 0; t < nt; ++t) {
        const io::PieceType& T = pr.types[t];
        first_[t] = static_cast<int>(info_.size());
        std::vector<double>& A = angles_[t];
        for (int pol = 0; pol < 4; ++pol) {
            for (double th : T.angles[pol]) {
                int idx = -1;
                for (size_t k = 0; k < A.size(); ++k)
                    if (sameAngle(A[k], th)) { idx = static_cast<int>(k); break; }
                if (idx < 0) { idx = static_cast<int>(A.size()); A.push_back(th); }
                policy_[t][pol].push_back(first_[t] + idx);
            }
        }
        if (A.empty()) {   // defensive: a type always has at least angle 0
            A.push_back(0.0);
            for (int pol = 0; pol < 4; ++pol) policy_[t][pol].push_back(first_[t]);
        }
        for (size_t k = 0; k < A.size(); ++k) {
            KindInfo ki = makeKindInfo(pr, t, A[k]);
            ki.angleIdx = static_cast<int>(k);
            info_.push_back(std::move(ki));
        }
    }
}

KindInfo makeKindInfo(const io::Problem& pr, int type, double theta) {
    const io::PieceType& T = pr.types[type];
    KindInfo ki;
    ki.type = type;
    ki.angleIdx = -1;
    ki.theta = theta;
    ki.nfp = toPath64(geom::rotated(T.nfpShape, theta));
    if (!Clipper2Lib::IsPositive(ki.nfp)) std::reverse(ki.nfp.begin(), ki.nfp.end());
    ki.nfpBox = boxOf({ki.nfp});
    ki.col = collide::placed(T.col, theta, {0, 0});
    if (T.isCircle) ki.origBox = {-T.radius, -T.radius, T.radius, T.radius};
    else ki.origBox = geom::bounds(geom::rotated(T.orig, theta));
    return ki;
}

int Kinds::find(int type, double theta) const {
    const std::vector<double>& A = angles_[type];
    for (size_t k = 0; k < A.size(); ++k)
        if (sameAngle(A[k], theta)) return first_[type] + static_cast<int>(k);
    return -1;
}

Nfp computeNfpFull(const Path64& A, const Path64& B) {
    if (A.empty() || B.empty()) return {};
    Path64 C(B.size());
    for (size_t i = 0; i < B.size(); ++i) C[i] = Point64(-B[i].x, -B[i].y);
    Paths64 parts = edgeQuads(A, C, 0, A.size());
    for (Path64& p : fillParts(A, B, C)) parts.push_back(std::move(p));
    return finishNfp(Clipper2Lib::Union(parts, Clipper2Lib::FillRule::NonZero));
}

Nfp computeNfp(const Path64& A, const Path64& B) {
    if (A.empty() || B.empty()) return {};
    Path64 C(B.size());   // C = -B (a point reflection keeps CCW)
    for (size_t i = 0; i < B.size(); ++i) C[i] = Point64(-B[i].x, -B[i].y);
    // Same set as computeNfpFull, built bottom-up: the quads of every two consecutive edges of A
    // are unioned first, then the partial unions are merged pairwise (plus the two fill
    // polygons). Interior edges disappear early, so Clipper sees far fewer intersections
    // (measured 2.5-3.6x faster on training kinds). Intermediate rounding moves boundary
    // vertices by < 1 grid unit (0.1 um), far inside the 1 um nfpShape margin.
    constexpr size_t kGroup = 2;
    std::vector<Paths64> level;
    for (size_t i = 0; i < A.size(); i += kGroup)
        level.push_back(Clipper2Lib::Union(edgeQuads(A, C, i, std::min(A.size(), i + kGroup)),
                                           Clipper2Lib::FillRule::NonZero));
    level.push_back(fillParts(A, B, C));
    while (level.size() > 1) {
        std::vector<Paths64> next;
        for (size_t k = 0; k < level.size(); k += 2) {
            if (k + 1 == level.size()) { next.push_back(std::move(level[k])); break; }
            Paths64 s = std::move(level[k]);
            for (Path64& p : level[k + 1]) s.push_back(std::move(p));
            next.push_back(Clipper2Lib::Union(s, Clipper2Lib::FillRule::NonZero));
        }
        level.swap(next);
    }
    return finishNfp(level[0]);
}

NfpCache::NfpCache(const Kinds& kinds) : kinds_(kinds), n_(kinds.count()) {
    rows_.reset(new std::atomic<Row*>[static_cast<size_t>(n_)]);
    for (int i = 0; i < n_; ++i) rows_[i].store(nullptr);
}

NfpCache::~NfpCache() {
    for (int i = 0; i < n_; ++i) {
        Row* r = rows_[i].load();
        if (!r) continue;
        for (auto& e : *r) {
            const Nfp* p = e.load();
            if (p != busy()) delete p;
        }
        delete r;
    }
}

const Nfp& NfpCache::nfp(int a, int b) {
    Row* row = rows_[a].load(std::memory_order_acquire);
    if (!row) {
        Row* fresh = new Row(static_cast<size_t>(n_));
        for (auto& e : *fresh) e.store(nullptr, std::memory_order_relaxed);
        if (rows_[a].compare_exchange_strong(row, fresh, std::memory_order_acq_rel)) row = fresh;
        else delete fresh;   // `row` now holds the winner
    }
    std::atomic<const Nfp*>& slot = (*row)[b];
    for (;;) {
        const Nfp* v = slot.load(std::memory_order_acquire);
        if (v && v != busy()) return *v;
        if (v == busy()) {   // another thread computes it: wait instead of computing it twice
            std::this_thread::yield();
            continue;
        }
        const Nfp* expected = nullptr;
        if (!slot.compare_exchange_strong(expected, busy(), std::memory_order_acq_rel)) continue;
        const auto t0 = std::chrono::steady_clock::now();
        Nfp* fresh = nullptr;
        try {
            fresh = new Nfp(computeNfp(kinds_[a].nfp, kinds_[b].nfp));
        } catch (...) {
            slot.store(nullptr, std::memory_order_release);   // let another caller retry
            throw;
        }
        const auto ns =
            std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now() - t0).count();
        computed_.fetch_add(1);
        computeNs_.fetch_add(ns);
        long long nv = 0;
        for (const Path64& p : fresh->loops) nv += static_cast<long long>(p.size());
        vertices_.fetch_add(nv);
        slot.store(fresh, std::memory_order_release);
        return *fresh;
    }
}

}  // namespace place
