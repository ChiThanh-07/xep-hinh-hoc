// Kinds (piece type x discrete angle) and the no-fit polygon cache (docs/ALGO.md §4).
//
// Integer frame: Clipper2 Path64 at scale K = 1e4 (0.1 um), the same grid as the offsets.
// NFP(A, B) is the set of offsets d = p_B - p_A at which B (moving) overlaps A (fixed); its
// boundary is touching contact. NFPs are built from the rotated nfpShape of each kind, so a
// reference point on or outside an NFP keeps the colShapes >= ~2 um apart (ALGO §2 item 3).
#pragma once

#include <atomic>
#include <cstdint>
#include <memory>
#include <vector>

#include "clipper2/clipper.h"
#include "collide/collide.hpp"
#include "geom/vec.hpp"
#include "io/problem.hpp"

namespace place {

using Clipper2Lib::Path64;
using Clipper2Lib::Paths64;
using Clipper2Lib::Point64;

constexpr double kScale = 1e4;             // Clipper units per mm
constexpr double kHoleDropArea = 100.0;    // mm^2: hole loops of an NFP below this are dropped (safe)

struct Kind {
    int type = 0;
    int angleIdx = 0;   // index into Kinds::angles(type) (the union of all policies' angles)
};

struct IBox {
    int64_t x0 = 0, y0 = 0, x1 = -1, y1 = -1;
};

struct KindInfo {
    int type = 0;
    int angleIdx = 0;
    double theta = 0.0;          // radians
    Path64 nfp;                  // Rot(theta) * nfpShape, rounded to the K grid (CCW)
    IBox nfpBox;                 // bounds of `nfp`
    collide::Shape col;          // Rot(theta) * colShape at the origin (ring, box, poles)
    geom::AABB origBox;          // bounds of Rot(theta) * orig (circle: [-r, r]^2), mm
};

// Rotated shapes of one (type, theta); used by Kinds and for off-table angles (BLF `fixed` items).
KindInfo makeKindInfo(const io::Problem&, int type, double theta);

// All kinds of a problem. Read-only after construction (safe to share between threads).
class Kinds {
public:
    explicit Kinds(const io::Problem&);
    int count() const { return static_cast<int>(info_.size()); }
    int id(Kind k) const { return first_[k.type] + k.angleIdx; }
    int id(int type, int angleIdx) const { return first_[type] + angleIdx; }
    const KindInfo& operator[](int id) const { return info_[id]; }
    const std::vector<double>& angles(int type) const { return angles_[type]; }
    // Kind ids of `type` under a rotation policy (geom::AnglePolicy), the policy's order.
    const std::vector<int>& policyKinds(int type, int policy) const { return policy_[type][policy]; }
    // Kind id with exactly this angle (within 1e-12 rad), or -1.
    int find(int type, double theta) const;

private:
    std::vector<KindInfo> info_;
    std::vector<int> first_;
    std::vector<std::vector<double>> angles_;
    std::vector<std::vector<std::vector<int>>> policy_;
};

struct Nfp {
    Paths64 loops;   // outer loops positive (CCW), kept holes negative; fill rule NonZero
    IBox box;
};

// Offsets of B relative to A at which the polygons overlap (ALGO §4): Union(edge quads of
// A (+) (-B), A - B[0], -B + A[0]) with NonZero, unioned again to split bow-ties, hole loops with
// |area| < kHoleDropArea dropped. A and B must be simple CCW polygons on the K grid.
// computeNfpFull does it in one Union (ALGO's formula verbatim; kept for tests). computeNfp
// builds the same set bottom-up (quads of two consecutive edges of A, then pairwise merges),
// 2.5-3.6x faster; intermediate rounding moves vertices by < 1 grid unit.
Nfp computeNfp(const Path64& A, const Path64& B);
Nfp computeNfpFull(const Path64& A, const Path64& B);

// Path64 of a ring in mm (rounded to the K grid).
Path64 toPath64(const geom::Ring&);

// Lazy, thread-safe NFP cache keyed by (fixed kind id, moving kind id). Entries are computed
// on first use by one thread; concurrent callers of the same entry wait for it.
class NfpCache {
public:
    explicit NfpCache(const Kinds&);
    ~NfpCache();
    NfpCache(const NfpCache&) = delete;
    NfpCache& operator=(const NfpCache&) = delete;

    const Nfp& nfp(int fixedKind, int movingKind);
    const Paths64& get(Kind fixed, Kind moving) { return nfp(kinds_.id(fixed), kinds_.id(moving)).loops; }
    const Kinds& kinds() const { return kinds_; }

    long computed() const { return computed_.load(); }
    double computeSeconds() const { return computeNs_.load() * 1e-9; }
    long long totalVertices() const { return vertices_.load(); }

private:
    using Row = std::vector<std::atomic<const Nfp*>>;
    // Slot marker: computation in progress (never dereferenced).
    static const Nfp* busy() { return reinterpret_cast<const Nfp*>(static_cast<uintptr_t>(1)); }
    const Kinds& kinds_;
    int n_;
    std::unique_ptr<std::atomic<Row*>[]> rows_;
    std::atomic<long> computed_{0};
    std::atomic<long long> computeNs_{0};
    std::atomic<long long> vertices_{0};
};

}  // namespace place
