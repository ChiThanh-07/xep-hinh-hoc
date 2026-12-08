// NFP bottom-left-fill on the joint item list of N sets in a strip [0, 3L] x [0, W]
// (docs/ALGO.md §4).
#pragma once

#include <cstdint>
#include <optional>
#include <vector>

#include "io/problem.hpp"
#include "place/deadline.hpp"
#include "place/nfp.hpp"
#include "validate/validate.hpp"

namespace place {

constexpr double kStripWidth = 120.0;   // S_w, mm
constexpr double kStripFactor = 3.0;    // container length Lmax = 3 L

struct Layout {
    std::vector<validate::Placement> items;
    double length = 0.0;                         // max over items of p.x + maxx_orig(theta)
    double usedLength() const { return length; }
};

// max over items of p.x + maxx_orig(theta) (0 for an empty layout).
double usedLength(const io::Problem&, const std::vector<validate::Placement>&);
// §6: for each type, its copies sorted by (x, y); copy k gets set k / q + 1. Requires a multiple
// of q copies per type and the same multiple for every type (true for every BLF layout).
void assignSets(const io::Problem&, std::vector<validate::Placement>&);

enum Order { kOrderArea = 0, kOrderLength = 1 };

struct BlfConfig {
    int policy = 0;          // geom::AnglePolicy
    int order = kOrderArea;  // Order
    bool critRight = true;   // true: minimise p.x + maxx_orig; false: p.x + minx_orig
    uint64_t seed = 0;       // 0: no order perturbation; else neighbouring swaps (p = 0.15)
};

struct BlfStats {
    long long placements = 0;   // committed placements
    long long regions = 0;      // Clipper region computations
    long long rejected = 0;     // region vertices rejected by the direct colShape test
    double seconds = 0.0;       // wall time inside blf()
    double clipSeconds = 0.0;   // of which in Clipper region differences
    long long regionVertices = 0, clipVertices = 0;   // summed over region computations
    double scratchSeconds = 0.0;                      // Clipper time of first-time (kind, strip) regions
    long long scratchRegions = 0;
    void add(const BlfStats& o) {
        placements += o.placements; regions += o.regions; rejected += o.rejected; seconds += o.seconds;
        clipSeconds += o.clipSeconds; regionVertices += o.regionVertices; clipVertices += o.clipVertices;
        scratchSeconds += o.scratchSeconds; scratchRegions += o.scratchRegions;
    }
};

// Item order for N sets (type ids), as the config dictates (deterministic).
std::vector<int> itemOrder(const io::Problem&, int N, const BlfConfig&);

// Place all pieces of N sets in [x0, 3L] x [0, W] (x0 bounds the pieces' leftmost points) after
// `fixed` (already placed, treated as obstacles, kept first and unchanged in the result). Returns
// nullopt when a piece does not fit in the strip or the deadline expires. Set ids are assigned
// over the whole result with assignSets().
std::optional<Layout> blf(const io::Problem&, NfpCache&, int N, const BlfConfig&, const Layout* fixed = nullptr,
                          double x0 = 0.0, Deadline dl = Deadline::never(), BlfStats* stats = nullptr);

}  // namespace place
