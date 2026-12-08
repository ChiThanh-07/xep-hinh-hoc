// Uniform-grid broad phase over AABBs (docs/ALGO.md §5.1). Not thread-safe (query uses a
// mutable stamp array); give each thread its own Grid.
#pragma once

#include <vector>

#include "geom/vec.hpp"

namespace collide {

class Grid {
public:
    // Cells of size `cell` covering `area`. Boxes outside `area` are clamped to the border cells,
    // so they are still found (just less selectively).
    Grid(double cell, geom::AABB area);

    void insert(int id, geom::AABB box);   // id >= 0; re-inserting an id updates it
    void erase(int id);                    // no-op if absent
    void update(int id, geom::AABB box);
    // Clears `out`, then appends every stored id (once) whose box overlaps `box` (closed).
    void query(geom::AABB box, std::vector<int>& out) const;

    bool contains(int id) const { return id >= 0 && id < static_cast<int>(where_.size()) && where_[id].in; }
    double cell() const { return cell_; }

private:
    struct Range { int i0 = 0, j0 = 0, i1 = -1, j1 = -1; bool in = false; geom::AABB box{}; };
    void cellRange(const geom::AABB& b, int& i0, int& j0, int& i1, int& j1) const;

    double cell_, x0_, y0_;
    int nx_, ny_;
    std::vector<std::vector<int>> cells_;
    std::vector<Range> where_;
    mutable std::vector<unsigned> stamp_;
    mutable unsigned cur_ = 0;
};

}  // namespace collide
