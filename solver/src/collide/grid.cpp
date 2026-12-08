#include "collide/grid.hpp"

#include <algorithm>
#include <cmath>

namespace collide {

namespace {
constexpr long long kMaxCells = 1 << 22;

int clampIndex(double v, double origin, double cell, int n) {
    const double t = std::floor((v - origin) / cell);
    if (!(t >= 0.0)) return 0;              // also NaN -> 0
    if (t >= n - 1) return n - 1;
    return static_cast<int>(t);
}
}  // namespace

Grid::Grid(double cell, geom::AABB area) {
    const double w = std::fmax(area.x1 - area.x0, 1e-9), h = std::fmax(area.y1 - area.y0, 1e-9);
    cell_ = (cell > 0.0 && std::isfinite(cell)) ? cell : std::fmax(w, h);
    while (std::ceil(w / cell_) * std::ceil(h / cell_) > static_cast<double>(kMaxCells)) cell_ *= 2.0;
    x0_ = area.x0;
    y0_ = area.y0;
    nx_ = std::max(1, static_cast<int>(std::ceil(w / cell_)));
    ny_ = std::max(1, static_cast<int>(std::ceil(h / cell_)));
    cells_.assign(static_cast<size_t>(nx_) * ny_, {});
}

void Grid::cellRange(const geom::AABB& b, int& i0, int& j0, int& i1, int& j1) const {
    i0 = clampIndex(b.x0, x0_, cell_, nx_);
    i1 = clampIndex(b.x1, x0_, cell_, nx_);
    j0 = clampIndex(b.y0, y0_, cell_, ny_);
    j1 = clampIndex(b.y1, y0_, cell_, ny_);
    if (i1 < i0) std::swap(i0, i1);
    if (j1 < j0) std::swap(j0, j1);
}

void Grid::insert(int id, geom::AABB box) {
    if (id < 0) return;
    if (contains(id)) erase(id);
    if (id >= static_cast<int>(where_.size())) where_.resize(id + 1);
    Range& r = where_[id];
    cellRange(box, r.i0, r.j0, r.i1, r.j1);
    r.in = true;
    r.box = box;
    for (int j = r.j0; j <= r.j1; ++j)
        for (int i = r.i0; i <= r.i1; ++i) cells_[static_cast<size_t>(j) * nx_ + i].push_back(id);
}

void Grid::erase(int id) {
    if (!contains(id)) return;
    Range& r = where_[id];
    for (int j = r.j0; j <= r.j1; ++j)
        for (int i = r.i0; i <= r.i1; ++i) {
            std::vector<int>& c = cells_[static_cast<size_t>(j) * nx_ + i];
            auto it = std::find(c.begin(), c.end(), id);
            if (it != c.end()) { *it = c.back(); c.pop_back(); }
        }
    r.in = false;
}

void Grid::update(int id, geom::AABB box) { insert(id, box); }

void Grid::query(geom::AABB box, std::vector<int>& out) const {
    out.clear();
    if (stamp_.size() < where_.size()) stamp_.resize(where_.size(), 0);
    if (++cur_ == 0) {                      // wrapped: reset stamps
        std::fill(stamp_.begin(), stamp_.end(), 0);
        cur_ = 1;
    }
    int i0, j0, i1, j1;
    cellRange(box, i0, j0, i1, j1);
    for (int j = j0; j <= j1; ++j)
        for (int i = i0; i <= i1; ++i)
            for (int id : cells_[static_cast<size_t>(j) * nx_ + i]) {
                if (stamp_[id] == cur_) continue;
                stamp_[id] = cur_;
                if (geom::overlaps(where_[id].box, box)) out.push_back(id);
            }
}

}  // namespace collide
