#include "opt/state.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

#include "geom/polygon.hpp"

namespace opt {

namespace {
constexpr double kIfpMargin = 1e-7;   // ALGO §2: IFP shrunk by 1e-7 mm on every side
}

bool setParam(Params& P, const std::string& kv) {
    const size_t eq = kv.find('=');
    if (eq == std::string::npos) return false;
    const std::string k = kv.substr(0, eq), v = kv.substr(eq + 1);
    double x;
    try {
        size_t used = 0;
        x = std::stod(v, &used);
        if (used != v.size()) return false;
    } catch (const std::exception&) {
        return false;
    }
    int* ints[] = {&P.nDiv, &P.nFoc, &P.nRefine, &P.cdMaxEval, &P.kMax, &P.nMaxExplore, &P.nMaxFinal, &P.shrinkMode, &P.failMode, &P.maxContFails, &P.startSort, &P.startTop, &P.maxSepIters, &P.restartMode, &P.appendStart};
    const char* inames[] = {"nDiv", "nFoc", "nRefine", "cdMaxEval", "kMax", "nMaxExplore", "nMaxFinal", "shrinkMode", "failMode", "maxContFails", "startSort", "startTop", "maxSepIters", "restartMode", "appendStart"};
    for (size_t i = 0; i < sizeof ints / sizeof ints[0]; ++i)
        if (k == inames[i]) { *ints[i] = static_cast<int>(x); return true; }
    double* dbl[] = {&P.mU, &P.mL, &P.mD, &P.eps, &P.r0, &P.rMin, &P.rMax, &P.focusFrac, &P.cdStep0, &P.cdMinStep, &P.appendBack, &P.shareTol, &P.impFrac, &P.restartStall};
    const char* dnames[] = {"mU", "mL", "mD", "eps", "r0", "rMin", "rMax", "focusFrac", "cdStep0", "cdMinStep", "appendBack", "shareTol", "impFrac", "restartStall"};
    for (size_t i = 0; i < sizeof dbl / sizeof dbl[0]; ++i)
        if (k == dnames[i]) { *dbl[i] = x; return true; }
    if (k == "freeRot") { P.freeRot = x != 0; return true; }
    return false;
}

uint64_t mixSeed(uint64_t a, uint64_t b, uint64_t c) {
    Rng r(a * 0x100000001B3ULL ^ 0x5DEECE66DULL);
    uint64_t h = r.next();
    r.s ^= b * 0x9E3779B97F4A7C15ULL;
    h ^= r.next();
    r.s ^= c * 0xC2B2AE3D27D4EB4FULL;
    h ^= r.next();
    return h ? h : 1;
}

void makeRot(const io::Problem& pr, int type, double theta, RotShape& out) {
    const io::PieceType& T = pr.types[type];
    out.type = type;
    out.theta = theta;
    out.local = collide::placed(T.col, theta, {0, 0});
    if (T.isCircle) {
        out.obox = {-T.radius, -T.radius, T.radius, T.radius};
    } else {
        const double c = std::cos(theta), s = std::sin(theta);
        geom::AABB b{1e300, 1e300, -1e300, -1e300};
        for (const geom::Vec2& v : T.orig) {
            const geom::Vec2 q = geom::rotate(v, c, s);
            b.x0 = std::fmin(b.x0, q.x);
            b.y0 = std::fmin(b.y0, q.y);
            b.x1 = std::fmax(b.x1, q.x);
            b.y1 = std::fmax(b.y1, q.y);
        }
        out.obox = b;
    }
}

State::State(const io::Problem& pr, int policy) : pr_(pr) {
    std::vector<double> d;
    for (const auto& t : pr.types) d.push_back(t.col.diam);
    std::sort(d.begin(), d.end());
    const double med = d.empty() ? 80.0 : d[d.size() / 2];
    cell_ = std::fmax(40.0, 0.5 * med);
    setPolicy(policy);
}

void State::setPolicy(int policy) {
    policy_ = policy;
    table_.assign(pr_.types.size(), {});
    for (size_t t = 0; t < pr_.types.size(); ++t) {
        const std::vector<double>& A = pr_.types[t].angles[policy];
        table_[t].resize(A.size());
        for (size_t k = 0; k < A.size(); ++k) makeRot(pr_, static_cast<int>(t), A[k], table_[t][k]);
        if (A.empty()) {   // cannot happen (policyAngles is never empty); keep theta = 0 usable
            table_[t].resize(1);
            makeRot(pr_, static_cast<int>(t), 0.0, table_[t][0]);
        }
    }
}

const RotShape& State::rot(int type, double theta, RotShape& tmp) const {
    for (const RotShape& r : table_[type])
        if (r.theta == theta) return r;
    makeRot(pr_, type, theta, tmp);
    return tmp;
}

void State::translateInto(collide::Shape& dst, const collide::Shape& local, geom::Vec2 p) const {
    const size_t n = local.ring.size();
    dst.ring.resize(n);
    for (size_t k = 0; k < n; ++k) dst.ring[k] = {local.ring[k].x + p.x, local.ring[k].y + p.y};
    dst.box = {local.box.x0 + p.x, local.box.y0 + p.y, local.box.x1 + p.x, local.box.y1 + p.y};
    const size_t m = local.poles.size();
    dst.poles.resize(m);
    for (size_t k = 0; k < m; ++k) dst.poles[k] = {{local.poles[k].c.x + p.x, local.poles[k].c.y + p.y}, local.poles[k].r};
    dst.diam = local.diam;
    dst.lam = local.lam;
}

void State::load(const std::vector<validate::Placement>& pls, double Lc) {
    Lc_ = Lc;
    const int n = static_cast<int>(pls.size());
    items_.assign(n, Item{});
    grid_ = std::make_unique<collide::Grid>(cell_, geom::AABB{0, 0, 3.0 * pr_.L, pr_.W});
    coll_.assign(n, {});
    w_.assign(n, {});
    wDense_.assign(n, 1.0);
    pairs_ = 0;
    RotShape tmp;
    for (int i = 0; i < n; ++i) {
        Item& it = items_[i];
        it.rs = rot(pls[i].type, pls[i].theta, tmp);
        it.p = pls[i].p;
        translateInto(it.world, it.rs.local, it.p);
        grid_->insert(i, it.world.box);
    }
    for (int i = 0; i < n; ++i) {
        grid_->query(items_[i].world.box, near_);
        std::sort(near_.begin(), near_.end());
        for (int j : near_) {
            if (j <= i) continue;
            if (!collide::collide(items_[i].world, items_[j].world)) continue;
            const double o = collide::overlapProxy(items_[i].world, items_[j].world);
            coll_[i].push_back({j, o});
            coll_[j].push_back({i, o});
            ++pairs_;
        }
    }
}

bool State::ifp(const RotShape& rs, geom::AABB& out) const {
    out = {-rs.obox.x0 + kIfpMargin, -rs.obox.y0 + kIfpMargin, Lc_ - rs.obox.x1 - kIfpMargin,
           pr_.W - rs.obox.y1 - kIfpMargin};
    return out.x0 <= out.x1 && out.y0 <= out.y1;
}

geom::Vec2 State::clampIfp(const RotShape& rs, geom::Vec2 p) const {
    geom::AABB b;
    if (!ifp(rs, b)) return p;
    return {std::fmin(std::fmax(p.x, b.x0), b.x1), std::fmin(std::fmax(p.y, b.y0), b.y1)};
}

void State::setLc(double Lc) {
    Lc_ = Lc;
    for (int i = 0; i < size(); ++i) {
        const geom::Vec2 q = clampIfp(items_[i].rs, items_[i].p);
        if (q != items_[i].p) move(i, items_[i].rs, q);
    }
}

void State::shrinkAt(double xSplit, double delta) {
    Lc_ -= delta;
    for (int i = 0; i < size(); ++i) {
        geom::Vec2 q = items_[i].p;
        if (q.x > xSplit) q.x -= delta;
        q = clampIfp(items_[i].rs, q);
        if (q != items_[i].p) move(i, items_[i].rs, q);
    }
}

void State::beginMove(int i) {
    for (const WPair& e : w_[i]) wDense_[e.j] = e.w;
}

void State::endMove(int i) {
    for (const WPair& e : w_[i]) wDense_[e.j] = 1.0;
}

double State::eval(int i, const RotShape& rs, geom::Vec2 p, double ub) {
    ++evals;
    translateInto(cand_, rs.local, p);
    grid_->query(cand_.box, near_);
    double sum = 0.0;
    for (int j : near_) {
        if (j == i) continue;
        const collide::Shape& o = items_[j].world;
        if (!collide::collide(cand_, o)) continue;
        sum += wDense_[j] * collide::overlapProxy(cand_, o);
        if (sum >= ub) return sum;
    }
    return sum;
}

void State::dropPairs(int i) {
    for (const Pair& e : coll_[i]) {
        std::vector<Pair>& v = coll_[e.j];
        for (size_t k = 0; k < v.size(); ++k)
            if (v[k].j == i) { v[k] = v.back(); v.pop_back(); break; }
        --pairs_;
    }
    coll_[i].clear();
}

void State::addPairs(int i) {
    const Item& it = items_[i];
    grid_->query(it.world.box, near_);
    for (int j : near_) {
        if (j == i) continue;
        if (!collide::collide(it.world, items_[j].world)) continue;
        const double o = collide::overlapProxy(it.world, items_[j].world);
        coll_[i].push_back({j, o});
        coll_[j].push_back({i, o});
        ++pairs_;
    }
}

void State::move(int i, const RotShape& rs, geom::Vec2 p) {
    Item& it = items_[i];
    if (&rs != &it.rs) it.rs = rs;
    it.p = p;
    translateInto(it.world, it.rs.local, p);
    grid_->update(i, it.world.box);
    dropPairs(i);
    addPairs(i);
}

void State::collidingItems(std::vector<int>& out) const {
    out.clear();
    for (int i = 0; i < size(); ++i)
        if (!coll_[i].empty()) out.push_back(i);
}

double State::overlap() const {
    double z = 0.0;
    for (int i = 0; i < size(); ++i)
        for (const Pair& e : coll_[i])
            if (e.j > i) z += e.o;
    return z;
}

double State::maxPairOverlap() const {
    double m = 0.0;
    for (int i = 0; i < size(); ++i)
        for (const Pair& e : coll_[i]) m = std::fmax(m, e.o);
    return m;
}

void State::clearWeights() {
    for (auto& v : w_) v.clear();
    std::fill(wDense_.begin(), wDense_.end(), 1.0);
}

double* State::wfind(int i, int j) {
    for (WPair& e : w_[i])
        if (e.j == j) return &e.w;
    return nullptr;
}

double State::weight(int i, int j) const {
    for (const WPair& e : w_[i])
        if (e.j == j) return e.w;
    return 1.0;
}

void State::updateWeights(double mL, double mU, double mD) {
    const double emax = maxPairOverlap();
    // decay stored weights of pairs that do not collide now (each pair once, from its lower index)
    for (int i = 0; i < size(); ++i) {
        for (WPair& e : w_[i]) {
            if (e.j < i) continue;
            bool hit = false;
            for (const Pair& c : coll_[i])
                if (c.j == e.j) { hit = true; break; }
            if (hit) continue;
            e.w = std::fmax(1.0, mD * e.w);
            if (double* o = wfind(e.j, i)) *o = e.w;
        }
    }
    // grow the weights of colliding pairs
    if (emax > 0.0) {
        for (int i = 0; i < size(); ++i)
            for (const Pair& c : coll_[i]) {
                if (c.j < i) continue;
                double* a = wfind(i, c.j);
                const double w0 = a ? *a : 1.0;
                const double w1 = std::fmax(1.0, w0 * (mL + (mU - mL) * c.o / emax));
                if (a) *a = w1; else w_[i].push_back({c.j, w1});
                if (double* b = wfind(c.j, i)) *b = w1; else w_[c.j].push_back({i, w1});
            }
    }
    // drop weights back at 1
    for (auto& v : w_)
        v.erase(std::remove_if(v.begin(), v.end(), [](const WPair& e) { return e.w <= 1.0; }), v.end());
}

void State::poses(std::vector<Pose>& out) const {
    out.resize(items_.size());
    for (size_t i = 0; i < items_.size(); ++i) out[i] = {items_[i].rs.theta, items_[i].p};
}

void State::restore(const std::vector<Pose>& ps) {
    RotShape tmp;
    for (int i = 0; i < size(); ++i) {
        const Item& it = items_[i];
        if (it.rs.theta == ps[i].theta && it.p == ps[i].p) continue;
        if (it.rs.theta == ps[i].theta) move(i, it.rs, ps[i].p);
        else move(i, rot(it.rs.type, ps[i].theta, tmp), ps[i].p);
    }
}

double State::usedLength() const {
    double l = 0.0;
    for (const Item& it : items_) l = std::fmax(l, it.p.x + it.rs.obox.x1);
    return l;
}

std::vector<validate::Placement> State::placements() const {
    std::vector<validate::Placement> out(items_.size());
    for (size_t i = 0; i < items_.size(); ++i) out[i] = {items_[i].rs.type, items_[i].rs.theta, items_[i].p, 0};
    return out;
}

}  // namespace opt
