#include "opt/explore.hpp"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <limits>
#include <mutex>
#include <numeric>
#include <thread>

#include "place/blf.hpp"

namespace opt {

namespace {

using Clock = std::chrono::steady_clock;
constexpr double kProgressFrac = 0.0005;   // stall rule: an improvement of >= 0.05 % of the length

double since(Clock::time_point t0) { return std::chrono::duration<double>(Clock::now() - t0).count(); }

// Disruption (ALGO §5.6): swap the positions of two large items of different types whose rotated
// orig boxes are similar. Returns false when no such pair exists.
bool disrupt(State& s, Rng& rng) {
    const int n = s.size();
    if (n < 2) return false;
    const io::Problem& pr = s.problem();
    std::vector<int> idx(n);
    std::iota(idx.begin(), idx.end(), 0);
    std::stable_sort(idx.begin(), idx.end(), [&](int a, int b) {
        return pr.types[s.item(a).rs.type].area > pr.types[s.item(b).rs.type].area;
    });
    const int large = std::max(2, n / 4);
    const int a = idx[rng.below(large)];
    const geom::AABB& ba = s.item(a).rs.obox;
    int b = -1;
    double bestD = std::numeric_limits<double>::infinity();
    for (int k = 0; k < 16; ++k) {
        const int c = idx[rng.below(large)];
        if (s.item(c).rs.type == s.item(a).rs.type) continue;
        const geom::AABB& bc = s.item(c).rs.obox;
        const double d = std::fabs((ba.x1 - ba.x0) - (bc.x1 - bc.x0)) + std::fabs((ba.y1 - ba.y0) - (bc.y1 - bc.y0));
        if (d < bestD) { bestD = d; b = c; }
    }
    if (b < 0) return false;
    const geom::Vec2 pa = s.item(a).p, pb = s.item(b).p;
    s.move(a, s.item(a).rs, s.clampIfp(s.item(a).rs, pb));
    s.move(b, s.item(b).rs, s.clampIfp(s.item(b).rs, pa));
    return true;
}

}  // namespace

std::optional<std::vector<validate::Placement>> explore(State& s, const std::vector<validate::Placement>& start,
                                                         const Params& P, Rng& rng, Control& ctl,
                                                         const ExploreHooks& hooks, ExploreStats* st) {
    ExploreStats local;
    ExploreStats& S = st ? *st : local;
    const double L = s.problem().L;
    Searcher srch(s, P, rng);
    s.load(start, 3.0 * L);
    if (s.pairCount() > 0) {
        // Not expected for BLF layouts; make the start feasible inside the strip first.
        const SepResult r = srch.separate(P.nMaxExplore, ctl, &S.sep);
        if (r != SepResult::Feasible) return std::nullopt;
    }
    std::vector<Pose> bestFeas;
    s.poses(bestFeas);
    double lbest = s.usedLength();
    if (hooks.onFeasible) hooks.onFeasible(s, lbest);
    double r = P.r0;
    int fails = 0;
    int contFails = 0;        // failMode 1: consecutive failed separations at ltry from the kept infeasible state
    double lcont = 0.0;       // failMode 1: length of the kept infeasible state
    while (true) {
        if (lbest <= L) {
            s.restore(bestFeas);
            return s.placements();
        }
        if (ctl.stop()) return std::nullopt;
        if (hooks.adopt) {
            // share mode: switch to a clearly shorter feasible layout found by another worker
            std::vector<validate::Placement> lay;
            int pol = s.policy();
            double len = lbest;
            if (hooks.adopt(lay, pol, len) && len < lbest) {
                if (pol != s.policy()) s.setPolicy(pol);
                s.load(lay, 3.0 * L);
                if (s.pairCount() == 0) {
                    s.poses(bestFeas);
                    lbest = s.usedLength();
                    r = P.r0;
                    fails = 0;
                    contFails = 0;
                    ++S.adopted;
                    continue;
                }
                s.restore(bestFeas);   // not expected: keep our own layout
            }
        }
        double ltry;
        if (contFails > 0) {
            // failMode 1 (sparrow-style): keep the best infeasible state of the failed attempt at the
            // same length, disrupt it and separate again instead of falling back to bestFeas.
            ltry = lcont;
            ++S.disrupts;
            disrupt(s, rng);
        } else {
            ltry = std::max(L, lbest * (1.0 - r));
            s.restore(bestFeas);
            if (P.shrinkMode == 1) {
                s.setLc(lbest);
                s.shrinkAt(rng.uni(0.0, lbest), lbest - ltry);
            } else {
                s.setLc(ltry);
            }
        }
        const int nMax = ltry <= L ? P.nMaxFinal : P.nMaxExplore;
        const long long it0 = S.sep.iters, mv0 = S.sep.moves, ev0 = s.evals;
        const auto tc = Clock::now();
        const SepResult res = srch.separate(nMax, ctl, &S.sep);
        if (hooks.debug >= 0)
            std::fprintf(stderr, "dbg w%d sep ltry=%.1f (lbest %.1f r=%.4f cont=%d) -> %s in %.3f s, %lld iters, %lld moves, %lld evals, pairs=%lld z=%.4g\n",
                         hooks.debug, ltry, lbest, r, contFails,
                         res == SepResult::Feasible ? "OK" : res == SepResult::Stopped ? "stop" : "fail",
                         std::chrono::duration<double>(Clock::now() - tc).count(), S.sep.iters - it0, S.sep.moves - mv0,
                         s.evals - ev0, s.pairCount(), s.overlap());
        if (res == SepResult::Feasible) {
            s.poses(bestFeas);
            lbest = s.usedLength();
            r = std::min(P.rMax, 1.5 * r);
            fails = 0;
            contFails = 0;
            ++S.shrinkOk;
            if (hooks.onFeasible) hooks.onFeasible(s, lbest);
            continue;
        }
        if (res == SepResult::Stopped) {
            if (ctl.stop()) return std::nullopt;
            contFails = 0;   // preempted (share mode): adopt the better layout at the top of the loop
            continue;
        }
        ++S.shrinkFail;
        if (P.failMode == 1) {
            if (++contFails <= P.maxContFails) {
                lcont = ltry;
                continue;
            }
            contFails = 0;
            r = std::max(P.rMin, 0.5 * r);
            continue;
        }
        r = std::max(P.rMin, 0.5 * r);
        if (r <= P.rMin) ++fails;
        if (fails >= 3) {
            fails = 0;
            s.restore(bestFeas);
            s.setLc(lbest);
            ++S.disrupts;
            if (!disrupt(s, rng)) continue;
            const SepResult d = srch.separate(P.nMaxExplore, ctl, &S.sep);
            if (d == SepResult::Feasible) {
                s.poses(bestFeas);
                lbest = s.usedLength();
                ++S.disruptOk;
                if (hooks.onFeasible) hooks.onFeasible(s, lbest);
            } else if (d == SepResult::Stopped && ctl.stop()) {
                return std::nullopt;
            }
        }
    }
}

namespace {

struct Shared {
    std::mutex m;                                  // guards inc*, gains, progress, bestLen, publishing
    std::atomic<int> solvedN{0};
    std::atomic<bool> stop{false};
    std::atomic<long long> lastProgressNs{0};      // since t0
    std::vector<validate::Placement> inc;          // published layout of solvedN sets
    int incPolicy = 0;
    double bestLen = std::numeric_limits<double>::infinity();   // best feasible length for solvedN + 1
    int shareN = -1;                               // share mode: N of shareLay (the layout of bestLen)
    std::vector<validate::Placement> shareLay;
    int sharePolicy = 0;
    std::vector<std::pair<double, int>> gains;
    std::vector<double> progress;
    bool stalled = false;
    std::string error;
    // restartStall (study prototype, ALGO §14): epoch counter; every worker restarts when it changes
    std::atomic<int> epoch{0};
    std::atomic<long long> epochStartNs{0};
};

long long nsSince(Clock::time_point t0) {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now() - t0).count();
}

}  // namespace

ImproveResult improve(const io::Problem& pr, place::NfpCache& cache, const place::PortfolioResult& p1,
                      const ImproveConfig& cfg, const PublishFn& publish) {
    ImproveResult out;
    out.tStart = since(cfg.t0);
    out.n = p1.n;
    Shared sh;
    sh.solvedN = p1.n;
    sh.inc = p1.best.items;
    sh.incPolicy = p1.bestVariant >= 0 ? p1.variants[p1.bestVariant].cfg.policy : 0;
    sh.lastProgressNs = nsSince(cfg.t0);
    sh.progress.push_back(out.tStart);
    const int n0 = p1.n;
    const int T = std::max(1, cfg.threads);
    out.workers = T;
    if (pr.ubGap <= n0) {
        out.tEnd = since(cfg.t0);
        return out;
    }

    struct WorkerStats {
        long long evals = 0;
        ExploreStats ex;
        double seconds = 0.0;
    };
    std::vector<WorkerStats> ws(T);
    std::vector<int> ranked;   // variants with a phase-1 strip of n0 + 1 sets, by length (startSort)
    for (int v = 0; v < static_cast<int>(p1.variants.size()); ++v)
        if (p1.variants[v].res.strips.count(n0 + 1)) ranked.push_back(v);
    std::stable_sort(ranked.begin(), ranked.end(), [&](int a, int b) {
        return p1.variants[a].res.strips.at(n0 + 1).length < p1.variants[b].res.strips.at(n0 + 1).length;
    });

    auto stallCheck = [&]() {
        if (!(cfg.stall > 0.0)) return false;
        const long long now = nsSince(cfg.t0);
        if (static_cast<double>(now - sh.lastProgressNs.load()) * 1e-9 >= cfg.stall) {
            if (!sh.stop.exchange(true)) {
                std::lock_guard<std::mutex> lk(sh.m);
                sh.stalled = true;
            }
            return true;
        }
        return false;
    };

    // restartStall: true when this worker's epoch is over (another worker started a new one, or the
    // best length of N has not improved for restartStall s, and this call starts the new epoch).
    auto restartCheck = [&](int myEpoch, int N) {
        if (!(cfg.params.restartStall > 0.0)) return false;
        if (sh.epoch.load(std::memory_order_relaxed) != myEpoch) return true;
        const long long now = nsSince(cfg.t0);
        const long long ref = std::max(sh.lastProgressNs.load(), sh.epochStartNs.load());
        if (static_cast<double>(now - ref) * 1e-9 < cfg.params.restartStall) return false;
        int e = myEpoch;
        if (sh.epoch.compare_exchange_strong(e, myEpoch + 1)) {
            sh.epochStartNs = now;
            std::lock_guard<std::mutex> lk(sh.m);
            sh.bestLen = std::numeric_limits<double>::infinity();
            sh.shareN = -1;
            if (cfg.verbose)
                std::fprintf(stderr, "nest: phase2 restart epoch=%d N=%d at t=%.3f\n", myEpoch + 1, N, 1e-9 * now);
        }
        return true;
    };

    auto worker = [&](int k) {
        const auto tw = Clock::now();
        WorkerStats& W = ws[k];
        State st(pr, sh.incPolicy);
        long long itersLeft = cfg.iters;
        int lastN = -1, attempt = 0;   // a repeated N (validator rejection) gets a fresh seed
        try {
            while (!sh.stop.load() && !cfg.dl.expired()) {
                const int N = sh.solvedN.load() + 1;
                attempt = N == lastN ? attempt + 1 : 0;
                lastN = N;
                if (N > pr.ubGap) { sh.stop = true; break; }
                // start layout
                std::vector<validate::Placement> start;
                int policy = 0;
                int v = k % place::kNumVariants;
                bool fromStrip = false;
                const int myEpoch = sh.epoch.load();   // > 0 only with restartStall (study prototype)
                if (cfg.params.startSort && N == n0 + 1) {
                    // phase-1 strips of n0 + 1 sets, shortest first; worker k takes rank k (or k mod startTop)
                    const int m = static_cast<int>(ranked.size());
                    const int S = cfg.params.startTop > 0 ? std::min(m, cfg.params.startTop) : m;
                    if (S > 0 && (cfg.params.startTop > 0 || k < m)) v = ranked[k % S];
                    else v = -1;
                }
                if (myEpoch > 0) {
                    // restart: mode 0 takes the next unused phase-1 strips of n0 + 1 (by length), else appends
                    const int idx = myEpoch * T + k;
                    v = (cfg.params.restartMode == 0 && idx < static_cast<int>(ranked.size())) ? ranked[idx] : -1;
                    if (cfg.params.restartMode == 1) {
                        place::BlfConfig bc = place::variantConfig((k + myEpoch * T) % place::kNumVariants, cfg.seed);
                        bc.seed = mixSeed(cfg.seed, static_cast<uint64_t>(k) + 7919ULL * myEpoch, static_cast<uint64_t>(N));
                        std::optional<place::Layout> G = place::blf(pr, cache, N, bc, nullptr, 0.0, cfg.dl);
                        if (!G) break;   // deadline
                        start = std::move(G->items);
                        policy = bc.policy;
                        fromStrip = true;
                    }
                }
                if (cfg.params.appendStart > 0 && k >= T - cfg.params.appendStart) v = -1;   // study: append instead
                if (!fromStrip && N == n0 + 1 && v >= 0 && v < static_cast<int>(p1.variants.size())) {
                    const auto& strips = p1.variants[v].res.strips;
                    auto it = strips.find(N);
                    if (it != strips.end()) {
                        start = it->second.items;
                        policy = p1.variants[v].cfg.policy;
                        fromStrip = true;
                    }
                }
                if (!fromStrip) {
                    place::Layout F;
                    {
                        std::lock_guard<std::mutex> lk(sh.m);
                        if (sh.solvedN.load() + 1 != N) continue;
                        F.items = sh.inc;
                        policy = sh.incPolicy;
                    }
                    F.length = place::usedLength(pr, F.items);
                    place::BlfConfig bc = place::variantConfig((k + myEpoch * T) % place::kNumVariants, cfg.seed);
                    bc.policy = policy;
                    bc.seed = k == 0 && myEpoch == 0
                                  ? 0
                                  : mixSeed(cfg.seed, static_cast<uint64_t>(k) + 7919ULL * myEpoch, static_cast<uint64_t>(N));
                    const double x0 = cfg.params.appendBack < 0 ? (F.items.empty() ? 0.0 : F.length + 1.002)
                                                                : std::max(0.0, F.length - cfg.params.appendBack);
                    std::optional<place::Layout> G = place::blf(pr, cache, 1, bc, &F, x0, cfg.dl);
                    if (!G) break;   // deadline (a single set always fits in the 3L strip)
                    start = std::move(G->items);
                }
                if (st.policy() != policy) st.setPolicy(policy);
                Rng rng(mixSeed(cfg.seed, static_cast<uint64_t>(k), static_cast<uint64_t>(N) + 1000003ULL * attempt));
                Control ctl;
                ctl.dl = cfg.dl;
                ctl.iters = cfg.iters > 0 ? &itersLeft : nullptr;
                ctl.abort = [&]() {
                    return sh.stop.load(std::memory_order_relaxed) || sh.solvedN.load() >= N || stallCheck() ||
                           restartCheck(myEpoch, N);
                };
                ExploreHooks hooks;
                hooks.debug = std::getenv("NEST_DEBUG") ? k : -1;
                double myBest = std::numeric_limits<double>::infinity();   // this worker's best length for N
                hooks.onFeasible = [&](const State& cur, double len) {
                    myBest = std::min(myBest, len);
                    std::lock_guard<std::mutex> lk(sh.m);
                    if (sh.solvedN.load() + 1 != N || sh.epoch.load() != myEpoch) return;
                    if (len < sh.bestLen && cfg.params.shareTol > 0) {
                        sh.shareN = N;
                        sh.shareLay = cur.placements();
                        sh.sharePolicy = cur.policy();
                    }
                    if (len < sh.bestLen * (1.0 - kProgressFrac)) {
                        sh.bestLen = len;
                        sh.lastProgressNs = nsSince(cfg.t0);
                        sh.progress.push_back(since(cfg.t0));
                        if (cfg.verbose)
                            std::fprintf(stderr, "nest: phase2 N=%d len=%.1f (worker %d) t=%.3f\n", N, len, k,
                                         sh.progress.back());
                    } else if (len < sh.bestLen) {
                        sh.bestLen = len;
                    }
                };
                if (cfg.params.shareTol > 0)
                    ctl.preempt = [&]() {
                        std::lock_guard<std::mutex> lk(sh.m);
                        return sh.shareN == N && sh.bestLen < myBest * (1.0 - cfg.params.shareTol);
                    };
                if (cfg.params.shareTol > 0)
                    hooks.adopt = [&](std::vector<validate::Placement>& lay, int& pol, double& len) {
                        std::lock_guard<std::mutex> lk(sh.m);
                        if (sh.shareN != N || sh.epoch.load() != myEpoch ||
                            !(sh.bestLen < len * (1.0 - cfg.params.shareTol)))
                            return false;
                        lay = sh.shareLay;
                        pol = sh.sharePolicy;
                        len = sh.bestLen;
                        myBest = len;
                        return true;
                    };
                std::optional<std::vector<validate::Placement>> lay = explore(st, start, cfg.params, rng, ctl, hooks, &W.ex);
                W.evals = st.evals;
                if (!lay) {
                    if (cfg.iters > 0 && itersLeft <= 0) break;
                    continue;   // aborted: another worker solved N, or time is up (loop condition)
                }
                std::lock_guard<std::mutex> lk(sh.m);
                if (sh.solvedN.load() >= N) continue;
                if (publish(*lay, N)) {
                    sh.inc = *lay;
                    sh.incPolicy = st.policy();
                    sh.solvedN = N;
                    sh.bestLen = std::numeric_limits<double>::infinity();
                    const double t = since(cfg.t0);
                    sh.gains.push_back({t, N});
                    sh.progress.push_back(t);
                    sh.lastProgressNs = nsSince(cfg.t0);
                    if (cfg.verbose)
                        std::fprintf(stderr, "nest: phase2 N=%d by worker %d (policy %d, %s) at t=%.3f s\n", N, k,
                                     st.policy(), fromStrip ? "strip" : "append", t);
                    if (N >= pr.ubGap) sh.stop = true;
                } else {
                    std::fprintf(stderr, "nest: phase2 N=%d from worker %d was rejected by the validator\n", N, k);
                }
            }
        } catch (const std::exception& e) {
            std::lock_guard<std::mutex> lk(sh.m);
            if (sh.error.empty()) sh.error = e.what();
        } catch (...) {
            std::lock_guard<std::mutex> lk(sh.m);
            if (sh.error.empty()) sh.error = "unknown exception";
        }
        W.evals = st.evals;
        W.seconds = std::chrono::duration<double>(Clock::now() - tw).count();
    };

    if (T == 1) {
        worker(0);
    } else {
        std::vector<std::thread> pool;
        for (int k = 0; k < T; ++k) pool.emplace_back(worker, k);
        for (auto& th : pool) th.join();
    }
    out.tEnd = since(cfg.t0);
    out.n = sh.solvedN.load();
    for (const WorkerStats& w : ws) {
        out.evals += w.evals;
        out.iters += w.ex.sep.iters;
        out.moves += w.ex.sep.moves;
        out.sepCalls += w.ex.sep.calls;
        out.sepFeasible += w.ex.sep.feasible;
        out.disrupts += w.ex.disrupts;
        out.workerSeconds += w.seconds;
    }
    out.gains = sh.gains;
    out.progress = sh.progress;
    out.stalled = sh.stalled;
    out.error = sh.error;
    return out;
}

}  // namespace opt
