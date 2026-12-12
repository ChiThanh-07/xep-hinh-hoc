// nest <input.json> <output.json> [--time S=100] [--seed K=1] [--threads T=hw] [--phase1-only]
//      [--iters N] [--free-rot 0|1] [--stall S=0]
// nest --validate <input.json> <layout.json>
//
// Solve mode (docs/ALGO.md §3, §4, §5, §6): writes the empty layout at once, then runs phase 1
// (NFP bottom-left-fill portfolio), validates the best layout with validate::check (dropping
// violating sets on failure, logged as VALIDATOR BUG) and replaces the output file atomically
// (temp file + rename). Phase 2 (strip-shrink + GLS workers, skipped with --phase1-only) then
// raises n one set at a time; every N it finds is validated (no repair) before it replaces the
// file. A watchdog thread exits at --time minus a small margin, leaving the last validated layout
// on disk. --iters N caps the GLS iterations per worker (with --threads 1 the run is
// bit-reproducible); --free-rot 1 adds continuous rotation steps to the coordinate descent;
// --stall S stops phase 2 when the best strip length has not improved by >= 0.05 % for S s.
// The last stderr line is `n=.. ub=.. ub_gap=.. util=.. n0=.. variant=.. time=..` followed by the
// phase-2 keys (n1, p2_*, t_first_gain, stallS / stallS_n = when a stall of S s would have
// stopped the run and the n it would have kept).
//
// Validate mode parses a layout, runs validate::check and prints a JSON report to stdout; exit 0
// valid, 1 invalid, 2 unreadable input.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <mutex>
#include <set>
#include <string>
#include <thread>

#include <nlohmann/json.hpp>

#include "io/layout.hpp"
#include "opt/explore.hpp"
#include "io/problem.hpp"
#include "place/blf.hpp"
#include "place/deadline.hpp"
#include "place/nfp.hpp"
#include "place/portfolio.hpp"
#include "validate/validate.hpp"

using json = nlohmann::json;
using Clock = std::chrono::steady_clock;

namespace {

[[noreturn]] void fail(const std::string& msg) {
    std::cerr << "nest: error: " << msg << "\n";
    std::exit(2);
}

void usage() {
    std::cerr << "usage: nest <input.json> <output.json> [--time S] [--seed K] [--threads T] [--phase1-only]\n"
                 "                 [--iters N] [--free-rot 0|1] [--stall S] [--variants V]\n"
                 "       nest --validate <input.json> <layout.json>\n";
    std::exit(1);
}

int runValidate(const std::string& inPath, const std::string& layoutPath) {
    io::Problem pr;
    io::LayoutRead lr;
    try {
        pr = io::readProblem(inPath, /*buildShapes=*/false);
        lr = io::parseLayout(pr, io::readFile(layoutPath));
    } catch (const io::InputError& e) {
        fail(e.what());
    }
    // The checker rejects inputs with non-string ids or pieces carrying both vertices and radius;
    // the solver accepts them, the validator reports them like the checker does.
    try {
        const json doc = json::parse(io::readFile(inPath));
        for (const json& p : doc["pieces"]) {
            if (!p["id"].is_string()) lr.errors.push_back("input piece id " + p["id"].dump() + " is not a string");
            if (p.contains("vertices") && p.contains("radius"))
                lr.errors.push_back("input piece " + p["id"].dump() + " has both vertices and radius");
        }
    } catch (const std::exception& e) {
        lr.errors.push_back(std::string("input re-check failed: ") + e.what());
    }
    const validate::Report rep = validate::check(pr, lr.placements);
    const bool valid = lr.errors.empty() && rep.ok;
    json out;
    out["valid"] = valid;
    out["n"] = valid ? rep.sets : 0;
    out["placements"] = lr.placements.size();
    out["min_gap"] = std::isfinite(rep.minGap) ? json(rep.minGap) : json(nullptr);
    out["max_rigid_dev"] = lr.maxRigidDev;
    out["errors"] = lr.errors;
    out["num_violations"] = rep.v.size();
    json vs = json::array();
    for (size_t k = 0; k < rep.v.size() && k < 100; ++k) {
        const validate::Violation& v = rep.v[k];
        vs.push_back({{"what", v.what}, {"a", v.a}, {"b", v.b}, {"dist", v.dist}});
    }
    out["violations"] = vs;
    std::cout << out.dump(2) << "\n";
    return valid ? 0 : 1;
}

// The output file and the summary of the layout it holds. Every write goes to <path>.tmp and is
// renamed over <path>, under the mutex, so the file always holds a complete validated layout.
struct Output {
    std::mutex m;
    std::string path;
    Clock::time_point t0;
    // summary of the layout on disk
    int n = 0, n0 = 0, variant = -1;
    long long ub = 0, ubGap = 0;
    std::string extra;   // phase-2 keys appended to the final summary line
    double setArea = 0, L = 0, W = 0;

    void writeLocked(const std::string& text) {
        const std::string tmp = path + ".tmp";
        {
            std::ofstream f(tmp, std::ios::binary | std::ios::trunc);
            if (!f) throw io::InputError("cannot open output " + tmp);
            f << text;
            f.close();
            if (!f) throw io::InputError("write failed: " + tmp);
        }
        std::error_code ec;
        std::filesystem::rename(tmp, path, ec);
        if (ec) {   // fall back to a direct write
            std::ofstream f(path, std::ios::binary | std::ios::trunc);
            if (!f) throw io::InputError("cannot open output " + path);
            f << text;
            std::filesystem::remove(tmp, ec);
        }
    }

    void summaryLocked(const char* extra) const {
        const double el = std::chrono::duration<double>(Clock::now() - t0).count();
        const double util = (L > 0 && W > 0) ? n * setArea / (L * W) : 0.0;
        std::fprintf(stderr, "n=%d ub=%lld ub_gap=%lld util=%.4f n0=%d variant=%d time=%.3f%s\n", n, ub, ubGap, util,
                     n0, variant, el, extra);
        std::fflush(stderr);
    }
};

int distinctSets(const std::vector<validate::Placement>& v) {
    std::set<int> s;
    for (const auto& p : v) s.insert(p.setId);
    return static_cast<int>(s.size());
}

// Validate, repair if needed (loudly), and write when it beats what is on disk.
void publish(Output& out, const io::Problem& pr, std::vector<validate::Placement> items, int n0, int variant) {
    place::assignSets(pr, items);
    validate::Report rep = validate::check(pr, items);
    if (!rep.ok) {
        std::fprintf(stderr, "nest: VALIDATOR BUG: layout with %d sets (%zu pieces) has %zu violations\n",
                     distinctSets(items), items.size(), rep.v.size());
        for (size_t k = 0; k < rep.v.size() && k < 20; ++k) {
            const validate::Violation& v = rep.v[k];
            std::fprintf(stderr, "nest: VALIDATOR BUG:   %s a=%d b=%d dist=%.9f\n", v.what.c_str(), v.a, v.b, v.dist);
        }
        items = validate::dropViolatingSets(pr, std::move(items));
        place::assignSets(pr, items);
        rep = validate::check(pr, items);
        if (!rep.ok) {
            std::fprintf(stderr, "nest: VALIDATOR BUG: repair failed, keeping the previous layout\n");
            return;
        }
    }
    const int n = items.empty() ? 0 : rep.sets;
    std::lock_guard<std::mutex> lk(out.m);
    if (n <= out.n) return;   // the empty layout is already on disk
    out.writeLocked(io::layoutJson(pr, items));
    out.n = n;
    out.n0 = n0;
    out.variant = variant;
}

// Phase 2: a layout of exactly N sets replaces the file only if validate::check passes as is
// (no repair: a violation is a bug, logged, and the incumbent stays) and N beats the file.
bool publishStrict(Output& out, const io::Problem& pr, std::vector<validate::Placement> items, int N) {
    place::assignSets(pr, items);
    const validate::Report rep = validate::check(pr, items);
    if (!rep.ok || rep.sets != N) {
        std::fprintf(stderr, "nest: VALIDATOR BUG: phase-2 layout of %d sets rejected (%zu violations, %d sets)\n", N,
                     rep.v.size(), rep.sets);
        for (size_t k = 0; k < rep.v.size() && k < 20; ++k) {
            const validate::Violation& v = rep.v[k];
            std::fprintf(stderr, "nest: VALIDATOR BUG:   %s a=%d b=%d dist=%.9f\n", v.what.c_str(), v.a, v.b, v.dist);
        }
        return false;
    }
    std::lock_guard<std::mutex> lk(out.m);
    if (N <= out.n) return false;
    out.writeLocked(io::layoutJson(pr, items));
    out.n = N;
    return true;
}

// When a stall rule of S seconds would have fired (seconds since start, -1: never) and the n on
// disk at that moment, from the phase-2 progress events.
std::pair<double, int> stallFire(const opt::ImproveResult& r, int n0, double S) {
    std::vector<double> ev = r.progress;
    std::sort(ev.begin(), ev.end());
    double fire = -1.0;
    for (size_t k = 0; k < ev.size(); ++k) {
        const double next = k + 1 < ev.size() ? ev[k + 1] : r.tEnd;
        if (next - ev[k] >= S) { fire = ev[k] + S; break; }
    }
    int n = n0;
    for (const auto& g : r.gains)
        if (fire < 0 || g.first <= fire) n = std::max(n, g.second);
    return {fire, n};
}

}  // namespace

int main(int argc, char** argv) {
    const Clock::time_point t0 = Clock::now();
    std::string inPath, outPath;
    double timeLimit = 100.0;
    long long seed = 1;
    int threads = 0;
    long long iters = 0;
    int freeRot = 0;
    double stall = 0.0;
    int variants = place::kNumVariants;
    bool validateMode = false, phase1Only = false;
    opt::Params p2params;
    for (int i = 1; i < argc; ++i) {
        std::string a = argv[i];
        auto next = [&]() -> std::string {
            if (i + 1 >= argc) fail("missing value for " + a);
            return argv[++i];
        };
        try {
            if (a == "--time") timeLimit = std::stod(next());
            else if (a == "--seed") seed = std::stoll(next());
            else if (a == "--threads") threads = std::stoi(next());
            else if (a == "--iters") iters = std::stoll(next());
            else if (a == "--free-rot") freeRot = std::stoi(next());
            else if (a == "--stall") stall = std::stod(next());
            else if (a == "--variants") variants = std::stoi(next());   // study (ALGO §14): phase-1 portfolio size
            else if (a == "--param") {   // tuning: opt::Params field, e.g. --param nMaxExplore=50
                const std::string kv = next();
                if (!opt::setParam(p2params, kv)) fail("bad --param " + kv);
            }
            else if (a == "--phase1-only") phase1Only = true;
            else if (a == "--validate") validateMode = true;
            else if (!a.empty() && a[0] == '-') fail("unknown option " + a);
            else if (inPath.empty()) inPath = a;
            else if (outPath.empty()) outPath = a;
            else usage();
        } catch (const std::logic_error&) {
            fail("bad numeric value for " + a);
        }
    }
    if (inPath.empty() || outPath.empty()) usage();
    if (validateMode) return runValidate(inPath, outPath);
    if (!(timeLimit > 0)) fail("--time must be positive");
    if (threads <= 0) threads = static_cast<int>(std::thread::hardware_concurrency());
    threads = std::max(1, std::min(threads, 16));

    // Budget (ALGO §3): reserve for validation + output, phase 1 at most 12 s.
    const double reserve = std::min(2.5, std::max(0.3, 0.15 * timeLimit));
    const double phase1Cap = std::max(0.05, std::min(12.0, timeLimit - reserve));
    const auto secs = [](double s) { return std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(s)); };
    const Clock::time_point hardEnd = t0 + secs(std::max(0.05, timeLimit - std::min(0.25, 0.1 * timeLimit)));

    Output out;
    out.path = outPath;
    out.t0 = t0;
    // The empty layout is valid (n = 0): put it on disk before anything can go wrong.
    try {
        std::lock_guard<std::mutex> lk(out.m);
        out.writeLocked(io::layoutJson(io::Problem{}, {}));
    } catch (const io::InputError& e) {
        fail(e.what());
    }

    // Watchdog: at the hard deadline, leave the last validated layout on disk and exit.
    std::mutex wm;
    std::condition_variable wcv;
    bool done = false;
    std::thread watchdog([&]() {
        std::unique_lock<std::mutex> lk(wm);
        if (wcv.wait_until(lk, hardEnd, [&] { return done; })) return;
        std::lock_guard<std::mutex> olk(out.m);   // never exit in the middle of a write
        std::fprintf(stderr, "nest: watchdog: time limit reached, exiting with the last validated layout\n");
        out.summaryLocked(" watchdog=1");
        std::_Exit(0);
    });
    auto stopWatchdog = [&]() {
        {
            std::lock_guard<std::mutex> lk(wm);
            done = true;
        }
        wcv.notify_all();
        watchdog.join();
    };

    int rc = 0;
    io::Problem pr;
    try {
        pr = io::readProblem(inPath);
        {
            std::lock_guard<std::mutex> lk(out.m);
            out.ub = pr.ub;
            out.ubGap = pr.ubGap;
            out.setArea = pr.setArea;
            out.L = pr.L;
            out.W = pr.W;
        }
        std::fprintf(stderr, "nest: types=%zu pieces_per_set=%lld set_area=%.3f ub=%lld ub_gap=%lld threads=%d seed=%lld\n",
                     pr.types.size(), pr.perSet, pr.setArea, pr.ub, pr.ubGap, threads, seed);

        const place::Kinds kinds(pr);
        place::NfpCache cache(kinds);
        const place::Deadline p1 = place::Deadline::at(t0 + secs(phase1Cap));
        const auto tp = Clock::now();
        place::PortfolioResult res = place::runPortfolio(pr, cache, threads, static_cast<uint64_t>(seed), p1,
                                                            std::max(1, variants));
        const double p1s = std::chrono::duration<double>(Clock::now() - tp).count();

        int ran = 0, cut = 0;
        std::string perVariant;
        for (const auto& o : res.variants) {
            ran += o.ran;
            cut += o.res.cut;
            perVariant += " " + std::to_string(o.res.n);
            if (!o.error.empty())
                std::fprintf(stderr, "nest: variant %d failed: %s\n", o.variant, o.error.c_str());
        }
        const double perPlacementUs = res.stats.placements ? 1e6 * res.stats.seconds / res.stats.placements : 0.0;
        std::fprintf(stderr,
                     "nest: phase1 %.3f s, variants ran=%d cut=%d, n per variant:%s; kinds=%d nfp=%ld "
                     "(%.3f ms each, %.1f vertices), placements=%lld (%.1f us each, thread time), regions=%lld, "
                     "rejected=%lld; clipper %.3f s, mean region %.0f / clip %.0f vertices\n",
                     p1s, ran, cut, perVariant.c_str(), kinds.count(), cache.computed(),
                     cache.computed() ? 1e3 * cache.computeSeconds() / cache.computed() : 0.0,
                     cache.computed() ? double(cache.totalVertices()) / cache.computed() : 0.0,
                     res.stats.placements, perPlacementUs, res.stats.regions, res.stats.rejected, res.stats.clipSeconds,
                     res.stats.regions ? double(res.stats.regionVertices) / res.stats.regions : 0.0,
                     res.stats.regions ? double(res.stats.clipVertices) / res.stats.regions : 0.0);
        std::fprintf(stderr, "nest: scratch regions %lld (%.3f s)\n", res.stats.scratchRegions, res.stats.scratchSeconds);
        if (res.n > 0) publish(out, pr, res.best.items, res.n, res.bestVariant);

        // Phase 2 (ALGO §5): from the validated phase-1 layout (the floor), never below it.
        int p1n;
        {
            std::lock_guard<std::mutex> lk(out.m);
            p1n = out.n;
        }
        if (!phase1Only && p1n == res.n && res.n < pr.ubGap) {
            opt::ImproveConfig ic;
            ic.params = p2params;
            if (freeRot) ic.params.freeRot = true;
            ic.threads = threads;
            ic.seed = static_cast<uint64_t>(seed);
            ic.dl = place::Deadline::at(t0 + secs(std::max(0.05, timeLimit - reserve)));
            ic.iters = iters;
            ic.stall = stall;
            ic.t0 = t0;
            const opt::ImproveResult r2 = opt::improve(
                pr, cache, res, ic,
                [&](const std::vector<validate::Placement>& items, int N) { return publishStrict(out, pr, items, N); });
            if (!r2.error.empty()) std::fprintf(stderr, "nest: phase2 worker failed: %s\n", r2.error.c_str());
            const double p2s = r2.tEnd - r2.tStart;
            const double eps = r2.workerSeconds > 0 ? r2.evals / r2.workerSeconds : 0.0;
            std::fprintf(stderr,
                         "nest: phase2 %.3f s, workers=%d, evals=%lld (%.0f /s per worker), gls_iters=%lld, moves=%lld, "
                         "separate=%lld (feasible %lld), disrupts=%lld%s\n",
                         p2s, r2.workers, r2.evals, eps, r2.iters, r2.moves, r2.sepCalls, r2.sepFeasible, r2.disrupts,
                         r2.stalled ? ", stopped by --stall" : "");
            char buf[512];
            int len = std::snprintf(buf, sizeof buf, " n1=%d p2_evals_per_s=%.0f t_first_gain=%.3f p2_iters=%lld p2_time=%.3f"
                                    " p2_stalled=%d",
                                    r2.n, eps, r2.gains.empty() ? -1.0 : r2.gains.front().first, r2.iters, p2s,
                                    r2.stalled ? 1 : 0);
            double next0 = -1.0;   // shortest phase-1 strip of n0 + 1 sets (how far the first gain is)
            for (const auto& o : res.variants) {
                auto it = o.res.strips.find(res.n + 1);
                if (it != o.res.strips.end() && (next0 < 0 || it->second.length < next0)) next0 = it->second.length;
            }
            len += std::snprintf(buf + len, sizeof buf - len, " next0=%.1f", next0);
            for (double S : {10.0, 15.0, 20.0}) {
                const auto f = stallFire(r2, res.n, S);
                len += std::snprintf(buf + len, sizeof buf - len, " stall%.0f=%.3f stall%.0f_n=%d", S, f.first, S, f.second);
            }
            std::lock_guard<std::mutex> lk(out.m);
            out.extra = buf;
        }
    } catch (const io::InputError& e) {
        std::fprintf(stderr, "nest: error: %s\n", e.what());
        rc = 2;
    } catch (const std::exception& e) {
        std::fprintf(stderr, "nest: error: %s (keeping the last validated layout)\n", e.what());
    } catch (...) {
        std::fprintf(stderr, "nest: error: unknown exception (keeping the last validated layout)\n");
    }
    stopWatchdog();
    {
        std::lock_guard<std::mutex> lk(out.m);
        out.summaryLocked(out.extra.c_str());
    }
    return rc;
}
