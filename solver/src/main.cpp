// nest <input.json> <output.json> [--time S] [--seed K] [--threads T]
// nest --validate <input.json> <layout.json>
//
// Solve mode is still the scaffold: reads and checks the input, writes an empty (valid, n = 0)
// layout (task 5 replaces it). Validate mode parses a layout, runs validate::check and prints a
// JSON report to stdout; exit 0 valid, 1 invalid, 2 unreadable input.
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <iostream>
#include <string>

#include <nlohmann/json.hpp>

#include "io/layout.hpp"
#include "io/problem.hpp"
#include "validate/validate.hpp"

using json = nlohmann::json;

namespace {

[[noreturn]] void fail(const std::string& msg) {
    std::cerr << "nest: error: " << msg << "\n";
    std::exit(2);
}

void usage() {
    std::cerr << "usage: nest <input.json> <output.json> [--time S] [--seed K] [--threads T]\n"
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

}  // namespace

int main(int argc, char** argv) {
    std::string inPath, outPath;
    double timeLimit = 60.0;
    long long seed = 0;
    int threads = 0;
    bool validateMode = false;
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
    (void)timeLimit; (void)seed; (void)threads;

    io::Problem pr;
    try {
        pr = io::readProblem(inPath);
    } catch (const io::InputError& e) {
        fail(e.what());
    }

    try {
        io::writeLayout(outPath, pr, {});
    } catch (const io::InputError& e) {
        fail(e.what());
    }

    std::fprintf(stderr, "nest: types=%zu pieces_per_set=%lld set_area=%.3f area_ub=%lld ub_gap=%lld\n",
                 pr.types.size(), pr.perSet, pr.setArea, pr.ub, pr.ubGap);
    return 0;
}
