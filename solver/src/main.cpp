// nest <input.json> <output.json> [--time S] [--seed K] [--threads T]
// Scaffold: reads and checks the input, writes an empty (valid, n = 0) layout.
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <string>

#include <nlohmann/json.hpp>

using json = nlohmann::json;

namespace {

[[noreturn]] void fail(const std::string& msg) {
    std::cerr << "nest: error: " << msg << "\n";
    std::exit(2);
}

void usage() {
    std::cerr << "usage: nest <input.json> <output.json> [--time S] [--seed K] [--threads T]\n";
    std::exit(1);
}

double polygonArea(const json& verts, const std::string& id) {
    if (!verts.is_array() || verts.size() < 3) fail("piece " + id + ": vertices must be an array of >= 3 points");
    double s = 0.0;
    const size_t n = verts.size();
    for (size_t i = 0; i < n; ++i) {
        const json& a = verts[i];
        const json& b = verts[(i + 1) % n];
        if (!a.is_array() || a.size() != 2 || !a[0].is_number() || !a[1].is_number())
            fail("piece " + id + ": vertex " + std::to_string(i) + " is not [x, y]");
        s += a[0].get<double>() * b[1].get<double>() - b[0].get<double>() * a[1].get<double>();
    }
    return std::fabs(s) * 0.5;
}

}  // namespace

int main(int argc, char** argv) {
    std::string inPath, outPath;
    double timeLimit = 60.0;
    long long seed = 0;
    int threads = 0;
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
            else if (!a.empty() && a[0] == '-') fail("unknown option " + a);
            else if (inPath.empty()) inPath = a;
            else if (outPath.empty()) outPath = a;
            else usage();
        } catch (const std::logic_error&) {
            fail("bad numeric value for " + a);
        }
    }
    if (inPath.empty() || outPath.empty()) usage();
    (void)timeLimit; (void)seed; (void)threads;

    std::ifstream in(inPath);
    if (!in) fail("cannot open input " + inPath);
    json doc;
    try { in >> doc; } catch (const json::exception& e) { fail(std::string("invalid JSON: ") + e.what()); }

    if (!doc.is_object() || !doc.contains("L") || !doc["L"].is_number() || !doc.contains("W") || !doc["W"].is_number())
        fail("input needs numeric L and W");
    const double L = doc["L"].get<double>(), W = doc["W"].get<double>();
    if (!(L > 0 && W > 0)) fail("L and W must be positive");
    if (!doc.contains("pieces") || !doc["pieces"].is_array() || doc["pieces"].empty())
        fail("input needs a non-empty pieces array");

    size_t types = 0;
    long long perSet = 0;
    double setArea = 0.0;
    for (const json& p : doc["pieces"]) {
        if (!p.is_object() || !p.contains("id")) fail("piece without id");
        const std::string id = p["id"].is_string() ? p["id"].get<std::string>() : p["id"].dump();
        if (!p.contains("quantity") || !p["quantity"].is_number_integer() || p["quantity"].get<long long>() < 1)
            fail("piece " + id + ": quantity must be a positive integer");
        const long long q = p["quantity"].get<long long>();
        double a;
        if (p.contains("vertices")) a = polygonArea(p["vertices"], id);
        else if (p.contains("radius") && p["radius"].is_number() && p["radius"].get<double>() > 0) {
            const double r = p["radius"].get<double>();
            a = M_PI * r * r;
        } else fail("piece " + id + ": needs vertices or positive radius");
        ++types;
        perSet += q;
        setArea += a * static_cast<double>(q);
    }
    if (!(setArea > 0)) fail("total set area is zero");

    std::ofstream out(outPath);
    if (!out) fail("cannot open output " + outPath);
    out << json{{"placements", json::array()}}.dump() << "\n";
    if (!out) fail("write failed: " + outPath);

    const long long ub = static_cast<long long>(std::floor(L * W / setArea));
    std::fprintf(stderr, "nest: types=%zu pieces_per_set=%lld set_area=%.3f area_ub=%lld\n",
                 types, perSet, setArea, ub);
    return 0;
}
