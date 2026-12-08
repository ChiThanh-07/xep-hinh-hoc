#include "io/problem.hpp"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <sstream>

#include <nlohmann/json.hpp>

#include "geom/offset.hpp"
#include "geom/poles.hpp"

namespace io {

using json = nlohmann::json;

namespace {

[[noreturn]] void bad(const std::string& msg) { throw InputError(msg); }

bool finiteNumber(const json& v) { return v.is_number() && std::isfinite(v.get<double>()); }

geom::Ring parseVertices(const json& verts, const std::string& id) {
    if (!verts.is_array() || verts.size() < 3) bad("piece " + id + ": vertices must be an array of >= 3 points");
    geom::Ring r;
    r.reserve(verts.size());
    for (size_t i = 0; i < verts.size(); ++i) {
        const json& a = verts[i];
        if (!a.is_array() || a.size() != 2 || !finiteNumber(a[0]) || !finiteNumber(a[1]))
            bad("piece " + id + ": vertex " + std::to_string(i) + " is not [x, y]");
        r.push_back({a[0].get<double>(), a[1].get<double>()});
    }
    return r;
}

void buildPolygonShapes(PieceType& t) {
    const geom::Ring inflated = geom::inflateMiter(t.orig, kColDelta);
    t.col = collide::makeShape(geom::simplifyOutward(inflated, kSimplifyFrac));
    t.nfpShape = geom::inflateMiter(t.col.ring, kNfpExtra);
    for (int k = 0; k < 4; ++k) t.angles[k] = geom::policyAngles(t.orig, static_cast<geom::AnglePolicy>(k));
}

void buildCircleShapes(PieceType& t) {
    const double rc = t.radius + kColDelta;
    t.col = collide::makeShape(geom::circumscribedPolygon({0, 0}, rc, kCircleSides), false);
    t.col.poles = {geom::Circle{{0, 0}, rc - 1e-6}};
    t.nfpShape = geom::circumscribedPolygon({0, 0}, t.radius + kColDelta + kNfpExtra, kCircleSides);
    for (int k = 0; k < 4; ++k) t.angles[k] = {0.0};
}

}  // namespace

int Problem::typeIndex(const std::string& id) const {
    for (size_t i = 0; i < types.size(); ++i)
        if (types[i].id == id) return static_cast<int>(i);
    return -1;
}

std::string readFile(const std::string& path) {
    std::ifstream in(path, std::ios::binary);
    if (!in) bad("cannot open input " + path);
    std::ostringstream ss;
    ss << in.rdbuf();
    return ss.str();
}

Problem parseProblem(const std::string& text, bool buildShapes) {
    json doc;
    try {
        doc = json::parse(text);
    } catch (const json::exception& e) {
        bad(std::string("invalid JSON: ") + e.what());
    }
    if (!doc.is_object() || !doc.contains("L") || !finiteNumber(doc["L"]) || !doc.contains("W") ||
        !finiteNumber(doc["W"]))
        bad("input needs numeric L and W");
    Problem pr;
    pr.L = doc["L"].get<double>();
    pr.W = doc["W"].get<double>();
    if (!(pr.L > 0 && pr.W > 0)) bad("L and W must be positive");
    if (!doc.contains("pieces") || !doc["pieces"].is_array() || doc["pieces"].empty())
        bad("input needs a non-empty pieces array");

    double offsetSum = 0.0;
    for (const json& p : doc["pieces"]) {
        if (!p.is_object() || !p.contains("id")) bad("piece without id");
        PieceType t;
        t.id = p["id"].is_string() ? p["id"].get<std::string>() : p["id"].dump();
        t.idJson = p["id"].dump();
        const std::string& id = t.id;
        if (pr.typeIndex(id) >= 0) bad("piece " + id + ": duplicate id");
        if (!p.contains("quantity") || !p["quantity"].is_number_integer() || p["quantity"].get<long long>() < 1 ||
            p["quantity"].get<long long>() > 1000000)
            bad("piece " + id + ": quantity must be a positive integer");
        t.quantity = static_cast<int>(p["quantity"].get<long long>());
        if (p.contains("vertices")) {
            t.P = parseVertices(p["vertices"], id);
            const double sa = geom::signedArea(t.P);
            if (!(std::fabs(sa) > 0.0)) bad("piece " + id + ": polygon has zero area");
            t.area = std::fabs(sa);
            t.c = geom::centroid(t.P);
            t.orig.resize(t.P.size());
            for (size_t i = 0; i < t.P.size(); ++i) t.orig[i] = t.P[i] - t.c;
            geom::makeCCW(t.orig);
            t.perimeter = geom::perimeter(t.orig);
            if (!geom::isSimple(t.orig))
                std::fprintf(stderr, "nest: warning: piece %s is not a simple polygon\n", id.c_str());
            if (buildShapes) {
                t.offsetArea = geom::offsetAreaLowerBound(t.orig, 0.5);
                buildPolygonShapes(t);
            } else {
                t.offsetArea = t.area;
            }
        } else if (p.contains("radius") && finiteNumber(p["radius"]) && p["radius"].get<double>() > 0) {
            t.isCircle = true;
            t.radius = p["radius"].get<double>();
            t.area = M_PI * t.radius * t.radius;
            t.perimeter = 2 * M_PI * t.radius;
            t.offsetArea = M_PI * (t.radius + 0.5) * (t.radius + 0.5);
            if (buildShapes) buildCircleShapes(t);
        } else {
            bad("piece " + id + ": needs vertices or positive radius");
        }
        pr.perSet += t.quantity;
        pr.setArea += t.area * t.quantity;
        offsetSum += t.offsetArea * t.quantity;
        pr.types.push_back(std::move(t));
    }
    if (!(pr.setArea > 0)) bad("total set area is zero");
    pr.ub = static_cast<long long>(std::floor(pr.L * pr.W / pr.setArea));
    pr.ubGap = static_cast<long long>(std::floor((pr.L + 1) * (pr.W + 1) / offsetSum));
    if (pr.ubGap > pr.ub) pr.ubGap = pr.ub;
    return pr;
}

Problem readProblem(const std::string& path, bool buildShapes) { return parseProblem(readFile(path), buildShapes); }

std::string fmt12(double v) {
    char buf[64];
    std::snprintf(buf, sizeof buf, "%.12f", v);
    return buf;
}

double round12(double v) {
    char buf[64];
    std::snprintf(buf, sizeof buf, "%.12f", v);
    return std::strtod(buf, nullptr);
}

geom::Ring outputVertices(const PieceType& t, double theta, geom::Vec2 p) {
    if (t.isCircle) return {geom::Vec2{round12(p.x), round12(p.y)}};
    const double c = std::cos(theta), s = std::sin(theta);
    geom::Ring q(t.P.size());
    for (size_t i = 0; i < t.P.size(); ++i) {
        const geom::Vec2 v = p + geom::rotate(t.P[i] - t.c, c, s);
        q[i] = {round12(v.x), round12(v.y)};
    }
    return q;
}

}  // namespace io
