#include "io/layout.hpp"

#include <cmath>
#include <climits>
#include <cstdio>
#include <fstream>

#include <nlohmann/json.hpp>

namespace io {

using json = nlohmann::json;

std::string layoutJson(const Problem& pr, const std::vector<validate::Placement>& pls) {
    if (pls.empty()) return "{\"placements\":[]}\n";   // byte-identical to the scaffold's output
    std::string s = "{\"placements\": [\n";
    for (size_t k = 0; k < pls.size(); ++k) {
        const validate::Placement& pl = pls[k];
        const PieceType& t = pr.types.at(pl.type);
        const geom::Ring q = outputVertices(t, pl.theta, pl.p);
        s += " {\"set_id\": " + std::to_string(pl.setId) + ", \"piece_id\": " + t.idJson + ", ";
        if (t.isCircle) {
            s += "\"center\": [" + fmt12(q[0].x) + ", " + fmt12(q[0].y) + "]}";
        } else {
            s += "\"vertices\": [";
            for (size_t i = 0; i < q.size(); ++i) {
                if (i) s += ", ";
                s += "[" + fmt12(q[i].x) + ", " + fmt12(q[i].y) + "]";
            }
            s += "]}";
        }
        s += (k + 1 < pls.size()) ? ",\n" : "\n";
    }
    s += "]}\n";
    return s;
}

void writeLayout(const std::string& path, const Problem& pr, const std::vector<validate::Placement>& pls) {
    std::ofstream out(path, std::ios::binary);
    if (!out) throw InputError("cannot open output " + path);
    out << layoutJson(pr, pls);
    if (!out) throw InputError("write failed: " + path);
}

namespace {
bool finiteNumber(const json& v) { return v.is_number() && std::isfinite(v.get<double>()); }
}  // namespace

LayoutRead parseLayout(const Problem& pr, const std::string& text) {
    json doc;
    try {
        doc = json::parse(text);
    } catch (const json::exception& e) {
        throw InputError(std::string("invalid layout JSON: ") + e.what());
    }
    LayoutRead res;
    if (!doc.is_object() || !doc.contains("placements") || !doc["placements"].is_array()) {
        res.errors.push_back("output must be a JSON object with a \"placements\" list");
        return res;
    }
    const json& arr = doc["placements"];
    for (size_t i = 0; i < arr.size(); ++i) {
        const json& pl = arr[i];
        const std::string lab = "placement #" + std::to_string(i);
        if (!pl.is_object()) { res.errors.push_back(lab + ": not a JSON object"); continue; }
        bool ok = true;
        long long sid = 0;
        if (!pl.contains("set_id") || !pl["set_id"].is_number_integer()) {
            res.errors.push_back(lab + ": set_id missing or not an integer");
            ok = false;
        } else {
            // out-of-range values are reported; the checker would accept any integer
            sid = pl["set_id"].is_number_unsigned() && pl["set_id"].get<unsigned long long>() > LLONG_MAX
                      ? LLONG_MAX : pl["set_id"].get<long long>();
            if (sid < INT_MIN || sid > INT_MAX) {
                res.errors.push_back(lab + ": set_id out of the supported int range");
                ok = false;
            }
        }
        int type = -1;
        if (pl.contains("piece_id") && pl["piece_id"].is_string()) type = pr.typeIndex(pl["piece_id"].get<std::string>());
        if (type < 0) { res.errors.push_back(lab + ": unknown piece_id"); continue; }
        const PieceType& t = pr.types[type];
        validate::Placement out;
        out.type = type;
        out.setId = static_cast<int>(sid);
        if (t.isCircle) {
            if (pl.contains("vertices")) { res.errors.push_back(lab + ": circle piece must not have 'vertices'"); ok = false; }
            if (!pl.contains("center") || !pl["center"].is_array() || pl["center"].size() != 2 ||
                !finiteNumber(pl["center"][0]) || !finiteNumber(pl["center"][1])) {
                res.errors.push_back(lab + ": circle needs center [x, y]");
                continue;
            }
            out.p = {pl["center"][0].get<double>(), pl["center"][1].get<double>()};
        } else {
            if (pl.contains("center")) { res.errors.push_back(lab + ": polygon piece must not have 'center'"); ok = false; }
            if (!pl.contains("vertices") || !pl["vertices"].is_array()) {
                res.errors.push_back(lab + ": polygon piece has no 'vertices'");
                continue;
            }
            const json& vs = pl["vertices"];
            geom::Ring Q;
            bool vok = true;
            for (const json& v : vs) {
                if (!v.is_array() || v.size() != 2 || !finiteNumber(v[0]) || !finiteNumber(v[1])) { vok = false; break; }
                Q.push_back({v[0].get<double>(), v[1].get<double>()});
            }
            if (!vok) { res.errors.push_back(lab + ": vertices are not pairs of finite numbers"); continue; }
            if (Q.size() != t.P.size()) {
                res.errors.push_back(lab + ": " + std::to_string(Q.size()) + " vertices, input has " +
                                     std::to_string(t.P.size()));
                continue;
            }
            const validate::RigidFit f = validate::fitRigid(t.P, Q);
            res.maxRigidDev = std::fmax(res.maxRigidDev, f.dev);
            if (!(f.dev <= validate::kRigidTol)) {
                char buf[160];
                std::snprintf(buf, sizeof buf, ": not a rigid copy of the input polygon, deviation %.3e > %.0e",
                              f.dev, validate::kRigidTol);
                res.errors.push_back(lab + buf);
                ok = false;
            }
            out.theta = f.theta;
            out.p = f.qbar + geom::rotate(t.c - f.pbar, f.theta);
        }
        if (ok) res.placements.push_back(out);
    }
    return res;
}

}  // namespace io
