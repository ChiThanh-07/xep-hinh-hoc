// Output layout JSON: writing placements (ALGO §6 output) and reading a submitted layout back
// into placements for `nest --validate`.
#pragma once

#include <string>
#include <vector>

#include "io/problem.hpp"
#include "validate/validate.hpp"

namespace io {

// {"placements":[{"set_id":..,"piece_id":..,"vertices":[[x,y],..]} | {..,"center":[x,y]}]},
// coordinates from outputVertices() printed with %.12f. Empty layout: {"placements": []}.
std::string layoutJson(const Problem&, const std::vector<validate::Placement>&);
void writeLayout(const std::string& path, const Problem&, const std::vector<validate::Placement>&);  // throws InputError

struct LayoutRead {
    std::vector<validate::Placement> placements;   // structurally valid placements only
    std::vector<std::string> errors;               // structural problems and rigid-fit deviations
    double maxRigidDev = 0.0;                      // largest |Q_i - F_i| over polygon placements
};

// Parse a submitted layout. For polygons, (theta, p) come from the checker-style rigid fit of
// the submitted vertices onto the input vertices (p = qbar + Rot(theta)(c - pbar)); a fit
// deviation above validate::kRigidTol is an error. Throws InputError only for unreadable JSON.
LayoutRead parseLayout(const Problem&, const std::string& jsonText);

}  // namespace io
