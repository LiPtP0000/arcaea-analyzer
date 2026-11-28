#pragma once
#include "arcaea/execution/planner.hpp"
#include <limits>
namespace arcaea::reading {
json analyze(const execution::Prepared &);
json spatial_symbols(const json &per_note);
double speed_at(const json &reading, double time);
json scene(const execution::Prepared &, double base_bpm, double time,
           double begin = -std::numeric_limits<double>::infinity(),
           double end = std::numeric_limits<double>::infinity(), bool quarter_lines = false);
}
