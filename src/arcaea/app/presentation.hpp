#pragma once
#include "arcaea/execution/planner.hpp"
namespace arcaea::presentation {
json analyze(const execution::Prepared &, const json &record, const json &bundle,
             const json &options = json::object());
json summarize(const json &result, double start, double end);
json scene(const execution::Prepared &, double base_bpm, double time);
}
