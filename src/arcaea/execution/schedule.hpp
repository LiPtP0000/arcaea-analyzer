#pragma once
#include "arcaea/judgment/source.hpp"
namespace arcaea::schedule {
inline constexpr const char *version="execution/2";
// Profile generation preference; physical contact names remain explicit.
std::vector<std::string> generation_fingers();
int physical_finger_id(const std::string &);
// maximumSeconds bounds optional search work. Generation reports deterministic
// probe-limit stops and emergency deadline exits in search.generationBudget;
// an unfinished generation returns its last complete, independently replayed
// beam checkpoint and never claims that omitted obligations were satisfied.
json solve(const judgment::Source &,const json &settings=json::object());
json check(const judgment::Source &,const json &plan);
json demands(const judgment::Source &,const json &plan);
// Same fixed W/tail/side scalars, without detailed diagnostic geometry.
json refinement_gate_measurements(const judgment::Source &,const json &plan);
}
