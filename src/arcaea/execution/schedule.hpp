#pragma once
#include "arcaea/judgment/source.hpp"
namespace arcaea::schedule {
inline constexpr const char *version="execution/2";
// Profile generation preference; physical contact names remain explicit.
std::vector<std::string> generation_fingers();
int physical_finger_id(const std::string &);
// Optional work stops on operation counts in search.workBudget. workScale
// increases those quotas; elapsed seconds are diagnostic only. Every emitted
// candidate is independently replayed, including after work exhaustion.
json solve(const judgment::Source &,const json &settings=json::object());
json check(const judgment::Source &,const json &plan);
json demands(const judgment::Source &,const json &plan);
// Same fixed W/tail/side scalars, without detailed diagnostic geometry.
json refinement_gate_measurements(const judgment::Source &,const json &plan);
}
