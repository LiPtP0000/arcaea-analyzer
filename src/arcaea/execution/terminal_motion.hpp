#pragma once
#include "arcaea/execution/policy.hpp"

namespace arcaea::schedule {
// Nominally fit local yellow windows after a proven paired gray-tail release.
// Whole-chart replay and the caller's final refinement still decide acceptance.
json fit_terminal_release_motion(const judgment::Source &, const json &, const Necessity &, json &audit);
}
