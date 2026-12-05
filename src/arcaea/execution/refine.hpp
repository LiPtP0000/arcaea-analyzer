#pragma once
#include "arcaea/judgment/source.hpp"

namespace arcaea::schedule {
// Mapped RegionMacro ECO over independently observed physical defects.
// The native commit authority preserves frozen context and actual permissions;
// only the separate absolute Signoff protocol can certify final acceptance.
json refine_trajectory(const judgment::Source &, const json &, const json &options=json::object());
}
