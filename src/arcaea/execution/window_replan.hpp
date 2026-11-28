#pragma once
#include "arcaea/judgment/source.hpp"
#include <optional>
namespace arcaea::schedule {
// Bounded two-index LNS proposals; full Source replay is the admission authority.
std::optional<json> replan_unresolved_windows(const judgment::Source &,const json &,json &audit,double seconds=3.);
}
