#pragma once
#include "arcaea/judgment/source.hpp"
#include <optional>
namespace arcaea::schedule {
// Consecutive discrete index downs below 90 ms with the other index idle,
// including a brief Hold scoring down immediately followed by a real press.
// Source geometry supplies the canonical ordering in both AFF orientations.
json idle_index_burst_windows(const judgment::Source &,const json &);
// Bounded two-index LNS proposals; full Source replay is the admission authority.
std::optional<json> replan_unresolved_windows(const judgment::Source &,const json &,json &audit,double seconds=3.);
}
