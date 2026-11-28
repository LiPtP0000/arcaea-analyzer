#pragma once
#include "arcaea/judgment/source.hpp"
#include <optional>
namespace arcaea::schedule {
// Actual downs, continuous hits and global dye state on one clock. Contact
// declarations provide explanatory preference only, never dye ownership.
json replay_timeline(const judgment::Source &,const std::vector<const json*> &,
                     std::optional<double> through_ms=std::nullopt,bool capture_boundary_state=false);
json observe_execution_boundary(const judgment::Source &,const json &,double normalized_time_ms);
}
