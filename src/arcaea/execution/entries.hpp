#pragma once
#include "arcaea/judgment/source.hpp"
namespace arcaea::schedule {
judgment::Point input_interior(const judgment::Object &,judgment::Point target);
std::vector<judgment::Point> input_entry_points(const judgment::Object &,judgment::Point original,judgment::Point target);
json optimize_deferred_entry(const judgment::Source &,const json &);
}
