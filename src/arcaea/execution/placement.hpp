#pragma once
#include "arcaea/judgment/source.hpp"
namespace arcaea::schedule {
// Optimize isolated discrete targets, then whole idle hand-role components.
// Preserve actual input consumption, continuous hits and the dye timeline.
json optimize_input_positions(const judgment::Source &,const json &);
}
