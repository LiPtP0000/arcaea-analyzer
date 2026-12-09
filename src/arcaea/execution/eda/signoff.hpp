#pragma once
#include "arcaea/execution/eda/techfile.hpp"
namespace arcaea::schedule::eda {
// The sole final acceptance authority. Re-elaborates AFF and reads only actual
// physical contacts plus independently witnessed explicit tool declarations.
json signoff(const judgment::Source &,const json &physical_layout,const json &options=json::object());
}
