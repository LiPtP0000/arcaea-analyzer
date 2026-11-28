#pragma once
#include "arcaea/judgment/source.hpp"
namespace arcaea::schedule {
json legalize_local_path(const judgment::Source &,const json &);
json optimize_execution_phases(const judgment::Source &,const json &);
json polish_local_bridges(const judgment::Source &,const json &);
}
