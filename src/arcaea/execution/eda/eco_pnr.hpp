#pragma once
#include "arcaea/judgment/source.hpp"
namespace arcaea::schedule {
json invoke_techniques(const judgment::Source &,const json &);
}

namespace arcaea::schedule::eda {
json refine_layout_seed(const judgment::Source &,const json &,const json &options);
}
