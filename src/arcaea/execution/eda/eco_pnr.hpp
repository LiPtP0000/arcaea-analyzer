#pragma once
#include "arcaea/judgment/source.hpp"
namespace arcaea::schedule {
json invoke_techniques(const judgment::Source &,const json &);
}

namespace arcaea::schedule::eda {
json refine_layout_seed(const judgment::Source &,const json &,const json &options);
}

#include "arcaea/execution/eda/global_pnr.hpp"
#include "arcaea/execution/eda/eco_closure.hpp"
namespace arcaea::schedule::eda {
struct EcoResult {LayoutSeed seed;EcoCone cone;json attempts=json::array();bool improved=false;};
EcoResult repair_layout_seed(const DesignSpec &,const MacroGraph &,const LayoutSeed &,
                            const std::vector<EcoWindow> &,PnrBudget &);
}
