#pragma once
#include "arcaea/judgment/source.hpp"
#include <functional>
namespace arcaea::schedule {
json invoke_techniques(const judgment::Source &,const json &);
}

namespace arcaea::schedule::eda {
struct PhraseSearchContext;
bool layout_red_clear(const judgment::Source &,const json &);
json legalize_layout_seed(const judgment::Source &,const json &,const json &settings=json::object(),
                          const PhraseSearchContext *shared_window_search=nullptr);
using RedClearObserver=std::function<void(const json &layout,const json &signoff)>;
json macro_replace_layout(const judgment::Source &,const json &,const json &settings=json::object(),
                          const PhraseSearchContext *shared_window_search=nullptr,const json *alternate_contacts=nullptr,
                          const RedClearObserver &observe_red_clear={});
json refine_layout_seed(const judgment::Source &,const json &,const json &options,
                        const PhraseSearchContext *shared_window_search=nullptr);
}

#include "arcaea/execution/eda/global_pnr.hpp"
#include "arcaea/execution/eda/eco_closure.hpp"
namespace arcaea::schedule::eda {
struct EcoResult {LayoutSeed seed;EcoCone cone;json attempts=json::array();bool improved=false,search_exhausted=false;std::size_t committed_components=0;};
EcoResult repair_layout_seed(const DesignSpec &,const MacroGraph &,const LayoutSeed &,
                            const std::vector<EcoWindow> &,PnrBudget &,bool allow_topology=true);
}
