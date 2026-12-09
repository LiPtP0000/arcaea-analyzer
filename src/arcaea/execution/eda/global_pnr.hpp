#pragma once
#include "arcaea/execution/eda/region_macros.hpp"
#include "arcaea/execution/eda/drc_oracle.hpp"
#include <chrono>
#include <set>
namespace arcaea::schedule::eda {
struct LayoutSeed {
  json physical_layout;
  json selected_macro_choices=json::array();
  json drc_assessment;
  json violations=json::array();
  json state_frontier=json::object();
};
struct PnrBudget {
  std::size_t maximum_states=4096,states=0;
  bool spend(){return states<maximum_states?(++states,true):false;}
};
class GlobalPnRStrategy {
public:
  virtual ~GlobalPnRStrategy()=default;
  virtual LayoutSeed place_and_route(const DesignSpec &,const MacroGraph &,const DrcOracle &,PnrBudget &) const=0;
};
const GlobalPnRStrategy &global_pnr_strategy();
std::vector<std::string> default_generation_fingers();
struct PhraseSearchContext;
class EcoCommitCache;
json run_global_pnr(const DesignSpec &,const json &,int mode,json *draft=nullptr,
    std::chrono::steady_clock::time_point *draft_ready=nullptr,
    std::shared_ptr<const PhraseSearchContext> *shared_search=nullptr);
json run_global_pnr(const judgment::Source &,const json &,int,const Necessity &,json *draft=nullptr,double *seconds=nullptr,
    std::chrono::steady_clock::time_point *draft_ready=nullptr);
const DesignSpec &window_search_design(const PhraseSearchContext &);
const MacroGraph &window_search_macros(const PhraseSearchContext &);
std::shared_ptr<const PhraseSearchContext> prepare_pnr_window_search(std::shared_ptr<const DesignSpec>);
struct PnrWindowScope {
  std::set<std::string> editable_contact_ids;
  std::set<std::string> auxiliary_fingers;
  bool dye_progress=false;
  std::string target_kind;
  std::optional<judgment::Interval> target_interval;
  std::optional<double> suffix_join;
  double suffix_limit=0;
  // A suffix search continues from a staged exit but must preserve the
  // ledgers from before the encompassing ECO.
  const json *admission_layout=nullptr;
  std::optional<double> admission_begin;
};
double close_pnr_window_right(const judgment::Source &,double begin,double end,double limit);
std::vector<json> replan_pnr_window(const PhraseSearchContext &,const json &plan,double begin,double end,
    const json &settings,const PnrWindowScope *scope=nullptr,json *evidence=nullptr,EcoCommitCache *cache=nullptr);
}

namespace arcaea::schedule {
bool same_hand_pair_geometry_compliant(const std::string &,const judgment::Point &,const std::string &,const judgment::Point &,bool);
}
