#pragma once
#include "arcaea/execution/eda/region_macros.hpp"
#include "arcaea/execution/eda/drc_oracle.hpp"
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
json construct_layout(const judgment::Source &,const json &settings);
json run_global_pnr(const judgment::Source &,const json &,int,const Necessity &,json *draft=nullptr,double *seconds=nullptr);
LayoutSeed search_macro_graph(const DesignSpec &,const MacroGraph &,const DrcOracle &,PnrBudget &,const json &settings=json::object());
}

namespace arcaea::schedule {
bool same_hand_pair_geometry_compliant(const std::string &,const judgment::Point &,const std::string &,const judgment::Point &,bool);
}
