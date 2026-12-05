#include "arcaea/execution/refine.hpp"
#include "arcaea/execution/eda/eco_pnr.hpp"
namespace arcaea::schedule {
json refine_trajectory(const judgment::Source &s,const json &p,const json &options){
  return eda::refine_layout_seed(s,p,options);
}
}
