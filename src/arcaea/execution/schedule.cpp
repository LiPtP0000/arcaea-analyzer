#include "arcaea/execution/eda/flow_driver.hpp"
#include "arcaea/execution/policy.hpp"
#include "arcaea/execution/schedule.hpp"
#include "arcaea/execution/eda/global_pnr.hpp"
#include "arcaea/execution/eda/layout_codec.hpp"
#include "arcaea/execution/motion_frame.hpp"
#include "arcaea/execution/invocations.hpp"
#include "arcaea/execution/aff_identify.hpp"
#include "arcaea/execution/work_budget.hpp"
namespace arcaea::schedule {
using judgment::Source;
using eda::layout_detail::work_progress;
std::vector<std::string> generation_fingers(){return eda::default_generation_fingers();}
int physical_finger_id(const std::string &name){return eda::layout_detail::finger(name);}
json check(const Source &s,const json &plan){return eda::DrcOracle(s).assess(plan);}
json search(const Source &s,const json &settings,int mode,const Necessity &grants,json *draft,double *seconds){
  return eda::run_global_pnr(s,settings,mode,grants,draft,seconds);
}
json solve(const Source &s,const json &settings){return eda::run_eda_flow(s,settings);}
}
