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
json solve(const Source &s,const json &settings) {
  MotionFrame motion_frame(s);
  SolveToolScope tools(s,settings);
  auto config=judgment::definition("execution").at("search").at("workBudget");
  if(settings.contains("workBudget"))config.update(settings.at("workBudget"));
  WorkLimits limits;
  const auto scale=settings.value("workScale",1u);
  if(scale<1||scale>16)throw std::invalid_argument("workScale must be in [1,16]");
  limits.replayChecks=config.at("maximumReplayChecks").get<std::size_t>()*scale;
  limits.stageReplayChecks=config.at("maximumStageReplayChecks").get<std::size_t>()*scale;
  limits.probeChecks=config.at("maximumProbeChecks").get<std::size_t>()*scale;
  limits.checkpoints=config.at("maximumCheckpoints").get<std::size_t>()*scale;
  if(!limits.replayChecks||!limits.stageReplayChecks||!limits.probeChecks||!limits.checkpoints)throw std::invalid_argument("Work quotas must be positive");
  WorkOperation operation(limits);
  struct Progress{bool previous=work_progress;~Progress(){work_progress=previous;}} progress;
  work_progress=settings.value("diagnosticTimings",false);
  auto result=eda::construct_layout(s,settings);
  if(settings.contains("supplement"))result["supplement"]=settings.at("supplement");
  // Some structural finalists intentionally rebuild a minimal plan. Retain
  // the independent pre-search facts even when that strips presentation data.
  if(!result.contains("affIdentification"))result["affIdentification"]=identify_aff_constraints(s,finger_necessity(s).certificates);
  result["workBudget"]={{"mode","operation-count"},{"workScale",scale},{"wallClockStops",false},
    {"replayChecks",work_usage.replayChecks},{"maximumReplayChecks",limits.replayChecks},
    {"probeChecks",work_usage.probeChecks},{"maximumProbeChecks",limits.probeChecks},
    {"checkpoints",work_usage.checkpoints},{"maximumCheckpoints",limits.checkpoints},
    {"optionalWorkExhausted",optional_work_exhausted()}};
  return result;
}

}
