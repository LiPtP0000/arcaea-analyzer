#include "arcaea/execution/eda/eco_pnr.hpp"
#include "arcaea/execution/eda/layout_codec.hpp"
#include "arcaea/execution/eda/drc_oracle.hpp"
#include "arcaea/execution/robustness.hpp"
#include "arcaea/execution/motion_frame.hpp"
#include "arcaea/execution/repair_budget.hpp"
#include "arcaea/execution/invocations.hpp"
#include <chrono>
namespace arcaea::schedule::eda {
json refine_layout_seed(const judgment::Source &s,const json &input,const json &options){
 MotionFrame frame(s);auto result=input;DrcOracle oracle(s);result["report"]=oracle.assess(input);
 const auto &settings=judgment::definition("execution").at("search").at("trajectoryRelaxation");
 const auto strength=options.value("strength",std::string("normal"));
 if(!settings.at("budgets").contains(strength))throw std::invalid_argument("Unknown trajectory refinement strength");
 const auto scale=std::clamp(options.value("workScale",1),1,16);
 const auto limit=std::max(0,std::min(options.value("maximumReplayChecks",4*settings.at("budgets").at(strength).at("maximumReplayChecks").get<int>()*scale),4*settings.at("budgets").at(strength).at("maximumReplayChecks").get<int>()*scale));
 PnrBudget budget;budget.maximum_states=std::size_t(limit);json attempts=json::array(),cones=json::array();bool changed=false,completed=true;
 auto started=std::chrono::steady_clock::now();
 auto finish=[&](const char *status){
  result["report"]=oracle.assess(result);auto motion=review_route_motion(result);auto ta=measure_touch_area_stability(s,result,result.at("report"));
  const bool clean=refinement_nominal_clean(result.at("report"));const bool clear=clean&&motion.at("yellowLineClear").get<bool>()&&ta.at("belowThresholdCount")==0;
  result["trajectoryRefinement"]={{"method","mapped-region-eco/1"},{"status",clear?(changed?"refined":"early-accept"):status},{"completed",completed&&clear},{"searchCompleted",completed},{"redLineClear",clean},{"yellowLineClear",motion.at("yellowLineClear")},{"replayChecks",budget.states+1},{"maximumReplayChecks",limit},{"nominalProposals",budget.states},{"appliedTransactions",changed?1:0},{"strength",strength},{"ecoRoundsTriggered",changed?1:0},{"appliedEcoMoves",json::array()},{"regionAttempts",attempts},{"audit",attempts},{"cones",cones},{"taPolishWindows",json::array()},{"absoluteRobustnessClaim",false},{"signoffIssued",false},{"elapsedSeconds",std::chrono::duration<double>(std::chrono::steady_clock::now()-started).count()}};
  result["edaEco"]={{"attempts",attempts},{"cones",cones},{"improved",changed},{"signoffIssued",false}};return result;
 };
 if(!settings.value("enabled",true))return finish("disabled-by-rule");
 if(!s.issues.empty())return finish("unsupported-source");
 if(limit==0){completed=false;return finish("work-budget-exhausted");}
 auto design=elaborate(s,explicit_tool_request(validated_technique_invocations(s,input)));auto graph=synthesize_macros(design);
 try {
  // Writable domains come from fresh actual defects. Preparation and physical
  // dependencies enlarge the read cone only. No label grants a write.
  for(int round=0;round<2&&budget.states<budget.maximum_states;++round){
   auto motion=review_route_motion(result);auto failed=failing_touch_area_witnesses(s,result,result.at("report"));std::set<std::string> affected;
   for(const auto &e:motion.at("yellowRegions"))for(const auto &id:e.value("contacts",json::array()))affected.insert(id);
   for(const auto &e:failed)if(e.contains("contact")&&e.at("contact").is_string())affected.insert(e.at("contact"));
   for(const auto &e:result.at("report").at("issues"))for(const auto &id:e.value("sources",json::array()))for(const auto &c:result.at("contacts"))if(c.at("id")==id)affected.insert(id);
   if(affected.empty()&&!refinement_nominal_clean(result.at("report")))for(const auto &c:result.at("contacts"))affected.insert(c.at("id"));
   std::vector<EcoWindow> write;for(const auto &c:result.at("contacts"))if(affected.count(c.at("id")))write.push_back({c.at("id"),c.at("finger"),c.at("startMs"),c.at("endMs")});
   if(write.empty())break;
   LayoutSeed seed;seed.physical_layout=result;auto eco=repair_layout_seed(design,graph,seed,write,budget);cones.push_back(eco.cone.describe());for(const auto &a:eco.attempts)attempts.push_back(a);
   if(!eco.improved)break;result=std::move(eco.seed.physical_layout);changed=true;
  }
 }catch(const RepairDeadlineReached &){completed=false;return finish("work-budget-exhausted");}
 return finish(changed?"partial-refinement":"no-clearing-local-candidate");
}
}
