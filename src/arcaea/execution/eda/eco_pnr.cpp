#include "arcaea/execution/control_roles.hpp"
#include "arcaea/execution/eda/eco_pnr.hpp"
#include "arcaea/execution/eda/flow_driver.hpp"
#include "arcaea/execution/eda/layout_codec.hpp"
#include "arcaea/execution/eda/drc_oracle.hpp"
#include "arcaea/execution/robustness.hpp"
#include "arcaea/execution/motion_frame.hpp"
#include "arcaea/execution/repair_budget.hpp"
#include "arcaea/execution/invocations.hpp"
#include <chrono>
namespace arcaea::schedule::eda {
json refine_layout_seed(const judgment::Source &s,const json &input,const json &options){
 const auto replay_begin=work_usage.replayChecks;
 MotionFrame frame(s);auto result=options.contains("writeWindows")?input:remove_unused_auxiliary(s,input);DrcOracle oracle(s);result["report"]=oracle.assess(result);
 const auto &settings=judgment::definition("execution").at("search").at("trajectoryRelaxation");
 const auto strength=options.value("strength",std::string("normal"));
 if(!settings.at("budgets").contains(strength))throw std::invalid_argument("Unknown trajectory refinement strength");
 const bool acquisition_only=options.value("acquisitionOnly",false);
 const auto prior_eco=std::clamp(options.value("ecoRoundsUsed",0),0,8);
 const auto scale=std::clamp(options.value("workScale",1),1,16);
 const auto limit=std::max(0,std::min(options.value("maximumReplayChecks",4*settings.at("budgets").at(strength).at("maximumReplayChecks").get<int>()*scale),4*settings.at("budgets").at(strength).at("maximumReplayChecks").get<int>()*scale));
 PnrBudget budget;budget.maximum_states=std::size_t(limit);json attempts=json::array(),cones=json::array(),moves=options.value("appliedEcoMoves",json::array());bool changed=false,completed=true;std::size_t committed_transactions=0;
 const auto inherited_moves=moves.size();
 auto started=std::chrono::steady_clock::now();
 auto finish=[&](const char *status){
  result["report"]=oracle.assess(result);auto motion=review_route_motion(result);auto ta=measure_touch_area_stability(s,result,result.at("report"));
  auto grants=derive_finger_grants(s);auto policy=assess_finger_scope(s,result,grants,result.at("report"),arc_hand_violations(s,result,result.at("report")));
  result["fingerPolicy"]=policy;
  const bool clean=refinement_nominal_clean(result.at("report"))&&policy.value("accepted",false)&&policy.value("fingerScopeSupported",false);const bool clear=clean&&motion.at("yellowLineClear").get<bool>()&&(nominal_acceptance_only||ta.at("belowThresholdCount")==0);
  result["trajectoryRefinement"]={{"method","mapped-region-eco/1"},{"acquisitionOnly",acquisition_only},{"status",clear?(changed?"refined":"early-accept"):status},{"completed",completed&&clear},{"searchCompleted",completed},{"redLineClear",clean},{"yellowLineClear",motion.at("yellowLineClear")},{"replayChecks",work_usage.replayChecks-replay_begin},{"maximumReplayChecks",std::max<std::size_t>(work_limits.replayChecks,limit+2)},{"proposalChecks",budget.states},{"maximumProposalChecks",limit},{"nominalProposals",budget.states},{"appliedTransactions",committed_transactions},{"strength",strength},{"ecoRoundsTriggered",std::min(8,prior_eco+int(moves.size()-inherited_moves))},{"appliedEcoMoves",moves},{"regionAttempts",attempts},{"audit",attempts},{"cones",cones},{"taPolishWindows",json::array()},{"absoluteRobustnessClaim",false},{"signoffIssued",false},{"elapsedSeconds",std::chrono::duration<double>(std::chrono::steady_clock::now()-started).count()}};
  result["edaEco"]={{"attempts",attempts},{"cones",cones},{"improved",changed},{"signoffIssued",false}};return result;
 };
 if(!settings.value("enabled",true))return finish("disabled-by-rule");
 if(!s.issues.empty())return finish("unsupported-source");
 if(limit==0){completed=false;return finish("work-budget-exhausted");}
 auto design=elaborate(s,explicit_tool_request(validated_technique_invocations(s,input)));auto graph=synthesize_macros(design);
 try {
  RepairBudget optional_work(settings.at("maximumSeconds").get<double>());
  // Writable domains come from fresh actual defects. Preparation and physical
  // dependencies enlarge the read cone only. No label grants a write.
  for(int round=0;round<2&&budget.states<budget.maximum_states;++round){
   auto motion=review_route_motion(result);auto failed=nominal_acceptance_only?std::vector<json>{}:failing_touch_area_witnesses(s,result,result.at("report"));std::set<std::string> affected,native_defects;
   for(const auto &e:motion.at("yellowRegions"))for(const auto &id:e.value("contacts",json::array()))affected.insert(id);
   for(const auto &e:failed)if(e.contains("contact")&&e.at("contact").is_string())affected.insert(e.at("contact"));
   for(const auto &e:result.at("report").at("issues"))for(const auto &id:e.value("sources",json::array()))for(const auto &c:result.at("contacts"))if(c.at("id")==id){affected.insert(id);native_defects.insert(id);}
   for(const auto &e:result.at("report").at("timelineAudit").at("ambiguities")){
    if(e.contains("contact")&&e.at("contact").is_string()){affected.insert(e.at("contact"));native_defects.insert(e.at("contact"));}
    for(const auto &id:e.value("contacts",json::array())){affected.insert(id);native_defects.insert(id);}
   }
   if(affected.empty()&&!refinement_nominal_clean(result.at("report")))for(const auto &c:result.at("contacts"))affected.insert(c.at("id"));
   // A real simultaneous down packet is a placement choice as a whole.
   // Explicitly request its base-Finger episodes from the coordinator; cone
   // read dependencies and preparation padding still grant no writes.
   std::map<double,std::set<std::string>> input_packets;
   for(const auto &event:result.at("report").at("timelineAudit").at("physicalInputConsumptions"))for(const auto &o:s.objects)if(o.id==event.at("source"))input_packets[o.time].insert(event.at("contact"));
   for(const auto &[clock,ids]:input_packets)if(std::any_of(ids.begin(),ids.end(),[&](const auto &id){return affected.count(id);}))affected.insert(ids.begin(),ids.end());
   std::vector<EcoWindow> write;
   for(const auto &c:result.at("contacts"))if(affected.count(c.at("id"))){
    double begin=c.at("startMs"),end=c.at("endMs");
    if(c.at("finger")=="L.index"||c.at("finger")=="R.index"){
     std::set<std::string> duties;for(const auto &hit:result.at("report").at("judgmentHits"))if(hit.at("contact")==c.at("id"))duties.insert(hit.at("source"));
     for(const auto &event:result.at("report").at("timelineAudit").at("physicalInputConsumptions"))if(event.at("contact")==c.at("id"))duties.insert(event.at("source"));
     for(const auto &macro:graph.macros)if(macro.kind==MacroKind::Down)for(auto oi:macro.sources)if(duties.count(design.source().objects[oi].id)){begin=std::min(begin,macro.entry.time.earliest);end=std::max(end,macro.entry.time.latest+(c.at("endMs").get<double>()-c.at("startMs").get<double>()));}
     for(const auto &macro:graph.macros)if(macro.kind==MacroKind::Corridor)for(auto oi:macro.sources)if(duties.count(design.source().objects[oi].id)){begin=std::min(begin,macro.entry.time.earliest);end=std::max(end,macro.exit.time.latest);}
    }
    // These are native action-clock domains for already observed duties,
    // rather than preparation padding. Auxiliary Finger spans stay frozen.
    write.push_back({c.at("id"),c.at("finger"),begin,end});
   }
   for(const auto &[clock,ids]:input_packets){double begin=INFINITY,end=-INFINITY;
    for(const auto &w:write)if(ids.count(w.contact)&&(w.finger=="L.index"||w.finger=="R.index")){begin=std::min(begin,w.begin);end=std::max(end,w.end);}
    for(auto &w:write)if(ids.count(w.contact)&&(w.finger=="L.index"||w.finger=="R.index")){w.begin=begin;w.end=end;}
   }
   auto clock_domains=write;
   for(auto &w:write)if(w.finger=="L.index"||w.finger=="R.index")for(const auto &domain:clock_domains)
    if((domain.finger=="L.index"||domain.finger=="R.index")&&w.begin>=domain.begin&&w.begin<=domain.end)w.end=std::max(w.end,domain.end);
   if(options.contains("writeWindows")){
    write.clear();for(const auto &w:options.at("writeWindows"))write.push_back({w.value("contact",std::string()),w.value("finger",std::string()),w.at("startMs"),w.at("endMs")});
   }else std::stable_sort(write.begin(),write.end(),[&](const auto &a,const auto &b){return native_defects.count(a.contact)>native_defects.count(b.contact);});
   if(write.empty())break;
   auto physical_domains=write;for(const auto &w:physical_domains)for(const std::string finger:{"L.index","R.index"})write.push_back({"",finger,w.begin,w.end});
   LayoutSeed seed;seed.physical_layout=result;auto eco=repair_layout_seed(design,graph,seed,write,budget,prior_eco+int(moves.size()-inherited_moves)<8&&!options.value("freezeTopology",false),acquisition_only);if(eco.search_exhausted){completed=false;budget.states=budget.maximum_states;}cones.push_back(eco.cone.describe());for(const auto &a:eco.attempts)attempts.push_back(a);
   if(!eco.improved)break;committed_transactions+=eco.committed_components;
   bool topology=result.at("contacts").size()!=eco.seed.physical_layout.at("contacts").size(),tail=false,egress=false;json ids=json::array();
   for(const auto &next:eco.seed.physical_layout.at("contacts")){auto old=std::find_if(result.at("contacts").begin(),result.at("contacts").end(),[&](const json &c){return c.at("id")==next.at("id");});
    if(old==result.at("contacts").end()){topology=true;ids.push_back(next.at("id"));continue;}
    if(old->at("finger")!=next.at("finger")||old->at("startMs")!=next.at("startMs")||old->at("endMs")!=next.at("endMs")){topology=true;ids.push_back(next.at("id"));tail|=next.at("endMs")<old->at("endMs");egress|=next.at("path").back().at("point")!=old->at("path").back().at("point");}
   }
   if(topology)moves.push_back({{"kind","mapped-region-eco"},{"contacts",ids},{"creditedIdleTailRelease",tail},{"idleTailEgress",egress},{"colorGapReleaseReentry",std::any_of(eco.attempts.begin(),eco.attempts.end(),[](const json &a){return a.value("admitted",false)&&a.value("handoffMode",std::string())=="gap";})},{"nativeReplayRebuilt",true}});
   result=std::move(eco.seed.physical_layout);changed=true;
   if(acquisition_only&&refinement_nominal_clean(result.at("report")))return finish("native-acquisition-defects-cleared");
  }
 }catch(const RepairDeadlineReached &){completed=false;return finish("work-budget-exhausted");}
 return finish(changed?"partial-refinement":"no-clearing-local-candidate");
}
}
