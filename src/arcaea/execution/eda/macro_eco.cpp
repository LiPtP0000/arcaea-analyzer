#include "arcaea/execution/eda/eco_commit.hpp"
#include "arcaea/execution/eda/eco_pnr.hpp"
#include "arcaea/execution/eda/macro_routes.hpp"
#include "arcaea/execution/eda/layout_codec.hpp"
#include "arcaea/execution/eda/drc_oracle.hpp"
#include "arcaea/execution/robustness.hpp"
#include "arcaea/execution/event_identity.hpp"
#include "arcaea/execution/policy.hpp"
#include "arcaea/execution/repair_budget.hpp"
#include <tuple>
namespace arcaea::schedule::eda {
namespace {
std::set<std::string> hit_ids(const json &r){std::set<std::string> out;for(const auto &h:r.at("judgmentHits"))out.insert(h.at("judgment"));return out;}
auto quality(const judgment::Source &s,const json &p,const json &r){auto motion=review_route_motion(p);auto ta=measure_touch_area_stability(s,p,r);return std::tuple{r.at("issues").size()+r.at("timelineAudit").at("ambiguities").size(),s.ticks.size()-r.at("judgmentHits").size(),ta.at("belowThresholdCount").get<std::size_t>(),motion.at("yellowRegionCount").get<std::size_t>()};}
bool within(const EcoWindow &w,const json &before,const json &after){
 if(w.permission==EditPermission::RemoveOnly)return false;
 if(after.at("startMs").get<double>()<w.begin||after.at("endMs").get<double>()>w.end)return false;
 // This generator writes complete contacts only. Frozen exterior paths are
 // never silently cut off to make an undersized cone appear sufficient.
 return before.at("startMs").get<double>()>=w.begin&&before.at("endMs").get<double>()<=w.end;
}
}
EcoResult repair_layout_seed(const DesignSpec &design,const MacroGraph &graph,const LayoutSeed &input,const std::vector<EcoWindow> &write,PnrBudget &budget){
 const auto &s=design.source();DrcOracle oracle(s);EcoResult result;result.seed=input;
 result.seed.drc_assessment=oracle.assess(input.physical_layout);
 result.seed.violations=result.seed.drc_assessment.at("issues");
 result.cone=derive_eco_cone(design,input.physical_layout,write);
 if(result.cone.status!=ConeStatus::Closed){result.attempts.push_back({{"reason",result.cone.describe().at("status")},{"defects",result.cone.defects}});return result;}
 auto try_candidate=[&](json candidate,const std::string &operation){
  if(!budget.spend())return;repair_checkpoint();auto report=oracle.assess(candidate);auto old=result.seed.drc_assessment;
  auto old_hits=hit_ids(old),new_hits=hit_ids(report);auto old_events=stable_rule_events(old),new_events=stable_rule_events(report);
  bool preserve=std::includes(new_hits.begin(),new_hits.end(),old_hits.begin(),old_hits.end())&&std::includes(old_events.begin(),old_events.end(),new_events.begin(),new_events.end());
  auto input_duties=[](const json &r){auto rows=r.at("timelineAudit").at("physicalInputConsumptions");for(auto &row:rows){row.erase("contact");row.erase("finger");}return stable_event_rows(rows);};
  preserve&=input_duties(old)==input_duties(report);
  auto policy=assess_finger_scope(s,candidate,design.finger_grants(),report,oracle.responsibility(candidate).at("violations"));
  bool admitted=preserve&&policy.value("fingerScopeSupported",false)&&quality(s,candidate,report)<quality(s,result.seed.physical_layout,old);
  json reason;admitted&=refinement_touch_area_admitted(s,result.seed.physical_layout,old,candidate,report,&reason);
  result.attempts.push_back({{"operation",operation},{"admitted",admitted},{"issues",report.at("issues")},{"taWitness",reason}});
  if(admitted){auto committed=commit_eco_components(design,result.seed.physical_layout,candidate,result.cone);admitted=committed.committed>0;result.attempts.back()["components"]=committed.components;result.attempts.back()["admitted"]=admitted;if(!admitted)return;candidate=std::move(committed.layout);report=oracle.assess(candidate);candidate["report"]=report;result.seed.physical_layout=std::move(candidate);result.seed.drc_assessment=std::move(report);result.seed.violations=result.seed.drc_assessment.at("issues");result.improved=true;}
 };
 for(const auto &window:result.cone.write){
  auto &contacts=result.seed.physical_layout.at("contacts");auto it=std::find_if(contacts.begin(),contacts.end(),[&](const json &c){return c.at("id")==window.contact;});if(it==contacts.end())continue;
  const std::size_t index=std::size_t(it-contacts.begin());const auto original=*it;
  std::set<std::size_t> duties;for(const auto &hit:result.seed.drc_assessment.at("judgmentHits"))if(hit.at("contact")==window.contact)for(std::size_t oi=0;oi<s.objects.size();++oi)if(s.objects[oi].id==hit.at("source"))duties.insert(oi);
  for(std::size_t oi=0;oi<s.objects.size();++oi){const auto &o=s.objects[oi];
   if(o.kind!="arc"&&o.kind!="hold")continue;
   for(auto ti:o.ticks)for(auto w:s.windows(s.ticks[ti]))if(w[1]>=window.begin&&w[0]<=window.end)for(const auto &k:original.at("path"))if(s.accepts(o,k.at("point"),k.at("timeMs")))duties.insert(oi);
  }
  for(const auto &macro:graph.macros){
   if(budget.states>=budget.maximum_states)break;if(macro.kind==MacroKind::Handoff||macro.kind==MacroKind::Down)continue;
   if(!std::any_of(macro.sources.begin(),macro.sources.end(),[&](auto oi){return duties.count(oi);}))continue;
   auto replacement=original;
   if(macro.dwell_point){for(auto &k:replacement["path"])k["point"]=*macro.dwell_point;}
   else {auto routed=route_macro_contact(s,replacement,std::vector<std::size_t>(duties.begin(),duties.end()));if(!routed)continue;replacement=*routed;}
   for(double release:macro.exit.time.choices()){
    if(release<=replacement.at("startMs").get<double>()||release>original.at("endMs").get<double>())continue;
    auto c=replacement;auto point=layout_detail::path_at(c,release);auto &path=c["path"];while(!path.empty()&&path.back().at("timeMs").get<double>()>=release)path.erase(path.size()-1);
    path.push_back({{"timeMs",release},{"point",point}});c["endMs"]=release;
    if(!within(window,original,c))continue;auto p=result.seed.physical_layout;p["contacts"][index]=std::move(c);try_candidate(std::move(p),macro.dwell_point?"macro-dwell-placement-and-release":"macro-corridor-timing-and-release");
   }
  }
 }
 if(result.attempts.empty())result.attempts.push_back({{"reason","unsupported-no-mapped-proposal-in-authorized-domain"},{"defects",result.seed.violations},{"wholeChartImpossibility",false}});
 result.seed.state_frontier=result.cone.describe();return result;
}
}
