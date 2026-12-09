#include "arcaea/execution/eda/flow_driver.hpp"
#include "arcaea/execution/control_roles.hpp"
#include "arcaea/execution/eda/layout_codec.hpp"
#include "arcaea/execution/event_identity.hpp"
#include "arcaea/execution/repair_budget.hpp"
#include "arcaea/execution/robustness.hpp"
#include <algorithm>
#include <set>
#include <tuple>

namespace arcaea::schedule::eda {
json complete_missing_continuous(const judgment::Source &s,const json &input,std::size_t maximum){
  NominalAcceptanceScope nominal;DrcOracle oracle(s);auto best=input;
  best.erase("signoff");best.erase("softwareAccepted");best["report"]=oracle.assess(best);
  // Explicit Tool-bound layouts keep their established repair adapter. This
  // completion only opens ordinary base-index episodes, never a new grant.
  if((input.contains("techniqueInvocations")&&!input.at("techniqueInvocations").empty())||
     (input.contains("supplement")&&!input.at("supplement").empty()))return best;
  const auto grants=derive_finger_grants(s);
  std::map<std::string,std::size_t> missing;
  for(const auto &issue:best.at("report").at("issues"))
    if((issue.at("rule")=="E001"||issue.at("rule")=="E006")&&!issue.at("sources").empty())++missing[issue.at("sources")[0]];
  std::vector<std::size_t> pending;
  for(std::size_t oi=0;oi<s.objects.size();++oi)if(missing.count(s.objects[oi].id)&&
      (s.objects[oi].kind=="hold"||s.objects[oi].kind=="arc"))pending.push_back(oi);
  std::stable_sort(pending.begin(),pending.end(),[&](auto a,auto b){
    return std::tuple{s.objects[a].kind!="hold",-int(missing[s.objects[a].id]),s.objects[a].time}<
           std::tuple{s.objects[b].kind!="hold",-int(missing[s.objects[b].id]),s.objects[b].time};
  });
  json audit=best.value("continuousCompletionAudit",json::array());std::size_t probes=0;
  std::vector<std::string> opened;
  const double quantum=judgment::definition("judgment").at("dye").at("replayStepMs");
  auto judgments=[](const json &r){std::set<std::string> ids;for(const auto &h:r.at("judgmentHits"))ids.insert(h.at("judgment"));return ids;};
  auto contains=[](const auto &a,const auto &b){return std::includes(a.begin(),a.end(),b.begin(),b.end());};
  try{for(auto oi:pending){
    if(probes>=maximum||optional_work_exhausted())break;
    const auto &o=s.objects[oi];bool remains=false;
    for(const auto &issue:best.at("report").at("issues"))if(!issue.at("sources").empty()&&issue.at("sources")[0]==o.id)remains=true;
    if(!remains||o.ticks.empty())continue;
    std::set<double> starts{o.time};
    for(auto w:s.windows(s.ticks[o.ticks.front()])){starts.insert(w[0]);starts.insert((w[0]+w[1])/2);}
    std::vector<std::string> fingers{"L.index","R.index"};
    if(o.kind=="arc"&&required_arc_hand(int(o.arc.color))=="R")std::reverse(fingers.begin(),fingers.end());
    bool completed=false;
    for(const auto &finger:fingers){if(completed)break;
      for(double begin:starts){
       if(completed)break;
       const double end=o.end+quantum;
        if(probes>=maximum||optional_work_exhausted())break;
        if(end<=begin||!s.present(o,begin))continue;
        bool occupied=false;
        for(const auto &c:best.at("contacts"))if(c.at("finger")==finger&&c.at("startMs").get<double>()<end&&c.at("endMs").get<double>()>begin)occupied=true;
        if(occupied)continue;
        json path=json::array();std::set<double> clocks{begin,end};
        if(o.kind=="arc"){
          for(double t=begin+quantum;t<end;t+=quantum)clocks.insert(t);
          for(auto ti:o.ticks)if(s.ticks[ti].time>begin&&s.ticks[ti].time<end)clocks.insert(s.ticks[ti].time);
        }
        for(double t:clocks)path.push_back({{"timeMs",t},{"point",s.target(o,t)}});
        std::string id="native-continuous/"+o.id+"/"+finger;
        while(std::any_of(best.at("contacts").begin(),best.at("contacts").end(),[&](const auto &c){return c.at("id")==id;}))id+="/next";
        auto candidate=best;candidate["contacts"].push_back({{"id",id},{"finger",finger},{"startMs",begin},{"endMs",end},
          {"sources",{o.id}},{"pressSource",nullptr},{"path",std::move(path)}});
        ++probes;auto report=oracle.assess(candidate);const auto &old=best.at("report");
        const auto before=judgments(old),after=judgments(report);
        const bool ledger=after.size()>before.size()&&contains(after,before)&&
          contains(stable_rule_events(old),stable_rule_events(report))&&
          contains(stable_event_rows(old.at("timelineAudit").at("ambiguities")),stable_event_rows(report.at("timelineAudit").at("ambiguities")))&&
          contains(stable_event_rows(report.at("timelineAudit").at("physicalInputConsumptions")),stable_event_rows(old.at("timelineAudit").at("physicalInputConsumptions")));
        auto policy=assess_finger_scope(s,candidate,grants,report,arc_hand_violations(s,candidate,report));
        auto motion=review_route_motion(candidate);
        const bool accepted=ledger&&policy.value("fingerScopeSupported",false)&&policy.value("sameHandGeometryCompliant",false)&&
          motion.at("invalidRouteConditions")==0&&motion.at("route").at("untimedDisplacements")==0;
        audit.push_back({{"source",o.id},{"finger",finger},{"startMs",begin},{"endMs",end},{"accepted",accepted},
          {"beforeMissing",s.ticks.size()-before.size()},{"afterMissing",s.ticks.size()-after.size()},
          {"existingNativeLedgersPreserved",ledger},{"fingerScopeSupported",policy.value("fingerScopeSupported",false)},
          {"sameHandGeometryCompliant",policy.value("sameHandGeometryCompliant",false)},{"newAuxiliaryContacts",0},{"signoffIssued",false}});
        if(accepted){candidate["report"]=std::move(report);candidate["fingerPolicy"]=std::move(policy);best=std::move(candidate);opened.push_back(id);completed=true;break;}
      }
    }
  }
  // Release timing gets a separate bounded pass, after primary completion.
  // A long Source must not consume the next Source's acquisition budget.
  std::size_t release_probes=0;
  for(const auto &id:opened){
    if(release_probes>=8||optional_work_exhausted())break;
    auto ci=std::find_if(best["contacts"].begin(),best["contacts"].end(),[&](const auto &c){return c.at("id")==id;});
    double last=ci->at("startMs");
    for(const auto &h:best.at("report").at("judgmentHits"))if(h.at("contact")==id)last=std::max(last,h.at("timeMs").get<double>());
    for(const auto &h:best.at("report").at("timelineAudit").at("physicalInputConsumptions"))if(h.at("contact")==id)last=std::max(last,h.at("timeMs").get<double>()+8);
    double end=last+quantum;if(end>=ci->at("endMs").get<double>()||end<=ci->at("startMs").get<double>())continue;
    auto candidate=best;auto &c=candidate["contacts"][std::size_t(ci-best["contacts"].begin())];
    auto &path=c["path"];json clipped=json::array();
    for(std::size_t k=0;k<path.size();++k){
      if(path[k].at("timeMs").get<double>()<end){clipped.push_back(path[k]);continue;}
      auto point=path[k].at("point");if(k){double lo=path[k-1].at("timeMs"),hi=path[k].at("timeMs");
        for(int d=0;d<2;++d)point[d]=path[k-1].at("point")[d].get<double>()+(point[d].get<double>()-path[k-1].at("point")[d].get<double>())*(end-lo)/(hi-lo);}
      clipped.push_back({{"timeMs",end},{"point",point}});break;
    }
    c["endMs"]=end;c["path"]=std::move(clipped);++release_probes;auto report=oracle.assess(candidate);const auto &old=best.at("report");
    const bool ledger=contains(judgments(report),judgments(old))&&contains(stable_rule_events(old),stable_rule_events(report))&&
      contains(stable_event_rows(old.at("timelineAudit").at("ambiguities")),stable_event_rows(report.at("timelineAudit").at("ambiguities")))&&
      contains(stable_event_rows(report.at("timelineAudit").at("physicalInputConsumptions")),stable_event_rows(old.at("timelineAudit").at("physicalInputConsumptions")));
    auto policy=assess_finger_scope(s,candidate,grants,report,arc_hand_violations(s,candidate,report));auto motion=review_route_motion(candidate);
    const bool accepted=ledger&&policy.value("fingerScopeSupported",false)&&policy.value("sameHandGeometryCompliant",false)&&
      motion.at("invalidRouteConditions")==0&&motion.at("route").at("untimedDisplacements")==0;
    audit.push_back({{"contact",id},{"kind","actual-credit-tail-release"},{"endMs",end},{"accepted",accepted},{"signoffIssued",false}});
    if(accepted){candidate["report"]=std::move(report);candidate["fingerPolicy"]=std::move(policy);best=std::move(candidate);}
  }
  }catch(const RepairDeadlineReached &){audit.push_back({{"status","work-budget-exhausted"},{"signoffIssued",false}});}
  best["continuousCompletionAudit"]=std::move(audit);return best;
}
json remove_unused_auxiliary(const judgment::Source &s,const json &input,std::size_t maximum){
  NominalAcceptanceScope nominal;DrcOracle oracle(s);const auto grants=derive_finger_grants(s);auto best=input;
  auto assess_actual=[&](json &plan){
    // A label-free replay owns the observed down targets. Export those
    // presentation labels before the unchanged J007 declaration audit;
    // otherwise every correctly consumed down looks falsely unresolved.
    auto observed=oracle.assess(physical_layout(plan));std::map<std::string,std::size_t> indices;
    for(std::size_t i=0;i<plan.at("contacts").size();++i){auto &c=plan["contacts"][i];indices[c.at("id")]=i;c["pressSource"]=nullptr;}
    for(const auto &event:observed.at("timelineAudit").at("physicalInputConsumptions"))if(event.contains("contact")){
      auto found=indices.find(event.at("contact"));if(found!=indices.end())plan["contacts"][found->second]["pressSource"]=event.at("source");
    }
    return oracle.assess(plan);
  };
  best.erase("signoff");best.erase("softwareAccepted");best["report"]=assess_actual(best);
  auto policy=[&](const json &p,const json &r){return assess_finger_scope(s,p,grants,r,arc_hand_violations(s,p,r));};
  auto ids=[](const json &r){std::set<std::string> out;for(const auto &h:r.at("judgmentHits"))out.insert(h.at("judgment"));return out;};
  auto contains=[](const auto &a,const auto &b){return std::includes(a.begin(),a.end(),b.begin(),b.end());};
  auto retained_issue_allowance=[](const json &report){
    // Removing an idle contact can change why an already missing tick
    // lacked support. Keep the scored tick and its clock as the identity.
    auto allowed=stable_rule_events(report);
    for(auto issue:report.at("issues"))if(issue.at("rule")=="E006"){
      issue["rule"]="E001";
      issue["reason"]="Missing judgment on the common timeline";
      allowed.insert(stable_event_key(std::move(issue)));
    }
    return allowed;
  };
  auto supported=policy(best,best.at("report"));json audit=best.value("unusedAuxiliaryCleanup",json::array());
  std::set<std::string> activating_contacts;
  for(const auto &hold:best.at("report").at("timelineAudit").at("holdActivations"))
    activating_contacts.insert(hold.at("contact"));
  std::vector<std::string> unused;
  for(const auto &e:supported.at("extraEpisodes"))if(e.at("admissionSources").empty()&&
      e.at("incidentalContinuousSources").empty()&&e.at("holdActivationSources").empty()&&e.at("carrierAcquisitionSources").empty()&&
      !activating_contacts.count(e.at("contact")))unused.push_back(e.at("contact"));
  std::size_t checked=0;
  for(const auto &id:unused){
    if(checked++>=maximum)break;auto candidate=best;auto &contacts=candidate["contacts"];
    contacts.erase(std::remove_if(contacts.begin(),contacts.end(),[&](const auto &c){return c.at("id")==id;}),contacts.end());
    auto report=assess_actual(candidate);const auto &old=best.at("report");
    const bool ledger=contains(ids(report),ids(old))&&contains(retained_issue_allowance(old),stable_rule_events(report))&&
      contains(stable_event_rows(old.at("timelineAudit").at("ambiguities")),stable_event_rows(report.at("timelineAudit").at("ambiguities")))&&
      contains(report.at("timelineAudit").at("holdStartedSources").get<std::set<std::string>>(),
        old.at("timelineAudit").at("holdStartedSources").get<std::set<std::string>>())&&
      stable_event_rows(old.at("timelineAudit").at("physicalInputConsumptions"))==stable_event_rows(report.at("timelineAudit").at("physicalInputConsumptions"));
    const auto before=review_route_motion(best),after=review_route_motion(candidate);
    const bool accepted=ledger&&after.at("invalidRouteConditions").get<int>()<=before.at("invalidRouteConditions").get<int>()&&
      after.at("yellowRegionCount").get<int>()<=before.at("yellowRegionCount").get<int>();
    audit.push_back({{"contact",id},{"removed",accepted},{"actualDutyEmpty",true},{"nativeLedgersPreserved",ledger},{"signoffIssued",false}});
    if(accepted){candidate["report"]=std::move(report);best=std::move(candidate);}
  }
  best["fingerPolicy"]=policy(best,best.at("report"));best["unusedAuxiliaryCleanup"]=std::move(audit);return best;
}

}
