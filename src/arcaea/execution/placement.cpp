#include "arcaea/execution/placement.hpp"
#include "arcaea/execution/roles.hpp"
#include "arcaea/execution/schedule.hpp"
#include <algorithm>
#include <cmath>
#include <map>
#include <set>

namespace arcaea::schedule {
namespace {
constexpr double eps=1e-7,ry=2.5/8.5;
bool same_replay(const json &a,const json &b){
  for(const char *key:{"judgmentHits","issues","warnings","sourceIssues","timelineAudit","physicalContactPeak"})
    if(a.at(key)!=b.at(key))return false;
  return true;
}
}
json optimize_input_positions(const judgment::Source &s,const json &input){
  auto baseline=optimize_index_roles(s,input);
  const auto settings=judgment::definition("execution").at("search").value("postPlacement",json::object());
  auto skip=[&](const char *reason){
    baseline["positionOptimization"]={{"method","isolated-discrete-interior/1"},{"status","skipped"},{"reason",reason}};
    return baseline;
  };
  if(!settings.value("enabled",false))return skip("disabled-by-rule");
  if(!s.issues.empty())return skip("unsupported-source");
  if(input.at("contacts").empty())return skip("empty-plan");
  FrozenExtraBoundary boundary;
  for(const auto &c:input.at("contacts"))if(c.at("finger")!="L.index"&&c.at("finger")!="R.index"){
    const auto frozen=settings.value("frozenCertifiedExtras",json::object());
    if(!frozen.value("enabled",false))return skip("extra-finger-scope-is-preserved");
    boundary=freeze_extra_boundary(s,input,frozen.value("diagnosticOnly",json::object()).value("enabled",false));
    if(!boundary.supported)return skip("extra-finger-necessity-or-boundary-unresolved");break;
  }
  std::map<std::string,const judgment::Object*> objects;
  for(const auto &o:s.objects)objects[o.id]=&o;
  std::map<std::string,const judgment::Object*> actual_down;std::set<std::string> ambiguous_down,fragile_down;
  std::vector<std::pair<double,std::string>> down_events;
  for(const auto &h:input.at("report").at("judgmentHits")){
    const auto &o=*objects.at(h.at("source"));if(o.kind!="tap"&&o.kind!="sky")continue;
    std::string id=h.at("contact");if(actual_down.count(id))ambiguous_down.insert(id);actual_down[id]=&o;
    down_events.push_back({h.at("timeMs"),id});
  }
  for(const auto &w:input.at("report").at("warnings"))if(w.at("rule")=="T002")fragile_down.insert(w.at("source"));
  const auto margin=judgment::definition("techniques").at("margin");
  double phase=margin.at("phaseMs"),inset=ry*margin.at("spatialRadiusFraction").get<double>()*settings.value("interiorMarginMultiplier",2.);
  double begin=1e30,end=-1e30;
  for(const auto &c:input.at("contacts")){begin=std::min(begin,c.at("startMs").get<double>()-phase);end=std::max(end,c.at("endMs").get<double>()+phase);}
  // All continuous and auxiliary geometry matters, even with no score ticks.
  // Merge actual availability once; do not approximate by nominal tails.
  std::vector<judgment::Interval> occupied,merged;
  for(std::size_t oi=0;oi<s.objects.size();++oi){const auto &o=s.objects[oi];
    if(o.kind=="tap"||o.kind=="sky")continue;
    for(auto w:s.compute_windows(judgment::Tick{"",oi,begin,end,0,{}}))occupied.push_back(w);
  }
  std::sort(occupied.begin(),occupied.end());
  for(auto w:occupied){if(merged.empty()||merged.back()[1]<w[0]-eps)merged.push_back(w);else merged.back()[1]=std::max(merged.back()[1],w[1]);}
  auto free=[&](double a,double b){
    auto i=std::lower_bound(merged.begin(),merged.end(),a,[](const auto &w,double time){return w[1]<time;});
    return i==merged.end()||(*i)[0]>b;
  };
  auto candidate=input;json changes=json::array();
  constexpr double ground_top=(1+4.5*.4)/8.5;
  for(std::size_t i=0;i<candidate.at("contacts").size();++i){auto &c=candidate["contacts"][i];
    if(c.at("finger")!="L.index"&&c.at("finger")!="R.index")continue;
    std::string id=c.at("id");auto source=actual_down.find(id);if(source==actual_down.end()||ambiguous_down.count(id))continue;
    const auto &o=*source->second;
    double a=c.at("startMs"),b=c.at("endMs");if(b-a>8+eps||!free(a-phase,b+phase))continue;
    if(boundary.hasExtras){
      // This new frozen-extra family changes only genuinely isolated downs.
      // A coupled packet needs a separately checked joint-consumption family;
      // individual target acceptance cannot certify those perturbations.
      if(fragile_down.count(o.id))continue;
      bool coupled=false;for(const auto &[time,other]:down_events)if(other!=id&&std::abs(time-a)<=2*phase+eps){coupled=true;break;}
      if(coupled)continue;
    }
    bool pinned_overlap=false;
    for(const auto &extra:input.at("contacts"))if(extra.at("finger")!="L.index"&&extra.at("finger")!="R.index"&&
      extra.at("startMs").get<double>()<b+phase+eps&&extra.at("endMs").get<double>()>a-phase-eps){pinned_overlap=true;break;}
    if(pinned_overlap)continue;
    auto point=c.at("path").front().at("point").get<judgment::Point>();bool stationary=true;
    for(const auto &k:c.at("path"))if(k.at("point").get<judgment::Point>()!=point)stationary=false;
    if(!stationary)continue;
    auto target=point;
    target[1]=o.kind=="tap"?ground_top-inset:std::clamp(ground_top,o.point[1]-ry+inset,o.point[1]+ry-inset);
    bool robust=true;
    for(double dx:{-1.9/8.5*margin.at("spatialRadiusFraction").get<double>(),0.,1.9/8.5*margin.at("spatialRadiusFraction").get<double>()})
      for(double dy:{-ry*margin.at("spatialRadiusFraction").get<double>(),0.,ry*margin.at("spatialRadiusFraction").get<double>()})
        if(!s.accepts(o,{target[0]+dx,target[1]+dy},a))robust=false;
    if(!robust||target==point)continue;
    for(auto &k:c["path"])k["point"]=target;
    c["method"]="interior-discrete-target";
    changes.push_back({{"contact",c.at("id")},{"source",o.id},{"before",point},{"after",target},{"continuousFreeIntervalMs",{a-phase,b+phase}}});
  }
  if(changes.empty())return skip("no-isolated-discrete-targets");
  auto report=check(s,candidate);
  if(!same_replay(report,input.at("report")))return skip("independent-input-or-dye-replay-changed");
  if(!preserves_extra_boundary(s,boundary,candidate,report))return skip("frozen-extra-boundary-changed");
  candidate["report"]=std::move(report);candidate["measurements"]=demands(s,candidate);
  candidate=optimize_index_roles(s,candidate);
  if(!preserves_extra_boundary(s,boundary,candidate,candidate.at("report")))return skip("final-role-frozen-extra-boundary-changed");
  auto before=demands(s,baseline),after=demands(s,candidate);const auto &cost=judgment::definition("execution").at("cost");
  double old_work=before.at("cost").at("total"),new_work=after.at("cost").at("total");
  double old_tail=before.at("tail2s"),new_tail=after.at("tail2s");
  double minimum=std::min(old_work,new_work),budget=minimum*cost.at("burdenBudget").get<double>();
  if(input.contains("search")&&input.at("search").contains("objective")){
    minimum=std::min(minimum,input.at("search").at("objective").at("minimumCandidateBurden").get<double>());
    budget=minimum*cost.at("burdenBudget").get<double>();
  }
  double tolerance=cost.at("nearTieFraction").get<double>()*std::max(1.,old_tail);
  bool selected=new_work<=budget+eps&&(old_work>budget+eps||new_tail<old_tail-tolerance||(std::abs(new_tail-old_tail)<=tolerance&&new_work<old_work-eps));
  auto best=selected?std::move(candidate):std::move(baseline);
  best["positionOptimization"]={{"method","isolated-discrete-interior/1"},{"status",selected?"repositioned":"original-retained"},
    {"workBefore",old_work},{"workAfter",selected?new_work:old_work},{"tailBefore",old_tail},{"tailAfter",selected?new_tail:old_tail},
    {"candidateWork",new_work},{"candidateTail",new_tail},{"minimumCandidateBurden",minimum},{"changes",changes},
    {"actualInputAndDyeReplayUnchanged",true},{"continuousInputsPathsAndTimesUnchanged",true},{"inputBinding","fresh-native-actual-discrete-consumption"}};
  if(boundary.hasExtras)best["positionOptimization"]["frozenExtraBoundary"]=extra_boundary_audit(boundary);
  if(boundary.diagnosticOnly){best["positionOptimization"]["diagnosticOnly"]=true;best["positionOptimization"]["bAccepted"]=false;}
  return best;
}
}
