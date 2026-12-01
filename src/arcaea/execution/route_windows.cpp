#include "arcaea/execution/robustness.hpp"
#include "arcaea/execution/event_identity.hpp"
#include "arcaea/execution/route_windows.hpp"
#include "arcaea/execution/schedule.hpp"
#include "arcaea/execution/roles.hpp"
#include "arcaea/execution/control_roles.hpp"
#include <algorithm>
#include <cmath>
#include <map>
#include <optional>
#include <set>
#include <tuple>

namespace arcaea::schedule {
namespace {
constexpr double eps=1e-7;
using judgment::Point;
bool base(const json &c){return c.at("finger")=="L.index"||c.at("finger")=="R.index";}
Point at(const json &c,double time){
  const auto &path=c.at("path");auto next=std::upper_bound(path.begin(),path.end(),time,[](double t,const json &k){return t<k.at("timeMs").get<double>();});
  if(next==path.begin())return path.front().at("point").get<Point>();
  if(next==path.end())return path.back().at("point").get<Point>();
  auto prior=std::prev(next);double a=prior->at("timeMs"),b=next->at("timeMs"),f=(time-a)/(b-a);
  auto p=prior->at("point").get<Point>(),q=next->at("point").get<Point>();return {p[0]+f*(q[0]-p[0]),p[1]+f*(q[1]-p[1])};
}
void knot(json &path,double t,Point p){path.push_back({{"timeMs",t},{"point",p}});}
std::set<std::string> hits(const json &r){std::set<std::string> out;for(const auto &h:r.at("judgmentHits"))out.insert(h.at("judgment"));return out;}
std::set<std::string> risks(const json &r){std::set<std::string> out;if(red_repair_phase)return out;for(const auto &w:r.at("warnings"))if(w.at("rule")=="T002")out.insert(w.at("judgment"));return out;}
std::set<std::string> issues(const json &r,bool continuous){std::set<std::string> out;for(const auto &e:r.at("issues")){
  auto rule=e.at("rule").get<std::string>();if((continuous&&rule=="E006")||(!continuous&&rule!="E001"&&rule!="E006"))out.insert(rule+e.at("sources").dump());
}return out;}
std::set<std::string> ambiguities(const json &r){return stable_event_keys(r.at("timelineAudit").at("ambiguities"));}
bool includes(const std::set<std::string> &a,const std::set<std::string> &b){return std::includes(a.begin(),a.end(),b.begin(),b.end());}
struct Recipe {std::size_t first,second;double start,rejoin,blend;bool window;std::string judgment;};
json exchange(const json &input,const Recipe &r,double start_shift,double rejoin_shift){
  auto result=input;const auto &a=input.at("contacts").at(r.first),&b=input.at("contacts").at(r.second);
  double start=r.start+start_shift,rejoin=r.rejoin+rejoin_shift;
  auto route=[&](std::size_t into,const json &own,const json &other){
    json path=json::array();for(const auto &k:own.at("path"))if(k.at("timeMs").get<double>()<start)path.push_back(k);
    knot(path,start,at(own,start));knot(path,start+r.blend,at(other,start+r.blend));
    double end=r.window?rejoin-r.blend:other.at("endMs").get<double>();
    for(const auto &k:other.at("path"))if(k.at("timeMs").get<double>()>start+r.blend&&k.at("timeMs").get<double>()<end)path.push_back(k);
    knot(path,end,at(other,end));
    if(r.window){knot(path,rejoin,at(own,rejoin));for(const auto &k:own.at("path"))if(k.at("timeMs").get<double>()>rejoin)path.push_back(k);}
    auto &c=result["contacts"][into];c["path"]=std::move(path);if(!r.window)c["endMs"]=end;
    c["method"]=r.window?"bounded-two-route-exchange":"paired-complete-suffix-exchange";
    // These are only declared search provenance. check reconstructs every hit.
    for(const auto &id:other.at("sources"))if(std::find(c.at("sources").begin(),c.at("sources").end(),id)==c.at("sources").end())c["sources"].push_back(id);
  };
  route(r.first,a,b);route(r.second,b,a);
  if(!r.window){auto left=a.at("finger"),right=b.at("finger");for(std::size_t i=0;i<result.at("contacts").size();++i){
    if(i==r.first||i==r.second)continue;auto &c=result["contacts"][i];
    if(c.at("startMs").get<double>()>=start-eps){if(c.at("finger")==left)c["finger"]=right;else if(c.at("finger")==right)c["finger"]=left;}
  }}return result;
}
json contact_changes(const json &before,const json &after){
  json out=json::array();for(std::size_t i=0;i<before.at("contacts").size();++i){
    const auto &a=before.at("contacts").at(i),&b=after.at("contacts").at(i);json changed=json::object();
    for(auto it=b.begin();it!=b.end();++it)if(!a.contains(it.key())||a.at(it.key())!=it.value())changed[it.key()]=it.value();
    if(!changed.empty())out.push_back({{"index",i},{"id",a.at("id")},{"set",changed}});
  }return out;
}
std::optional<std::string> margin_key(const judgment::Source &s,const json &plan,const json &report,const json &issue){
  if(issue.at("sources").size()!=2)return {};
  const auto &source_id=issue.at("sources")[0],&contact_id=issue.at("sources")[1];
  auto object=std::find_if(s.objects.begin(),s.objects.end(),[&](const auto &o){return o.id==source_id;});
  if(object==s.objects.end())return {};
  auto c=std::find_if(plan.at("contacts").begin(),plan.at("contacts").end(),[&](const json &v){return v.at("id")==contact_id;});
  if(c==plan.at("contacts").end())return {};
  double phase=judgment::definition("techniques").at("margin").at("phaseMs");
  std::map<std::string,const judgment::Tick*> ticks;for(const auto &t:s.ticks)ticks[t.id]=&t;
  std::map<std::string,json> witnesses;
  for(const auto &h:report.at("judgmentHits")){
    if(h.at("source")!=source_id||h.at("contact")!=contact_id||h.at("timeMs")!=issue.at("startMs"))continue;
    auto ti=ticks.find(h.at("judgment"));if(ti==ticks.end()||s.objects[ti->second->object].id!=source_id)return {};
    json windows=json::array();
    for(auto w:s.windows(*ti->second)){
      double lo=w[0]-phase,hi=w[1]+phase,a=std::max(lo,c->at("startMs").get<double>()),b=std::min(hi,c->at("endMs").get<double>());
      json trace={{"sourceWindowMs",w},{"expandedWindowMs",{lo,hi}},{"presenceMs",nullptr},{"path",json::array()}};
      if(a<=b){
        trace["presenceMs"]={a,b};trace["endOpen"]=c->at("endMs").get<double>()<=hi;
        auto &path=trace["path"];knot(path,a,at(*c,a));
        for(const auto &k:c->at("path"))if(k.at("timeMs").get<double>()>a&&k.at("timeMs").get<double>()<b)path.push_back(k);
        if(b>a)knot(path,b,at(*c,b));
      }
      windows.push_back(std::move(trace));
    }
    witnesses[h.at("judgment")]={{"judgment",h.at("judgment")},{"hitMs",h.at("timeMs")},{"pointAtHit",at(*c,h.at("timeMs"))},{"windows",windows}};
  }
  if(witnesses.empty())return {};
  json rows=json::array();for(const auto &[id,witness]:witnesses)rows.push_back(witness);
  json source_binding={{"id",source_id},{"kind",object->kind},{"timeMs",object->time},{"endMs",object->end},{"point",object->point},
    {"group",object->group},{"auxiliary",object->auxiliary}};
  if(object->kind=="arc")source_binding["geometry"]={{"x0",object->arc.x0},{"x1",object->arc.x1},{"y0",object->arc.y0},
    {"y1",object->arc.y1},{"curve",object->arc.curve},{"color",object->arc.color}};
  return json{{"rule","T003"},{"reason",issue.at("reason")},{"source",source_binding},{"startMs",issue.at("startMs")},
    {"endMs",issue.at("endMs")},{"actualMarginWitnesses",rows}}.dump();
}
}
std::optional<std::string> route_margin_witness_signature(const judgment::Source &s,const json &plan,const json &report,const json &issue){
  if(issue.at("rule")!="T003")return {};
  return margin_key(s,plan,report,issue);
}
std::set<std::string> route_structural_signatures(const judgment::Source &s,const json &plan,const json &report,bool identity_invariant_margins){
  // T003's optional exact geometric witness is proof data, separate from
  // stable problem identity. Preserve its anti-shortcut contract.
  auto out=stable_rule_keys(report,{"E001","E006","T003"});
  for(const auto &e:report.at("issues"))if(e.at("rule")=="T003"){
    if(identity_invariant_margins){auto key=margin_key(s,plan,report,e);if(key){out.insert(*key);continue;}}
    out.insert(stable_event_key(e));
  }return out;
}
json optimize_route_windows(const judgment::Source &s,const json &input){
  const auto options=judgment::definition("execution").at("search").value("routeWindowOptimization",json::object());
  auto best=input;json audit=json::array(),alternatives=json::array(),rejected=json::array();int proposals=0,replays=0,failed=0;
  bool applied=false,exhausted=false;std::string mode=options.value("mode",std::string("window"));
  auto finish=[&](const char *status){
    best["routeWindowOptimization"]={{"method","shared-state-two-route-window/1"},{"status",status},{"mode",mode},
      {"appliedWindows",applied?1:0},{"nominalProposals",proposals},{"replayChecks",replays},{"budgetExhausted",exhausted},
      {"failedRequirementsVisited",failed},{"audit",audit},{"admittedAlternatives",alternatives},
      {"identityInvariantMargins",options.value("identityInvariantMargins",false)},{"balancedCutPairs",options.value("balancedCutPairs",false)},
      {"rejectedImprovingCandidates",rejected},
      {"alternativeEncoding","Apply contact sets to the same complete input plan; independently replay to obtain all actual ledgers"},
      {"evidenceScope","Joint start/rejoin clock probes in the final-hand full plan; original episode clocks fixed"},
      {"priorStructuralClockComposition","not-certified"},{"globalOptimalityClaim",false},{"bAccepted",false}};return best;
  };
  if(input.value("routeWindowOptimization",json::object()).value("appliedWindows",0)>0){
    auto preserved=input;preserved["routeWindowOptimization"]["skipReason"]="existing-route-window-lineage-preserved";return preserved;
  }
  if(!options.value("enabled",false))return finish("disabled-by-rule");
  if(mode!="window"&&mode!="suffix")return finish("unsupported-experimental-mode");
  if(!s.issues.empty())return finish("unsupported-source");
  auto initial=input;initial["report"]=check(s,initial);best=initial;
  const auto &old=initial.at("report");for(const auto &e:old.at("issues")){
    auto rule=e.at("rule").get<std::string>();if(rule=="E002"||rule=="E003"||rule=="E004"||rule=="E005")return finish("invalid-physical-path-or-finger-timeline");
  }
  initial["measurements"]=demands(s,initial);best=initial;
  auto boundary=freeze_extra_boundary(s,initial,options.value("allowUnresolvedExtraDiagnostic",false));
  if(!boundary.supported)return finish("extra-boundary-unresolved");
  double phase=judgment::definition("techniques").at("margin").at("phaseMs"),blend=options.value("blendMs",20.);
  if(blend<=0||!std::isfinite(blend))return finish("invalid-blend-duration");
  const auto &cost=judgment::definition("execution").at("cost");double work0=initial.at("measurements").at("cost").at("total"),tail0=initial.at("measurements").at("tail2s");
  double work_budget=work0*cost.at("burdenBudget").get<double>(),tail_limit=tail0+cost.at("nearTieFraction").get<double>()*std::max(1.,tail0);
  bool invariant_margins=options.value("identityInvariantMargins",false);
  auto required=hits(old),old_risks=risks(old),old_hard=route_structural_signatures(s,initial,old,invariant_margins),old_dye=issues(old,true),old_ambiguities=ambiguities(old);
  int maximum=std::clamp(options.value("maximumNominalProposals",24),0,24),check_budget=std::clamp(options.value("maximumReplayChecks",216),0,216);
  int target_limit=std::clamp(options.value("maximumFailedRequirements",4),0,4);
  std::map<std::string,const judgment::Tick*> ticks;for(const auto &t:s.ticks)ticks[t.id]=&t;
  std::vector<const judgment::Tick*> targets;std::set<std::string> target_ids;
  for(const auto &e:old.at("issues"))if(e.at("rule")=="E006")for(const auto &id:e.at("sources")){
    auto t=ticks.find(id);if(t!=ticks.end()&&target_ids.insert(id).second&&targets.size()<std::size_t(target_limit))targets.push_back(t->second);
  }
  if(targets.empty())return finish("no-continuous-color-conflict");
  auto diagnose=[&](const json &p,const json &r,const std::set<std::string> &nominal){
    auto now=hits(r),current_risks=risks(r),hard=route_structural_signatures(s,p,r,invariant_margins),dye=issues(r,true),ambiguity=ambiguities(r);
    auto difference=[](const auto &a,const auto &b){json out=json::array();for(const auto &x:a)if(!b.count(x)&&out.size()<8)out.push_back(x);return out;};
    json d={{"lostOld",difference(required,now)},{"lostNominal",difference(nominal,now)},
      {"newRisks",difference(current_risks,old_risks)},{"newStructural",difference(hard,old_hard)},
      {"newColorFailures",difference(dye,old_dye)},{"newAmbiguities",difference(ambiguity,old_ambiguities)},
      {"sourceIssuesUnchanged",r.at("sourceIssues")==old.at("sourceIssues")},
      {"issueCountNonincreasing",r.at("issues").size()<=old.at("issues").size()},
      {"peakNonincreasing",r.at("physicalContactPeak").get<int>()<=old.at("physicalContactPeak").get<int>()},
      {"frozenExtrasPreserved",preserves_extra_boundary(s,boundary,p,r)}};
    bool pass=d.at("sourceIssuesUnchanged")&&d.at("issueCountNonincreasing")&&d.at("peakNonincreasing")&&d.at("frozenExtrasPreserved");
    for(const char *key:{"lostOld","lostNominal","newRisks","newStructural","newColorFailures","newAmbiguities"})if(!d.at(key).empty())pass=false;
    d["valid"]=pass;return d;
  };
  std::tuple<long long,std::size_t,double,double> best_score{0,old.at("issues").size(),work0,continuous_judgment_lateness(s,old)};
  int per_target=std::max(1,maximum/int(targets.size()));std::set<std::string> attempted;
  for(auto target:targets){
    ++failed;int spent=0;const auto &object=s.objects[target->object];if(object.kind!="arc")continue;
    auto windows=s.windows(*target);if(windows.empty())continue;
    std::set<double> starts{object.time,target->time-2*phase-blend,windows.front()[0]-2*phase-blend};
    std::map<std::string,double> latest;
    for(const auto &e:old.at("timelineAudit").at("dye"))if(e.at("color")==int(object.arc.color)&&e.at("timeMs").get<double>()<=target->time){
      latest[e.at("kind")]=e.at("timeMs");
    }
    for(const auto &[kind,time]:latest)starts.insert(time);
    for(std::size_t i=0;i<initial.at("contacts").size()&&spent<per_target&&proposals<maximum;++i){
      const auto &a=initial.at("contacts").at(i);if(!base(a))continue;
      for(std::size_t j=i+1;j<initial.at("contacts").size()&&spent<per_target&&proposals<maximum;++j){
        const auto &b=initial.at("contacts").at(j);if(!base(b)||a.at("finger")==b.at("finger"))continue;
        double begin=std::max(a.at("startMs").get<double>(),b.at("startMs").get<double>()),end=std::min(a.at("endMs").get<double>(),b.at("endMs").get<double>());
        if(begin>=windows.back()[1]||end<=windows.front()[0])continue;
        bool geometry=false;for(double time:{target->time,(windows.front()[0]+windows.back()[1])/2,windows.back()[1]}){
          if(begin<=time&&time<end&&(s.accepts(object,at(a,time),time)||s.accepts(object,at(b,time),time)))geometry=true;
        }if(!geometry)continue;
        std::set<double> rejoins{object.end+2*phase+blend,windows.back()[1]+2*phase+blend,end-2*phase-blend};
        for(const auto *contact:{&a,&b}){int count=0;for(const auto &k:contact->at("path"))if(k.at("timeMs").get<double>()>windows.back()[1]&&count++<2)rejoins.insert(k.at("timeMs").get<double>()+phase+blend);}
        std::vector<double> eligible_starts;for(double start:starts)if(start-phase>begin+eps&&start+phase+blend<end-eps)eligible_starts.push_back(start);
        std::vector<double> end_options(rejoins.begin(),rejoins.end());std::vector<std::pair<double,double>> cuts;
        if(options.value("balancedCutPairs",false)&&mode=="window"){
          for(std::size_t round=0;round<end_options.size();++round)for(std::size_t si=0;si<eligible_starts.size();++si)
            cuts.push_back({eligible_starts[si],end_options[(si+round)%end_options.size()]});
        }else for(double start:eligible_starts)for(double rejoin:end_options)cuts.push_back({start,rejoin});
        for(const auto &[start,rejoin]:cuts){if(spent>=per_target||proposals>=maximum)break;
            if(mode=="window"&&(rejoin+phase>=end-eps||rejoin-start<=2*blend+2*phase+eps))continue;
            std::string key=std::to_string(i)+":"+std::to_string(j)+":"+json(start).dump()+(mode=="window"?":"+json(rejoin).dump():"");
            if(!attempted.insert(key).second)continue;
            if(replays>=check_budget){exhausted=true;break;}
            ++spent;++proposals;Recipe recipe{i,j,start,rejoin,blend,mode=="window",target->id};
            auto candidate=exchange(initial,recipe,0,0);auto report=check(s,candidate);++replays;auto nominal=hits(report);
            json witness={{"contacts",{a.at("id"),b.at("id")}},{"judgment",target->id},{"intervalMs",{start,rejoin}},{"blendMs",blend},
              {"boundedRejoin",recipe.window},
              {"hits",nominal.size()},{"errors",report.at("issues").size()},{"phaseVariants",json::array()},{"status","rejected"}};
            auto remember=[&](const json &p,const json &r,const json &recipe){if(rejected.size()<4&&r.at("judgmentHits").size()>required.size())
              rejected.push_back({{"recipe",recipe},{"contactChanges",contact_changes(initial,p)},{"actualHits",r.at("judgmentHits").size()},{"actualIssues",r.at("issues").size()}});};
            witness["validation"]=diagnose(candidate,report,nominal);
            if(!nominal.count(target->id)||!witness.at("validation").at("valid").get<bool>()){
              witness["reason"]="nominal-ledger-risk-or-extra-boundary";remember(candidate,report,witness);audit.push_back(std::move(witness));continue;
            }
            candidate["report"]=report;candidate["measurements"]=demands(s,candidate);double work=candidate.at("measurements").at("cost").at("total"),tail=candidate.at("measurements").at("tail2s");
            witness["W"]=work;witness["tail2s"]=tail;
            if(work>work_budget+eps||tail>tail_limit+eps){witness["reason"]="fixed-input-work-or-pressure-budget";remember(candidate,report,witness);audit.push_back(std::move(witness));continue;}
            bool robust=true;
            for(double ss:endpoint_shifts(phase)){OuterNominalReplay outer_probe(ss!=0);if(!robust)break;for(double rs:endpoint_shifts(phase)){OuterNominalReplay outer_probe(rs!=0);
              // A full-suffix control has only one cut; retain the same common
              // nine-clock upper budget and record its redundant second clock.
              bool pass=true;std::size_t n=nominal.size(),errors=report.at("issues").size();json validation=witness.at("validation");
              if(ss!=0||rs!=0){if(replays>=check_budget){exhausted=true;robust=false;break;}
                auto p=exchange(initial,recipe,ss,rs);auto r=check(s,p);++replays;validation=diagnose(p,r,nominal);pass=validation.at("valid");n=r.at("judgmentHits").size();errors=r.at("issues").size();
                if(!pass){auto rejected_recipe=witness;rejected_recipe["startShiftMs"]=ss;rejected_recipe["rejoinShiftMs"]=rs;rejected_recipe["validation"]=validation;remember(p,r,rejected_recipe);}
              }
              witness["phaseVariants"].push_back({{"startShiftMs",ss},{"rejoinShiftMs",rs},{"valid",pass},{"hits",n},{"errors",errors},{"validation",validation}});
              if(!pass){robust=false;break;}
            }}
            if(robust){
              witness["status"]="replay-admissible";double late=continuous_judgment_lateness(s,report);
              auto score=std::tuple{-static_cast<long long>(nominal.size()-required.size()),report.at("issues").size(),work,late};
              json added=json::array();for(const auto &id:nominal)if(!required.count(id))added.push_back(id);
              alternatives.push_back({{"recipe",witness},{"contactChanges",contact_changes(initial,candidate)},{"newActualJudgments",added},{"W",work},{"tail2s",tail},{"D",late}});
              if(!applied||score<best_score){best_score=score;best=std::move(candidate);applied=true;}
            }else witness["reason"]=exhausted?"replay-budget-exhausted":"joint-cut-clock-conflict";
            audit.push_back(std::move(witness));
          }
      }
    }
    if(proposals>=maximum||exhausted)break;
  }
  exhausted=exhausted||proposals>=maximum||failed<int(targets.size());
  auto result=finish(applied?"reordered-routes":"unchanged");
  result["routeWindowOptimization"]["fixedWorkBudget"]=work_budget;result["routeWindowOptimization"]["fixedTailLimit"]=tail_limit;
  result["routeWindowOptimization"]["frozenExtras"]=extra_boundary_audit(boundary);
  return result;
}
}
