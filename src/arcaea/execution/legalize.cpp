#include "arcaea/execution/legalize.hpp"
#include "arcaea/execution/schedule.hpp"
#include "arcaea/execution/roles.hpp"
#include "arcaea/execution/entries.hpp"
#include "arcaea/execution/alternatives.hpp"
#include <algorithm>
#include <cmath>
#include <map>
#include <limits>
#include <set>

namespace arcaea::schedule {
namespace {
constexpr double eps=1e-7;
using judgment::Point;
Point at(const json &c,double t){
  const auto &p=c.at("path");auto i=std::upper_bound(p.begin(),p.end(),t,[](double x,const json &k){return x<k.at("timeMs").get<double>();});
  if(i==p.begin())return p.front().at("point").get<Point>();if(i==p.end())return p.back().at("point").get<Point>();
  auto j=std::prev(i);double a=j->at("timeMs"),b=i->at("timeMs"),f=(t-a)/(b-a);auto x=j->at("point").get<Point>(),y=i->at("point").get<Point>();return {x[0]+f*(y[0]-x[0]),x[1]+f*(y[1]-x[1])};
}
std::set<std::string> hits(const json &r){std::set<std::string> v;for(const auto &h:r.at("judgmentHits"))v.insert(h.at("judgment"));return v;}
std::set<std::string> risks(const json &r){std::set<std::string> v;for(const auto &h:r.at("warnings"))if(h.at("rule")=="T002")v.insert(h.at("judgment"));return v;}
std::set<std::string> hard(const json &r){std::set<std::string> v;for(const auto &e:r.at("issues"))if(e.at("rule")!="E001"&&e.at("rule")!="E006")v.insert(e.at("rule").get<std::string>()+e.at("sources").dump());return v;}
std::set<std::string> dye(const json &r){std::set<std::string> v;for(const auto &e:r.at("timelineAudit").at("ambiguities"))v.insert(json{{"kind",e.at("kind")},{"timeMs",e.at("timeMs")},{"sources",e.value("sources",json::array())}}.dump());return v;}
bool includes(const std::set<std::string> &a,const std::set<std::string> &b){return std::includes(a.begin(),a.end(),b.begin(),b.end());}
bool base_index(const json &c){return c.at("finger")=="L.index"||c.at("finger")=="R.index";}
int changes(const json &p){return p.value("pathLegalization",json::object()).value("appliedDetours",0)+p.value("entryOptimization",json::object()).value("appliedSplits",0)+p.value("handoffOptimization",json::object()).value("appliedHandoffs",0);}
json summary(const judgment::Source &s,const json &p){auto m=demands(s,p);const auto &r=p.at("report");return {{"errors",r.at("counts").at("error")},{"constraints",r.at("issues").size()+r.at("sourceIssues").size()+r.at("timelineAudit").at("ambiguities").size()},{"hits",r.at("judgmentHits").size()},{"risks",r.at("counts").at("risk")},{"ambiguities",r.at("timelineAudit").at("ambiguities").size()},{"physicalPeak",r.at("physicalContactPeak")},{"W",m.at("cost").at("total")},{"tail2s",m.at("tail2s")}};}
}
json polish_local_bridges(const judgment::Source &s,const json &input){
  const auto settings=judgment::definition("execution").at("search").value("pathLegalization",json::object()).value("bridgePolish",json::object());
  auto skip=[&](const char *reason){auto p=input;auto a=input.value("bridgePolish",json::object());if(a.empty())a={{"method","margin-safe-wider-detour-bridges/1"},{"status","skipped"},{"applied",false}};a["skipReason"]=reason;p["bridgePolish"]=std::move(a);return p;};
  if(!settings.value("enabled",false))return skip("disabled-by-rule");
  const auto meta=input.value("pathLegalization",json::object());if(!s.issues.empty()||meta.value("appliedDetours",0)!=1||changes(input)!=1||!meta.contains("audit"))return skip("requires-one-current-path-detour");
  FrozenExtraBoundary boundary;
  for(const auto &c:input.at("contacts"))if(!base_index(c)){
    if(!judgment::definition("execution").at("search").at("pathLegalization").value("frozenCertifiedExtras",json::object()).value("enabled",false))return skip("whole-two-index-scope-only");
    boundary=freeze_extra_boundary(s,input);if(!boundary.supported)return skip("extra-finger-necessity-or-boundary-unresolved");break;
  }
  const json *recipe=nullptr;for(const auto &a:meta.at("audit"))if(a.value("status",std::string())=="replay-admissible"){recipe=&a;break;}if(!recipe)return skip("no-current-source-recipe");
  auto oi=std::find_if(s.objects.begin(),s.objects.end(),[&](const auto &o){return o.id==recipe->at("source");});auto ti=std::find_if(s.ticks.begin(),s.ticks.end(),[&](const auto &t){return t.id==recipe->at("judgment");});
  if(oi==s.objects.end()||ti==s.ticks.end()||ti->object!=std::size_t(oi-s.objects.begin())||(oi->kind!="hold"&&oi->kind!="arc")||(oi->kind=="arc"&&(oi->arc.x0!=oi->arc.x1||oi->arc.y0!=oi->arc.y1)))return skip("recipe-does-not-match-current-Source");
  auto ci=std::find_if(input.at("contacts").begin(),input.at("contacts").end(),[&](const json &c){return c.at("id")==recipe->at("contact");});if(ci==input.at("contacts").end())return skip("recipe-contact-is-missing");
  const auto &contact=*ci;std::size_t index=std::size_t(ci-input.at("contacts").begin());double t=recipe->at("timeMs"),phase=judgment::definition("techniques").at("margin").at("phaseMs"),dwell=judgment::definition("techniques").at("necessaryPress").at("maximumEpisodeMs");Point target=s.target(*oi,t),claimed=recipe->at("point").get<Point>();bool in_window=false;for(auto w:s.windows(*ti))if(w[0]<=t&&t<=w[1])in_window=true;
  if(!base_index(contact))return skip("pinned-extra-is-not-a-polish-target");
  if(!in_window||compat::hypot(target[0]-claimed[0],target[1]-claimed[1])>eps)return skip("recipe-point-or-window-is-stale");
  auto interval=recipe->at("localIntervalMs").get<judgment::Interval>();if(input.value("bridgePolish",json::object()).contains("selectedIntervalMs"))interval=input.at("bridgePolish").at("selectedIntervalMs").get<judgment::Interval>();
  auto speed=[&](double left,double right){auto a=at(contact,left),b=at(contact,right);return std::max(compat::hypot(a[0]-target[0],a[1]-target[1])/(t-phase-left),compat::hypot(b[0]-target[0],b[1]-target[1])/(right-t-phase-dwell))*1000.;};
  if(interval[0]>=t-phase-eps||interval[1]<=t+phase+dwell+eps)return skip("invalid-old-bridge-interval");
  const auto &old=input.at("report");auto old_risks=risks(old),old_hard=hard(old),old_dye=dye(old),required=hits(old);if(!required.count(ti->id))return skip("selected-target-is-not-actually-hit");
  auto best=input;best["measurements"]=demands(s,best);double work0=best.at("measurements").at("cost").at("total"),tail0=best.at("measurements").at("tail2s"),tolerance=judgment::definition("execution").at("cost").at("nearTieFraction").get<double>()*std::max(1.,tail0),speed0=speed(interval[0],interval[1]),best_speed=speed0;json audit=json::array();bool applied=false;int attempts=0;
  for(double factor:settings.value("scaleFactors",std::vector<double>{2,4,8})){
    if(attempts++>=3)break;double left=std::max(contact.at("startMs").get<double>()+phase+dwell,t-phase-(phase+dwell)*factor),right=std::min(contact.at("endMs").get<double>()-phase,t+phase+dwell+(phase+dwell)*factor);
    if(left>interval[0]+eps||right<interval[1]-eps||left>=t-2*phase-eps||right<=t+2*phase+dwell+eps)continue;double peak=speed(left,right);if(peak>=best_speed-eps)continue;
    auto make=[&](double us,double ds){auto p=input;json path=json::array();for(const auto &k:contact.at("path"))if(k.at("timeMs").get<double>()<left)path.push_back(k);path.push_back({{"timeMs",left},{"point",at(contact,left)}});path.push_back({{"timeMs",t-phase+ds},{"point",target}});path.push_back({{"timeMs",t+phase+dwell+us},{"point",target}});path.push_back({{"timeMs",right},{"point",at(contact,right)}});for(const auto &k:contact.at("path"))if(k.at("timeMs").get<double>()>right)path.push_back(k);p["contacts"][index]["path"]=std::move(path);return p;};
    auto candidate=make(0,0);candidate["report"]=check(s,candidate);candidate["measurements"]=demands(s,candidate);auto nominal=hits(candidate.at("report"));double work=candidate.at("measurements").at("cost").at("total"),tail=candidate.at("measurements").at("tail2s"),best_work=best.at("measurements").at("cost").at("total"),best_tail=best.at("measurements").at("tail2s");
    auto valid=[&](const json &p,const json &r){auto now=hits(r);return includes(now,required)&&includes(now,nominal)&&includes(old_risks,risks(r))&&includes(old_hard,hard(r))&&includes(old_dye,dye(r))&&r.at("issues").size()<=old.at("issues").size()&&r.at("timelineAudit").at("ambiguities").size()<=old.at("timelineAudit").at("ambiguities").size()&&r.at("physicalContactPeak").get<int>()<=old.at("physicalContactPeak").get<int>()&&preserves_extra_boundary(s,boundary,p,r);};
    json witness={{"factor",factor},{"intervalMs",{left,right}},{"bridgePeakSpeed",peak},{"W",work},{"tail2s",tail},{"phaseVariants",json::array()}};bool robust=work<=best_work+eps&&tail<=std::min(tail0+tolerance,best_tail+tolerance)+eps&&valid(candidate,candidate.at("report"));
    if(robust)for(double us:{-phase,0.,phase}){if(!robust)break;for(double ds:{-phase,0.,phase}){auto p=make(us,ds);auto r=check(s,p);bool pass=valid(p,r);witness["phaseVariants"].push_back({{"upShiftMs",us},{"downShiftMs",ds},{"valid",pass},{"hits",r.at("judgmentHits").size()},{"errors",r.at("counts").at("error")}});if(!pass){robust=false;break;}}}
    witness["accepted"]=robust;audit.push_back(std::move(witness));if(robust){best=std::move(candidate);best_speed=peak;interval={left,right};required=nominal;applied=true;}
  }
  if(best.at("contacts")!=input.at("contacts"))best.erase("roleAlternativeClaims");
  auto previous=input.value("bridgePolish",json::object());
  if(!applied&&previous.value("applied",false)){best["bridgePolish"]=previous;best["bridgePolish"]["lastAttemptStatus"]="unchanged";best["bridgePolish"]["lastAttemptAudit"]=audit;return best;}
  best["bridgePolish"]={{"method","margin-safe-wider-detour-bridges/1"},{"status",applied?"improved":"unchanged"},{"applied",applied},{"selectedIntervalMs",interval},{"peakSpeedBefore",speed0},{"peakSpeedAfter",best_speed},{"speedUnit","analyzer-coordinate-units/second"},{"WBefore",work0},{"WAfter",best.at("measurements").at("cost").at("total")},{"tailBefore",tail0},{"tailAfter",best.at("measurements").at("tail2s")},{"audit",audit},{"globalOptimalityClaim",false}};if(boundary.hasExtras)best["bridgePolish"]["frozenExtraBoundary"]=extra_boundary_audit(boundary);return best;
}
json legalize_local_path(const judgment::Source &s,const json &input){
  const auto settings=judgment::definition("execution").at("search").value("pathLegalization",json::object());
  auto skip=[&](const char *reason){auto p=input;auto a=input.value("pathLegalization",json::object());if(a.empty())a={{"method","existing-contact-source-detour/1"},{"status","skipped"},{"appliedDetours",0}};a["skipReason"]=reason;p["pathLegalization"]=std::move(a);return p;};
  if(!settings.value("enabled",false))return skip("disabled-by-rule");if(input.value("pathLegalization",json::object()).value("appliedDetours",0)==1&&settings.value("bridgePolish",json::object()).value("enabled",false))return polish_local_bridges(s,input);if(changes(input)>0)return skip("one-structural-phase-lineage-limit");
  if(!s.issues.empty())return skip("unsupported-source");FrozenExtraBoundary boundary;
  for(const auto &c:input.at("contacts"))if(!base_index(c)){
    if(!settings.value("frozenCertifiedExtras",json::object()).value("enabled",false))return skip("whole-two-index-scope-only");
    boundary=freeze_extra_boundary(s,input);if(!boundary.supported)return skip("extra-finger-necessity-or-boundary-unresolved");break;
  }
  const auto &old=input.at("report");auto old_hits=hits(old),old_risks=risks(old),old_hard=hard(old),old_dye=dye(old);if(old_hits.size()==s.ticks.size())return skip("no-missing-source-judgment");
  double phase=judgment::definition("techniques").at("margin").at("phaseMs"),dwell=judgment::definition("techniques").at("necessaryPress").at("maximumEpisodeMs"),initial=demands(s,input).at("cost").at("total"),budget=initial*judgment::definition("execution").at("cost").at("burdenBudget").get<double>();
  json audit=json::array();int attempts=0,eligible=0;
  for(const auto &tick:s.ticks){
    if(old_hits.count(tick.id))continue;const auto &o=s.objects[tick.object];if(o.kind!="hold"&&o.kind!="arc")continue;
    if(o.kind=="arc"&&(o.arc.x0!=o.arc.x1||o.arc.y0!=o.arc.y1))continue;bool found=false;
    for(std::size_t ci=0;ci<input.at("contacts").size();++ci){const auto &c=input.at("contacts").at(ci);if(!base_index(c))continue;
      for(auto w:s.windows(tick)){
        double lo=std::max(w[0]+phase,c.at("startMs").get<double>()+3*phase+dwell),hi=std::min(w[1]-phase,c.at("endMs").get<double>()-3*phase-2*dwell);if(lo>hi)continue;found=true;
        std::vector<double> times;for(double t:{lo,(lo+hi)/2,hi})if(times.empty()||std::abs(times.back()-t)>eps)times.push_back(t);
        for(double t:times){
          if(attempts++>=settings.value("maximumNominalProposals",6))goto done;
          Point target=s.target(o,t);double left=t-2*phase-dwell,right=t+2*phase+2*dwell;
          auto make=[&](double us,double ds){auto p=input;auto &track=p["contacts"][ci];json path=json::array();for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()<left)path.push_back(k);
            path.push_back({{"timeMs",left},{"point",at(c,left)}});path.push_back({{"timeMs",t-phase+ds},{"point",target}});path.push_back({{"timeMs",t+phase+dwell+us},{"point",target}});path.push_back({{"timeMs",right},{"point",at(c,right)}});
            for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()>right)path.push_back(k);track["path"]=std::move(path);track["method"]="existing-contact-source-detour";return p;};
          auto nominal=make(0,0);nominal["report"]=check(s,nominal);auto nominal_hits=hits(nominal.at("report"));
          auto valid=[&](const json &p,const json &r){auto now=hits(r);return now.count(tick.id)&&includes(now,old_hits)&&includes(now,nominal_hits)&&includes(old_risks,risks(r))&&includes(old_hard,hard(r))&&includes(old_dye,dye(r))&&r.at("issues").size()<old.at("issues").size()&&r.at("timelineAudit").at("ambiguities").size()<=old.at("timelineAudit").at("ambiguities").size()&&r.at("physicalContactPeak").get<int>()<=old.at("physicalContactPeak").get<int>()&&preserves_extra_boundary(s,boundary,p,r);};
          json witness={{"judgment",tick.id},{"source",o.id},{"contact",c.at("id")},{"timeMs",t},{"point",target},{"sourceWindows",s.windows(tick)},{"localIntervalMs",{left,right}},{"nominalErrors",nominal.at("report").at("counts").at("error")},{"roleTrials",json::array()}};
          nominal["measurements"]=demands(s,nominal);
          if(!valid(nominal,nominal.at("report"))||nominal.at("measurements").at("cost").at("total").get<double>()>budget+eps){witness["status"]="nominal-rejected";audit.push_back(std::move(witness));continue;}
          std::vector<json> trials;auto roles=optimize_index_roles(s,nominal);if(roles.at("contacts")!=nominal.at("contacts"))trials.push_back(std::move(roles));trials.push_back(nominal);
          for(auto &candidate:trials){candidate["measurements"]=demands(s,candidate);double work=candidate.at("measurements").at("cost").at("total");if(work>budget+eps||!valid(candidate,candidate.at("report")))continue;
            auto final_hits=hits(candidate.at("report"));std::map<std::string,json> map;for(const auto &x:candidate.at("contacts"))map[x.at("id")]=x.at("finger");json trial={{"W",work},{"rolesChanged",candidate.at("contacts")!=nominal.at("contacts")},{"phaseVariants",json::array()}};bool robust=true;
            for(double us:{-phase,0.,phase}){if(!robust)break;for(double ds:{-phase,0.,phase}){auto p=make(us,ds);for(auto &x:p["contacts"])x["finger"]=map.at(x.at("id"));auto r=check(s,p);bool pass=valid(p,r)&&includes(hits(r),final_hits);trial["phaseVariants"].push_back({{"upShiftMs",us},{"downShiftMs",ds},{"valid",pass},{"hits",r.at("judgmentHits").size()},{"errors",r.at("counts").at("error")}});if(!pass){robust=false;break;}}}
            trial["accepted"]=robust;witness["roleTrials"].push_back(std::move(trial));
            if(robust){witness["status"]="replay-admissible";audit.push_back(std::move(witness));candidate.erase("roleAlternativeClaims");candidate["pathLegalization"]={{"method","existing-contact-source-detour/1"},{"status","improved"},{"appliedDetours",1},{"initialW",initial},{"fixedWorkBudget",budget},{"audit",audit},{"globalOptimalityClaim",false},{"evidenceScope","Historical search audit, not necessity or extra-finger admission"}};if(boundary.hasExtras)candidate["pathLegalization"]["frozenExtraBoundary"]=extra_boundary_audit(boundary);return settings.value("bridgePolish",json::object()).value("enabled",false)?polish_local_bridges(s,candidate):candidate;}
          }
          witness["status"]="final-role-phase-rejected";audit.push_back(std::move(witness));
        }
      }
    }
    if(found&&++eligible>=settings.value("maximumEligibleTargets",8))break;
  }
 done:
  auto result=input;result["pathLegalization"]={{"method","existing-contact-source-detour/1"},{"status","unresolved"},{"appliedDetours",0},{"initialW",initial},{"fixedWorkBudget",budget},{"audit",audit},{"globalOptimalityClaim",false}};return result;
}
json optimize_execution_phases(const judgment::Source &s,const json &input){
  struct Candidate {std::string phase;json plan,metrics;};std::vector<Candidate> candidates;auto add=[&](std::string phase,json p){p["measurements"]=demands(s,p);candidates.push_back({phase,p,summary(s,p)});};
  add("input",input);add("global-index-roles",optimize_index_roles(s,input));add("local-path-and-roles",legalize_local_path(s,input));add("deferred-entry-and-roles",optimize_deferred_entry(s,input));
  if(changes(input)==0)add("verified-handoff",optimize_role_handoff(s,input));
  double initial=candidates.front().metrics.at("W"),factor=judgment::definition("execution").at("cost").at("burdenBudget"),near=judgment::definition("execution").at("cost").at("nearTieFraction"),budget=initial*factor;std::size_t errors=std::numeric_limits<std::size_t>::max();
  const auto &old=input.at("report");auto old_hits=hits(old),old_risks=risks(old),old_hard=hard(old),old_dye=dye(old);
  std::vector<std::size_t> pool;json trace=json::array();
  for(std::size_t i=0;i<candidates.size();++i){const auto &c=candidates[i];const auto &r=c.plan.at("report");bool safe=includes(hits(r),old_hits)&&includes(old_risks,risks(r))&&includes(old_hard,hard(r))&&includes(old_dye,dye(r))&&r.at("timelineAudit").at("ambiguities").size()<=old.at("timelineAudit").at("ambiguities").size()&&r.at("physicalContactPeak").get<int>()<=old.at("physicalContactPeak").get<int>();bool allowed=safe&&c.metrics.at("W").get<double>()<=budget+eps;
    trace.push_back({{"phase",c.phase},{"metrics",c.metrics},{"withinOriginalBudgetAndSafety",allowed}});if(allowed){auto e=c.metrics.at("constraints").get<std::size_t>();errors=std::min(errors,e);pool.push_back(i);}}
  double minimum=std::numeric_limits<double>::infinity();for(auto i:pool)if(candidates[i].metrics.at("constraints")==errors)minimum=std::min(minimum,candidates[i].metrics.at("W").get<double>());std::size_t best=0;bool selected=false;
  for(auto i:pool){const auto &m=candidates[i].metrics;if(m.at("constraints")!=errors||m.at("W").get<double>()>minimum*factor+eps)continue;const auto &b=candidates[best].metrics;double t=m.at("tail2s"),old_t=b.at("tail2s"),tol=near*std::max(1.,old_t);if(!selected||t<old_t-tol||(std::abs(t-old_t)<=tol&&m.at("W").get<double>()<b.at("W").get<double>())){best=i;selected=true;}}
  auto result=std::move(candidates[best].plan);result["phaseOptimization"]={{"method","bounded-coupled-phase-portfolio/1"},{"selectedPhase",candidates[best].phase},{"initialW",initial},{"fixedWorkBudget",budget},{"minimumCandidateW",minimum},{"phases",trace},{"globalOptimalityClaim",false},{"composition","Alternatives originate from the same input; one selected experimental structural phase per lineage, without a compound perturbation claim"}};
  if(judgment::definition("execution").at("search").value("pathLegalization",json::object()).value("bridgePolish",json::object()).value("enabled",false))result=polish_local_bridges(s,result);
  return result;
}
}
