#include "arcaea/execution/robustness.hpp"
#include "arcaea/execution/event_identity.hpp"
#include "arcaea/execution/repair_budget.hpp"
#include "arcaea/execution/recovery.hpp"
#include "arcaea/execution/schedule.hpp"
#include "arcaea/execution/roles.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
#include <set>

namespace arcaea::schedule {
namespace {
constexpr double eps=1e-7;
std::set<std::string> hits(const json &r){std::set<std::string> out;for(const auto &h:r.at("judgmentHits"))out.insert(h.at("judgment"));return out;}
std::set<std::string> risks(const json &r){std::set<std::string> out;if(red_repair_phase)return out;for(const auto &w:r.at("warnings"))if(w.at("rule")=="T002")out.insert(w.at("judgment"));return out;}
std::set<std::string> hard(const json &r){std::set<std::string> out;for(const auto &e:r.at("issues"))if(e.at("rule")!="E001"&&e.at("rule")!="E006")out.insert(e.at("rule").get<std::string>()+e.at("sources").dump());return out;}
std::set<std::string> ambiguities(const json &r){return stable_event_keys(r.at("timelineAudit").at("ambiguities"));}
bool includes(const std::set<std::string> &a,const std::set<std::string> &b){return std::includes(a.begin(),a.end(),b.begin(),b.end());}
judgment::Point path_point(const json &c,double t){
  const auto &p=c.at("path");auto i=std::upper_bound(p.begin(),p.end(),t,[](double x,const json &k){return x<k.at("timeMs").get<double>();});
  if(i==p.begin())return p.front().at("point").get<judgment::Point>();if(i==p.end())return p.back().at("point").get<judgment::Point>();
  const auto &a=*std::prev(i);double f=(t-a.at("timeMs").get<double>())/(i->at("timeMs").get<double>()-a.at("timeMs").get<double>());
  auto x=a.at("point").get<judgment::Point>(),y=i->at("point").get<judgment::Point>();return {x[0]+f*(y[0]-x[0]),x[1]+f*(y[1]-x[1])};
}
}
json recover_discrete_inputs(const judgment::Source &s,const json &input){
  auto original=input;original["report"]=check(s,original);original["measurements"]=demands(s,original);
  const auto search=judgment::definition("execution").at("search");
  const auto settings=search.value("discreteInputRecovery",json::object());
  const bool occupied=settings.value("occupiedControllers",json::object()).value("enabled",false);
  json audit=json::array();
  auto finish=[&](json result,const std::string &status,int applied){
    result["discreteInputRecovery"]={{"method",occupied?"whole-timeline-required-down/2":"whole-timeline-free-index-down/1"},{"status",status},{"appliedEpisodes",applied},
      {"audit",audit},{"evidenceScope","One added episode, at most one existing controller split; other contacts retained. Finite endpoint grid with prior plan fixed; no arbitrary/composed perturbation proof"},
      {"necessityProof",false},{"globalOptimalityClaim",false}};return result;
  };
  if(!settings.value("enabled",false))return finish(original,"disabled-by-rule",0);
  if(!s.issues.empty())return finish(original,"unsupported-source",0);
  // Do not silently compose independently admitted clock perturbations.
  if(input.value("discreteInputRecovery",json::object()).value("appliedEpisodes",0)>0)return input;
  auto boundary=freeze_extra_boundary(s,original);
  if(!boundary.supported)return finish(original,"physical-or-extra-boundary-unresolved",0);
  const auto &old=original.at("report");auto old_hits=hits(old),old_risks=risks(old),old_hard=hard(old),old_ambiguities=ambiguities(old);
  for(const auto &e:old.at("issues"))if(e.at("rule")=="E002"||e.at("rule")=="E003"||e.at("rule")=="E004"||e.at("rule")=="E005")return finish(original,"physical-timeline-unresolved",0);
  double phase=judgment::definition("techniques").at("margin").at("phaseMs"),dwell=judgment::definition("techniques").at("necessaryPress").at("maximumEpisodeMs");
  const double pure=judgment::definition("judgment").at("parameters").at("bigPureMs");
  double old_work=original.at("measurements").at("cost").at("total"),budget=old_work*judgment::definition("execution").at("cost").at("burdenBudget").get<double>();
  struct Down {const judgment::Tick *tick;std::string finger,id;double time,work;std::optional<std::size_t> held;double lead=0;};std::vector<Down> proposals;
  int eligible=0;std::size_t nominal_calls=0;
  std::set<std::string> continuous_sources,controllers;
  for(const auto &o:s.objects)if(o.kind=="arc"||o.kind=="hold")continuous_sources.insert(o.id);
  for(const auto &h:old.at("judgmentHits"))if(continuous_sources.count(h.at("source")))controllers.insert(h.at("contact"));
  auto make=[&](const Down &p,double ds,double us){
    auto plan=original;const auto &o=s.objects[p.tick->object];double start=p.time+ds,end=p.time+2*phase+dwell+us;
    if(p.held){
      const auto &old=original.at("contacts").at(*p.held);auto prefix=old,suffix=old;
      double up=p.time-p.lead+us,ret=start+dwell+phase;json a=json::array(),b=json::array();
      for(const auto &k:old.at("path"))if(k.at("timeMs").get<double>()<up)a.push_back(k);
      a.push_back({{"timeMs",up},{"point",path_point(old,up)}});
      b.push_back({{"timeMs",start},{"point",o.point}});b.push_back({{"timeMs",start+dwell},{"point",o.point}});
      b.push_back({{"timeMs",ret},{"point",path_point(old,ret)}});
      for(const auto &k:old.at("path"))if(k.at("timeMs").get<double>()>ret)b.push_back(k);
      prefix["endMs"]=up;prefix["path"]=std::move(a);prefix["method"]="required-down-controller-prefix";
      suffix["id"]=p.id;suffix["startMs"]=start;suffix["path"]=std::move(b);suffix["pressSource"]=o.id;suffix["method"]="required-down-controller-excursion";
      if(std::find(suffix.at("sources").begin(),suffix.at("sources").end(),json(o.id))==suffix.at("sources").end())suffix["sources"].push_back(o.id);
      plan["contacts"][*p.held]=std::move(prefix);plan["contacts"].push_back(std::move(suffix));return plan;
    }
    auto point=o.point;plan["contacts"].push_back({{"id",p.id},{"finger",p.finger},{"startMs",start},{"endMs",end},
      {"pressSource",o.id},{"sources",{o.id}},{"judgmentHits",json::array()},{"method","free-index-required-down"},
      {"path",json::array({json{{"timeMs",start},{"point",point}},json{{"timeMs",end},{"point",point}}})}});
    return plan;
  };
  for(const auto &tick:s.ticks){repair_checkpoint();
    const auto &o=s.objects[tick.object];if((o.kind!="tap"&&o.kind!="sky")||old_hits.count(tick.id))continue;
    bool available=false;
    for(const std::string f:{"L.index","R.index"})for(double shift:std::array<double,3>{0.,-(std::max(0.,pure-phase)),std::max(0.,pure-phase)}){
      double time=o.time+shift,lo=time-phase-dwell,hi=time+3*phase+2*dwell;bool free=true;
      for(const auto &c:original.at("contacts"))if(c.at("finger")==f&&c.at("startMs").get<double>()<hi-eps&&c.at("endMs").get<double>()>lo+eps){repair_checkpoint();free=false;break;}
      if(!free)continue;available=true;std::string id="recovered-down-"+tick.id+"-"+f;
      while(std::any_of(original.at("contacts").begin(),original.at("contacts").end(),[&](const json &c){return c.at("id")==id;}))id+="-next";
      Down p{&tick,f,id,time,0,{}};p.work=demands(s,make(p,0,0)).at("cost").at("total");
      if(std::none_of(proposals.begin(),proposals.end(),[&](const Down &p){return p.tick==&tick&&p.finger==f&&p.time==time;}))proposals.push_back(p);
    }
    if(occupied){
      double transfer=1000*judgment::definition("execution").at("cost").at("minimumTransferSeconds").get<double>();
      for(std::size_t ci=0;ci<original.at("contacts").size();++ci){const auto &c=original.at("contacts").at(ci);std::string f=c.at("finger");
        if((f!="L.index"&&f!="R.index")||!controllers.count(c.at("id")))continue;
        for(double lead:std::array<double,3>{2*phase+dwell,2*phase+transfer/2,2*phase+transfer}){
          double time=o.time;if(c.at("startMs").get<double>()+2*phase+dwell>=time-lead||c.at("endMs").get<double>()<=time+dwell+3*phase)continue;
          available=true;std::string id="recovered-excursion-"+tick.id+"-"+f;
          while(std::any_of(original.at("contacts").begin(),original.at("contacts").end(),[&](const json &a){return a.at("id")==id;}))id+="-next";
          Down p{&tick,f,id,time,0,ci,lead};p.work=demands(s,make(p,0,0)).at("cost").at("total");proposals.push_back(std::move(p));
        }
      }
    }
    if(available&&++eligible>=settings.value("maximumEligibleTargets",8))break;
  }
  std::stable_sort(proposals.begin(),proposals.end(),[](const Down &a,const Down &b){
    if(a.work!=b.work)return a.work<b.work;if(a.time!=b.time)return a.time<b.time;return a.finger<b.finger;
  });
  auto valid=[&](const json &p,const json &r,const Down &proposal,const std::set<std::string> &nominal,double down_shift,double up_shift){
    auto now=hits(r),now_risks=risks(r);
    // Nominal already checks this stationary point's spatial and temporal
    // probes. Reapplying a20ms temporal probe after a20ms grid shift would
    // claim40ms. Keep raw warnings; exclude only that duplicated comparison.
    if(down_shift!=0)now_risks.erase(proposal.tick->id);
    if(proposal.held){const auto &id=original.at("contacts").at(*proposal.held).at("id");double up=proposal.time-proposal.lead+up_shift;
      for(const auto &event:r.at("timelineAudit").at("dye"))if(event.at("kind")=="cooldown-start"&&event.value("contact",json(nullptr))==id&&std::abs(event.at("timeMs").get<double>()-up)<eps)return false;
    }
    return now.count(proposal.tick->id)&&includes(now,old_hits)&&includes(now,nominal)&&
      includes(old_risks,now_risks)&&includes(old_hard,hard(r))&&includes(old_ambiguities,ambiguities(r))&&
      r.at("issues").size()<old.at("issues").size()&&r.at("sourceIssues")==old.at("sourceIssues")&&
      r.at("timelineAudit").at("ambiguities").size()<=old.at("timelineAudit").at("ambiguities").size()&&
      preserves_extra_boundary(s,boundary,p,r);
  };
  struct Candidate {Down down;json plan,witness;};std::vector<Candidate> candidates;
  for(const auto &p:proposals){
    if(nominal_calls>=std::size_t(settings.value("maximumNominalProposals",12)))break;
    json witness={{"judgment",p.tick->id},{"source",s.objects[p.tick->object].id},{"scoreWeight",s.objects[p.tick->object].score},
      {"finger",p.finger},{"nominalDownMs",p.time},{"nominalUpMs",p.time+2*phase+dwell},{"W",p.work},{"fixedWorkBudget",budget},{"phaseVariants",json::array()}};
    witness["family"]=p.held?"occupied-controller-excursion":"free-index-down";
    if(p.held){witness["originalContact"]=original.at("contacts").at(*p.held).at("id");witness["nominalUpMs"]=p.time-p.lead;witness["controllerReleaseMs"]=p.time-p.lead;witness["controllerReturnMs"]=p.time+dwell+phase;}
    if(p.work>budget+eps){witness["status"]="work-budget-rejected";audit.push_back(std::move(witness));continue;}
    ++nominal_calls;auto candidate=make(p,0,0);candidate["report"]=check(s,candidate);auto nominal=hits(candidate.at("report"));
    if(!valid(candidate,candidate.at("report"),p,nominal,0,0)){witness["status"]="nominal-rejected";audit.push_back(std::move(witness));continue;}
    candidates.push_back({p,std::move(candidate),std::move(witness)});
  }
  std::stable_sort(candidates.begin(),candidates.end(),[](const Candidate &a,const Candidate &b){
    auto ea=a.plan.at("report").at("issues").size(),eb=b.plan.at("report").at("issues").size();return ea!=eb?ea<eb:a.down.work<b.down.work;
  });
  for(auto &candidate:candidates){
    auto nominal=hits(candidate.plan.at("report"));bool robust=true;
    for(double ds:endpoint_shifts(phase)){OuterNominalReplay outer_probe(ds!=0);if(!robust)break;for(double us:endpoint_shifts(phase)){OuterNominalReplay outer_probe(us!=0);
      auto variant=make(candidate.down,ds,us);auto r=check(s,variant);bool pass=valid(variant,r,candidate.down,nominal,ds,us);
      candidate.witness["phaseVariants"].push_back({{"downShiftMs",ds},{"upShiftMs",us},{"hits",r.at("judgmentHits").size()},{"errors",r.at("issues").size()},
        {"reportedRisks",r.at("warnings")},{"duplicateTemporalProbeJudgment",ds!=0&&risks(r).count(candidate.down.tick->id)?json(candidate.down.tick->id):json(nullptr)},{"preservesLedgerAndBoundary",pass}});
      if(!pass){robust=false;break;}
    }}
    candidate.witness["status"]=robust?"replay-admissible":"phase-rejected";audit.push_back(std::move(candidate.witness));
    if(robust){auto result=std::move(candidate.plan);result.erase("roleAlternativeClaims");result["measurements"]=demands(s,result);return finish(std::move(result),"recovered",1);}
  }
  return finish(original,occupied?"unresolved-no-admitted-required-down":"unresolved-no-admitted-free-index-down",0);
}
}
