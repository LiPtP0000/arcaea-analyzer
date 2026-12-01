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
struct Gap {std::string finger;double begin,end;};
struct Proposal {const judgment::Tick *tick;std::string finger,id;double time,work;judgment::Point point;double start=0,end=0;bool following=false;std::vector<judgment::Interval> control_windows{};double free_begin=0,free_end=0;std::size_t potential=0;std::vector<std::size_t> chain{};};
std::optional<json> recover(const judgment::Source &s,const json &input,json &audit,int &proposals,bool following){
  const auto settings=judgment::definition("execution").at("search").at("replayRepair").value(following?"idleGapFollowing":"idleWindowRecovery",json::object());
  if(!settings.value("enabled",false)||proposals>=settings.value("maximumNominalProposals",4))return {};
  auto boundary=freeze_extra_boundary(s,input);if(!boundary.supported)return {};
  const auto &old=input.at("report");auto old_hits=hits(old),old_risks=risks(old),old_hard=hard(old),old_ambiguities=ambiguities(old);
  if(old_hits.size()==s.ticks.size())return {};
  double phase=judgment::definition("techniques").at("margin").at("phaseMs"),dwell=judgment::definition("techniques").at("necessaryPress").at("maximumEpisodeMs");
  std::vector<Gap> gaps;std::string anchor="L.index";double first=std::numeric_limits<double>::infinity();
  for(const auto &c:input.at("contacts"))if(c.at("startMs").get<double>()<first){repair_checkpoint();first=c.at("startMs");anchor=c.at("finger");}
  for(const std::string finger:{"L.index","R.index"}){
    std::vector<const json*> cs;for(const auto &c:input.at("contacts"))if(c.at("finger")==finger)cs.push_back(&c);
    std::sort(cs.begin(),cs.end(),[](auto a,auto b){return a->at("startMs").template get<double>()<b->at("startMs").template get<double>();});
    double end=-std::numeric_limits<double>::infinity();
    for(auto c:cs){gaps.push_back({finger,end,c->at("startMs")});end=std::max(end,c->at("endMs").get<double>());}
    gaps.push_back({finger,end,std::numeric_limits<double>::infinity()});
  }
  auto make=[&](const Proposal &p,double us,double ds){
    double start=(p.following?p.start:p.time-phase)+ds,end=(p.following?p.end:p.time+phase+dwell)+us;
    json path=json::array();
    auto point=[&](double t){
      if(!p.following)return p.point;
      auto oi=p.tick->object;
      for(auto next:p.chain){if(s.objects[next].time<=t)oi=next;else break;}
      return s.target(s.objects[oi],t);
    };
    path.push_back({{"timeMs",start},{"point",point(start)}});
    if(p.following){double step=4.;
      for(double t=start+step;t<end-eps;t+=step)path.push_back({{"timeMs",t},{"point",point(t)}});
    }
    path.push_back({{"timeMs",end},{"point",point(end)}});
    json source_ids=json::array();source_ids.push_back(s.objects[p.tick->object].id);for(auto oi:p.chain)if(oi!=p.tick->object)source_ids.push_back(s.objects[oi].id);
    json cs=input.at("contacts");cs.push_back({{"id",p.id},{"finger",p.finger},{"startMs",start},{"endMs",end},
      {"pressSource",nullptr},{"sources",source_ids},{"judgmentHits",json::array()},{"method",p.following?"idle-gap-source-following":"window-local-stationary-control"},
      {"path",std::move(path)}});
    return json{{"format","execution-plan/2"},{"contacts",std::move(cs)}};
  };
  std::vector<Proposal> choices;int eligible=0;
  for(const auto &tick:s.ticks){repair_checkpoint();
    if(old_hits.count(tick.id))continue;const auto &o=s.objects[tick.object];if(o.kind!="arc"&&o.kind!="hold")continue;
    std::vector<judgment::Interval> components;
    if(following){
      std::vector<judgment::Interval> all;for(auto ti:o.ticks)for(auto w:s.windows(s.ticks[ti]))all.push_back(w);
      std::sort(all.begin(),all.end());for(auto w:all){
        if(components.empty()||w[0]>components.back()[1]+eps)components.push_back(w);
        else components.back()[1]=std::max(components.back()[1],w[1]);
      }
    }
    bool found=false;
    for(const std::string finger:{"L.index","R.index"}){
      std::optional<double> earliest;double extended_end=0,free_begin=0,free_end=0;
      for(const auto &gap:gaps)if(gap.finger==finger)for(auto w:s.windows(tick)){repair_checkpoint();
        // Independent endpoint shifts leave an ordinary dwell-sized gap at
        // both neighboring episodes and preserve the complete Source window.
        double lo=std::max(w[0]+phase,gap.begin+2*phase+dwell),hi=std::min(w[1]-phase,gap.end-2*phase-2*dwell);
        if(lo<=hi&&(!earliest||lo<*earliest)){
          double end=lo+phase+dwell;
          if(following){
            auto component=std::find_if(components.begin(),components.end(),[&](auto c){return c[0]<=lo&&c[1]>=lo;});
            if(component==components.end())continue;
            end=std::min({component->at(1)+phase,gap.end-phase-dwell,lo-phase+settings.value("maximumEpisodeMs",1200.)});
            if(end<=lo+phase+dwell+eps)continue;
          }
          earliest=lo;extended_end=end;free_begin=gap.begin;free_end=gap.end;
        }
      }
      if(!earliest)continue;
      found=true;Proposal p{&tick,finger,"idle-window-"+tick.id+"-"+finger,*earliest,0,s.target(o,*earliest)};
      p.start=*earliest-phase;p.end=extended_end;p.following=following;
      p.control_windows=components;p.free_begin=free_begin;p.free_end=free_end;
      if(following){
        p.chain.push_back(tick.object);
        if(o.kind=="arc"){
          auto previous=tick.object;
          while(true){
            std::size_t next=s.objects.size();double earliest_next=1e100;
            for(auto oi:s.arc_objects){const auto &n=s.objects[oi];const auto &prev=s.objects[previous];
              if(n.kind!="arc"||n.arc.color!=o.arc.color||n.time<=prev.time||n.time>prev.end+4*phase||n.time>=p.start+settings.value("maximumEpisodeMs",12000.))continue;
              bool missing=false;for(auto ti:n.ticks)if(!old_hits.count(s.ticks[ti].id))for(auto w:s.windows(s.ticks[ti]))if(w[0]<free_end-2*phase-dwell&&w[1]>p.start+phase)missing=true;
              if(missing&&n.time<earliest_next){next=oi;earliest_next=n.time;}
            }
            if(next==s.objects.size())break;
            double end=p.end;for(auto ti:s.objects[next].ticks)for(auto w:s.windows(s.ticks[ti]))end=std::max(end,w[1]+phase);
            end=std::min({end,free_end-phase-dwell,p.start+settings.value("maximumEpisodeMs",12000.)});
            if(end<=p.end)break;p.chain.push_back(next);p.end=end;previous=next;
          }
        }
        for(auto oi:p.chain)for(auto ti:s.objects[oi].ticks)if(!old_hits.count(s.ticks[ti].id))for(auto w:s.windows(s.ticks[ti]))
          if(w[0]<=p.end-phase&&w[1]>=p.start+phase){++p.potential;break;}
      }
      if(following)p.id="idle-follow-"+tick.id+"-"+finger;
      while(std::any_of(input.at("contacts").begin(),input.at("contacts").end(),[&](const json &c){return c.at("id")==p.id;}))p.id+="-next";
      p.work=following?0:demands(s,make(p,0,0)).at("cost").at("total").get<double>();choices.push_back(std::move(p));
    }
    if(found&&++eligible>=settings.value("maximumEligibleTargets",8)&&!following)break;
  }
  if(following){
    // A run of early missing ticks must not consume every source proposal.
    // Rank geometric gain before allocating/encoding full candidate plans;
    // keep the best window per source/finger, then evaluate the fixed shortlist.
    std::stable_sort(choices.begin(),choices.end(),[&](const Proposal &a,const Proposal &b){
      if(a.potential!=b.potential)return a.potential>b.potential;
      if(a.tick->time!=b.tick->time)return a.tick->time<b.tick->time;
      return a.finger!=b.finger&&a.finger==anchor;
    });
    std::set<std::pair<std::size_t,std::string>> seen;std::vector<Proposal> selected;
    for(auto &p:choices){
      if(!seen.emplace(p.tick->object,p.finger).second)continue;
      selected.push_back(std::move(p));
      if(selected.size()>=std::size_t(std::max(1,settings.value("maximumEligibleTargets",8))))break;
    }
    choices=std::move(selected);
    for(auto &p:choices)p.work=demands(s,make(p,0,0)).at("cost").at("total");
  }
  std::stable_sort(choices.begin(),choices.end(),[&](const Proposal &a,const Proposal &b){
    if(following&&a.potential!=b.potential)return a.potential>b.potential;
    if(a.work!=b.work)return a.work<b.work;
    if(a.tick->time!=b.tick->time)return a.tick->time<b.tick->time;
    if(a.finger!=b.finger)return a.finger==anchor;
    return a.tick->id<b.tick->id;
  });
  auto valid=[&](const json &plan,const json &r,const std::set<std::string> &nominal,const Proposal &p){
    auto now=hits(r);return preserves_extra_boundary(s,boundary,plan,r)&&now.count(p.tick->id)&&includes(now,old_hits)&&includes(now,nominal)&&includes(old_risks,risks(r))&&includes(old_hard,hard(r))&&
      includes(old_ambiguities,ambiguities(r))&&r.at("issues").size()<old.at("issues").size()&&
      r.at("timelineAudit").at("ambiguities").size()<=old.at("timelineAudit").at("ambiguities").size()&&r.at("physicalContactPeak").get<int>()<=old.at("physicalContactPeak").get<int>();
  };
  struct Candidate {Proposal proposal;json plan,witness;};std::vector<Candidate> candidates;
  for(const auto &original:choices){
    if(proposals>=settings.value("maximumNominalProposals",4))break;++proposals;
    for(int inset=0;inset<(following?4:1);++inset){
    auto p=original;p.start+=(inset&1)?phase:0.;p.end-=(inset&2)?phase:0.;
    if(following&&p.end-p.start<=2*phase+dwell)continue;
    auto candidate=make(p,0,0);candidate["report"]=check(s,candidate);const auto &r=candidate.at("report");auto nominal=hits(r);
    json witness={{"judgment",p.tick->id},{"source",s.objects[p.tick->object].id},{"finger",p.finger},{"nominalCentreMs",p.time},{"point",p.point},
      {"following",p.following},{"endpointInsetMs",{p.start-original.start,original.end-p.end}},{"episodeMs",{p.start,p.end}},
      {"potentialMissingWindowIntersections",p.potential},
      {"sourceWindowComponents",p.control_windows},{"actualFreeGapMs",{std::isfinite(p.free_begin)?json(p.free_begin):json(nullptr),std::isfinite(p.free_end)?json(p.free_end):json(nullptr)}},
      {"sourceWindows",s.windows(*p.tick)},{"hitsBefore",old_hits.size()},{"hitsAfter",nominal.size()},{"errorsBefore",old.at("issues").size()},
      {"errorsAfter",r.at("issues").size()},{"W",p.work},{"allContactsBaseIndices",!boundary.hasExtras},{"phaseVariants",json::array()}};
    if(valid(candidate,r,nominal,p))candidates.push_back({p,std::move(candidate),std::move(witness)});
    else {witness["status"]="nominal-rejected";audit.push_back(std::move(witness));}
  }
  }
  std::stable_sort(candidates.begin(),candidates.end(),[](const Candidate &a,const Candidate &b){
    auto ea=a.plan.at("report").at("issues").size(),eb=b.plan.at("report").at("issues").size();return ea!=eb?ea<eb:a.proposal.work<b.proposal.work;
  });
  for(auto &candidate:candidates){
    auto nominal=hits(candidate.plan.at("report"));bool robust=true;
    for(double us:endpoint_shifts(phase)){OuterNominalReplay outer_probe(us!=0);if(!robust)break;for(double ds:endpoint_shifts(phase)){OuterNominalReplay outer_probe(ds!=0);
      auto changed=make(candidate.proposal,us,ds);auto r=check(s,changed);bool passed=valid(changed,r,nominal,candidate.proposal);
      candidate.witness["phaseVariants"].push_back({{"upShiftMs",us},{"downShiftMs",ds},{"hits",r.at("judgmentHits").size()},
        {"errors",r.at("issues").size()},{"risks",r.at("warnings").size()},{"preservesLedgerAndMargins",passed},{"preservesOldHits",includes(hits(r),old_hits)},{"preservesNominalHits",includes(hits(r),nominal)},{"preservesRisks",includes(old_risks,risks(r))},{"preservesHardIssues",includes(old_hard,hard(r))},{"preservesAmbiguities",includes(old_ambiguities,ambiguities(r))}});
      if(!passed){robust=false;break;}
    }}
    candidate.witness["status"]=robust?"replay-admissible":"phase-rejected";audit.push_back(std::move(candidate.witness));
    if(robust){auto result=input;result["contacts"]=std::move(candidate.plan["contacts"]);result["report"]=std::move(candidate.plan["report"]);return result;}
  }
  return {};
}
}
std::optional<json> recover_idle_index(const judgment::Source &s,const json &input,json &audit,int &proposals){return recover(s,input,audit,proposals,false);}
std::optional<json> recover_idle_following(const judgment::Source &s,const json &input,json &audit,int &proposals){return recover(s,input,audit,proposals,true);}
json recover_discrete_inputs(const judgment::Source &s,const json &input,bool repair_context){
  auto original=input;original["report"]=check(s,original);original["measurements"]=demands(s,original);
  const auto search=judgment::definition("execution").at("search");
  const auto settings=repair_context?search.at("replayRepair").at("missingDiscreteDownRecovery"):search.value("discreteInputRecovery",json::object());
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
    if(!repair_context&&down_shift!=0)now_risks.erase(proposal.tick->id);
    if(proposal.held){const auto &id=original.at("contacts").at(*proposal.held).at("id");double up=proposal.time-proposal.lead+up_shift;
      for(const auto &event:r.at("timelineAudit").at("dye"))if(event.at("kind")=="cooldown-start"&&event.value("contact",json(nullptr))==id&&std::abs(event.at("timeMs").get<double>()-up)<eps)return false;
    }
    return (!repair_context||r.at("physicalContactPeak").get<int>()<=old.at("physicalContactPeak").get<int>())&&now.count(proposal.tick->id)&&includes(now,old_hits)&&includes(now,nominal)&&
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
    const double down_probe=repair_context?std::min(phase,std::max(0.,pure-phase)):phase;
    for(double ds:endpoint_shifts(down_probe)){OuterNominalReplay outer_probe(ds!=0);if(!robust)break;for(double us:endpoint_shifts(phase)){OuterNominalReplay outer_probe(us!=0);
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
