#include "arcaea/execution/policy.hpp"
#include "arcaea/execution/schedule.hpp"
#include "arcaea/execution/robustness.hpp"
#include "arcaea/execution/repair_budget.hpp"
#include "arcaea/execution/contact_scope.hpp"
#include "arcaea/execution/roles.hpp"
#include <algorithm>
#include <limits>

namespace arcaea::schedule {
namespace {
constexpr double eps=1e-7;
judgment::Point point_at(const json &c,double t){
  const auto &path=c.at("path");auto it=std::upper_bound(path.begin(),path.end(),t,[](double x,const json &k){return x<k.at("timeMs").get<double>();});
  if(it==path.begin())return path.front().at("point").get<judgment::Point>();if(it==path.end())return path.back().at("point").get<judgment::Point>();
  const auto &a=*std::prev(it);double u=(t-a.at("timeMs").get<double>())/(it->at("timeMs").get<double>()-a.at("timeMs").get<double>());
  auto p=a.at("point").get<judgment::Point>(),q=it->at("point").get<judgment::Point>();return {p[0]+u*(q[0]-p[0]),p[1]+u*(q[1]-p[1])};
}
json clip(const json &c,double a,double b){auto p=c;p["startMs"]=a;p["endMs"]=b;p["path"]=json::array({json{{"timeMs",a},{"point",point_at(c,a)}}});
  for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()>a&&k.at("timeMs").get<double>()<b)p["path"].push_back(k);
  p["path"].push_back({{"timeMs",b},{"point",point_at(c,b)}});return p;
}
std::set<std::string> hits(const json &r){std::set<std::string> ids;for(const auto &h:r.at("judgmentHits"))ids.insert(h.at("judgment"));return ids;}
// Prefix/suffix IDs describe one old physical controller. Normalize only those
// known aliases in comparison ledgers; the real report retains both episodes,
// every E007 event, Source/judgment identity and event multiplicity.
json comparison_report(json r,const json &aliases){
  auto rename=[&](json &value){if(value.is_string()){auto i=aliases.find(value.get<std::string>());if(i!=aliases.end())value=*i;}};
  for(const char *key:{"issues","warnings"})for(auto &e:r.at(key)){
    if(e.contains("contact"))rename(e["contact"]);if(e.contains("sources"))for(auto &id:e["sources"])rename(id);}
  for(auto &e:r["timelineAudit"]["ambiguities"]){if(e.contains("contact"))rename(e["contact"]);if(e.contains("contacts"))for(auto &id:e["contacts"])rename(id);}
  if(r.contains("arcHandActualEvents")){json ledger=json::object();
    for(const auto &entry:r["arcHandActualEvents"]["ledger"].items()){auto row=json::parse(entry.key());rename(row[0]);auto key=row.dump();ledger[key]=ledger.value(key,std::size_t(0))+entry.value().get<std::size_t>();}
    r["arcHandActualEvents"]["ledger"]=ledger;}
  return r;
}
std::set<std::string> physical(const json &r){std::set<std::string> ids;for(const auto &h:r.at("timelineAudit").at("physicalInputConsumptions"))ids.insert(h.at("source"));return ids;}
std::set<std::string> risks(const json &r){std::set<std::string> ids;for(const auto &e:r.at("warnings"))if(e.at("rule")=="T002"||e.at("rule")=="T003")ids.insert(stable_event_key(e));return ids;}
}
json recover_hold_activations(const judgment::Source &s,const json &input,const Necessity &necessity){
  auto best=input;json audit=best.value("holdActivationRecoveryAudit",json::array());
  const auto settings=judgment::definition("techniques").at("ergonomicSustainedOverlap");
  const int limit=settings.at("maximumActivationRepressProposals");
  const double phase=judgment::definition("techniques").at("margin").at("phaseMs"),dwell=judgment::definition("techniques").at("necessaryPress").at("maximumEpisodeMs");
  std::vector<std::size_t> pending;
  for(const auto &e:input.at("report").at("issues"))if(e.at("rule")=="E001")for(auto oi:s.hold_objects)if(s.objects[oi].id==e.at("sources")[0]&&std::find(pending.begin(),pending.end(),oi)==pending.end())pending.push_back(oi);
  int probes=0;
  try{for(auto oi:pending){repair_checkpoint();const auto &o=s.objects[oi];
    double deadline=std::numeric_limits<double>::infinity();std::vector<double> times{o.time+phase};
    for(const auto &e:best.at("report").at("issues"))if(e.at("rule")=="E001"&&e.at("sources")[0]==o.id){
      deadline=std::min(deadline,e.at("endMs").get<double>());times.push_back(e.at("startMs").get<double>()+phase);}
    if(!std::isfinite(deadline))continue;
    bool activated=false;for(const auto &c:best.at("contacts")){double t=c.at("startMs");if(t<=deadline&&s.accepts(o,point_at(c,t),t))activated=true;}
    if(activated)continue;
    auto boundary=freeze_extra_boundary(s,best);if(!boundary.supported)continue;
    bool done=false;
    for(double t:times){if(done||probes>=limit)break;if(t>deadline-phase||!s.present(o,t))continue;
      for(std::size_t ci=0;ci<best.at("contacts").size();++ci){const auto c=best.at("contacts")[ci];auto f=c.at("finger").get<std::string>();
        if(f!="L.index"&&f!="R.index")continue;
        if(c.at("startMs").get<double>()+2*dwell>=t||c.at("endMs").get<double>()<=t+dwell||!s.accepts(o,point_at(c,t),t))continue;
        if(++probes>limit)break;repair_checkpoint();
        const auto original=c.at("id").get<std::string>();std::string suffix=original+"/hold-down/"+o.id;
        while(std::any_of(best.at("contacts").begin(),best.at("contacts").end(),[&](const auto &v){return v.at("id")==suffix;}))suffix+="/next";
        auto aliases=best.value("holdActivationContactAliases",json::object());aliases[suffix]=aliases.value(original,original);
        auto old=comparison_report(best.at("report"),aliases);const auto old_hits=hits(old),old_physical=physical(old),old_hard=stable_rule_keys(old),old_risks=risks(old),old_ambiguities=stable_event_keys(old.at("timelineAudit").at("ambiguities"));
        std::set<std::string> nominal;
        auto make=[&](double up_shift,double down_shift){double up=t-dwell+up_shift,down=t+down_shift;
          if(up<=c.at("startMs").get<double>()+dwell||down>=c.at("endMs").get<double>()-dwell||up>=down||!s.accepts(o,point_at(c,down),down))return json(nullptr);
          auto p=best;auto prefix=clip(c,c.at("startMs"),up),resumed=clip(c,down,c.at("endMs"));resumed["id"]=suffix;resumed["pressSource"]=nullptr;
          if(std::find(resumed["sources"].begin(),resumed["sources"].end(),json(o.id))==resumed["sources"].end())resumed["sources"].push_back(o.id);
          p["contacts"][ci]=prefix;p["contacts"].push_back(resumed);p["holdActivationContactAliases"]=aliases;return p;};
        std::string rejection;
        auto admissible=[&](json &p){if(p.is_null()){rejection="activation-clock";return false;}
          p["report"]=check(s,p);auto r=comparison_report(p.at("report"),aliases);auto h=hits(r),ph=physical(r),hard=stable_rule_keys(r),risk=risks(r),ambiguities=stable_event_keys(r.at("timelineAudit").at("ambiguities"));
          if(h.size()<=old_hits.size()||!std::includes(h.begin(),h.end(),old_hits.begin(),old_hits.end())||!std::includes(h.begin(),h.end(),nominal.begin(),nominal.end())){rejection="judgment-ledger";return false;}
          if(ph!=old_physical||!std::includes(old_hard.begin(),old_hard.end(),hard.begin(),hard.end())||!std::includes(old_risks.begin(),old_risks.end(),risk.begin(),risk.end())||!std::includes(old_ambiguities.begin(),old_ambiguities.end(),ambiguities.begin(),ambiguities.end())){rejection="replay-ledger";return false;}
          if(!preserves_extra_boundary(s,boundary,p,p.at("report"))){rejection="frozen-extras";return false;}
          p["fingerPolicy"]=finger_policy(s,p,necessity);
          if(!p["fingerPolicy"].at("fingerScopeSupported").get<bool>()||!p["fingerPolicy"].at("sameHandGeometryCompliant").get<bool>()){rejection="finger-admission";return false;}return true;};
        auto candidate=make(0,0);bool pass=admissible(candidate);json variants=json::array();
        if(pass){nominal=hits(candidate.at("report"));for(double up:endpoint_shifts(phase)){if(!pass)break;for(double down:endpoint_shifts(phase)){OuterNominalReplay outer(up!=0||down!=0);repair_checkpoint();auto v=make(up,down);bool ok=admissible(v);variants.push_back({{"upShiftMs",up},{"downShiftMs",down},{"passed",ok}});if(!ok){pass=false;break;}}}}
        audit.push_back({{"source",o.id},{"contact",original},{"suffix",suffix},{"timeMs",t},{"applied",pass},{"rejection",pass?"":rejection},{"phaseVariants",variants}});
        if(pass){best=std::move(candidate);best["measurements"]=demands(s,best);done=true;break;}
      }
    }
  }}catch(const RepairDeadlineReached &){audit.push_back({{"status","budget-exhausted"}});}
  best["holdActivationRecoveryAudit"]=audit;return best;
}
}
