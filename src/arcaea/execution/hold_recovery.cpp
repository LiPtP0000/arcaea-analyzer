#include "arcaea/execution/policy.hpp"
#include "arcaea/execution/schedule.hpp"
#include "arcaea/execution/robustness.hpp"
#include "arcaea/execution/repair_budget.hpp"
#include "arcaea/execution/contact_scope.hpp"
#include "arcaea/execution/roles.hpp"
#include "arcaea/execution/repair.hpp"
#include "arcaea/execution/motion.hpp"
#include "arcaea/execution/control_roles.hpp"
#include <algorithm>
#include <cmath>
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
// A concurrent occupancy certificate can cover two held lanes, two Arc heads
// with coincident Sky inputs, and a separate Sky input. Construct the entire
// allocation before replay: changing just one contact leaves its old duty open.
void recover_stacked_heads(const judgment::Source &s,json &best,const Necessity &necessity,
                          int &probes,int limit,json &audit,double phase,double dwell){
  if(legacy_endpoint_diagnostics()||necessity.certificates.empty())return;
  std::set<std::string> missing;
  for(const auto &issue:best.at("report").at("issues"))
    if(issue.at("rule")=="E001")missing.insert(issue.at("sources").at(0));
  if(missing.empty())return;
  std::map<std::string,const judgment::Object*> objects;
  for(const auto &o:s.objects)objects.emplace(o.id,&o);
  for(const auto &proof:necessity.certificates){
    if(proof.value("kind","")!="ergonomic-concurrent-occupancy"||
       proof.at("continuousSources").size()!=4||proof.at("downSources").size()!=3)continue;
    std::vector<const judgment::Object*> arcs,holds;
    for(const auto &id:proof.at("continuousSources")){
      const auto *o=objects.at(id);
      if(o->kind=="arc"&&!o->auxiliary&&(o->arc.color==0||o->arc.color==1))arcs.push_back(o);
      if(o->kind=="hold")holds.push_back(o);
    }
    if(arcs.size()!=2||holds.size()!=2||arcs[0]->arc.color==arcs[1]->arc.color||
       arcs[0]->time!=arcs[1]->time||(!missing.count(arcs[0]->id)&&!missing.count(arcs[1]->id)))continue;
    std::sort(holds.begin(),holds.end(),[](auto a,auto b){return a->point[0]<b->point[0];});
    std::array<const judgment::Object*,2> inputs{};
    const judgment::Object *separate=nullptr;
    for(const auto &id:proof.at("downSources")){
      auto o=objects.at(id);if(o->kind!="sky"||o->time!=arcs.front()->time)break;
      bool shared=false;
      for(std::size_t i=0;i<2;++i)if(o->point==s.target(*arcs[i],o->time)){inputs[i]=o;shared=true;}
      if(!shared)separate=o;
    }
    if(!inputs[0]||!inputs[1]||!separate)continue;
    // Reuse the actual press actors and each Hold's sole controller. An
    // unrelated shared task or a split controller needs a wider transaction.
    std::map<std::string,std::string> actors;
    for(const auto &entry:best.at("report").at("timelineAudit").at("physicalInputConsumptions"))
      actors[entry.at("source")]=entry.at("contact");
    for(auto h:holds)for(const auto &hit:best.at("report").at("judgmentHits"))if(hit.at("source")==h->id){
      auto [it,fresh]=actors.emplace(h->id,hit.at("contact").get<std::string>());
      if(!fresh&&it->second!=hit.at("contact"))it->second.clear();
    }
    std::map<std::string,std::size_t> positions;
    for(std::size_t i=0;i<best.at("contacts").size();++i){
      const auto &c=best.at("contacts")[i];
      if(!c.at("sources").is_array()||c.at("sources").size()!=1)continue;
      auto it=actors.find(c.at("sources")[0]);
      if(it!=actors.end()&&it->second==c.at("id"))positions[it->first]=i;
    }
    if(!positions.count(inputs[0]->id)||!positions.count(inputs[1]->id)||!positions.count(separate->id)||
       !positions.count(holds[0]->id)||!positions.count(holds[1]->id))continue;
    bool available=true;
    for(auto sky:{inputs[0],inputs[1],separate}){
      const auto &c=best.at("contacts")[positions.at(sky->id)];
      available&=c.at("pressSource")==sky->id&&c.at("endMs").get<double>()-c.at("startMs").get<double>()<=dwell+eps;
    }
    for(auto h:holds)available&=best.at("contacts")[positions.at(h->id)].at("pressSource").is_null();
    for(std::size_t i=0;i<2;++i)available&=arcs[i]->end>best.at("contacts")[positions.at(inputs[i]->id)].at("startMs").get<double>()+dwell+phase;
    if(!available)continue;
    auto base=best;
    for(std::size_t i=0;i<2;++i){
      const auto &arc=*arcs[i];auto &c=base["contacts"][positions.at(inputs[i]->id)];
      const double down=c.at("startMs"),join=down+dwell+phase;
      c["finger"]=required_arc_hand(int(arc.arc.color))+".index";
      c["endMs"]=arc.end;c["sources"].push_back(arc.id);
      auto head=s.target(*inputs[i],down);
      json path=json::array({json{{"timeMs",down},{"point",head}},json{{"timeMs",down+dwell},{"point",head}}});
      for(double t=join;t<arc.end;t+=4)path.push_back({{"timeMs",t},{"point",s.target(arc,t)}});
      path.push_back({{"timeMs",arc.end},{"point",s.target(arc,arc.end)}});c["path"]=std::move(path);
      auto &h=base["contacts"][positions.at(holds[i]->id)];
      h["finger"]=i?"R.thumb":"L.thumb";
      for(auto &k:h["path"])k["point"]=holds[i]->point;
    }
    constexpr double index_thumb_reach=1.; // two lanes, as in pair_geometry
    for(auto arc:arcs){
      if(probes>=limit)return;
      auto trial=base;auto &c=trial["contacts"][positions.at(separate->id)];
      // Clip the real Sky press to the index/thumb axial reach. Split
      // available slack with the input box so the pulse has interior room.
      auto point=separate->point,head=s.target(*arc,arc->time);
      const double gap=std::abs(head[0]-point[0]);
      if(gap>index_thumb_reach){
        double low=gap-index_thumb_reach,high=gap;
        auto shifted=[&](double offset){auto p=point;p[0]+=std::copysign(offset,head[0]-point[0]);return p;};
        if(!s.accepts(*separate,shifted(low),separate->time))continue;
        for(int i=0;i<16;++i){double mid=(low+high)/2;if(s.accepts(*separate,shifted(mid),separate->time))low=mid;else high=mid;}
        point=shifted((gap-index_thumb_reach+low)/2);
      }
      c["finger"]=required_arc_hand(int(arc->arc.color))+".thumb";
      for(auto &k:c["path"])k["point"]=point;
      ++probes;repair_checkpoint();trial["report"]=check(s,trial);
      const auto &old=best.at("report"),&r=trial.at("report");
      auto was=hits(old),now=hits(r);
      if(now.size()<=was.size()||!std::includes(now.begin(),now.end(),was.begin(),was.end())||
         !replay_repair_progress(old,r,was,false)||
         old.at("timelineAudit").at("physicalInputConsumptions")!=r.at("timelineAudit").at("physicalInputConsumptions"))continue;
      auto policy=finger_policy(s,trial,necessity);
      if(!policy.at("fingerScopeSupported").get<bool>()||!policy.at("sameHandGeometryCompliant").get<bool>()||
         !refinement_touch_area_admitted(s,best,old,trial,r)||!continuous_red_repair_admitted(s,best,trial))continue;
      trial["fingerPolicy"]=std::move(policy);trial["measurements"]=demands(s,trial);
      audit.push_back({{"method","stacked-Arc-heads-with-Hold-controllers"},{"certificate",proof.at("id")},{"addedJudgments",now.size()-was.size()},{"applied",true}});
      best=std::move(trial);break;
    }
  }
}
// A pure Hold return has no authored down clock. Its required scoring windows,
// rather than the end of the preceding input plus one millisecond, bound entry.
// This spends the activation recovery's existing proposal allowance.
json defer_pure_hold_returns(const judgment::Source &s,json best,const Necessity &necessity,
                            int &probes,int limit,json &audit,double phase,double dwell){
  auto object=[&](const std::string &id)->const judgment::Object*{
    for(const auto &o:s.objects)if(o.id==id)return &o;return nullptr;};
  auto input_rows=[](const json &r){std::multiset<std::string> rows;for(const auto &v:r.at("timelineAudit").at("physicalInputConsumptions"))rows.insert(v.dump());return rows;};
  auto stationary=[](const json &c){const auto p=c.at("path").front().at("point").get<judgment::Point>();
    for(const auto &k:c.at("path")){auto q=k.at("point").get<judgment::Point>();if(compat::hypot(p[0]-q[0],p[1]-q[1])>eps)return false;}return true;};
  for(std::size_t ci=0;ci<best.at("contacts").size()&&probes<limit;++ci){repair_checkpoint();
    const auto c=best.at("contacts")[ci];if(!c.at("pressSource").is_null()||c.at("sources").empty()||!stationary(c))continue;
    bool pure=true;for(const auto &id:c.at("sources")){auto o=object(id);if(!o||o->kind!="hold")pure=false;}if(!pure)continue;
    const json *previous=nullptr;double down=c.at("startMs"),end=c.at("endMs");
    for(const auto &p:best.at("contacts"))if(p.at("finger")==c.at("finger")&&p.at("endMs").get<double>()<=down&&
       (!previous||p.at("endMs").get<double>()>previous->at("endMs").get<double>()))previous=&p;
    if(!previous||previous->at("pressSource").is_null()||!stationary(*previous))continue;
    const double up=previous->at("endMs"),start=previous->at("startMs");
    auto sky=object(previous->at("pressSource"));if(!sky||sky->kind!="sky"||up-start>dwell+eps)continue;
    for(const auto &id:previous->at("sources")){auto o=object(id);if(!o||o->kind!="sky")pure=false;}
    bool real_input=false;for(const auto &row:best.at("report").at("timelineAudit").at("physicalInputConsumptions"))if(row.at("contact")==previous->at("id")){
      if(row.at("source")!=sky->id||std::abs(row.at("timeMs").get<double>()-start)>eps)pure=false;else real_input=true;}
    std::vector<const judgment::Tick*> required;
    for(const auto &h:best.at("report").at("judgmentHits")){
      if(h.at("contact")==previous->at("id")){auto o=object(h.at("source"));if(!o||o->kind!="sky")pure=false;}
      if(h.at("contact")!=c.at("id"))continue;auto o=object(h.at("source"));if(!o||o->kind!="hold"){pure=false;break;}
      for(auto ti:o->ticks)if(s.ticks[ti].id==h.at("judgment"))required.push_back(&s.ticks[ti]);
    }
    if(!pure||!real_input||required.empty())continue;
    auto a=previous->at("path").back().at("point").get<judgment::Point>(),b=c.at("path").front().at("point").get<judgment::Point>();
    const double travel=compat::hypot(a[0]-b[0],a[1]-b[1])*1000/route_peak_speed_trigger();
    if(down-up>=travel+phase-eps)continue;
    double latest=end-dwell;
    const double minimum=judgment::definition("techniques").at("ergonomicSustainedOverlap").at("minimumSpanMs");
    if(end-down>=minimum)latest=std::min(latest,end-minimum);
    std::vector<double> times{std::ceil(up+travel+phase)};
    for(const auto *t:required){double edge=-std::numeric_limits<double>::infinity();for(const auto &w:s.windows(*t)){
        if(w[1]>=down&&w[0]<=end){edge=std::max(edge,std::min(w[1],end)-phase);times.push_back(std::max(times.front(),w[0]+phase));}}
      latest=std::min(latest,edge);}
    // An entry may otherwise consume a nearby Tap which belongs to a later
    // physical input. Also try after its actual consumed clock with phase room;
    // complete native input rows remain the admission authority.
    for(const auto &v:best.at("report").at("timelineAudit").at("physicalInputConsumptions")){
      double t=v.at("timeMs");if(t>=down-phase&&t<=latest+phase)times.push_back(t+phase+1);}
    std::sort(times.begin(),times.end());times.erase(std::unique(times.begin(),times.end()),times.end());
    const auto old=best;const auto old_hits=hits(old.at("report"));const auto old_inputs=input_rows(old.at("report"));
    const auto old_motion=measure_route_motion(old);const auto old_risks=risks(old.at("report"));
    for(double t:times){if(probes>=limit)break;if(t<=down+eps||t>latest+eps||t-up<travel+phase-eps)continue;
      bool present=true;for(const auto &id:c.at("sources")){const auto &o=*object(id);for(double d:{-phase,0.,phase})if(!s.accepts(o,b,t+d))present=false;}if(!present)continue;
      ++probes;repair_checkpoint();auto make=[&](double shift){auto p=old;p["contacts"][ci]=clip(c,t+shift,end);return p;};
      std::string rejection;auto admissible=[&](json &p){p["report"]=check(s,p);const auto &r=p.at("report");auto now=hits(r);
        if(input_rows(r)!=old_inputs){rejection="physical-input-ledger";return false;}
        if(!std::includes(now.begin(),now.end(),old_hits.begin(),old_hits.end())||!replay_repair_progress(old.at("report"),r,old_hits,false)){rejection="native-events-or-judgments";return false;}
        auto risk=risks(r);if(!std::includes(old_risks.begin(),old_risks.end(),risk.begin(),risk.end())||r.at("physicalContactPeak").get<int>()>old.at("report").at("physicalContactPeak").get<int>()){rejection="risk-or-physical-peak";return false;}
        p["fingerPolicy"]=finger_policy(s,p,necessity);if(!p.at("fingerPolicy").at("fingerScopeSupported").get<bool>()||!p.at("fingerPolicy").at("sameHandGeometryCompliant").get<bool>()||!same_hand_techniques_compliant(s,p)){rejection="Source-scope-or-geometry";return false;}
        if(!refinement_touch_area_admitted(s,old,old.at("report"),p,r)){rejection="touch-area";return false;}
        auto motion=measure_route_motion(p);if(motion.at("motionDemand").get<double>()>old_motion.at("motionDemand").get<double>()+eps||motion.at("peakSpeed").get<double>()>old_motion.at("peakSpeed").get<double>()+eps||!continuous_red_repair_admitted(s,old,p)){rejection="route-contract";return false;}return true;};
      auto candidate=make(0);bool pass=admissible(candidate);json variants=json::array({json{{"downShiftMs",0},{"passed",pass}}});
      if(pass)for(double shift:endpoint_shifts(phase)){if(shift==0)continue;OuterNominalReplay outer(true);repair_checkpoint();auto p=make(shift);bool ok=admissible(p);variants.push_back({{"downShiftMs",shift},{"passed",ok}});if(!ok){pass=false;break;}}
      audit.push_back({{"method","Source-window-pure-Hold-return"},{"contact",c.at("id")},{"previousInput",previous->at("id")},{"oldDownMs",down},{"downMs",t},{"applied",pass},{"rejection",pass?"":rejection},{"phaseVariants",variants}});
      if(pass){best=std::move(candidate);best["measurements"]=demands(s,best);break;}
    }
  }return best;
}
}
json recover_hold_activations(const judgment::Source &s,const json &input,const Necessity &necessity){
  auto best=input;json audit=best.value("holdActivationRecoveryAudit",json::array());
  const auto settings=judgment::definition("techniques").at("ergonomicSustainedOverlap");
  const int limit=settings.at("maximumActivationRepressProposals");
  const double phase=judgment::definition("techniques").at("margin").at("phaseMs"),dwell=judgment::definition("techniques").at("necessaryPress").at("maximumEpisodeMs");
  std::vector<std::size_t> pending;
  for(const auto &e:input.at("report").at("issues"))if(e.at("rule")=="E001")for(auto oi:s.hold_objects)if(s.objects[oi].id==e.at("sources")[0]&&std::find(pending.begin(),pending.end(),oi)==pending.end())pending.push_back(oi);
  int probes=0;
  try{recover_stacked_heads(s,best,necessity,probes,limit,audit,phase,dwell);}
  catch(const RepairDeadlineReached &){audit.push_back({{"status","budget-exhausted"}});}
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
  try{best=defer_pure_hold_returns(s,best,necessity,probes,limit,audit,phase,dwell);}
  catch(const RepairDeadlineReached &){audit.push_back({{"status","budget-exhausted"}});}
  best["holdActivationRecoveryAudit"]=audit;return best;
}
}
