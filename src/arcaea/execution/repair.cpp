#include "arcaea/execution/motion_frame.hpp"
#include "arcaea/execution/robustness.hpp"
#include "arcaea/execution/event_identity.hpp"
#include "arcaea/execution/contact_scope.hpp"
#include "arcaea/execution/repair_budget.hpp"
#include "arcaea/execution/repair.hpp"
#include "arcaea/execution/eda/eco_pnr.hpp"
#include "arcaea/execution/eda/hand_geometry.hpp"
#include "arcaea/execution/schedule.hpp"
#include "arcaea/execution/policy.hpp"
#include "arcaea/execution/roles.hpp"
#include "arcaea/execution/control_roles.hpp"
#include "arcaea/execution/motion.hpp"
#include <algorithm>
#include <map>
#include <optional>
#include <set>
#include <iterator>
#include <chrono>
#include <functional>

namespace arcaea::schedule {
namespace {
using judgment::Point;
constexpr double eps=1e-7;
Point at(const json &c,double t){
  const auto &path=c.at("path");auto next=std::upper_bound(path.begin(),path.end(),t,[](double time,const json &k){return time<k.at("timeMs").get<double>();});
  if(next==path.begin())return path.front().at("point").get<Point>();
  if(next==path.end())return path.back().at("point").get<Point>();
  auto previous=std::prev(next);double a=previous->at("timeMs"),b=next->at("timeMs"),r=(t-a)/(b-a);
  auto p=previous->at("point").get<Point>(),q=next->at("point").get<Point>();return {p[0]+r*(q[0]-p[0]),p[1]+r*(q[1]-p[1])};
}
void knot(json &path,double time,Point p){
  if(!path.empty()&&std::abs(path.back().at("timeMs").get<double>()-time)<eps){path.back()={{"timeMs",time},{"point",p}};return;}
  path.push_back({{"timeMs",time},{"point",p}});
}
std::set<std::string> hit_ids(const json &report){std::set<std::string> out;for(const auto &h:report.at("judgmentHits"))out.insert(h.at("judgment"));return out;}
std::set<std::string> fragile(const json &report){std::set<std::string> out;if(red_repair_phase)return out;for(const auto &w:report.at("warnings"))if(w.at("rule")=="T002")out.insert(w.at("judgment"));return out;}
// Balance the old control window against the next real down's independent
// +/-5 ms clock. The release itself is checked at +/-phase by full replay.
std::vector<double> release_centres(const judgment::Source &s,const json &report,const json &c,double t,double phase){
  double balanced=t-40;
  for(const auto &h:report.at("judgmentHits"))if(h.at("contact")==c.at("id"))
    for(const auto &tick:s.ticks)if(tick.id==h.at("judgment"))
      for(auto w:tick.contact_windows)if(w[0]<=t-40&&w[1]>=t-40)
        balanced=std::max(balanced,w[0]+2*phase+1);
  std::vector<double> out;
  if(balanced<t-phase-5-eps&&balanced>c.at("startMs").get<double>()+8)out.push_back(balanced);
  for(double u:{t-26,t-40,t-48})if(u<t-phase-5-eps&&u>c.at("startMs").get<double>()+8&&std::find(out.begin(),out.end(),u)==out.end())out.push_back(u);
  return out;
}
std::set<std::string> structural(const json &report){
  return stable_rule_keys(report,{"E001","E006"});
}
bool preserves_inputs_and_constraints(const json &old,const json &r){
  auto inputs=[](const json &r){std::set<std::string> out;for(const auto &e:r.at("timelineAudit").at("physicalInputConsumptions"))out.insert(e.at("source"));return out;};
  auto contains=[](const auto &a,const auto &b){return std::includes(a.begin(),a.end(),b.begin(),b.end());};
  return contains(inputs(r),inputs(old))&&contains(stable_rule_events(old),stable_rule_events(r))&&contains(stable_event_rows(old.at("timelineAudit").at("ambiguities")),stable_event_rows(r.at("timelineAudit").at("ambiguities")));
}
// Admission compares actual full replay ledgers, independent of source declarations.
bool replay_constraint_preservation(const json &old,const json &r,const std::set<std::string> &nominal,bool actual_hand_events_guarded=false){
  (void)actual_hand_events_guarded;
  auto includes=[](const auto &a,const auto &b){return std::includes(a.begin(),a.end(),b.begin(),b.end());};
  auto inputs=[](const json &r){std::set<std::string> out;for(const auto &e:r.at("timelineAudit").at("physicalInputConsumptions"))out.insert(e.at("source"));return out;};
  return includes(inputs(r),inputs(old))&&includes(hit_ids(r),hit_ids(old))&&includes(hit_ids(r),nominal)&&includes(fragile(old),fragile(r))&&includes(stable_rule_events(old),stable_rule_events(r))&&includes(stable_event_rows(old.at("timelineAudit").at("ambiguities")),stable_event_rows(r.at("timelineAudit").at("ambiguities")))&&r.at("physicalContactPeak").get<int>()<=old.at("physicalContactPeak").get<int>();
}
void replay(const judgment::Source &s,json &plan){
  auto report=check(s,plan);std::set<std::string> downs;for(const auto &o:s.objects)if(o.kind=="tap"||o.kind=="sky")downs.insert(o.id);
  std::map<std::string,std::string> actual;for(const auto &h:report.at("judgmentHits"))if(downs.count(h.at("source")))actual[h.at("contact")]=h.at("source");
  bool changed=false;
  for(auto &c:plan["contacts"]){if(c.at("finger")!="L.index"&&c.at("finger")!="R.index")continue;auto found=actual.find(c.at("id"));json id=found==actual.end()?json(nullptr):json(found->second);
    if(c.at("pressSource")!=id)changed=true;c["pressSource"]=id;json ids=json::array();
    for(const auto &source:c.at("sources"))if(!downs.count(source))ids.push_back(source);
    if(!id.is_null())ids.push_back(id);c["sources"]=std::move(ids);
    c["judgmentHits"]=json::array();
    for(const auto &h:report.at("judgmentHits"))if(h.at("contact")==c.at("id"))
      c["judgmentHits"].push_back({{"judgment",h.at("judgment")},{"timeMs",h.at("timeMs")}});
  }
  plan["report"]=changed?check(s,plan):std::move(report);
}
}
bool replay_repair_progress(const json &old,const json &r,const std::set<std::string> &nominal,bool require_strict,bool actual_hand_events_guarded){
  return replay_constraint_preservation(old,r,nominal,actual_hand_events_guarded)&&(!require_strict||nominal_repair_progress(old,r));
}
json repair_dye_tracks(const judgment::Source &s,const json &input,bool){
  auto result=eda::legalize_layout_seed(s,input,{{"maximumLegalitySeconds",input.value("repairOptions",json::object()).value("maximumSeconds",30.)}});
  result["measurements"]=demands(s,result);
  return result;
}
json preserve_unsupported_six_packet_inputs(const judgment::Source &s,const json &input,const Necessity &necessity){
  auto best=input;json audit=json::array();int proposals=0,added=0;bool exhausted=false;
  const auto settings=judgment::definition("execution").at("search").value("unsupportedPacketRetention",json::object());
  int maximum_packets=std::clamp(settings.value("maximumPackets",16),0,16),maximum_checks=std::clamp(settings.value("maximumReplayChecks",48),0,48);
  const int supported=judgment::definition("execution").at("profile").at("maximumSimultaneousContacts");
  if(supported!=5||!s.issues.empty())return best;
  bool has_core=false;for(const auto &proof:necessity.certificates)
    if(proof.at("minimumDistinctFingers")==6&&proof.at("downSources").size()==6&&proof.at("controls").empty())has_core=true;
  if(!has_core)return best;
  std::map<std::string,const judgment::Object*> objects;std::set<std::string> required;
  for(const auto &o:s.objects){repair_checkpoint();objects[o.id]=&o;if((o.kind=="tap"||o.kind=="sky")&&!o.auxiliary)required.insert(o.id);}
  auto consumed=[](const json &report){std::set<std::string> ids;for(const auto &p:report.at("timelineAudit").at("physicalInputConsumptions"))ids.insert(p.at("source"));return ids;};
  auto rows=[](const json &records,bool capacity=false){std::multiset<std::string> out;for(const auto &e:records){repair_checkpoint();
    if(capacity&&e.at("rule")=="E004"&&e.at("reason")=="Physical contact profile capacity is exceeded after reduction")continue;
    out.insert(e.dump());}return out;};
  best["report"]=check(s,best);int packets=0;
  for(const auto &proof:necessity.certificates){
    if(proof.at("minimumDistinctFingers")!=6||proof.at("downSources").size()!=6||!proof.at("controls").empty())continue;
    auto actual=consumed(best.at("report"));std::vector<std::string> missing;
    for(const auto &id:proof.at("downSources"))if(!actual.count(id))missing.push_back(id);
    if(missing.size()!=1)continue;
    if(packets++>=maximum_packets||proposals>=maximum_checks){exhausted=true;break;}
    const auto &o=*objects.at(missing.front());double end=o.time+judgment::definition("techniques").at("necessaryPress").at("maximumEpisodeMs").get<double>();
    const auto &old=best.at("report");auto old_hits=rows(old.at("judgmentHits")),old_physical=rows(old.at("timelineAudit").at("physicalInputConsumptions"));
    auto old_issues=rows(old.at("issues"),true),old_warnings=rows(old.at("warnings")),old_ambiguities=rows(old.at("timelineAudit").at("ambiguities"));
    json entry={{"certificate",proof.at("id")},{"missingSource",o.id},{"status","unresolved"},{"proposals",0}};
    for(const auto &finger:generation_fingers()){
      if(proposals>=maximum_checks)break;
      bool occupied=false;std::set<std::string> ids;
      for(const auto &c:best.at("contacts")){repair_checkpoint();ids.insert(c.at("id"));
        if(c.at("finger")==finger&&c.at("startMs").get<double>()<end&&c.at("endMs").get<double>()>o.time)occupied=true;}
      if(occupied)continue;
      ++proposals;entry["proposals"]=entry.at("proposals").get<int>()+1;auto candidate=best;
      std::string id="unsupported-required-"+o.id;while(ids.count(id))id+="-next";
      candidate["contacts"].push_back({{"id",id},{"finger",finger},{"startMs",o.time},{"endMs",end},{"pressSource",o.id},
        {"sources",{o.id}},{"judgmentHits",json::array()},{"method","unsupported-source-required-input-preservation"},
        {"path",{{{"timeMs",o.time},{"point",o.point}},{{"timeMs",end},{"point",o.point}}}}});
      auto report=check(s,candidate);auto now=consumed(report);auto hits=rows(report.at("judgmentHits")),physical=rows(report.at("timelineAudit").at("physicalInputConsumptions"));
      auto issues=rows(report.at("issues"),true),warnings=rows(report.at("warnings")),ambiguities=rows(report.at("timelineAudit").at("ambiguities"));
      bool exact_new=false,unrelated=false;
      for(const auto &p:report.at("timelineAudit").at("physicalInputConsumptions"))if(p.at("contact")==id){
        exact_new=p.at("source")==o.id&&p.at("targetJudgmentHit").get<bool>();if(p.at("source")!=o.id)unrelated=true;}
      for(const auto &h:report.at("judgmentHits"))if(h.at("contact")==id&&h.at("source")!=o.id)unrelated=true;
      auto includes=[](const auto &whole,const auto &part){return std::includes(whole.begin(),whole.end(),part.begin(),part.end());};
      // Missing-judgment issues may disappear. No issue other than the explicit
      // unsupported-capacity report may be introduced by this diagnostic.
      bool only_removed=includes(old_issues,issues);
      if(!exact_new||unrelated||!now.count(o.id)||!includes(physical,old_physical)||!includes(hits,old_hits)||
        !only_removed||!includes(old_warnings,warnings)||!includes(old_ambiguities,ambiguities)||
        report.at("sourceIssues")!=old.at("sourceIssues")||report.at("timelineAudit").at("dye")!=old.at("timelineAudit").at("dye"))continue;
      bool capacity_reported=false;for(const auto &e:report.at("issues"))
        if(e.at("rule")=="E004"&&e.at("reason")=="Physical contact profile capacity is exceeded after reduction")capacity_reported=true;
      if(!capacity_reported||report.at("physicalContactPeak").get<int>()!=6)continue;
      candidate["report"]=std::move(report);candidate["fingerPolicy"]=finger_policy(s,candidate,necessity);
      if(candidate.at("fingerPolicy").at("accepted").get<bool>()||candidate.at("fingerPolicy").at("fingerScopeSupported").get<bool>())continue;
      candidate["measurements"]=demands(s,candidate);best=std::move(candidate);++added;entry["status"]="retained-unsupported";entry["finger"]=finger;break;
    }
    audit.push_back(std::move(entry));
  }
  auto actual=consumed(best.at("report"));bool complete=std::includes(actual.begin(),actual.end(),required.begin(),required.end());
  std::set<std::string> missing;std::set_difference(required.begin(),required.end(),actual.begin(),actual.end(),std::inserter(missing,missing.end()));
  bool capacity_reported=false;for(const auto &e:best.at("report").at("issues"))
    if(e.at("rule")=="E004"&&e.at("reason")=="Physical contact profile capacity is exceeded after reduction")capacity_reported=true;
  best["fingerPolicy"]=finger_policy(s,best,necessity);best["measurements"]=demands(s,best);
  best["sourceDemandRetention"]={{"method","source-certified-six-input-unsupported-retention/1"},{"status",complete?"unsupported-complete-physical-diagnostic":"unsupported-partial-physical-diagnostic"},
    {"actualDiscreteInputs",actual.size()},{"requiredDiscreteInputs",required.size()},{"allPhysicalInputsRetained",complete},
    {"supportedSimultaneousContacts",supported},{"sourceFamilyLowerBound",6},{"scopeExpanded",false},{"accepted",false},
    {"profileCapacityIssueRetained",capacity_reported},{"addedRequiredInputs",added},{"replayProposals",proposals},{"audit",audit},
    {"budgetExhausted",exhausted||(!complete&&proposals>=maximum_checks)},{"requiredDiscreteSources",required},{"missingPhysicalSources",missing},
    {"searchFailureIsNecessityProof",false},{"globalTwoIndexImpossibilityClaim",false}};
  best["jointEntryExitScheduleSolved"]=false;return best;
}
json complete_necessary_packets(const judgment::Source &s,const json &input,const Necessity &necessity,const std::string &focus){
  struct FreshPackets {
    std::chrono::steady_clock::time_point saved=repair_deadline;
    FreshPackets(){auto now=std::chrono::steady_clock::now();
      // A stale nested RepairBudget and the solve reserve used to suppress
      // every packet attempt. Completion owns one bounded progress slice;
      // the caller's exact deadline is restored on every return.
      const auto floor=now+std::chrono::milliseconds(750);
      repair_deadline=std::max(floor,std::min({saved,solve_deadline-std::chrono::seconds(2),now+std::chrono::seconds(6)}));}
    ~FreshPackets(){repair_deadline=saved;}
  } fresh_packets;
  auto best=input;
  const auto previous_completion=input.value("packetCompletion",json::object());
  json audit=previous_completion.value("audit",json::array());const auto settings=judgment::definition("execution").at("search").at("packetCompletion");
  if(!settings.at("enabled").get<bool>())return best;
  // Existing auxiliary contacts must already have Source-supported scope.
  if(!finger_policy(s,best,necessity).at("fingerScopeSupported").get<bool>()){
    best["packetCompletion"]={{"status","not-applied"},{"reason","Seed finger scope is unsupported"},{"audit",audit}};return best;
  }
  int maximum=judgment::definition("execution").at("profile").at("maximumSimultaneousContacts");
  bool has_core=std::any_of(necessity.certificates.begin(),necessity.certificates.end(),[&](const json &proof){
    return !proof.at("downSources").empty()&&proof.at("minimumDistinctFingers").get<int>()<=maximum;
  });
  if(!has_core){
    auto hits=best.at("report").at("judgmentHits").size();
    best["packetCompletion"]={{"method","source-certified-fresh-packet/1"},{"status","unchanged"},{"packetsAttempted",0},
      {"packetsCompleted",0},{"proposals",0},{"budgetExhausted",false},{"hitsBefore",hits},{"hitsAfter",hits},{"audit",audit}};
    return best;
  }
  // An uncovered discrete miss is not an extra-finger certificate. Try the
  // actual free index calendar and its Source window before certified packets.
  // This path cannot run for a chart with no certified multi-finger core.
  int base_window_checks=0; // Full replay count for uncovered index candidates.
  std::set<std::string> uncovered;
  for(const auto &e:best.at("report").at("issues"))if(e.at("rule")=="E001")uncovered.insert(e.at("sources")[0]);
  const bool base_reflected=source_search_mirror(s);
  for(std::size_t oi=0;oi<s.objects.size()&&base_window_checks<12;++oi){
    const auto &o=s.objects[oi];if((!focus.empty()&&o.id!=focus)||!uncovered.count(o.id)||(o.kind!="tap"&&o.kind!="sky")||necessity.eligible_extra_sources.count(oi))continue;
    bool done=false;
    for(auto ti:o.ticks)for(auto window:s.windows(s.ticks[ti])){
      for(double t:{o.time,window[0]+1,window[1]-1}){
        if(done||repair_work_exhausted())break;
        if(t<window[0]||t>window[1])continue;
        for(std::string f:{base_reflected?"R.index":"L.index",base_reflected?"L.index":"R.index"}){
          const double end=t+8;
          if(std::any_of(best.at("contacts").begin(),best.at("contacts").end(),[&](const json &c){return c.at("finger")==f&&c.at("startMs").get<double>()<end&&c.at("endMs").get<double>()>t;}))continue;
          for(double dx:{0.,-.18,.18}){if(done||base_window_checks>=12)break;
            auto point=o.point;point[0]+=base_reflected?-dx:dx;if(!s.accepts(o,point,t))continue;
            auto candidate=best;std::string id="index-window-"+o.id;
            while(std::any_of(candidate.at("contacts").begin(),candidate.at("contacts").end(),[&](const json &c){return c.at("id")==id;}))id+="-next";
            candidate["contacts"].push_back({{"id",id},{"finger",f},{"startMs",t},{"endMs",end},{"pressSource",o.id},{"sources",{o.id}},
              {"method","uncovered-index-source-window"},{"path",{{{"timeMs",t},{"point",point}},{{"timeMs",end},{"point",point}}}}});
            if(!same_hand_geometry_compliant(candidate,&s)||!same_hand_techniques_compliant(s,candidate)||!continuous_red_repair_admitted(s,best,candidate))continue;
            ++base_window_checks;candidate["report"]=check(s,candidate);
            auto now=hit_ids(candidate.at("report")),old=hit_ids(best.at("report"));
            if(now.size()<=old.size()||!std::includes(now.begin(),now.end(),old.begin(),old.end())||!preserves_inputs_and_constraints(best.at("report"),candidate.at("report"))||candidate.at("report").at("physicalContactPeak").get<int>()>best.at("report").at("physicalContactPeak").get<int>())continue;
            auto policy=finger_policy(s,candidate,necessity);if(!policy.at("fingerScopeSupported").get<bool>()||!policy.at("sameHandGeometryCompliant").get<bool>())continue;
            candidate["fingerPolicy"]=std::move(policy);best=std::move(candidate);done=true;
            audit.push_back({{"method","uncovered-index-source-window"},{"source",o.id},{"status","completed"}});
          }
          if(done)break;
        }
      }
    }
  }
  json nested=json::object();
  for(const char *key:{"diagnosticAlternative","twoIndexCandidate","toolScopedCandidate","certifiedSourceCandidate","packetCompletionCandidate"})if(best.contains(key)){nested[key]=std::move(best[key]);best.erase(key);}
  const auto initial_hits=hit_ids(best.at("report"));
  std::map<std::string,const judgment::Object*> objects;for(const auto &o:s.objects)objects[o.id]=&o;
  auto dye_failures=[](const json &r){std::set<std::string> ids;for(const auto &e:r.at("issues"))if(e.at("rule")=="E006")ids.insert(e.at("sources").dump());return ids;};
  auto ambiguities=[](const json &r){std::set<std::string> ids;for(const auto &key:stable_event_keys(r.at("timelineAudit").at("ambiguities")))ids.insert(key);return ids;};
  int attempted=0,accepted=0,proposals=0,fallback_attempted=0;bool exhausted=false;
  json packets=json::array();
  for(const auto &proof:necessity.certificates){
    if(proof.at("kind")!="protection-budget-excursion-bound"&&proof.at("kind")!="stored-protection-swap"){packets.push_back(proof);continue;}
    json current=proof;current["downSources"]=json::array();double start=-1e30;
    for(const auto &id:proof.at("downSources")){
      double t=objects.at(id)->time;
      if(t>start+judgment::definition("techniques").at("taxonomy").at("packetMs").get<double>()){
        if(!current["downSources"].empty())packets.push_back(current);current["downSources"]=json::array();start=t;
      }current["downSources"].push_back(id);
    }if(!current["downSources"].empty())packets.push_back(current);
  }
  if(!focus.empty())packets.erase(std::remove_if(packets.begin(),packets.end(),[&](const auto &proof){
    const auto &downs=proof.at("downSources");
    return proof.value("basis",std::string())!="necessary"||std::find(downs.begin(),downs.end(),json(focus))==downs.end();
  }),packets.end());
  std::set<std::string> missed_sources;
  for(const auto &e:best.at("report").at("issues"))if(e.at("rule")=="E001")missed_sources.insert(e.at("sources")[0]);
  std::stable_sort(packets.begin(),packets.end(),[&](const json &a,const json &b){
    auto priority=[&](const json &p){bool missing=false;for(const auto &id:p.at("downSources"))missing|=missed_sources.count(id)>0;
      return std::pair{missing,p.value("basis","necessary")=="necessary"};};
    return priority(a)>priority(b);
  });
  // Screen every packet before spending the replay budget. Proposals only add
  // stationary downs: they cannot crop a control or alter an existing route.
  struct LocalPacket {json proof, contacts;std::vector<std::string> missing;double lo,hi;};
  std::vector<LocalPacket> local;
  std::set<std::vector<std::string>> local_downs;
  std::set<std::string> screened;
  auto packet_key=[](const json &p){return p.at("id").dump()+p.at("downSources").dump();};
  std::set<std::string> initial_sources;
  for(const auto &h:best.at("report").at("judgmentHits"))initial_sources.insert(h.at("source"));
  bool reflected=false;for(const auto &o:s.objects)if(std::abs(o.point[0]-.5)>eps){reflected=o.point[0]>.5;break;}
  const double dwell=judgment::definition("techniques").at("necessaryPress").at("maximumEpisodeMs");
  const double transfer_speed=route_peak_speed_trigger();
  std::set<std::string> scheduled_sources;
  std::set<std::vector<std::string>> screened_missing;
  const auto screening_started=std::chrono::steady_clock::now();
  // Scope and reserved Stage 2 setup must not consume the packet guarantee.
  repair_deadline=std::max(repair_deadline,screening_started+std::chrono::milliseconds(750));
  // A locally matched packet is not progress until its full replay commits.
  // Leave half of this caller's slice for replay and recursive bisection,
  // instead of exhausting a short slice while screening the entire chart.
  for(const auto &proof:packets){
    if(repair_work_exhausted()){exhausted=true;break;}
    if(proof.at("minimumDistinctFingers").get<int>()>maximum)continue;
    std::vector<std::string> missing;
    for(const auto &id:proof.at("downSources"))if(!initial_sources.count(id)&&!scheduled_sources.count(id))missing.push_back(id);
    if(missing.empty())continue;
    auto missing_key=missing;std::sort(missing_key.begin(),missing_key.end());
    if(!screened_missing.insert(missing_key).second)continue;
    screened.insert(packet_key(proof));++attempted;
    auto match_window=[&](double lead){
      const double duration=lead>0?lead:dwell;
      std::set<std::string> packet_fingers;
      if(lead>0)for(const auto &c:best.at("contacts"))
        if(std::find(proof.at("downSources").begin(),proof.at("downSources").end(),c.at("pressSource"))!=proof.at("downSources").end())
          packet_fingers.insert(c.at("finger"));
      std::vector<std::vector<const json*>> overlaps(missing.size());
      std::vector<std::array<double,9>> color_penalty(missing.size());
      auto placement_point=[&](const judgment::Object &o,int placement){auto p=o.point;
        int x=placement%3,y=placement/3;
        if(x)p[0]+=(x==1?-1.:1.)*(reflected?-1.:1.)*(o.kind=="tap"?.18:.15);
        if(y)p[1]+=y==1?-.08:.08;
        return p;
      };
      for(std::size_t i=0;i<missing.size();++i){const auto &o=*objects.at(missing[i]);const double down=o.time-lead;
        for(const auto &c:best.at("contacts"))if(c.at("startMs").get<double>()<down+duration&&c.at("endMs").get<double>()>down)overlaps[i].push_back(&c);
        for(const auto &p:local)for(const auto &c:p.contacts)if(c.at("startMs").get<double>()<down+duration&&c.at("endMs").get<double>()>down)overlaps[i].push_back(&c);
        for(int placement=0;placement<(o.kind=="tap"?3:9);++placement){auto point=placement_point(o,placement);
          for(auto ai:s.arc_objects){const auto &arc=s.objects[ai];if(!arc.auxiliary&&s.present(arc,down)&&s.accepts(arc,point,down))color_penalty[i][placement]+=100.;}
        }
      }
      // Neighbor calendars are invariant during this packet's assignment.
      // Compute them once rather than scanning the full chart at every leaf.
      using Neighbors=std::pair<const json*,const json*>;
      std::vector<std::map<std::string,Neighbors>> neighbors(missing.size());
      for(std::size_t i=0;i<missing.size();++i){double t=objects.at(missing[i])->time-lead;
        auto collect=[&](const json &c){auto &pair=neighbors[i][c.at("finger").get<std::string>()];
          if(c.at("endMs").get<double>()<=t&&(!pair.first||c.at("endMs").get<double>()>pair.first->at("endMs").get<double>()))pair.first=&c;
          if(c.at("startMs").get<double>()>=t+duration&&(!pair.second||c.at("startMs").get<double>()<pair.second->at("startMs").get<double>()))pair.second=&c;
        };
        for(const auto &c:best.at("contacts"))collect(c);
        for(const auto &p:local)for(const auto &c:p.contacts)collect(c);
      }
      json additions=json::array(),chosen;
      double best_cost=std::numeric_limits<double>::infinity();std::size_t explored=0;
      std::array<int,3> best_priority{100,100,100};
      std::function<void(std::size_t,double)> assign=[&](std::size_t i,double cost){
        if(++explored>2048)return;
        std::array<int,3> partial_priority{};for(const auto &c:additions){auto f=c.at("finger").get<std::string>().substr(2);if(f=="ring")++partial_priority[0];else if(f=="middle")++partial_priority[1];else if(f=="thumb")++partial_priority[2];}
        if(partial_priority>best_priority)return;
        if(explored%128==0&&repair_work_exhausted())return;
        if(i==missing.size()){
          json contacts=additions;std::set<const json*> included;
          for(const auto &row:overlaps)for(const auto *c:row)if(included.insert(c).second)contacts.push_back(*c);
          json scope={{"contacts",contacts}};
          if(!same_hand_geometry_compliant(scope,&s)||!same_hand_techniques_compliant(s,scope))return;
          std::array<int,3> priority{};for(const auto &c:additions){auto f=c.at("finger").get<std::string>().substr(2);if(f=="ring")++priority[0];else if(f=="middle")++priority[1];else if(f=="thumb")++priority[2];}
          if(priority<best_priority||(priority==best_priority&&cost<best_cost)){chosen=additions;best_cost=cost;best_priority=priority;}return;
        }
        const auto &o=*objects.at(missing[i]);const double down=o.time-lead,up=down+duration;auto oi=std::size_t(&o-s.objects.data());
        if(o.kind!="tap"&&o.kind!="sky")return;
        std::vector<std::string> fingers{"L.index","R.index","L.thumb","R.thumb"};
        if(proof.value("basis","")!="ergonomic")fingers.insert(fingers.end(),{"L.middle","R.middle","L.ring","R.ring"});
        if(reflected)for(auto &f:fingers)f[0]=f[0]=='L'?'R':'L';
        for(const auto &f:fingers){
          if(packet_fingers.count(f))continue;
          bool extra=f.substr(2)!="index";
          if(extra&&(!necessity.eligible_extra_sources.count(oi)||
            (f.substr(2)!="thumb"&&necessity.thumb_only_extra_sources.count(oi)&&!necessity.necessary_extra_sources.count(oi))))continue;
          for(int placement=0;placement<(o.kind=="tap"?3:9);++placement){
            auto point=placement_point(o,placement);
            if(f.substr(2)=="thumb"&&point[1]>=eda::thumb_contact_height_limit())continue;
            if(!s.accepts(o,point,down))continue;
            bool valid=true;int active=1;
            auto compatible=[&](const json &c){
              double lo=std::max(down,c.at("startMs").get<double>()),hi=std::min(up,c.at("endMs").get<double>());
              if(hi<=lo+eps)return;
              auto g=c.at("finger").get<std::string>();
              if(g==f){valid=false;return;}
              if(c.at("startMs").get<double>()<=down&&c.at("endMs").get<double>()>down)++active;
              if(g[0]!=f[0]||(!extra&&g.substr(2)=="index"))return;
              // Defer the independent thumb-middle fallback until the complete
              // assignment knows whether an index is active. The full
              // layout also checks the exact credited Arc interval.
              const auto &duties=c.at("sources");
              const bool thumb_arc=g.substr(2)=="thumb"&&std::any_of(s.objects.begin(),s.objects.end(),[&](const auto &arc){
                return eda::thumb_carrier_arc(arc)&&std::max(lo,arc.time)<std::min(hi,arc.end)&&
                       std::find(duties.begin(),duties.end(),arc.id)!=duties.end();
              });
              auto within=[&](double t){return same_hand_pair_geometry_compliant(f,point,g,at(c,t),true,thumb_arc);};
              if(!within(lo)||!within(hi))valid=false;
              for(const auto &k:c.at("path")){double t=k.at("timeMs");if(t>lo&&t<hi&&!within(t))valid=false;}
            };
            for(const auto *c:overlaps[i])compatible(*c);
            for(const auto &c:additions)compatible(c);
            auto limit=necessity.extra_limit.find(oi);
            if(!valid||active>maximum||contacts_beyond_base(active)>proof.at("extraBeyondTwo").get<std::size_t>()||
              (extra&&(limit==necessity.extra_limit.end()||contacts_beyond_base(active)>limit->second)))continue;
            // Rank the actual free interval on both sides of the inserted down.
            // A finger free at the down clock can still be on another lane a
            // few milliseconds later. Screen that transfer before full replay.
            auto previous=neighbors[i][f].first;auto next=neighbors[i][f].second;
            auto adjacent=[&](const json &c){if(c.at("finger")!=f)return;
              double a=c.at("startMs"),b=c.at("endMs");
              if(b<=down&&(!previous||b>previous->at("endMs").get<double>()))previous=&c;
              if(a>=up&&(!next||a<next->at("startMs").get<double>()))next=&c;
            };
            for(const auto &c:additions)adjacent(c);
            double travel_cost=0.;
            for(const auto *c:{previous,next})if(c){bool before=c==previous;
              double gap=before?down-c->at("endMs").get<double>():c->at("startMs").get<double>()-up;
              auto q=(before?c->at("path").back():c->at("path").front()).at("point").get<Point>();
              double distance=std::hypot(point[0]-q[0],point[1]-q[1]);
              if(distance*1000>transfer_speed*gap+eps){valid=false;break;}
              travel_cost+=distance*distance/std::max(.001,gap/1000.);
            }
            if(!valid)continue;
            double penalty=extra?(f.substr(2)=="thumb"?10.:f.substr(2)=="middle"?20.:30.):0.;
            penalty+=travel_cost;
            // Avoid stealing a colored acquisition with an incidental thumb down.
            penalty+=color_penalty[i][placement];
            double x=reflected?1-point[0]:point[0];bool left=(f[0]=='L')!=reflected;
            penalty+=left?x:1-x;penalty+=placement*.001;
            std::string id="batch-press-"+o.id;
            auto exists=[&](const json &cs){return std::any_of(cs.begin(),cs.end(),[&](const json &c){return c.at("id")==id;});};
            while(exists(best.at("contacts"))||exists(additions))id+="-next";
            additions.push_back({{"id",id},{"finger",f},{"startMs",down},{"endMs",up},{"pressSource",o.id},{"sources",{o.id}},
              {"method","necessary-packet-batch"},{"judgmentHits",json::array()},
              {"path",{{{"timeMs",down},{"point",point}},{{"timeMs",up},{"point",point}}}}});
            assign(i+1,cost+penalty);additions.erase(additions.size()-1);
          }
        }
      };
      assign(0,0.);++proposals;
      return chosen;
    };
    auto chosen=match_window(0.);
    // A distinct-down certificate fixes physical finger identity, not one
    // mandatory down clock. Fit a separate short press before the occupied
    // onset, retaining the calibrated phase margin on each real input.
    if(chosen.is_null()&&proof.at("kind")=="distinct-down-no-roll"){
      double lead=dwell;
      const double phase=judgment::definition("techniques").at("margin").at("phaseMs");
      for(const auto &id:missing){
        const auto &o=*objects.at(id);
        if(o.ticks.size()!=1){lead=0;break;}
        lead=std::min(lead,o.time-s.ticks[o.ticks.front()].early-phase);
      }
      if(lead>eps)chosen=match_window(lead);
    }
    if(!chosen.is_null()&&local_downs.insert(missing).second){
      double lo=1e30,hi=-1e30;for(const auto &c:chosen){lo=std::min(lo,c.at("startMs").get<double>());hi=std::max(hi,c.at("endMs").get<double>());}
      local.push_back({proof,std::move(chosen),missing,lo,hi});
      scheduled_sources.insert(missing.begin(),missing.end());
    }
  }
  std::stable_sort(local.begin(),local.end(),[](const auto &a,const auto &b){return a.lo<b.lo;});
  int batch_checks=0,bisections=0;
  std::function<void(const LocalPacket &,std::size_t,std::size_t)> split_packet;
  split_packet=[&](const LocalPacket &packet,std::size_t a,std::size_t b){
    repair_checkpoint();auto candidate=best;std::set<std::string> requested;
    for(auto i=a;i<b;++i){candidate["contacts"].push_back(packet.contacts[i]);requested.insert(packet.contacts[i].at("pressSource"));}
    ++batch_checks;candidate["report"]=check(s,candidate);
    const auto &r=candidate.at("report"),&old=best.at("report");auto hits=hit_ids(r),oldhits=hit_ids(old);
    auto includes=[](const auto &whole,const auto &part){return std::includes(whole.begin(),whole.end(),part.begin(),part.end());};
    std::set<std::string> sources;for(const auto &h:r.at("judgmentHits"))sources.insert(h.at("source"));
    bool pass=hits.size()>oldhits.size()&&includes(hits,oldhits)&&includes(sources,requested)&&
      preserves_inputs_and_constraints(old,r)&&includes(fragile(old),fragile(r))&&includes(structural(old),structural(r))&&
      includes(dye_failures(old),dye_failures(r))&&includes(ambiguities(old),ambiguities(r))&&r.at("physicalContactPeak").get<int>()<=maximum;
    if(pass){candidate["fingerPolicy"]=finger_policy(s,candidate,necessity);
      pass=candidate.at("fingerPolicy").at("fingerScopeSupported").get<bool>()&&candidate.at("fingerPolicy").at("sameHandGeometryCompliant").get<bool>()&&
        continuous_red_repair_admitted(s,best,candidate);}
    if(pass){best=std::move(candidate);++accepted;
      audit.push_back({{"certificate",packet.proof.at("id")},{"missingSources",requested},{"status","completed"},{"method","bisected-packet"},{"batchSize",b-a}});
    }else if(b-a>1){++bisections;auto mid=a+(b-a)/2;split_packet(packet,a,mid);split_packet(packet,mid,b);}
    else audit.push_back({{"certificate",packet.proof.at("id")},{"missingSources",requested},{"status","batch-rejected"},
      {"batchSize",1},{"method","bisected-packet"},{"preservesHits",includes(hits,oldhits)},
      {"preservesConstraints",preserves_inputs_and_constraints(old,r)},{"preservesMargins",includes(fragile(old),fragile(r))},
      {"allMissingHit",includes(sources,requested)}});
  };
  std::function<void(std::size_t,std::size_t)> commit=[&](std::size_t a,std::size_t b){
    repair_checkpoint();
    auto candidate=best;
    for(auto i=a;i<b;++i)for(const auto &c:local[i].contacts)candidate["contacts"].push_back(c);
    ++batch_checks;candidate["report"]=check(s,candidate);
    const auto &r=candidate.at("report"),&old=best.at("report");auto hits=hit_ids(r),oldhits=hit_ids(old);
    auto subset=[](const auto &a,const auto &b){return std::includes(a.begin(),a.end(),b.begin(),b.end());};
    std::set<std::string> sources;for(const auto &h:r.at("judgmentHits"))sources.insert(h.at("source"));
    bool pass=hits.size()>oldhits.size()&&subset(hits,oldhits)&&preserves_inputs_and_constraints(old,r)&&
      subset(fragile(old),fragile(r))&&subset(structural(old),structural(r))&&subset(dye_failures(old),dye_failures(r))&&
      subset(ambiguities(old),ambiguities(r))&&r.at("physicalContactPeak").get<int>()<=maximum;
    for(auto i=a;i<b;++i)for(const auto &id:local[i].missing)pass=pass&&sources.count(id);
    if(pass){candidate["fingerPolicy"]=finger_policy(s,candidate,necessity);pass=candidate.at("fingerPolicy").at("fingerScopeSupported").get<bool>()&&candidate.at("fingerPolicy").at("sameHandGeometryCompliant").get<bool>()&&continuous_red_repair_admitted(s,best,candidate);}
    if(pass){best=std::move(candidate);accepted+=int(b-a);
      for(auto i=a;i<b;++i)audit.push_back({{"certificate",local[i].proof.at("id")},{"missingSources",local[i].missing},{"status","completed"},{"method","non-overlapping-batch"},{"batchSize",b-a}});
    }else if(b-a>1){++bisections;auto mid=a+(b-a)/2;commit(a,mid);commit(mid,b);}
    else if(local[a].contacts.size()>1){++bisections;auto mid=local[a].contacts.size()/2;
      split_packet(local[a],0,mid);split_packet(local[a],mid,local[a].contacts.size());}
    else audit.push_back({{"certificate",local[a].proof.at("id")},{"status","batch-rejected"},{"batchSize",1},{"missingSources",local[a].missing},
      {"preservesHits",subset(hits,oldhits)},{"preservesConstraints",preserves_inputs_and_constraints(old,r)},
      {"preservesMargins",subset(fragile(old),fragile(r))},{"allMissingHit",std::all_of(local[a].missing.begin(),local[a].missing.end(),[&](const auto &id){return sources.count(id);})}});
  };
  try{
    for(std::size_t a=0;a<local.size();){
      std::size_t b=a+1;while(b<local.size()&&b-a<64&&local[b].lo>local[b-1].hi+eps)++b;
      commit(a,b);a=b;
    }
  }catch(const RepairDeadlineReached &){exhausted=true;}
  // Reserve only a bounded tail for route-changing legacy alternatives after
  // all simple packets have had their batch replay opportunity.
  repair_deadline=std::min(repair_deadline,std::chrono::steady_clock::now()+std::chrono::seconds(1));
  std::set<std::vector<std::string>> fallback_missing;
  const auto calendar=std::hash<std::string>{}(best.at("contacts").dump());
  auto stalled=previous_completion.value("stalledCalendar",std::size_t(0))==calendar?previous_completion.value("stalledPackets",json::object()):json::object();
  try {for(const auto &proof:packets){
    if(!focus.empty())break;
    if(proof.at("downSources").empty()||proof.at("minimumDistinctFingers").get<int>()>maximum)continue;
    std::set<std::string> actual;for(const auto &h:best.at("report").at("judgmentHits"))actual.insert(h.at("source"));
    std::vector<std::string> missing;
    for(const auto &id:proof.at("downSources"))if(!actual.count(id))missing.push_back(id);
    if(missing.empty())continue;
    auto missing_key=missing;std::sort(missing_key.begin(),missing_key.end());
    if(!fallback_missing.insert(missing_key).second)continue;
    auto stalled_key=json(missing_key).dump();auto hit_count=hit_ids(best.at("report")).size();
    if(stalled.contains(stalled_key)&&stalled.at(stalled_key)==hit_count)continue;
    if(repair_work_exhausted()){exhausted=true;break;}
    json entry={{"certificate",proof.at("id")},{"missingSources",missing},{"proposals",0},{"status","unresolved"}};
    if(missing.size()>proof.at("downSources").size()){
      entry["reason"]="Missing inputs exceed the source-proved extra quota";audit.push_back(std::move(entry));continue;
    }
    if(fallback_attempted>=settings.at("maximumPackets").get<int>()){
      exhausted=true;entry["reason"]="Packet proposal budget exhausted";audit.push_back(std::move(entry));break;
    }
    ++fallback_attempted;
    if(!screened.count(packet_key(proof)))++attempted;
    auto old_hits=hit_ids(best.at("report")),old_fragile=fragile(best.at("report")),old_structural=structural(best.at("report"));
    auto old_dye=dye_failures(best.at("report")),old_ambiguities=ambiguities(best.at("report"));
    std::vector<std::vector<std::string>> assignments;
    double phase=judgment::definition("techniques").at("margin").at("phaseMs");
    double dwell=judgment::definition("techniques").at("necessaryPress").at("maximumEpisodeMs");
    double time=objects.at(missing.front())->time;
    std::vector<std::string> available;std::map<std::string,std::size_t> excursions;
    std::map<std::string,std::tuple<std::size_t,double,double>> boundary_shifts;
    for(const std::string f:{"L.index","R.index"}){
      bool free=true;std::vector<std::size_t> busy;
      for(std::size_t j=0;j<best.at("contacts").size();++j){const auto &c=best.at("contacts")[j];if(c.at("finger")==f&&c.at("startMs").get<double>()<time+3*phase+2*dwell&&c.at("endMs").get<double>()>time-phase-dwell){free=false;busy.push_back(j);}}
      if(!free&&busy.size()==1){auto j=busy.front();const auto &c=best.at("contacts")[j];bool hold=false,arc=false;
        for(const auto &h:best.at("report").at("judgmentHits"))if(h.at("contact")==c.at("id")){auto kind=objects.at(h.at("source"))->kind;hold=hold||kind=="hold";arc=arc||kind=="arc";}
        for(const auto &id:c.at("sources"))if(objects.count(id)){arc=arc||objects.at(id)->kind=="arc";}
        if(!arc&&c.at("pressSource").is_null()){
          double a=c.at("startMs"),b=c.at("endMs");
          if(b<=time+3*phase+2*dwell&&time-phase-8>a+8){free=true;boundary_shifts[f]={j,a,std::min(b,time-phase-8)};}
          else if(a>=time-phase-dwell&&time+dwell+phase+8<b-8){free=true;boundary_shifts[f]={j,std::max(a,time+dwell+phase+8),b};}
        }
        if(!free&&!arc&&c.at("startMs").get<double>()<time-2*phase-dwell&&c.at("endMs").get<double>()>time+3*phase+2*dwell){free=true;excursions[f]=j;}
      }
      if(free)available.push_back(f);
    }

    std::vector<std::string> truly_free_base,excursion_base;
    for(const auto &f:available)(excursions.count(f)?excursion_base:truly_free_base).push_back(f);
    std::vector<std::string> extras{"L.thumb","R.thumb"};
    if(proof.value("basis","")!="ergonomic")extras.insert(extras.end(),{"L.middle","R.middle","L.ring","R.ring"});
    bool mirror_frame=false;for(const auto &object:s.objects)if(std::abs(object.point[0]-.5)>eps){mirror_frame=object.point[0]>.5;break;}
    if(mirror_frame)for(auto &f:extras)f[0]=f[0]=='L'?'R':'L';
    extras.erase(std::remove_if(extras.begin(),extras.end(),[&](const std::string &f){
      for(const auto &c:best.at("contacts"))if(c.at("finger")==f&&c.at("startMs").get<double>()<time+dwell+phase&&c.at("endMs").get<double>()>time-phase)return true;
      return false;
    }),extras.end());
    // Certified extras must be tried before optional Hold excursions.
    for(int mode:{0,1}){
      auto bases=truly_free_base;
      if(mode)bases.insert(bases.end(),excursion_base.begin(),excursion_base.end());
      bases.resize(std::min(missing.size(),bases.size()));
      std::size_t needed=missing.size()-bases.size();
      if(needed>extras.size())continue;
      std::vector<std::vector<std::string>> choices;std::vector<std::string> choice;
      std::function<void(std::size_t)> choose=[&](std::size_t first){
        if(choice.size()==needed){choices.push_back(choice);return;}
        for(std::size_t k=first;k<extras.size();++k){choice.push_back(extras[k]);choose(k+1);choice.pop_back();}
      };choose(0);
      for(const auto &extra:choices){auto fingers=bases;fingers.insert(fingers.end(),extra.begin(),extra.end());std::sort(fingers.begin(),fingers.end());
        do{if(std::find(assignments.begin(),assignments.end(),fingers)==assignments.end())assignments.push_back(fingers);}while(std::next_permutation(fingers.begin(),fingers.end()));}
    }
    std::optional<json> improved;std::size_t best_errors=0;double best_work=0;
    std::array<int,3> improved_priority{100,100,100};
    bool arc_collision=false;
    for(const auto &id:missing){const auto &o=*objects.at(id);for(auto oi:s.arc_objects){const auto &arc=s.objects[oi];
      if(arc.kind=="arc"&&!arc.auxiliary&&s.present(arc,o.time)&&s.accepts(arc,o.point,o.time))arc_collision=true;
    }}
    struct PacketMatch {std::vector<std::string> fingers,downs;bool whole;bool swap_suffix=false;bool balanced=false;};
    std::vector<PacketMatch> matches;
    for(const auto &a:assignments)matches.push_back({a,missing,false});
    // Re-match the complete certified down packet, including occupied extras.
    // Every proposal below shares the incremental admission and clock checks.
    std::vector<std::string> packet_downs=proof.at("downSources").get<std::vector<std::string>>();
    double packet_ms=judgment::definition("techniques").at("taxonomy").at("packetMs");
    if(packet_downs.size()<=std::size_t(maximum)){
      std::size_t count=std::min(packet_downs.size(),std::size_t(2+proof.at("extraBeyondTwo").get<int>()));
      std::vector<std::string> fingers{"L.index","R.index"};
      for(const auto &c:best.at("contacts"))if(c.at("finger")!="L.index"&&c.at("finger")!="R.index"&&
        c.at("startMs").get<double>()<time+9&&c.at("endMs").get<double>()>time&&
        !c.at("pressSource").is_null()&&std::find(packet_downs.begin(),packet_downs.end(),c.at("pressSource").get<std::string>())!=packet_downs.end()){
          auto f=c.at("finger").get<std::string>();if(std::find(fingers.begin(),fingers.end(),f)==fingers.end())fingers.push_back(f);
      }
      for(const auto &f:extras)if(fingers.size()<count&&std::find(fingers.begin(),fingers.end(),f)==fingers.end())fingers.push_back(f);
      if(count==packet_downs.size()&&fingers.size()==count){
        std::sort(fingers.begin(),fingers.end());
        do{matches.push_back({fingers,packet_downs,true});}while(std::next_permutation(fingers.begin(),fingers.end()));
      }
    }
    auto originals=matches;for(auto m:originals)if(m.whole){m.balanced=true;matches.push_back(m);m.swap_suffix=true;matches.push_back(std::move(m));}
    auto role_cost=[&](const PacketMatch &m){double n=0;
      for(std::size_t i=0;i<m.downs.size();++i){const auto &o=*objects.at(m.downs[i]);bool base=m.fingers[i]=="L.index"||m.fingers[i]=="R.index";
        for(auto ai:s.arc_objects){const auto &arc=s.objects[ai];if(arc.kind!="arc"||arc.auxiliary)continue;
          bool overlaps=s.present(arc,o.time)&&s.accepts(arc,o.point,o.time);
          if(std::abs(arc.time-o.time)<=phase)overlaps=overlaps||s.accepts(arc,o.point,arc.time);
          if(overlaps&&!base)n+=1000;
        }
        if(base&&m.whole){auto finger=m.swap_suffix?(m.fingers[i]=="L.index"?"R.index":"L.index"):m.fingers[i];
          for(const auto &c:best.at("contacts"))if(c.at("finger")==finger&&c.at("startMs").get<double>()<=o.time+dwell+phase&&c.at("endMs").get<double>()>o.time+dwell+phase){
            auto q=at(c,o.time+dwell+phase);n+=std::hypot(o.point[0]-q[0],o.point[1]-q[1]);break;}
        }
      }return n;
    };
    auto finger_priority=[](const PacketMatch &m){std::array<int,3> priority{};
      for(const auto &f:m.fingers){auto n=f.substr(2);if(n=="ring")++priority[0];else if(n=="middle")++priority[1];else if(n=="thumb")++priority[2];}return priority;};
    std::stable_sort(matches.begin(),matches.end(),[&](const PacketMatch &a,const PacketMatch &b){
      if(finger_priority(a)!=finger_priority(b))return finger_priority(a)<finger_priority(b);
      if(a.whole!=b.whole)return arc_collision?a.whole:!a.whole;
      return role_cost(a)<role_cost(b);
    });
    // Search role partitions before spatial offsets; each role gets its centre
    // proposal before any role consumes the budget on placement variants.
    for(int placement=0;placement<(arc_collision?3:1);++placement)for(const auto &match:matches){
      if(improved&&finger_priority(match)>improved_priority)continue;
      if(!improved&&entry.value("inputLedgerRejected",0)+entry.value("replayRejected",0)+entry.value("scopeRejected",0)+entry.value("phaseRejected",0)>=8){entry["prunedWithoutProgress"]=true;break;}
      const auto &assignment=match.fingers;const auto &missing=match.downs;
      repair_checkpoint();
      if(entry.at("proposals").get<int>()>=settings.at("maximumAssignments").get<int>())break;
      entry["proposals"]=entry.at("proposals").get<int>()+1;++proposals;
      auto candidate=best;std::set<std::string> ids;for(const auto &c:candidate.at("contacts"))ids.insert(c.at("id"));
      bool constructed=true;
      for(std::size_t i=0;i<missing.size();++i){
        const auto &o=*objects.at(missing[i]);auto press_point=o.point;
        if(placement){
          int best_overlap=100000;
          for(double dx:(o.kind=="tap"?std::vector<double>{-.18,0.,.18}:std::vector<double>{-.15,0.,.15}))
            for(double dy:(o.kind=="tap"?std::vector<double>{0.}:std::vector<double>{-.08,0.,.08})){
              judgment::Point q{o.point[0]+dx,o.point[1]+dy};if(!s.accepts(o,q,o.time))continue;
              int overlap=0;for(auto oi:s.arc_objects){const auto &arc=s.objects[oi];if(arc.kind=="arc"&&!arc.auxiliary&&s.present(arc,o.time)&&s.accepts(arc,q,o.time))++overlap;}
              if(overlap<best_overlap||(placement==2&&overlap==best_overlap)){best_overlap=overlap;press_point=q;}
            }
        }
        std::string id="necessary-press-"+o.id;while(ids.count(id))id+="-next";ids.insert(id);
        double end=o.time+judgment::definition("techniques").at("necessaryPress").at("maximumEpisodeMs").get<double>();
        if(match.whole&&assignment[i]!="L.index"&&assignment[i]!="R.index"){
          std::vector<std::size_t> busy;
          for(std::size_t j=0;j<candidate["contacts"].size();++j){const auto &c=candidate["contacts"][j];
            if(c.at("finger")==assignment[i]&&c.at("startMs").get<double>()<o.time+9&&c.at("endMs").get<double>()>o.time)busy.push_back(j);
          }
          if(busy.size()>1){constructed=false;break;}
          if(!busy.empty()){
            auto &c=candidate["contacts"][busy.front()];
            if(c.at("pressSource").is_null()||std::find(packet_downs.begin(),packet_downs.end(),c.at("pressSource").get<std::string>())==packet_downs.end()){constructed=false;break;}
            c["pressSource"]=o.id;c["path"]=json::array({{{"timeMs",c.at("startMs")},{"point",press_point}},{{"timeMs",c.at("endMs")},{"point",press_point}}});
            continue;
          }
        }
        if(match.whole&&(assignment[i]=="L.index"||assignment[i]=="R.index")){
          std::vector<std::size_t> busy;
          for(std::size_t j=0;j<candidate["contacts"].size();++j){const auto &c=candidate["contacts"][j];
            if(c.at("finger")==assignment[i]&&c.at("startMs").get<double>()<o.time+9&&c.at("endMs").get<double>()>o.time)busy.push_back(j);
          }
          if(busy.size()>1){constructed=false;break;}
          if(!busy.empty()){
            auto j=busy.front();auto original=candidate["contacts"][j];double start=original.at("startMs"),finish=original.at("endMs");
            bool packet_press=!original.at("pressSource").is_null()&&std::find(packet_downs.begin(),packet_downs.end(),original.at("pressSource").get<std::string>())!=packet_downs.end()&&std::abs(start-time)<=packet_ms;
            auto centres=release_centres(s,best.at("report"),original,o.time,phase);
            double cut=match.balanced&&!centres.empty()?centres.front():o.time-40;
            if(!packet_press&&(!original.at("pressSource").is_null()&&start+8>=cut)){constructed=false;break;}
            if(!packet_press&&start<cut){
              auto prefix=original;prefix["endMs"]=cut;prefix["path"]=json::array();
              for(const auto &k:original.at("path"))if(k.at("timeMs").get<double>()<cut)prefix["path"].push_back(k);
              prefix["path"].push_back({{"timeMs",cut},{"point",at(original,cut)}});candidate["contacts"].push_back(prefix);
            }
            auto suffix_original=original;
            if(match.swap_suffix)for(const auto &c:best.at("contacts"))if(c.at("finger")!=(assignment[i])&&(c.at("finger")=="L.index"||c.at("finger")=="R.index")&&c.at("startMs").get<double>()<=end+phase&&c.at("endMs").get<double>()>end+phase){suffix_original=c;finish=c.at("endMs");break;}
            auto changed=original;changed["id"]=id;changed["pressSource"]=o.id;changed["startMs"]=o.time;changed["endMs"]=std::max(end,finish);
            changed["path"]=json::array({{{"timeMs",o.time},{"point",press_point}},{{"timeMs",end},{"point",press_point}}});
            double ret=std::min(finish,end+phase);
            if(ret>end)changed["path"].push_back({{"timeMs",ret},{"point",at(suffix_original,ret)}});
            for(const auto &k:suffix_original.at("path"))if(k.at("timeMs").get<double>()>ret)changed["path"].push_back(k);
            changed["method"]="necessary-whole-packet-carry";changed["sources"].push_back(o.id);
            candidate["contacts"][j]=changed;continue;
          }
        }
        if(!match.whole&&boundary_shifts.count(assignment[i])){
          auto [j,a,b]=boundary_shifts.at(assignment[i]);auto original=candidate["contacts"][j];json path=json::array({{{"timeMs",a},{"point",at(original,a)}}});
          for(const auto &k:original.at("path"))if(k.at("timeMs").get<double>()>a&&k.at("timeMs").get<double>()<b)path.push_back(k);
          path.push_back({{"timeMs",b},{"point",at(original,b)}});auto &changed=candidate["contacts"][j];changed["startMs"]=a;changed["endMs"]=b;changed["path"]=path;
        }
        if(!match.whole&&excursions.count(assignment[i])){
          auto j=excursions.at(assignment[i]);auto original=candidate["contacts"][j],prefix=original,suffix=original;
          double cut=o.time-phase-8,ret=end+phase;
          prefix["endMs"]=cut;prefix["path"]=json::array();suffix["startMs"]=o.time;suffix["id"]=id;suffix["pressSource"]=o.id;suffix["path"]=json::array();
          for(const auto &k:original.at("path"))if(k.at("timeMs").get<double>()<cut)prefix["path"].push_back(k);
          prefix["path"].push_back({{"timeMs",cut},{"point",at(original,cut)}});
          suffix["path"].push_back({{"timeMs",o.time},{"point",press_point}});suffix["path"].push_back({{"timeMs",end},{"point",press_point}});suffix["path"].push_back({{"timeMs",ret},{"point",at(original,ret)}});
          for(const auto &k:original.at("path"))if(k.at("timeMs").get<double>()>ret)suffix["path"].push_back(k);
          candidate["contacts"][j]=prefix;candidate["contacts"].push_back(suffix);continue;
        }
        candidate["contacts"].push_back({{"id",id},{"finger",assignment[i]},{"startMs",o.time},{"endMs",end},{"pressSource",o.id},
          {"sources",{o.id}},{"method","necessary-packet-completion"},{"judgmentHits",json::array()},
          {"path",{{{"timeMs",o.time},{"point",press_point}},{{"timeMs",end},{"point",press_point}}}}});
      }
      if(!constructed)continue;
      if(match.whole&&match.swap_suffix)for(auto &c:candidate["contacts"])if(c.at("startMs").get<double>()>time+dwell+phase&&
        std::any_of(best.at("contacts").begin(),best.at("contacts").end(),[&](const json &q){return q.at("id")==c.at("id");})){
          if(c.at("finger")=="L.index")c["finger"]="R.index";else if(c.at("finger")=="R.index")c["finger"]="L.index";
      }
      // Reject busy-finger insertions before any full-plan timeline replay.
      for(const auto &c:candidate.at("contacts"))if(c.value("method","")=="necessary-packet-completion"){
        bool inserted=std::none_of(best.at("contacts").begin(),best.at("contacts").end(),[&](const json &old){return old.at("id")==c.at("id");});
        if(!inserted)continue;
        for(const auto &d:candidate.at("contacts"))if(d.at("id")!=c.at("id")&&d.at("finger")==c.at("finger")&&
          d.at("startMs").get<double>()<c.at("endMs").get<double>()-eps&&d.at("endMs").get<double>()>c.at("startMs").get<double>()+eps){constructed=false;break;}
        if(!constructed)break;
      }
      if(constructed&&(!same_hand_geometry_compliant(candidate,&s)||!same_hand_techniques_compliant(s,candidate)))constructed=false;
      if(!constructed){entry["calendarRejected"]=entry.value("calendarRejected",0)+1;continue;}
      replay(s,candidate);const auto &report=candidate.at("report");auto now=hit_ids(report),risks=fragile(report),hard=structural(report);
      auto dyes=dye_failures(report),ambiguous=ambiguities(report);std::set<std::string> sources;
      for(const auto &h:report.at("judgmentHits"))sources.insert(h.at("source"));
      std::set<std::string> old_inputs,new_inputs;
      for(const auto &h:best.at("report").at("timelineAudit").at("physicalInputConsumptions"))old_inputs.insert(h.at("source"));
      for(const auto &h:report.at("timelineAudit").at("physicalInputConsumptions"))new_inputs.insert(h.at("source"));
      if(!std::includes(new_inputs.begin(),new_inputs.end(),old_inputs.begin(),old_inputs.end())){entry["inputLedgerRejected"]=entry.value("inputLedgerRejected",0)+1;continue;}
      bool all_new=std::all_of(missing.begin(),missing.end(),[&](const auto &id){return sources.count(id);});
      if(!all_new||now.size()<=old_hits.size()||!preserves_inputs_and_constraints(best.at("report"),report)||!std::includes(now.begin(),now.end(),old_hits.begin(),old_hits.end())||
        !std::includes(old_fragile.begin(),old_fragile.end(),risks.begin(),risks.end())||
        !std::includes(old_structural.begin(),old_structural.end(),hard.begin(),hard.end())||
        !std::includes(old_dye.begin(),old_dye.end(),dyes.begin(),dyes.end())||
        !std::includes(old_ambiguities.begin(),old_ambiguities.end(),ambiguous.begin(),ambiguous.end())||
        report.at("physicalContactPeak").get<int>()>maximum){
        entry["replayRejected"]=entry.value("replayRejected",0)+1;
        entry["lastRejection"]={{"allMissingHit",all_new},{"preservesHits",std::includes(now.begin(),now.end(),old_hits.begin(),old_hits.end())},{"preservesMargins",std::includes(old_fragile.begin(),old_fragile.end(),risks.begin(),risks.end())},{"preservesStructure",std::includes(old_structural.begin(),old_structural.end(),hard.begin(),hard.end())},{"preservesDye",std::includes(old_dye.begin(),old_dye.end(),dyes.begin(),dyes.end())},{"preservesAmbiguities",std::includes(old_ambiguities.begin(),old_ambiguities.end(),ambiguous.begin(),ambiguous.end())}};continue;
      }
      candidate["fingerPolicy"]=finger_policy(s,candidate,necessity);
      if(!candidate.at("fingerPolicy").at("fingerScopeSupported").get<bool>()||!candidate.at("fingerPolicy").at("sameHandGeometryCompliant").get<bool>()){entry["scopeRejected"]=entry.value("scopeRejected",0)+1;continue;}
      bool robust=true;json variants=json::array();
      const double probe=std::min(phase,std::max(0.,judgment::definition("judgment").at("parameters").at("bigPureMs").get<double>()-phase));
      // Atomic packet clocks: all rebound/new real downs move by +/-5 ms,
      // independently of all cropped index releases moving by +/-20 ms.
      for(double down:endpoint_shifts(probe))for(double release:endpoint_shifts(phase)){OuterNominalReplay outer_probe(release!=0||down!=0);
        repair_checkpoint();auto variant=candidate;
        for(auto &c:variant["contacts"]){
          auto prior=std::find_if(best.at("contacts").begin(),best.at("contacts").end(),[&](const json &v){return v.at("id")==c.at("id");});
          bool real=!c.at("pressSource").is_null()&&std::find(missing.begin(),missing.end(),c.at("pressSource").get<std::string>())!=missing.end();
          bool cropped=prior!=best.at("contacts").end()&&c.at("endMs").get<double>()<prior->at("endMs").get<double>();
          double start=c.at("startMs"),end=c.at("endMs");auto original=c;json path=json::array();
          if(real){c["startMs"]=start+down;if(end-start<=dwell+eps)c["endMs"]=end+down;
            for(auto &k:c["path"])if(k.at("timeMs").get<double>()<=start+dwell+eps)k["timeMs"]=k.at("timeMs").get<double>()+down;
          }
          if(cropped){end=c.at("endMs").get<double>()+release;c["endMs"]=end;
            for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()<end)path.push_back(k);
            knot(path,end,at(original,end));c["path"]=path;
          }
        }
        auto r=check(s,variant);auto vh=hit_ids(r),vf=fragile(r);
        bool pass=std::includes(vh.begin(),vh.end(),now.begin(),now.end())&&std::includes(old_fragile.begin(),old_fragile.end(),vf.begin(),vf.end())&&preserves_inputs_and_constraints(best.at("report"),r)&&r.at("physicalContactPeak").get<int>()<=maximum;
        if(pass){variant["report"]=r;auto policy=finger_policy(s,variant,necessity);pass=policy.at("fingerScopeSupported").get<bool>()&&policy.at("sameHandGeometryCompliant").get<bool>();}
        robust&=pass;variants.push_back({{"downShiftMs",down},{"releaseShiftMs",release},{"passed",pass}});
        if(!pass)break;
      }
      for(const auto &[finger,shifted]:boundary_shifts){
        if(match.whole)continue;
        if(std::find(assignment.begin(),assignment.end(),finger)==assignment.end())continue;
        auto [j,a,b]=shifted;const auto &original=best.at("contacts")[j];
        for(bool start_endpoint:{true,false}){
          if((start_endpoint?a:b)==original.at(start_endpoint?"startMs":"endMs").get<double>())continue;
          for(double delta:endpoint_shifts(phase,false)){OuterNominalReplay outer_probe(delta!=0);repair_checkpoint();auto variant=candidate;auto &c=variant["contacts"][j];
            double lo=c.at("startMs"),hi=c.at("endMs");if(start_endpoint)lo+=delta;else hi+=delta;
            json path=json::array({{{"timeMs",lo},{"point",at(original,lo)}}});
            for(const auto &k:original.at("path"))if(k.at("timeMs").get<double>()>lo&&k.at("timeMs").get<double>()<hi)path.push_back(k);
            path.push_back({{"timeMs",hi},{"point",at(original,hi)}});c["path"]=path;c["startMs"]=lo;c["endMs"]=hi;
            auto r=check(s,variant);auto vh=hit_ids(r),vf=fragile(r);
            bool pass=std::includes(vh.begin(),vh.end(),now.begin(),now.end())&&std::includes(old_fragile.begin(),old_fragile.end(),vf.begin(),vf.end())&&preserves_inputs_and_constraints(best.at("report"),r)&&r.at("physicalContactPeak").get<int>()<=maximum;
            robust&=pass;variants.push_back({{"boundaryFinger",finger},{"startEndpoint",start_endpoint},{"shiftMs",delta},{"passed",pass}});
          }
        }
      }
      if(match.whole)for(std::size_t j=0;j<candidate.at("contacts").size();++j){const auto &c=candidate.at("contacts")[j];
        auto found=std::find_if(best.at("contacts").begin(),best.at("contacts").end(),[&](const json &old){return old.at("id")==c.at("id");});
        if(found==best.at("contacts").end())continue;
        for(bool start_endpoint:{true,false}){const char *key=start_endpoint?"startMs":"endMs";
          if(c.at(key)==found->at(key))continue;
          for(double shift:endpoint_shifts(phase,false)){OuterNominalReplay outer_probe(shift!=0);repair_checkpoint();auto variant=candidate;auto &v=variant["contacts"][j];
            double a=v.at("startMs"),b=v.at("endMs");if(start_endpoint)a+=shift;else b+=shift;
            json path=json::array({{{"timeMs",a},{"point",at(c,a)}}});for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()>a&&k.at("timeMs").get<double>()<b)path.push_back(k);
            path.push_back({{"timeMs",b},{"point",at(c,b)}});v["path"]=path;v["startMs"]=a;v["endMs"]=b;
            auto r=check(s,variant);auto vh=hit_ids(r),vf=fragile(r);
            bool pass=std::includes(vh.begin(),vh.end(),now.begin(),now.end())&&std::includes(old_fragile.begin(),old_fragile.end(),vf.begin(),vf.end())&&preserves_inputs_and_constraints(best.at("report"),r)&&r.at("physicalContactPeak").get<int>()<=maximum;
            robust&=pass;variants.push_back({{"boundaryContact",c.at("id")},{"startEndpoint",start_endpoint},{"shiftMs",shift},{"passed",pass}});
          }
        }
      }
      entry["phaseVariants"]=variants;if(!robust){entry["phaseRejected"]=entry.value("phaseRejected",0)+1;continue;}
      auto errors=report.at("issues").size()+report.at("timelineAudit").at("ambiguities").size();
      candidate["measurements"]=demands(s,candidate);double work=candidate.at("measurements").at("cost").at("total");
      auto priority=finger_priority(match);
      if(!improved||priority<improved_priority||(priority==improved_priority&&(errors<best_errors||(errors==best_errors&&work<best_work)))){improved=std::move(candidate);best_errors=errors;best_work=work;improved_priority=priority;}
      if(improved&&(proof.at("kind")=="protection-budget-excursion-bound"||proof.at("kind")=="stored-protection-swap")&&missing.size()==1)break;
    }
    if(improved){
      best=std::move(*improved);++accepted;entry["status"]="completed";entry["hitsAdded"]=hit_ids(best.at("report")).size()-old_hits.size();
    }else {entry["reason"]="No assignment preserved the full replay, margins and actual finger scope";stalled[stalled_key]=hit_count;}
    audit.push_back(std::move(entry));
  }
  }catch(const RepairDeadlineReached &){exhausted=true;}
  // Return already certified packets even when a later proposal hits the slice.
  struct FinishPackets {std::chrono::steady_clock::time_point saved=repair_deadline;
    FinishPackets(){repair_deadline=std::chrono::steady_clock::time_point::max();}
    ~FinishPackets(){repair_deadline=saved;}
  } finish_packets;
  best["fingerPolicy"]=finger_policy(s,best,necessity);best["measurements"]=demands(s,best);
  best["jointEntryExitScheduleSolved"]=best.at("report").at("status")=="valid";
  best["packetCompletion"]={{"method","source-certified-fresh-packet/1"},{"status",accepted?"improved":"unchanged"},
    {"packetsAttempted",attempted+previous_completion.value("packetsAttempted",0)},{"packetsCompleted",accepted+previous_completion.value("packetsCompleted",0)},{"proposals",proposals+previous_completion.value("proposals",0)},{"budgetExhausted",exhausted},
    {"stalledPackets",stalled},{"stalledCalendar",calendar},{"baseWindowReplayChecks",base_window_checks},{"batchReplayChecks",batch_checks+previous_completion.value("batchReplayChecks",0)},{"batchBisections",bisections+previous_completion.value("batchBisections",0)},{"locallyValidPackets",local.size()+previous_completion.value("locallyValidPackets",std::size_t(0))},
    {"hitsBefore",initial_hits.size()},{"hitsAfter",hit_ids(best.at("report")).size()},{"audit",audit}};
  for(auto it=nested.begin();it!=nested.end();++it)best[it.key()]=std::move(it.value());
  return best;
}
}
