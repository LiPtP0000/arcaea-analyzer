#include "arcaea/execution/control_roles.hpp"
#include "arcaea/execution/eda/pnr_constraints.hpp"
#include "arcaea/execution/joint_planner.hpp"
#include "arcaea/execution/eda/eco_commit.hpp"
#include "arcaea/execution/eda/eco_pnr.hpp"
#include "arcaea/execution/eda/macro_routes.hpp"
#include "arcaea/execution/eda/layout_codec.hpp"
#include "arcaea/execution/eda/live_telemetry.hpp"
#include "arcaea/execution/eda/drc_oracle.hpp"
#include "arcaea/execution/robustness.hpp"
#include "arcaea/execution/route_edits.hpp"
#include "arcaea/execution/event_identity.hpp"
#include "arcaea/execution/policy.hpp"
#include "arcaea/execution/repair_budget.hpp"
#include <tuple>
#include <limits>
#include <cstdlib>
#include <cstdint>
#include <iostream>
#include <unordered_map>
namespace arcaea::schedule::eda {
namespace {
// Keep the contact order used by native replay, but retain only one copy of
// each distinct physical contact across the macro's proposals.
class ProposalHistory {
 using ContactId=std::uint32_t;
 struct OriginalContact {const json *contact;ContactId id;};
 std::unordered_map<std::string_view,OriginalContact> original_;
 std::unordered_map<std::string,ContactId> variants_;
 std::set<std::pair<std::string,std::vector<ContactId>>> seen_;
 ContactId next_id_=0;

 ContactId contact_id(const json &contact){
  const auto &name=contact.at("id").get_ref<const std::string &>();
  auto original=original_.find(name);
  if(original!=original_.end()){
   const auto &before=*original->second.contact;
   if(before.at("finger")==contact.at("finger")&&before.at("startMs")==contact.at("startMs")&&
      before.at("endMs")==contact.at("endMs")&&before.at("path")==contact.at("path"))
    return original->second.id;
  }
  auto key=json::array({name,contact.at("finger"),contact.at("startMs"),contact.at("endMs"),contact.at("path")}).dump();
  auto [entry,inserted]=variants_.try_emplace(std::move(key),next_id_);
  if(inserted)++next_id_;
  return entry->second;
 }

public:
 explicit ProposalHistory(const json &layout){
  for(const auto &contact:layout.at("contacts"))
   original_.emplace(contact.at("id").get_ref<const std::string &>(),OriginalContact{&contact,next_id_++});
 }
 bool insert(const json &layout){
  auto header=json::array({layout.value("format",std::string())});
  if(layout.contains("techniqueInvocations"))
   header.push_back({"techniqueInvocations",layout.at("techniqueInvocations")});
  else if(layout.contains("supplement"))
   header.push_back({"supplement",layout.at("supplement")});
  std::vector<ContactId> contacts;
  contacts.reserve(layout.at("contacts").size());
  for(const auto &contact:layout.at("contacts"))contacts.push_back(contact_id(contact));
  return seen_.emplace(header.dump(),std::move(contacts)).second;
 }
};

std::set<std::string> hit_ids(const json &r){std::set<std::string> out;for(const auto &h:r.at("judgmentHits"))out.insert(h.at("judgment"));return out;}
auto motion_key(const json &motion){
 auto number=[](const json &v){return v.is_number()?v.get<double>():std::numeric_limits<double>::infinity();};
 return std::tuple{motion.at("yellowRegionCount").get<std::size_t>(),number(motion.at("route").at("peakSpeed")),number(motion.at("route").at("motionDemand"))};
}
auto quality(const judgment::Source &s,const json &p,const json &r,json *observed_motion=nullptr){
 auto motion=review_route_motion(p);auto ta=nominal_acceptance_only?json{{"belowThresholdCount",0}}:measure_touch_area_stability(s,p,r);auto [yellow,peak,demand]=motion_key(motion);
 auto result=std::tuple{r.at("issues").size()+r.at("timelineAudit").at("ambiguities").size(),s.ticks.size()-r.at("judgmentHits").size(),ta.at("belowThresholdCount").get<std::size_t>(),yellow,peak,demand};
 if(observed_motion)*observed_motion=std::move(motion);return result;
}
bool within(const EcoWindow &w,const json &before,const json &after){
 if(w.permission==EditPermission::RemoveOnly)return false;
 if(w.permission==EditPermission::ReleaseOnly&&!unchanged_prefix_release(before,after))return false;
 if(after.at("startMs").get<double>()<w.begin||after.at("endMs").get<double>()>w.end)return false;
 // This generator writes complete contacts only. Frozen exterior paths are
 // never silently cut off to make an undersized cone appear sufficient.
 return before.at("startMs").get<double>()>=w.begin&&before.at("endMs").get<double>()<=w.end;
}

std::optional<json> round_native_reversals(const judgment::Source &s,const json &contact,
                                           const json &report,const json &events){
 const auto &path=contact.at("path"),&id=contact.at("id");
 if(path.size()<3)return {};
 std::vector<judgment::Interval> regions;
 for(const auto &event:events)if(event.at("kind")=="acute-reversal"&&
     !event.value("freeTransferLowerBound",false)&&
     std::find(event.at("contacts").begin(),event.at("contacts").end(),id)!=event.at("contacts").end())
  regions.push_back({event.at("witnessStartMs"),event.at("witnessEndMs")});
 if(regions.empty())return {};
 std::map<std::string,const judgment::Object *> objects;
 for(const auto &o:s.objects)objects.emplace(o.id,&o);
 std::vector<std::pair<double,const judgment::Object *>> hits;
 for(const auto &hit:report.at("judgmentHits"))if(hit.at("contact")==id)
  hits.emplace_back(hit.at("timeMs"),objects.at(hit.at("source")));
 json result=contact,rounded=json::array({path.front()});
 bool changed=false;
 for(std::size_t i=1;i+1<path.size();++i){
  const double prev=path[i-1].at("timeMs"),time=path[i].at("timeMs"),next=path[i+1].at("timeMs");
  double radius=0;
  for(const auto &span:regions)if(time>span[0]&&time<span[1])
   radius=std::max(radius,std::min({(time-prev)/2,(next-time)/2,time-span[0],span[1]-time}));
  if(radius<=route_edits::kEps){rounded.push_back(path[i]);continue;}
  const auto apex=path[i].at("point").get<judgment::Point>();
  const auto before=route_edits::path_at(contact,time-radius),after=route_edits::path_at(contact,time+radius);
  if((apex[0]-before[0])*(after[0]-apex[0])+(apex[1]-before[1])*(after[1]-apex[1])>=0){
   rounded.push_back(path[i]);continue;
  }
  const auto curve=[&](double clock){
   const double u=(clock-time+radius)/(2*radius),v=1-u;
   return judgment::Point{v*v*before[0]+2*u*v*apex[0]+u*u*after[0],v*v*before[1]+2*u*v*apex[1]+u*u*after[1]};
  };
  std::set<double> clocks{time-radius,time-radius/2,time,time+radius/2,time+radius};
  for(const auto &[clock,source]:hits)if(clock>=time-radius&&clock<=time+radius)clocks.insert(clock);
  bool supported=true;
  for(const auto &[clock,source]:hits){
   if(clock>=time-radius&&clock<=time+radius&&!s.accepts(*source,curve(clock),clock))supported=false;
   if(source->kind!="arc")continue;
   // Retain authored box support wherever this already credited Arc could
   // use the original shoulder, including between the credited clocks.
   for(const double check:clocks)if(s.accepts(*source,route_edits::path_at(contact,check),check)&&
                                  !s.accepts(*source,curve(check),check))supported=false;
  }
  if(!supported){rounded.push_back(path[i]);continue;}
  for(const double clock:clocks)route_edits::push_knot(rounded,clock,curve(clock));
  changed=true;
 }
 if(!changed)return {};
 rounded.push_back(path.back());
 result["path"]=std::move(rounded);
 return result;
}
}
EcoResult repair_layout_seed(const DesignSpec &design,const MacroGraph &graph,const LayoutSeed &input,const std::vector<EcoWindow> &write,PnrBudget &budget,bool allow_topology){
 const auto &s=design.source();DrcOracle oracle(s);EcoResult result;result.seed=input;
 EcoCommitCache commit_cache(design);
 result.seed.drc_assessment=oracle.assess(input.physical_layout);
 result.seed.violations=result.seed.drc_assessment.at("issues");
 result.cone=derive_eco_cone(design,input.physical_layout,write);
 if(result.cone.status!=ConeStatus::Closed){result.attempts.push_back({{"reason",result.cone.describe().at("status")},{"defects",result.cone.defects}});return result;}
 if(!refinement_nominal_clean(result.seed.drc_assessment)){
  result.attempts.push_back({{"reason","requires-unambiguous-legal-input"},{"defects",result.seed.violations}});
  return result;
 }
 // The reference is immutable until an authorized component is committed.
 // Measuring it for every rejected proposal needlessly replays the same AFF.
 json reference_motion;
 auto reference_quality=quality(s,result.seed.physical_layout,result.seed.drc_assessment,&reference_motion);
 struct NominalClear {};struct ContactClear {};struct NativeReplayBudget {};
 const auto native_begin=work_usage.replayChecks,native_limit=budget.maximum_states-budget.states;
 std::size_t geometric_attempts=0;
 const bool trace_work=std::getenv("ARCAEA_ECO_TRACE")!=nullptr;
 struct TraceWork {
  bool enabled;const char *phase;std::chrono::steady_clock::time_point start=std::chrono::steady_clock::now();
  TraceWork(bool enabled,const char *phase):enabled(enabled),phase(phase){if(enabled)std::cerr<<json{{"ecoWork",phase},{"state","begin"},{"replayChecks",work_usage.replayChecks}}.dump()<<'\n';}
  ~TraceWork(){if(enabled)std::cerr<<json{{"ecoWork",phase},{"state","end"},{"seconds",std::chrono::duration<double>(std::chrono::steady_clock::now()-start).count()},{"replayChecks",work_usage.replayChecks}}.dump()<<'\n';}
 };
 auto propose_recipe=[&](auto&&... args){
  // Infeasible clock/box fits consume work even when they yield no native
  // candidate. Do not let null proposals bypass the optional search budget.
  if(geometric_attempts++>=native_limit)throw NativeReplayBudget{};
  TraceWork trace(trace_work,"geometric-fit");
  return pnr_detail::window_recipe(std::forward<decltype(args)>(args)...);
 };
 std::string active_contact;
 ProposalHistory seen_proposals(input.physical_layout);
 json acquisition_replay;
 std::size_t proposal_end=budget.maximum_states;
 auto try_candidate=[&](json candidate,const std::string &operation,std::optional<HandoffMode> handoff=std::nullopt,
                        bool require_region_reduction=false){
  // Stop between complete proposals; committed components keep their fresh
  // native ledger even when subsequent optional work exhausts its share.
  if(native_limit&&work_usage.replayChecks-native_begin>=native_limit)throw NativeReplayBudget{};
  if(budget.states>=proposal_end)return;
  if(!seen_proposals.insert(candidate))return;
  if(!allow_topology){const auto &before=result.seed.physical_layout.at("contacts");bool same=before.size()==candidate.at("contacts").size();
   for(const auto &c:candidate.at("contacts")){auto old=std::find_if(before.begin(),before.end(),[&](const json &v){return v.at("id")==c.at("id");});same&=old!=before.end()&&old->at("finger")==c.at("finger")&&old->at("startMs")==c.at("startMs")&&old->at("endMs")==c.at("endMs");}
   if(!same){result.attempts.push_back({{"operation",operation},{"admitted",false},{"reason","ECO-topology-budget-exhausted"}});return;}
  }
  if(!budget.spend())return;repair_checkpoint();
  TraceWork trace(trace_work,operation.c_str());
  const std::string delta=live_telemetry_enabled()?describe_layout_delta(result.seed.physical_layout,candidate):std::string();
  if(live_telemetry_enabled()){
   const std::string op_label=live_operation_label(operation);
   live_report_move(op_label,op_label,"尝试: "+delta,false,std::nullopt,
     int(std::get<0>(reference_quality)),int(std::get<3>(reference_quality)));
  }
  // With an already nominal-clean seed, a motion candidate that cannot
  // improve the physical objective cannot become useful after replay. Screen
  // it before rebuilding the entire native ledger; this grants no admission.
  std::optional<decltype(motion_key(reference_motion))> candidate_motion;
  if(nominal_acceptance_only&&std::get<0>(reference_quality)==0&&std::get<1>(reference_quality)==0){
   candidate_motion=motion_key(review_route_motion(candidate));
   if((require_region_reduction&&std::get<0>(*candidate_motion)>=std::get<3>(reference_quality))||
      *candidate_motion>=std::tuple{std::get<3>(reference_quality),std::get<4>(reference_quality),std::get<5>(reference_quality)}){
    result.attempts.push_back({{"operation",operation},{"admitted",false},{"reason","physical-proposal-no-progress"},{"nativeReplayRequiredForAdmission",true}});return;
   }
  }
  auto report=[&]{TraceWork trace(trace_work,"producer-native-replay");return oracle.assess(candidate);}();
  const auto &old=result.seed.drc_assessment;
  if(operation=="macro-responsibility-split-and-fit")acquisition_replay=report;
  auto old_hits=hit_ids(old),new_hits=hit_ids(report);auto old_events=stable_rule_events(old),new_events=stable_rule_events(report);
  bool preserve=std::includes(new_hits.begin(),new_hits.end(),old_hits.begin(),old_hits.end())&&std::includes(old_events.begin(),old_events.end(),new_events.begin(),new_events.end());
  auto input_duties=[](const json &r){auto rows=r.at("timelineAudit").at("physicalInputConsumptions");for(auto &row:rows){row.erase("contact");row.erase("finger");row.erase("timeMs");}return stable_event_rows(rows);};
  preserve&=input_duties(old)==input_duties(report);
  auto policy=[&]{TraceWork trace(trace_work,"producer-native-scope");return assess_finger_scope(s,candidate,design.finger_grants(),report,arc_hand_violations(s,candidate,report));}();
  std::optional<decltype(reference_quality)> candidate_quality;
  if(preserve&&policy.value("fingerScopeSupported",false)){
   if(candidate_motion){
    const auto [yellow,peak,demand]=*candidate_motion;
    candidate_quality=std::tuple{report.at("issues").size()+report.at("timelineAudit").at("ambiguities").size(),
      s.ticks.size()-report.at("judgmentHits").size(),std::size_t(0),yellow,peak,demand};
   }else candidate_quality=quality(s,candidate,report);
  }
  bool admitted=candidate_quality&&*candidate_quality<reference_quality;
  json reason;if(admitted)admitted=refinement_touch_area_admitted(s,result.seed.physical_layout,old,candidate,report,&reason);
  result.attempts.push_back({{"operation",operation},{"candidateEligible",admitted},{"admitted",false},{"issues",report.at("issues")},{"ambiguities",report.at("timelineAudit").at("ambiguities")},{"taWitness",reason}});
  if(handoff)result.attempts.back()["handoffMode"]=*handoff==HandoffMode::Gap?"gap":"overlap";
  if(admitted){auto authorized=result.cone;
   // New base-Finger episodes require an explicit writable domain. Compose
   // their transaction conservatively; never infer topology permissions from
   // read context or an extra-Finger preparation interval.
   bool topology=false;std::set<std::string> old_ids;for(const auto &c:result.seed.physical_layout.at("contacts"))old_ids.insert(c.at("id"));
   for(const auto &c:candidate.at("contacts"))if(!old_ids.count(c.at("id"))){bool granted=false;for(const auto &w:authorized.write)if(w.contact.empty()&&w.finger==c.at("finger")&&w.begin<=c.at("startMs").get<double>()&&w.end>=c.at("endMs").get<double>()){EcoWindow explicit_write{c.at("id"),c.at("finger"),c.at("startMs"),c.at("endMs")};authorized.components.front().write.push_back(explicit_write);granted=true;break;}if(!granted){result.attempts.back()["admitted"]=false;result.attempts.back()["reason"]="needs-wider-topology-write-domain";return;}topology=true;}
   if(topology){EcoComponent whole;for(const auto &c:authorized.components){whole.contacts.insert(whole.contacts.end(),c.contacts.begin(),c.contacts.end());whole.write.insert(whole.write.end(),c.write.begin(),c.write.end());}authorized.components={whole};}
   auto committed=[&]{TraceWork trace(trace_work,"independent-commit");return commit_eco_components(design,result.seed.physical_layout,candidate,authorized,&commit_cache);}();admitted=committed.committed>0;result.attempts.back()["components"]=committed.components;result.attempts.back()["admitted"]=admitted;if(!admitted)return;candidate=std::move(committed.layout);report=candidate.at("report"); // Fresh ledger owned by the commit authority.
   json committed_motion;auto committed_quality=quality(s,candidate,report,&committed_motion);
   if(!(committed_quality<reference_quality)){result.attempts.back()["admitted"]=false;result.attempts.back()["reason"]="no-progress-in-authorized-components";return;}
   const int prev_yellow=int(std::get<3>(reference_quality));
   reference_quality=committed_quality;
   reference_motion=committed_motion;
   result.committed_components+=committed.committed;candidate["report"]=report;result.seed.physical_layout=std::move(candidate);result.seed.drc_assessment=std::move(report);result.seed.violations=result.seed.drc_assessment.at("issues");result.improved=true;
   if(live_telemetry_enabled()){
    const int next_yellow=int(std::get<3>(committed_quality));
    const std::string op_label=live_operation_label(operation);
    live_report_move(op_label,op_label,
      "✓ "+delta+" (黄区 "+std::to_string(prev_yellow)+"→"+std::to_string(next_yellow)+")",
      true,std::nullopt,int(std::get<0>(committed_quality)),next_yellow,true);
   }
   // This engine clears nominal defects. Absolute corners remain the
   // independent Signoff authority; unused nominal work cannot certify them.
   if(std::get<0>(committed_quality)==0&&std::get<1>(committed_quality)==0&&std::get<2>(committed_quality)==0&&std::get<3>(committed_quality)==0)throw NominalClear{};
   if(nominal_acceptance_only&&!active_contact.empty()&&std::get<0>(committed_quality)==0&&std::get<1>(committed_quality)==0){
    bool still_yellow=false;
    for(const auto &region:committed_motion.at("yellowRegions"))for(const auto &id:region.at("contacts"))still_yellow|=id==active_contact;
    if(!still_yellow)throw ContactClear{};
   }
  }
 };
 try {
 bool partial_write=false;
 for(const auto &w:result.cone.write)for(const auto &c:input.physical_layout.at("contacts"))if(c.at("id")==w.contact)partial_write|=w.begin>c.at("startMs").get<double>()||w.end<c.at("endMs").get<double>();
 if(nominal_acceptance_only){
  auto move_within_box=[](judgment::Point from,judgment::Point toward,double fraction,auto accepts){
   auto point=[&](double u){return judgment::Point{from[0]+u*(toward[0]-from[0]),from[1]+u*(toward[1]-from[1])};};
   if(accepts(point(fraction)))return point(fraction);
   double low=0,high=fraction;
   while(high-low>route_edits::kEps){
    const double mid=(low+high)/2;
    if(accepts(point(mid)))low=mid;else high=mid;
   }
   return point(low);
  };
  const auto events=reference_motion.at("yellowEvents");
  // A standalone real down can keep its exact clock, pose and dwell while
  // the other available index takes it. This frees the original index for
  // the following duty without moving either continuous route.
  for(const auto &event:events){
   if(!allow_topology||event.at("kind")!="peak-speed"||!event.value("freeTransferLowerBound",false))continue;
   for(const auto &id:event.at("contacts")){
    const auto &contacts=result.seed.physical_layout.at("contacts");
    const auto pulse=std::find_if(contacts.begin(),contacts.end(),[&](const auto &c){return c.at("id")==id;});
    if(pulse==contacts.end()||!eco_detail::base(*pulse)||pulse->at("pressSource").is_null())continue;
    const auto &press=pulse->at("pressSource");
    const auto &audit=result.seed.drc_assessment.at("timelineAudit");
    const auto &downs=audit.at("physicalInputConsumptions");
    const auto input=std::find_if(downs.begin(),downs.end(),[&](const auto &d){return d.at("contact")==id;});
    const double down=pulse->at("startMs"),up=pulse->at("endMs");
    if(input==downs.end()||input->at("source")!=press||input->at("timeMs")!=down||
       std::any_of(std::next(input),downs.end(),[&](const auto &d){return d.at("contact")==id;}))continue;
    const auto &hits=result.seed.drc_assessment.at("judgmentHits");
    if(std::any_of(hits.begin(),hits.end(),[&](const auto &h){return h.at("contact")==id&&h.at("source")!=press;}))continue;
    if(!std::all_of(pulse->at("path").begin(),pulse->at("path").end(),[&](const auto &k){return k.at("point")==pulse->at("path").front().at("point");}))continue;
    const char *peer=pulse->at("finger")=="L.index"?"R.index":"L.index";
    if(std::any_of(contacts.begin(),contacts.end(),[&](const auto &c){return c.at("finger")==peer&&c.at("startMs")<up&&c.at("endMs")>down;}))continue;
    const auto &write=result.cone.write;
    const auto domain=[&](const auto &w){return w.permission==EditPermission::PhysicalEdit&&w.begin<=down&&w.end>=up;};
    if(!std::any_of(write.begin(),write.end(),[&](const auto &w){return w.contact==id&&domain(w);})||
       !std::any_of(write.begin(),write.end(),[&](const auto &w){return w.contact.empty()&&w.finger==peer&&domain(w);}))continue;
    const auto new_id=id.get<std::string>()+"/peer-down";
    if(std::any_of(contacts.begin(),contacts.end(),[&](const auto &c){return c.at("id")==new_id;}))continue;
    auto candidate=result.seed.physical_layout;
    auto &transferred=candidate["contacts"][std::size_t(pulse-contacts.begin())];
    transferred["id"]=new_id;transferred["finger"]=peer;
    try_candidate(std::move(candidate),"macro-peer-stationary-down");
   }
  }
  for(const auto &event:events){
   if(event.at("kind")!="peak-speed"||!event.value("freeTransferLowerBound",false))continue;
   const double previous_up=event.at("startMs"),down=event.at("endMs");
   const auto &contacts=result.seed.physical_layout.at("contacts");
   const auto prior=std::find_if(contacts.begin(),contacts.end(),[&](const auto &c){
    return c.at("finger")==event.at("finger")&&c.at("endMs")==previous_up;
   });
   const auto next=std::find_if(contacts.begin(),contacts.end(),[&](const auto &c){
    return c.at("finger")==event.at("finger")&&c.at("startMs")==down;
   });
   if(prior==contacts.end()||next==contacts.end()||!eco_detail::base(*next)||
      !next->at("pressSource").is_null()||next->at("path").size()<2||down<=previous_up)continue;
   const auto write=std::find_if(result.cone.write.begin(),result.cone.write.end(),[&](const auto &w){
    return w.contact==next->at("id")&&w.permission==EditPermission::PhysicalEdit&&w.begin<=down;
   });
   if(write==result.cone.write.end())continue;
   const auto &report=result.seed.drc_assessment;
   const auto &activated=report.at("timelineAudit").at("holdStartedSources");
   const auto &hits=report.at("judgmentHits");
   const auto hit=std::find_if(hits.begin(),hits.end(),[&](const auto &h){
    return h.at("contact")==next->at("id")&&h.at("timeMs")==down&&
           std::find(activated.begin(),activated.end(),h.at("source"))!=activated.end();
   });
   if(hit==hits.end())continue;
   const auto hold=std::find_if(s.objects.begin(),s.objects.end(),[&](const auto &o){
    return o.kind=="hold"&&o.id==hit->at("source");
   });
   if(hold==s.objects.end())continue;
   const auto &path=next->at("path");
   const auto from=prior->at("path").back().at("point").get<judgment::Point>();
   const auto origin=path[0].at("point").get<judgment::Point>();
   const auto to=path[1].at("point").get<judgment::Point>();
   const double arrival=down-previous_up,departure=path[1].at("timeMs").get<double>()-down;
   const judgment::Point ideal{(from[0]*departure+to[0]*arrival)/(arrival+departure),
                               (from[1]*departure+to[1]*arrival)/(arrival+departure)};
   const auto pose=move_within_box(origin,ideal,1.,[&](auto point){return s.accepts(*hold,point,down);});
   if(pose==origin)continue;
   auto candidate=result.seed.physical_layout;
   candidate["contacts"][std::size_t(next-contacts.begin())]["path"][0]["point"]=pose;
   try_candidate(std::move(candidate),"native-hold-box-free-transfer");
  }

  // A straight ingress can start at a different point of the same native
  // down box. Keep its down clock and the next control pose. A path with
  // interior knots or another consumed duty is handled by the normal fit.
  for(const auto &event:events){
   if(event.at("kind")!="peak-speed"||event.value("freeTransferLowerBound",false)||event.at("contacts").size()!=1)continue;
   const auto &id=event.at("contacts")[0];
   const double start=event.at("startMs"),end=event.at("endMs");
   const auto &contacts=result.seed.physical_layout.at("contacts");
   const auto it=std::find_if(contacts.begin(),contacts.end(),[&](const auto &c){return c.at("id")==id;});
   if(it==contacts.end()||!eco_detail::base(*it)||it->at("startMs")!=start||it->at("path").size()<2||it->at("path")[1].at("timeMs")!=end)continue;
   const auto window=std::find_if(result.cone.write.begin(),result.cone.write.end(),[&](const auto &w){
    return w.contact==id&&w.permission==EditPermission::PhysicalEdit&&w.begin<=start&&w.end>=end;
   });
   if(window==result.cone.write.end())continue;
   const auto &report=result.seed.drc_assessment;
   const auto &downs=report.at("timelineAudit").at("physicalInputConsumptions");
   const auto down=std::find_if(downs.begin(),downs.end(),[&](const auto &row){
    return row.at("contact")==id&&row.at("timeMs")==start;
   });
   if(down==downs.end()||std::any_of(report.at("judgmentHits").begin(),report.at("judgmentHits").end(),[&](const auto &row){
      const double t=row.at("timeMs");
      return row.at("contact")==id&&t>start&&t<end;
   }))continue;
   const auto source=std::find_if(s.objects.begin(),s.objects.end(),[&](const auto &o){return o.id==down->at("source");});
   if(source==s.objects.end()||(source->kind!="tap"&&source->kind!="sky"))continue;
   const auto origin=it->at("path")[0].at("point").get<judgment::Point>();
   const auto destination=it->at("path")[1].at("point").get<judgment::Point>();
   const double distance=compat::hypot(destination[0]-origin[0],destination[1]-origin[1]);
   const double reach=route_peak_speed_trigger()*(end-start)/1000.*(1.-1e-8);
   if(!(distance>reach&&reach>0))continue;
   const auto moved=move_within_box(origin,destination,1.-reach/distance,[&](auto point){return s.accepts(*source,point,start);});
   auto endpoint=destination;
   const double remaining=compat::hypot(destination[0]-moved[0],destination[1]-moved[1]);
   if(remaining>reach){
    std::set<std::string> end_sources;
    for(const auto &row:report.at("judgmentHits"))if(row.at("contact")==id&&row.at("timeMs")==end)end_sources.insert(row.at("source"));
    for(const auto &row:report.at("timelineAudit").at("dye"))
     if(row.at("kind")=="acquire"&&row.at("contact")==id&&row.at("timeMs")==end&&row.contains("source"))
      end_sources.insert(row.at("source"));
    if(end_sources.empty())continue;
    endpoint=move_within_box(destination,moved,1.-reach/remaining,[&](auto point){
     return std::all_of(end_sources.begin(),end_sources.end(),[&](const auto &key){
      auto object=std::find_if(s.objects.begin(),s.objects.end(),[&](const auto &o){return o.id==key;});
      return object!=s.objects.end()&&s.accepts(*object,point,end);
     });
    });
   }
   auto candidate=result.seed.physical_layout;
   const auto index=std::size_t(it-contacts.begin());
   auto &path=candidate["contacts"][index]["path"];
   path[0]["point"]=moved;
   path[1]["point"]=endpoint;
   const double adjusted_distance=compat::hypot(endpoint[0]-moved[0],endpoint[1]-moved[1]);
   if(allow_topology&&adjusted_distance>reach&&!source->ticks.empty()){
    // If both poses reached their native box edges, spend only the
    // additional travel time required by the existing speed limit.
    const double quantum=design.techfile().judgment_rules().at("dye").at("replayStepMs");
    const double needed=1000.*adjusted_distance/route_peak_speed_trigger()-(end-start);
    const double earlier=start-std::ceil(needed/quantum)*quantum;
    const auto &score_windows=s.windows(s.ticks[source->ticks.front()]);
    if(earlier>=window->begin&&s.accepts(*source,moved,earlier)&&
       std::any_of(score_windows.begin(),score_windows.end(),[&](const auto &w){return w[0]<=earlier&&earlier<=w[1];})){
     auto shifted=candidate;
     shifted["contacts"][index]["startMs"]=earlier;
     shifted["contacts"][index]["path"][0]["timeMs"]=earlier;
     try_candidate(std::move(shifted),"native-down-ingress-required-travel-time");
    }
   }
   if(endpoint!=destination||moved!=origin)try_candidate(std::move(candidate),"native-down-box-straight-ingress");
  }
  const auto motion_events=reference_motion.at("yellowEvents");
  std::set<std::string> tried;
  for(const auto &window:result.cone.write){
   if(window.contact.empty()||window.permission!=EditPermission::PhysicalEdit||!tried.insert(window.contact).second)continue;
   const auto &contacts=result.seed.physical_layout.at("contacts");
   const auto c=std::find_if(contacts.begin(),contacts.end(),[&](const auto &row){return row.at("id")==window.contact;});
   if(c==contacts.end()||!eco_detail::base(*c))continue;
   if(auto rounded=round_native_reversals(s,*c,result.seed.drc_assessment,motion_events)){
    if(!within(window,*c,*rounded))continue;
    auto proposal=result.seed.physical_layout;
    proposal["contacts"][std::size_t(c-contacts.begin())]=std::move(*rounded);
    try_candidate(std::move(proposal),"round-reversal-with-native-box-support");
   }
  }
 }
 // Cheap isolated proposals run first. Reserve a bounded final share for
 // coupled replanning only on the hotspots that actually remain afterwards.
 const auto available=budget.maximum_states-budget.states;
 const auto joint_reserve=!partial_write&&available>=64?std::min<std::size_t>(16,available/4):0;
 const auto local_end=budget.maximum_states-joint_reserve;
 if(nominal_acceptance_only&&refinement_nominal_clean(result.seed.drc_assessment)&&design.tools().empty()&&local_end>budget.states){
  using namespace pnr_detail;
  auto motion=review_route_motion(result.seed.physical_layout);std::set<std::string> yellow;
  for(const auto &region:motion.at("yellowRegions"))for(const auto &id:region.at("contacts"))yellow.insert(id);
  std::vector<json> paired_contacts;
  for(const auto &c:result.seed.physical_layout.at("contacts"))if(base(c)&&yellow.count(c.at("id")))
   for(const auto &w:result.cone.write)if(w.contact==c.at("id")&&within(w,c,c)){paired_contacts.push_back(c);break;}
  std::map<std::string,const judgment::Object*> objects;for(const auto &o:s.objects)objects[o.id]=&o;
  std::map<std::string,const judgment::Tick*> ticks;for(const auto &t:s.ticks)ticks[t.id]=&t;
  std::size_t pairs=0;proposal_end=std::min(local_end,budget.states+6);
  for(const auto &a:paired_contacts)for(const auto &b:paired_contacts){
   if(a.at("finger")!="L.index"||b.at("finger")!="R.index"||budget.states>=proposal_end)continue;
   const double begin=std::max(a.at("startMs").get<double>(),b.at("startMs").get<double>()),end=std::min(a.at("endMs").get<double>(),b.at("endMs").get<double>());
   if(begin>=end)continue;
   auto planning=result.seed.drc_assessment;std::size_t reassigned=0;
   for(auto &hit:planning["judgmentHits"]){
    if(hit.at("contact")!=a.at("id")&&hit.at("contact")!=b.at("id"))continue;
    auto found=objects.find(hit.at("source"));if(found==objects.end()||found->second->kind!="arc")continue;
    const double time=hit.at("timeMs");if(time<begin||time>=end)continue;
    const auto hand=required_arc_hand(int(found->second->arc.color));if(hand!="L"&&hand!="R")continue;
    const auto &target=hand=="L"?a:b;
    if(hit.at("contact")!=target.at("id")){hit["contact"]=target.at("id");++reassigned;}
   }
   if(pairs++>=4)continue;
   // This is only a coupled proposal assignment for incidental gray credits;
   // already aligned credits still need both routes to move together.
   // Both existing base episodes need explicit complete write domains. The
   // Oracle and commit authority replay the resulting physical pair afresh;
   // no edited planning hit is used as acceptance evidence.
   const double phase=design.techfile().technique_rules().at("margin").at("phaseMs");
   for(auto clock:{ClockPolicy::Aligned,ClockPolicy::Source,ClockPolicy::Independent}){
    if(budget.states>=proposal_end)break;
    auto candidate=result.seed.physical_layout;bool fitted=true;json evidence=json::array();
    for(const auto &contact:{a,b}){
     json region={{"startMs",contact.at("startMs")},{"endMs",contact.at("endMs")},{"finger",contact.at("finger")},{"contacts",{contact.at("id")}}};
     ConstraintMode mode{clock,RouteShape::Smooth,SafeBox|Transit|TAClock,false,false};json detail;
     auto fit=propose_recipe(s,candidate,planning,region,1,"paired-native-responsibility-fit",mode,0,phase,route_peak_speed_trigger(),finger_route(candidate,contact.at("finger")),objects,ticks,detail);
     evidence.push_back(detail);if(!fit){fitted=false;break;}
     candidate=apply_recipe(candidate,*fit,contact_index(candidate));
    }
    if(fitted)try_candidate(std::move(candidate),"macro-paired-responsibility-fit");
    else result.attempts.push_back({{"operation","macro-paired-responsibility-fit"},{"admitted",false},{"planningEvidenceOnly",true},{"reassignedCredits",reassigned},{"contacts",{a.at("id"),b.at("id")}},{"evidence",evidence},{"signoffIssued",false}});
   }
  }
 }
 std::size_t remaining_windows=0;
 for(const auto &w:result.cone.write)remaining_windows+=std::any_of(result.seed.physical_layout.at("contacts").begin(),result.seed.physical_layout.at("contacts").end(),[&](const auto &c){return c.at("id")==w.contact;});
 for(const auto &window:result.cone.write){
  auto &contacts=result.seed.physical_layout.at("contacts");auto it=std::find_if(contacts.begin(),contacts.end(),[&](const json &c){return c.at("id")==window.contact;});if(it==contacts.end())continue;
  const std::size_t index=std::size_t(it-contacts.begin());const auto original=*it;
  const auto remaining=local_end-budget.states;
  proposal_end=budget.states+(remaining+remaining_windows-1)/remaining_windows;
  --remaining_windows;
  active_contact=window.contact;
  try {

  // Preserve the actual route through its last credited input or judgment.
  // The projected straight-line floor is constant-time; the committed
  // release still requires full motion screening and fresh Oracle replay.
  if(window.permission!=EditPermission::RemoveOnly){
   const double start=original.at("startMs"),end=original.at("endMs");
   const json *following=nullptr;
   for(const auto &peer:contacts)if(peer.at("finger")==original.at("finger")&&peer.at("id")!=original.at("id")&&
      peer.at("startMs").get<double>()>=end&&(!following||peer.at("startMs")<following->at("startMs")))following=&peer;
   if(following){
    const double down=following->at("startMs");
    const auto target=following->at("path").front().at("point").get<judgment::Point>();
    const auto old_transfer=assess_air_transfer(design,{window.finger,layout_detail::path_at(original,end),target,end,down});
    bool transfer_yellow=old_transfer.yellow;
    if(!transfer_yellow&&std::get<3>(reference_quality)>0){
     for(const auto &event:reference_motion.at("yellowEvents"))
      if(event.at("freeTransferLowerBound")==true&&event.at("finger")==window.finger&&
         event.at("startMs").get<double>()<=down&&event.at("endMs").get<double>()>=end)transfer_yellow=true;
    }
    if(transfer_yellow){
     const auto &report=result.seed.drc_assessment;
     const double quantum=design.techfile().judgment_rules().at("dye").at("replayStepMs");
     double last=start;
     for(const auto &hit:report.at("judgmentHits"))if(hit.at("contact")==window.contact)
      last=std::max(last,hit.at("timeMs").get<double>());
     for(const auto &input:report.at("timelineAudit").at("physicalInputConsumptions"))if(input.at("contact")==window.contact)
      last=std::max(last,input.at("timeMs").get<double>());
     const double up=last+quantum;
     if(up<end){
      const auto new_transfer=assess_air_transfer(design,{window.finger,layout_detail::path_at(original,up),target,up,down});
      if(!new_transfer.yellow||new_transfer.speed<old_transfer.speed){
       auto replacement=route_edits::clip_contact(original,start,up);
       if(within(window,original,replacement)){
        auto proposal=result.seed.physical_layout;
        proposal["contacts"][index]=std::move(replacement);
        try_candidate(std::move(proposal),"release-after-last-native-duty",std::nullopt,true);
        // A commit replaces the layout and all of its references.
        if(result.seed.physical_layout.at("contacts")[index]!=original)continue;
       }
      }
     }
    }
   }
  }

  std::set<std::size_t> duties;for(const auto &hit:result.seed.drc_assessment.at("judgmentHits"))if(hit.at("contact")==window.contact)for(std::size_t oi=0;oi<s.objects.size();++oi)if(s.objects[oi].id==hit.at("source"))duties.insert(oi);
  for(std::size_t oi=0;oi<s.objects.size();++oi){const auto &o=s.objects[oi];
   if(o.kind!="arc"&&o.kind!="hold")continue;
   for(auto ti:o.ticks)for(auto w:s.windows(s.ticks[ti]))if(w[1]>=window.begin&&w[0]<=window.end)for(const auto &k:original.at("path"))if(s.accepts(o,k.at("point"),k.at("timeMs")))duties.insert(oi);
  }
  // Native event anchors define a legal Corridor candidate. Remove phase-
  // induced zigzags only between actual judgment/down witnesses around an
  // existing yellow region; exterior knots and all witness poses stay fixed.
  // Full replay and the independent component commit still own admission.
  if(nominal_acceptance_only&&window.permission==EditPermission::PhysicalEdit){
   std::set<double> witnesses{original.at("startMs"),original.at("endMs")};
   for(const auto &h:result.seed.drc_assessment.at("judgmentHits"))if(h.at("contact")==window.contact)witnesses.insert(h.at("timeMs").get<double>());
   for(const auto &h:result.seed.drc_assessment.at("timelineAudit").at("physicalInputConsumptions"))if(h.at("contact")==window.contact)witnesses.insert(h.at("timeMs").get<double>());
   std::vector<std::pair<double,double>> spans;
   const auto motion=review_route_motion(result.seed.physical_layout);
   for(const auto &region:motion.at("yellowRegions")){
    bool own=false;for(const auto &id:region.at("contacts"))own|=id==window.contact;if(!own)continue;
    auto begin=witnesses.upper_bound(region.at("startMs").get<double>());if(begin!=witnesses.begin())--begin;
    auto end=witnesses.lower_bound(region.at("endMs").get<double>());if(end==witnesses.end())end=std::prev(witnesses.end());
    if(*begin<*end)spans.push_back({*begin,*end});
   }
   if(!spans.empty()){
    std::set<double> clocks;
    auto inside=[&](double t){return std::any_of(spans.begin(),spans.end(),[&](auto span){return t>span.first&&t<span.second;});};
    for(const auto &k:original.at("path"))if(!inside(k.at("timeMs")))clocks.insert(k.at("timeMs").get<double>());
    for(auto span:spans){clocks.insert(span.first);clocks.insert(span.second);}
    for(double time:witnesses)if(inside(time))clocks.insert(time);
    auto replacement=original;replacement["path"]=json::array();
    for(double time:clocks)replacement["path"].push_back({{"timeMs",time},{"point",layout_detail::path_at(original,time)}});
    // A Dwell may use the real native box at a witness, rather than its drawn
    // center. Keep actual downs and exterior geometry fixed; acquisition
    // boxes retain the old exclusive side of competing unreleased colors.
    std::map<double,pnr_detail::WindowNode> boxes;bool feasible=true;
    auto require=[&](double time,const std::string &source,bool acquisition){
     if(!inside(time))return;
     auto object=std::find_if(s.objects.begin(),s.objects.end(),[&](const auto &o){return o.id==source;});if(object==s.objects.end())return;
     clocks.insert(time);auto &box=boxes[time];feasible&=pnr_detail::source_box(s,*object,time,0,box,false);
     if(acquisition&&object->kind=="arc")for(auto oi:s.arc_objects){const auto &other=s.objects[oi];
      if(other.auxiliary||other.arc.color==object->arc.color||!s.present(other,time)||s.color_released(other,time))continue;
      pnr_detail::preserve_exclusive_side(box,layout_detail::path_at(original,time),s.target(other,time));
     }
    };
    for(const auto &hit:result.seed.drc_assessment.at("judgmentHits"))if(hit.at("contact")==window.contact)require(hit.at("timeMs"),hit.at("source"),false);
    for(const auto &event:result.seed.drc_assessment.at("timelineAudit").at("dye"))if(event.value("contact",std::string())==window.contact&&event.at("kind")=="acquire"&&event.contains("source"))require(event.at("timeMs"),event.at("source"),true);
    std::set<double> fixed;for(const auto &input:result.seed.drc_assessment.at("timelineAudit").at("physicalInputConsumptions"))if(input.at("contact")==window.contact)fixed.insert(input.at("timeMs").get<double>());
    std::vector<double> times(clocks.begin(),clocks.end());std::vector<judgment::Point> points;
    for(double time:times){auto old=layout_detail::path_at(original,time),target=old;auto &box=boxes[time];
     if(!inside(time)||fixed.count(time)){box.low=box.high=old;}
     else{
      judgment::Point sum{};std::size_t count=0;
      for(auto span:spans)if(time>span.first&&time<span.second)for(double witness:witnesses)if(witness>span.first&&witness<span.second){auto q=layout_detail::path_at(original,witness);for(int d=0;d<2;++d)sum[d]+=q[d];++count;}
      if(count)for(int d=0;d<2;++d)target[d]=sum[d]/count;
     }
     for(int d=0;d<2;++d){if(box.low[d]>box.high[d])feasible=false;else target[d]=std::clamp(target[d],box.low[d],box.high[d]);}points.push_back(target);
    }
    if(feasible){
     auto constrain=[&](std::size_t i,std::size_t j){auto q=points[i];const auto p=points[j];const double dt=std::abs(times[i]-times[j]),distance=compat::hypot(q[0]-p[0],q[1]-p[1]),allowed=route_peak_speed_trigger()*dt/1000*(1-1e-9);
      if(distance>allowed&&distance>0)for(int d=0;d<2;++d)q[d]=p[d]+(q[d]-p[d])*allowed/distance;
      const auto &box=boxes.at(times[i]);for(int d=0;d<2;++d)q[d]=std::clamp(q[d],box.low[d],box.high[d]);points[i]=q;
     };
     for(int pass=0;pass<16;++pass){for(std::size_t i=1;i<points.size();++i)constrain(i,i-1);for(std::size_t i=points.size()-1;i>0;--i)constrain(i-1,i);}
     auto dwell=original;dwell["path"]=json::array();for(std::size_t i=0;i<times.size();++i)dwell["path"].push_back({{"timeMs",times[i]},{"point",points[i]}});
     if(within(window,original,dwell)){auto candidate=result.seed.physical_layout;candidate["contacts"][index]=std::move(dwell);try_candidate(std::move(candidate),"macro-native-box-dwell-corridor");}
    }
    if(within(window,original,replacement)&&replacement.at("path")!=original.at("path")){auto candidate=result.seed.physical_layout;candidate["contacts"][index]=std::move(replacement);try_candidate(std::move(candidate),"macro-native-event-corridor");}
   }
  }
  // The entry pose of a down-free Arc episode need not follow the generator's
  // nominal head center before its first actual obligation. Keep the exact
  // trajectory from that first witnessed clock onward; propose only the idle
  // prefix, and let native replay decide whether earlier acquisition is legal.
  if(nominal_acceptance_only&&(window.finger=="L.index"||window.finger=="R.index")){
   bool down=false,hold=false;double first=INFINITY;
   for(const auto &event:result.seed.drc_assessment.at("timelineAudit").at("physicalInputConsumptions"))down|=event.value("contact",std::string())==window.contact;
   for(auto oi:duties)hold|=s.objects[oi].kind=="hold";
   for(const auto &hit:result.seed.drc_assessment.at("judgmentHits"))if(hit.at("contact")==window.contact)first=std::min(first,hit.at("timeMs").get<double>());
   for(const auto &event:result.seed.drc_assessment.at("timelineAudit").at("dye"))if(event.value("contact",std::string())==window.contact&&event.at("kind")=="acquire")first=std::min(first,event.at("timeMs").get<double>());
   bool prefix_yellow=false;
   if(!down&&!hold&&std::isfinite(first)&&first>original.at("startMs").get<double>()){
    const auto entry_motion=review_route_motion(result.seed.physical_layout);
    for(const auto &region:entry_motion.at("yellowRegions"))if(region.at("startMs").get<double>()<first&&region.at("endMs").get<double>()>original.at("startMs").get<double>())for(const auto &id:region.at("contacts"))prefix_yellow|=id==window.contact;
    if(prefix_yellow){auto replacement=original;auto point=layout_detail::path_at(original,first);json path=json::array();
     for(const auto &k:original.at("path"))if(k.at("timeMs").get<double>()<first)path.push_back({{"timeMs",k.at("timeMs")},{"point",point}});
     path.push_back({{"timeMs",first},{"point",point}});for(const auto &k:original.at("path"))if(k.at("timeMs").get<double>()>first)path.push_back(k);
     replacement["path"]=std::move(path);
     if(within(window,original,replacement)){auto candidate=result.seed.physical_layout;candidate["contacts"][index]=std::move(replacement);try_candidate(std::move(candidate),"macro-idle-entry-placement");}
    }
   }
  }
  // A stationary core can enter just beyond a motion limit even though its
  // native box has room. Move the whole constant block toward its preceding
  // pose; these are real layout alternatives, not robustness probes.
  if(nominal_acceptance_only&&(window.finger=="L.index"||window.finger=="R.index")){
   const auto motion=review_route_motion(result.seed.physical_layout);const auto &path=original.at("path");
   for(std::size_t i=1;i<path.size()&&budget.states<proposal_end;){
    std::size_t end=i+1;while(end<path.size()&&path[end].at("point")==path[i].at("point"))++end;
    const double time=path[i].at("timeMs");bool affected=false;
    if(end-i>=2&&path[end-1].at("timeMs").get<double>()>time)for(const auto &r:motion.at("yellowRegions"))if(r.at("startMs").get<double>()<=time&&r.at("endMs").get<double>()>=time)for(const auto &id:r.at("contacts"))affected|=id==window.contact;
    if(affected){const auto point=path[i].at("point").get<judgment::Point>(),previous=path[i-1].at("point").get<judgment::Point>();
     // An avoidance plateau may be correct while its abrupt ingress is not.
     // Spend existing idle time reaching the same pose; native replay keeps
     // every acquisition, actual input and judgment as the admission authority.
     if(nominal_acceptance_only)for(double lead:{20.,40.,60.}){
      if(budget.states>=proposal_end)break;
      const double begin=std::max(window.begin,time-lead);
      if(begin<original.at("startMs").get<double>()||begin>=path[i-1].at("timeMs").get<double>())continue;
      auto replacement=original;json ingress=json::array();
      for(const auto &k:path)if(k.at("timeMs").get<double>()<begin)ingress.push_back(k);
      ingress.push_back({{"timeMs",begin},{"point",layout_detail::path_at(original,begin)}});
      for(std::size_t j=i;j<path.size();++j)ingress.push_back(path[j]);replacement["path"]=std::move(ingress);
      if(within(window,original,replacement)){auto candidate=result.seed.physical_layout;candidate["contacts"][index]=std::move(replacement);try_candidate(std::move(candidate),"macro-stationary-core-ingress");}
     }
     for(double fraction:{.025,.05,.1}){
      if(budget.states>=proposal_end)break;auto replacement=original;judgment::Point moved{point[0]+fraction*(previous[0]-point[0]),point[1]+fraction*(previous[1]-point[1])};
      for(std::size_t j=i;j<end;++j)replacement["path"][j]["point"]=moved;
      if(within(window,original,replacement)){auto candidate=result.seed.physical_layout;candidate["contacts"][index]=std::move(replacement);try_candidate(std::move(candidate),"macro-stationary-core-placement");}
     }
    }
    i=end;
   }
  }
  // Release and airborne transfer are one physical timing problem. A real
  // unobserved tail can spend a bounded egress before up while its last duty
  // retains the original TA floor. No scoring down or other contact moves.
  if(window.permission!=EditPermission::RemoveOnly){
   const auto tail_end=budget.states+std::min<std::size_t>(3,std::max<std::size_t>(1,(proposal_end-budget.states)/3));
   double last=-INFINITY;std::optional<std::size_t> source;
   for(const auto &h:result.seed.drc_assessment.at("judgmentHits"))if(h.at("contact")==window.contact&&h.at("timeMs").get<double>()>last){last=h.at("timeMs");for(std::size_t oi=0;oi<s.objects.size();++oi)if(s.objects[oi].id==h.at("source"))source=oi;}
   const json *following=nullptr;for(const auto &c:result.seed.physical_layout.at("contacts"))if(c.at("finger")==original.at("finger")&&c.at("id")!=original.at("id")&&c.at("startMs").get<double>()>=original.at("endMs").get<double>()&&(!following||c.at("startMs")<following->at("startMs")))following=&c;
   if(source&&s.objects[*source].kind=="arc"){
    const auto &o=s.objects[*source];const double phase=judgment::definition("techniques").at("margin").at("phaseMs"),quantum=design.techfile().judgment_rules().at("dye").at("replayStepMs");
    const auto &ta=design.techfile().execution_rules().at("motionReview").at("touchAreaStability");double radius=ta.at("radiusFraction"),floor=ta.at("minimumStability");auto from=layout_detail::path_at(original,last),target=following?following->at("path").front().at("point").get<judgment::Point>():from;
    std::vector<double> releases{last+phase+quantum,last+2*phase+quantum};
    if(nominal_acceptance_only)releases.insert(releases.begin(),last+quantum);
    for(double up:releases)if(up<original.at("endMs").get<double>()&&up<=window.end&&last>=window.begin&&(nominal_acceptance_only||touch_area_stability(s,o,from,up,radius)>=floor)){
     if(budget.states>=tail_end)break;
     double low=0,high=1;for(int pass=0;pass<40;++pass){double f=(low+high)/2;judgment::Point p{from[0]+f*(target[0]-from[0]),from[1]+f*(target[1]-from[1])};if(nominal_acceptance_only||touch_area_stability(s,o,p,up,radius)>=floor)low=f;else high=f;}
     low*=1-1e-6;
     // Up may occur before the airborne move. Moving all the way to the next
     // down during a one-quantum tail would manufacture a speed violation.
     const std::vector<double> fractions=nominal_acceptance_only?std::vector<double>{0.,.5,1.}:std::vector<double>{1.};
     for(double fraction:fractions){
     if(budget.states>=tail_end)break;
     judgment::Point point{from[0]+fraction*low*(target[0]-from[0]),from[1]+fraction*low*(target[1]-from[1])};auto replacement=original;auto &path=replacement["path"];while(!path.empty()&&path.back().at("timeMs").get<double>()>last)path.erase(path.size()-1);
     if(path.empty()||path.back().at("timeMs").get<double>()<last)path.push_back({{"timeMs",last},{"point",from}});path.push_back({{"timeMs",up},{"point",point}});replacement["endMs"]=up;
     if(!within(window,original,replacement))continue;
     auto p=result.seed.physical_layout;p["contacts"][index]=std::move(replacement);try_candidate(std::move(p),"macro-release-with-airborne-egress");
     }
    }
   }
  }
  if(duties.empty()&&window.permission==EditPermission::PhysicalEdit){
   // A physical contact with no native duty can still carry a motion defect.
   // Compile a free Corridor between its actual boundary poses; full native
   // replay retains hidden dye, input and responsibility side effects.
   auto replacement=original;replacement["path"]=json::array({original.at("path").front(),original.at("path").back()});
   if(within(window,original,replacement)){auto candidate=result.seed.physical_layout;candidate["contacts"][index]=std::move(replacement);try_candidate(std::move(candidate),"macro-free-corridor");}
  }
  using namespace pnr_detail;
  if(window.permission==EditPermission::PhysicalEdit&&!original.at("pressSource").is_null()){
   // Logical down identity is fixed; its clock and placement are searchable
   // inside the coordinator's write domain and native Down macro clock range.
   std::optional<std::size_t> down;
   for(const auto &event:result.seed.drc_assessment.at("timelineAudit").at("physicalInputConsumptions"))if(event.at("contact")==window.contact)
    for(std::size_t oi=0;oi<s.objects.size();++oi)if(event.at("source")==s.objects[oi].id)down=oi;
   bool stationary=true;for(const auto &k:original.at("path"))stationary&=k.at("point")==original.at("path").front().at("point");
   if(down&&stationary){
    const auto &o=s.objects[*down];const double duration=original.at("endMs").get<double>()-original.at("startMs").get<double>();
    const json *previous=nullptr,*following=nullptr;
    for(const auto &c:result.seed.physical_layout.at("contacts"))if(c.at("finger")==original.at("finger")&&c.at("id")!=original.at("id")){
     if(c.at("endMs")<=original.at("startMs")&&(!previous||c.at("endMs")>previous->at("endMs")))previous=&c;
     if(c.at("startMs")>=original.at("endMs")&&(!following||c.at("startMs")<following->at("startMs")))following=&c;
    }
    std::vector<double> clocks{original.at("startMs")};
    for(const auto &macro:graph.macros)if(macro.kind==MacroKind::Down&&std::find(macro.presses.begin(),macro.presses.end(),*down)!=macro.presses.end())for(double t:macro.entry.time.choices())clocks.push_back(t);
    std::vector<std::pair<double,json>> choices;
    for(double start:clocks){
     if(start<window.begin||start+duration>window.end)continue;
     WindowNode box;if(!source_box(s,o,start,0,box,false))continue;
     auto project=[&](judgment::Point point){for(int d=0;d<2;++d)point[d]=std::clamp(point[d],box.low[d],box.high[d]);return point;};
     judgment::Point desired=original.at("path").front().at("point");
     if(previous&&following){
      auto a=previous->at("path").back().at("point").get<judgment::Point>(),b=following->at("path").front().at("point").get<judgment::Point>();
      const double before=std::max(0.,start-previous->at("endMs").get<double>()),after=std::max(0.,following->at("startMs").get<double>()-start-duration),sum=before+after;
      if(sum>0)desired={a[0]+(b[0]-a[0])*before/sum,a[1]+(b[1]-a[1])*before/sum};
     }else if(previous)desired=previous->at("path").back().at("point");else if(following)desired=following->at("path").front().at("point");
     for(auto point:{project(desired),project(o.point)}){
      auto replacement=original;replacement["startMs"]=start;replacement["endMs"]=start+duration;
      replacement["path"]=json::array({json{{"timeMs",start},{"point",point}},json{{"timeMs",start+duration},{"point",point}}});
      double peak=0;
      if(previous)peak=std::max(peak,assess_air_transfer(design,{window.finger,previous->at("path").back().at("point"),point,previous->at("endMs"),start}).speed);
      if(following)peak=std::max(peak,assess_air_transfer(design,{window.finger,point,following->at("path").front().at("point"),start+duration,following->at("startMs")}).speed);
      choices.push_back({peak,std::move(replacement)});
     }
    }
    std::stable_sort(choices.begin(),choices.end(),[](const auto &a,const auto &b){return a.first<b.first;});
    for(auto &choice:choices){if(budget.states>=proposal_end)break;auto candidate=result.seed.physical_layout;candidate["contacts"][index]=std::move(choice.second);try_candidate(std::move(candidate),"macro-down-clock-and-placement");}
   }
  }
  // A discrete Down followed by one continuous tail is a coupled clock problem.
  // Re-time both native duties, keeping the tail pose, and release an earlier
  // discrete-only episode in the same explicit write cone when necessary.
  if(nominal_acceptance_only&&window.permission==EditPermission::PhysicalEdit){
   std::vector<const json*> downs,tail_hits;
   for(const auto &event:result.seed.drc_assessment.at("timelineAudit").at("physicalInputConsumptions"))if(event.at("contact")==window.contact)downs.push_back(&event);
   for(const auto &hit:result.seed.drc_assessment.at("judgmentHits"))if(hit.at("contact")==window.contact){
    auto object=std::find_if(s.objects.begin(),s.objects.end(),[&](const auto &o){return o.id==hit.at("source");});
    if(object!=s.objects.end()&&object->kind!="tap"&&object->kind!="sky")tail_hits.push_back(&hit);
   }
   if(downs.size()==1&&tail_hits.size()==1){
    const auto *down_tick=static_cast<const judgment::Tick*>(nullptr),*arc_tick=static_cast<const judgment::Tick*>(nullptr);
    for(const auto &tick:s.ticks){if(tick.id==downs.front()->at("judgment"))down_tick=&tick;if(tick.id==tail_hits.front()->at("judgment"))arc_tick=&tick;}
    if(down_tick&&arc_tick&&(s.objects[arc_tick->object].kind=="arc"||s.objects[arc_tick->object].kind=="hold")){
     const auto &o=s.objects[down_tick->object];double witnessed=tail_hits.front()->at("timeMs");
     // Native acquisition can occur partway through a steep generator leg.
     // Freeze from its next geometric knot, rather than retaining the still
     // infeasible remainder of that same leg after the first credited tick.
     for(const auto &k:original.at("path"))if(k.at("timeMs").get<double>()>=witnessed){witnessed=k.at("timeMs");break;}
     const double suffix=original.at("endMs").get<double>()-witnessed;
     const auto target=layout_detail::path_at(original,witnessed);
     const json *previous=nullptr,*following=nullptr;
     for(const auto &c:result.seed.physical_layout.at("contacts"))if(c.at("finger")==original.at("finger")&&c.at("id")!=original.at("id")){
      if(c.at("endMs")<=original.at("startMs")&&(!previous||c.at("endMs")>previous->at("endMs")))previous=&c;
      if(c.at("startMs")>=original.at("endMs")&&(!following||c.at("startMs")<following->at("startMs")))following=&c;
     }
     std::optional<json> released;
     if(previous){
      bool discrete_only=true;double last=-INFINITY;
      for(const auto &hit:result.seed.drc_assessment.at("judgmentHits"))if(hit.at("contact")==previous->at("id")){
       auto object=std::find_if(s.objects.begin(),s.objects.end(),[&](const auto &x){return x.id==hit.at("source");});
       discrete_only&=object!=s.objects.end()&&(object->kind=="tap"||object->kind=="sky");last=std::max(last,hit.at("timeMs").get<double>());
      }
      const double up=last+8.;
      if(discrete_only&&std::isfinite(last)&&up<previous->at("endMs").get<double>())for(const auto &w:result.cone.write)if(w.contact==previous->at("id")&&w.permission==EditPermission::PhysicalEdit){
       auto c=*previous;c["endMs"]=up;json path=json::array();for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()<up)path.push_back(k);path.push_back({{"timeMs",up},{"point",layout_detail::path_at(*previous,up)}});c["path"]=std::move(path);if(within(w,*previous,c))released=std::move(c);
      }
     }
     std::vector<double> clocks{original.at("startMs")},tails{witnessed};
     for(auto w:s.windows(*down_tick)){clocks.push_back(w[0]+1e-6);clocks.push_back(w[1]-1e-6);}
     for(auto w:s.windows(*arc_tick))if(w[1]>witnessed)tails.push_back(w[1]-1e-6);
     std::vector<std::pair<double,json>> choices;
     for(double start:clocks)for(double anchor:tails){
      const double end=anchor+suffix,dwell=std::min(8.,(anchor-start)/2);
      if(start<window.begin||end>window.end||start+dwell>=anchor||suffix<0||following&&end>following->at("startMs").get<double>())continue;
      WindowNode box;if(!source_box(s,o,start,0,box,false))continue;
      auto project=[&](judgment::Point q){for(int d=0;d<2;++d)q[d]=std::clamp(q[d],box.low[d],box.high[d]);return q;};
      for(auto point:{project(target),project(o.point)}){
       auto replacement=original;replacement["startMs"]=start;replacement["endMs"]=end;
       replacement["path"]=json::array({json{{"timeMs",start},{"point",point}},json{{"timeMs",start+dwell},{"point",point}},json{{"timeMs",anchor},{"point",target}}});
       for(const auto &k:original.at("path"))if(k.at("timeMs").get<double>()>witnessed){auto shifted=k;shifted["timeMs"]=k.at("timeMs").get<double>()+anchor-witnessed;replacement["path"].push_back(std::move(shifted));}
       double peak=assess_air_transfer(design,{window.finger,point,target,start+dwell,anchor}).speed;
       if(previous){const auto &prior=released?*released:*previous;peak=std::max(peak,assess_air_transfer(design,{window.finger,prior.at("path").back().at("point"),point,prior.at("endMs"),start}).speed);}
       choices.push_back({peak,std::move(replacement)});
      }
     }
     std::stable_sort(choices.begin(),choices.end(),[](const auto &a,const auto &b){return a.first<b.first;});
     if(!choices.empty()){
      const auto base=result.seed.physical_layout;
      for(auto &choice:choices){
       if(budget.states>=proposal_end)break;
       auto candidate=base;
       candidate["contacts"][index]=std::move(choice.second);
       if(released)for(auto &c:candidate["contacts"])if(c.at("id")==released->at("id"))c=*released;
       try_candidate(std::move(candidate),"macro-down-and-continuous-tail-clock");
      }
     }
    }
   }
  }
  if(window.permission==EditPermission::PhysicalEdit&&original.at("pressSource").is_null()){
   bool stationary=true;for(const auto &k:original.at("path"))stationary&=k.at("point")==original.at("path").front().at("point");
   std::set<std::size_t> holds;bool pure=true;
   for(const auto &h:result.seed.drc_assessment.at("judgmentHits"))if(h.at("contact")==window.contact)for(std::size_t oi=0;oi<s.objects.size();++oi)if(s.objects[oi].id==h.at("source")){if(s.objects[oi].kind=="hold")holds.insert(oi);else pure=false;}
   for(const auto &h:result.seed.drc_assessment.at("timelineAudit").at("physicalInputConsumptions"))if(h.at("contact")==window.contact)pure=false;
   if(stationary&&pure&&holds.size()==1){
    const auto &hold=s.objects[*holds.begin()];const json *previous=nullptr,*following=nullptr;
    for(const auto &c:result.seed.physical_layout.at("contacts"))if(c.at("finger")==window.finger&&c.at("id")!=original.at("id")){
     if(c.at("endMs")<=original.at("startMs")&&(!previous||c.at("endMs")>previous->at("endMs")))previous=&c;
     if(c.at("startMs")>=original.at("endMs")&&(!following||c.at("startMs")<following->at("startMs")))following=&c;
    }
    WindowNode box;if(source_box(s,hold,original.at("startMs"),0,box,false)){
     auto project=[&](judgment::Point p){for(int d=0;d<2;++d)p[d]=std::clamp(p[d],box.low[d],box.high[d]);return p;};
     std::vector<judgment::Point> points{project(original.at("path").front().at("point"))};
     if(previous)points.insert(points.begin(),project(previous->at("path").back().at("point")));
     if(following)points.push_back(project(following->at("path").front().at("point")));
     const double previous_end=previous?previous->at("endMs").get<double>():0.;
     const auto previous_point=previous?previous->at("path").back().at("point").get<judgment::Point>():judgment::Point{};
     // An admitted proposal replaces the backing contacts array. The
     // neighbouring episode is immutable in this move, so keep its clock by value.
     const double following_start=following?following->at("startMs").get<double>():INFINITY;
     const double quantum=design.techfile().judgment_rules().at("dye").at("replayStepMs");
     for(auto point:points){
      std::vector<double> clocks{original.at("startMs")};
      if(allow_topology&&previous){
       const double needed=previous_end+1000*distance(previous_point,point)/route_peak_speed_trigger();
       for(double padding:{.001,quantum})for(auto span:s.windows(s.ticks[hold.ticks.front()]))clocks.insert(clocks.begin(),std::clamp(needed+padding,span[0],span[1]));
      }
      for(double start:clocks){
       if(budget.states>=proposal_end)break;
       // The old short episode's up is a searched choice, not the Hold's
       // native deadline. A later activation may need a correspondingly
       // later up so the incoming airborne transfer has enough time.
       const double end=std::max(original.at("endMs").get<double>(),start+8.);
       if(start<window.begin||end>window.end||end>following_start||!s.present(hold,start))continue;
       auto replacement=original;replacement["startMs"]=start;replacement["endMs"]=end;replacement["path"]=json::array({json{{"timeMs",start},{"point",point}},json{{"timeMs",end},{"point",point}}});
       auto candidate=result.seed.physical_layout;candidate["contacts"][index]=std::move(replacement);try_candidate(std::move(candidate),"macro-hold-entry-clock-and-placement");
      }
     }
    }
   }
  }
  if(window.permission==EditPermission::PhysicalEdit&&!duties.empty()){
   std::map<std::string,const judgment::Object*> objects;for(const auto &o:s.objects)objects[o.id]=&o;
   std::map<std::string,const judgment::Tick*> ticks;for(const auto &t:s.ticks)ticks[t.id]=&t;
   json region={{"startMs",window.begin},{"endMs",window.end},{"finger",window.finger},{"contacts",{window.contact}}};
   const double phase=judgment::definition("techniques").at("margin").at("phaseMs");
   // Incidental gray judgments are not a permanent obligation assignment.
   // Offer the other available base index a real Corridor, then rebuild the
   // shared native consumer ledger before fitting the original index. Both
   // routes are one authorized transaction, never independently certified.
   if(nominal_acceptance_only&&design.tools().empty()&&(window.finger=="L.index"||window.finger=="R.index")){
    const std::string other=window.finger=="L.index"?"R.index":"L.index";
    std::set<std::size_t> credited;
    for(const auto &hit:result.seed.drc_assessment.at("judgmentHits"))if(hit.at("contact")==window.contact)
     for(auto oi:duties)if(s.objects[oi].id==hit.at("source")&&s.objects[oi].kind=="arc"&&required_arc_hand(int(s.objects[oi].arc.color))==other.substr(0,1))credited.insert(oi);
    // Partition the opposite base index's actual free calendar. An earlier
    // occupied episode must not forbid a later, independently writable gap.
    std::vector<std::pair<double,double>> gaps;
    for(const auto &domain:result.cone.write)if(domain.permission==EditPermission::PhysicalEdit&&domain.contact.empty()&&domain.finger==other){
     std::vector<std::pair<double,double>> free{{domain.begin,domain.end}};
     for(const auto &contact:result.seed.physical_layout.at("contacts"))if(contact.at("finger")==other){
      std::vector<std::pair<double,double>> next;
      for(auto [lo,hi]:free){const double down=contact.at("startMs"),up=contact.at("endMs");
       if(up<=lo||down>=hi)next.push_back({lo,hi});else{if(lo<down)next.push_back({lo,down});if(up<hi)next.push_back({up,hi});}
      }free=std::move(next);
     }
     for(auto gap:free)if(std::find(gaps.begin(),gaps.end(),gap)==gaps.end())gaps.push_back(gap);
    }
    const double quantum=design.techfile().judgment_rules().at("dye").at("replayStepMs");
    for(auto [gap_begin,gap_end]:gaps){
     std::vector<std::size_t> transferred;
     for(auto oi:credited)if(s.objects[oi].time>=gap_begin&&s.objects[oi].end+quantum<=gap_end)transferred.push_back(oi);
     if(transferred.empty())continue;
     double begin=INFINITY,end=-INFINITY;
     for(auto oi:transferred){begin=std::min(begin,s.objects[oi].time);
      for(const auto &hit:result.seed.drc_assessment.at("judgmentHits"))if(hit.at("contact")==window.contact&&hit.at("source")==s.objects[oi].id)end=std::max(end,hit.at("timeMs").get<double>());
     }
     end+=quantum;if(begin>=end||budget.states>=proposal_end)continue;
     json added={{"id",window.contact+"/responsibility-"+other+"-"+std::to_string(transferred.front())},{"finger",other},{"startMs",begin},{"endMs",end},{"pressSource",nullptr},{"sources",json::array()},
      {"path",json::array({json{{"timeMs",begin},{"point",s.target(s.objects[transferred.front()],begin)}},json{{"timeMs",end},{"point",s.target(s.objects[transferred.back()],end)}}})}};
     for(auto oi:transferred)added["sources"].push_back(s.objects[oi].id);
     if(auto corridor=route_macro_contact(s,added,transferred)){
      auto paired=result.seed.physical_layout;paired["contacts"].push_back(*corridor);
      auto planning=result.seed.drc_assessment;json evidence;
      for(auto &hit:planning["judgmentHits"])if(hit.at("contact")==window.contact)
       for(auto oi:transferred)if(hit.at("source")==s.objects[oi].id)hit["contact"]=added.at("id");
      json feedback=json::array();
      for(auto clock:{ClockPolicy::Aligned,ClockPolicy::Independent,ClockPolicy::Source})for(int retry=0;retry<3;++retry){
       if(budget.states>=proposal_end)break;ConstraintMode mode{clock,RouteShape::Smooth,SafeBox|Transit,false,false};
       auto candidate=paired;
       json other_region={{"startMs",begin},{"endMs",end},{"finger",other},{"contacts",{added.at("id")}},{"nativeAcquisitionFeedback",feedback}};
       auto other_fit=propose_recipe(s,candidate,planning,other_region,1,"native-responsibility-new-route",mode,0,phase,route_peak_speed_trigger(),finger_route(candidate,other),objects,ticks,evidence);
       if(!other_fit){result.attempts.push_back({{"operation","macro-responsibility-new-route-fit"},{"admitted",false},{"evidence",evidence}});break;}
       candidate=apply_recipe(candidate,*other_fit,contact_index(candidate));
       auto local=region;local["nativeAcquisitionFeedback"]=feedback;
       auto fit=propose_recipe(s,candidate,planning,local,1,"native-responsibility-split",mode,0,phase,route_peak_speed_trigger(),finger_route(candidate,window.finger),objects,ticks,evidence);
       if(!fit){result.attempts.push_back({{"operation","macro-responsibility-split-and-fit"},{"admitted",false},{"contact",window.contact},{"otherFinger",other},{"evidence",evidence},{"signoffIssued",false}});break;}
       acquisition_replay=nullptr;try_candidate(apply_recipe(candidate,*fit,contact_index(candidate)),"macro-responsibility-split-and-fit");
       const auto previous=feedback.size();
       if(!acquisition_replay.is_null())for(const auto &issue:acquisition_replay.at("issues"))if(issue.at("rule")=="E007"&&issue.value("subtype",std::string())=="wrong-hand-acquisition")
        for(const auto &id:issue.at("sources"))if(id==window.contact||id==added.at("id"))for(const auto &source:issue.at("sources"))if(objects.count(source)){
         json witness={{"contact",id},{"source",source},{"timeMs",issue.at("startMs")}};
         if(std::find(feedback.begin(),feedback.end(),witness)==feedback.end())feedback.push_back(witness);
        }
       if(feedback.size()==previous)break;
      }
     }
    }
   }

   if(nominal_acceptance_only&&partial_write&&base(original)&&refinement_nominal_clean(result.seed.drc_assessment)){
    const double begin=std::max(window.begin,original.at("startMs").get<double>()),end=std::min(window.end,original.at("endMs").get<double>());
    for(const auto &opposite:result.seed.physical_layout.at("contacts")){
     if(!base(opposite)||opposite.at("finger")==window.finger||opposite.at("startMs").get<double>()>begin||opposite.at("endMs").get<double>()<end)continue;
     bool authorized=false;for(const auto &w:result.cone.write)authorized|=w.permission==EditPermission::PhysicalEdit&&w.contact==opposite.at("id")&&w.begin<=begin&&w.end>=end;
     if(!authorized)continue;const auto other=opposite;
     auto planning=result.seed.drc_assessment;std::size_t reassigned=0;
     for(auto &hit:planning["judgmentHits"]){
      if((hit.at("contact")!=original.at("id")&&hit.at("contact")!=other.at("id"))||hit.at("timeMs").get<double>()<begin||hit.at("timeMs").get<double>()>end)continue;
      const auto &o=*objects.at(hit.at("source"));if(o.kind!="arc")continue;
      const auto hand=required_arc_hand(int(o.arc.color));if(hand!="L"&&hand!="R")continue;
      const auto &target=window.finger.substr(0,1)==hand?original:other;
      if(hit.at("contact")!=target.at("id")){hit["contact"]=target.at("id");++reassigned;}
     }
     for(auto clock:{ClockPolicy::Aligned,ClockPolicy::Source,ClockPolicy::Independent}){
      if(budget.states>=proposal_end)break;auto candidate=result.seed.physical_layout;bool fitted=true;json evidence=json::array();
      for(const auto &contact:{original,other}){
       json local={{"startMs",begin},{"endMs",end},{"finger",contact.at("finger")},{"contacts",{contact.at("id")}},{"preserveNativeAcquisitions",true}};
       ConstraintMode mode{clock,RouteShape::Smooth,SafeBox|Transit|TAClock,false,false};json detail;
       auto fit=propose_recipe(s,candidate,planning,local,1,"local-paired-responsibility-fit",mode,0,phase,route_peak_speed_trigger(),finger_route(candidate,contact.at("finger")),objects,ticks,detail,nullptr,nullptr,true);
       evidence.push_back(detail);if(!fit){fitted=false;break;}candidate=apply_recipe(candidate,*fit,contact_index(candidate));
      }
      if(fitted)try_candidate(std::move(candidate),"macro-local-paired-responsibility-fit");
      else result.attempts.push_back({{"operation","macro-local-paired-responsibility-fit"},{"admitted",false},{"reassignedCredits",reassigned},{"planningEvidenceOnly",true},{"evidence",evidence},{"signoffIssued",false}});
     }
     break;
    }
   }
   const auto anchor_choices=nominal_acceptance_only&&partial_write&&refinement_nominal_clean(result.seed.drc_assessment)?std::vector<bool>{true,false}:std::vector<bool>{false};
   for(bool anchors:anchor_choices)for(auto clock:{ClockPolicy::Aligned,ClockPolicy::Source,ClockPolicy::Independent})for(auto shape:{RouteShape::Smooth,RouteShape::Stationary}){
    if(budget.states>=proposal_end)break;ConstraintMode mode{clock,shape,SafeBox|Transit|TAClock,false,false};json evidence;
    region["preserveNativeAcquisitions"]=anchors&&partial_write&&refinement_nominal_clean(result.seed.drc_assessment);
    auto fit=propose_recipe(s,result.seed.physical_layout,result.seed.drc_assessment,region,1,"mapped-region-fit",mode,0,phase,route_peak_speed_trigger(),finger_route(result.seed.physical_layout,window.finger),objects,ticks,evidence,nullptr,nullptr,anchors);
    if(fit)try_candidate(apply_recipe(result.seed.physical_layout,*fit,contact_index(result.seed.physical_layout)),"macro-selected-clock-fit");
    else result.attempts.push_back({{"operation","macro-selected-clock-fit"},{"admitted",false},{"defect",{{"kind","selected-clock-region"},{"contact",window.contact},{"clockPolicy",int(clock)},{"shape",int(shape)},{"evidence",evidence},{"wholeChartImpossibility",false}}}});
   }
  }
  std::vector<const RegionMacro*> mapped;for(const auto &m:graph.macros)mapped.push_back(&m);
  // Rank proposals by robust geometric coverage of the actual local duties.
  // This is a search hint only; stateful replay still decides every edit.
  std::map<const RegionMacro*,std::tuple<std::size_t,std::size_t,std::size_t>> rank;
  std::vector<const judgment::Object*> anchors;
  if(nominal_acceptance_only)for(const auto &o:s.objects)if(o.auxiliary&&required_arc_hand(int(o.arc.color))==window.finger.substr(0,1)&&o.end>=window.begin&&o.time<=window.end)anchors.push_back(&o);
  const auto &ta_rules=design.techfile().execution_rules().at("motionReview").at("touchAreaStability");
  for(auto m:mapped)if(m->kind==MacroKind::Dwell&&m->dwell_point){std::size_t stable_ticks=0;
   for(auto ti:m->covers){const auto &tick=s.ticks[ti];if(!duties.count(tick.object))continue;
    bool local=false;for(auto w:s.windows(tick))local|=w[0]<=window.end&&w[1]>=window.begin;if(!local)continue;
    if(nominal_acceptance_only){stable_ticks+=geometric_support_clock(s,ti,*m->dwell_point).has_value();continue;}
    const auto &o=s.objects[tick.object];double best=touch_area_stability(s,o,*m->dwell_point,tick.time,ta_rules.at("radiusFraction"));
    if(m->selected_clocks.count(ti))best=std::max(best,touch_area_stability(s,o,*m->dwell_point,m->selected_clocks.at(ti),ta_rules.at("radiusFraction")));
    stable_ticks+=best>=ta_rules.at("minimumStability").get<double>();
   }std::size_t anchored=0;const double mid=(m->entry.time.preferred+m->exit.time.preferred)/2;
   for(auto o:anchors)anchored+=o->time<=mid&&o->end>=mid&&s.accepts(*o,*m->dwell_point,mid);
   rank[m]={stable_ticks,anchored,m->sources.size()};
  }
  std::stable_sort(mapped.begin(),mapped.end(),[&](auto a,auto b){return rank[a]>rank[b];});
  for(const auto *mapped_macro:mapped){const auto &macro=*mapped_macro;
   if(budget.states>=proposal_end)break;if(macro.kind==MacroKind::Handoff)continue;
   if(!std::any_of(macro.sources.begin(),macro.sources.end(),[&](auto oi){return duties.count(oi);}))continue;
   if(macro.kind==MacroKind::Dwell&&macro.dwell_point&&window.permission==EditPermission::PhysicalEdit){
    double begin=INFINITY,finish=-INFINITY;for(auto oi:macro.sources){begin=std::min(begin,s.objects[oi].time);finish=std::max(finish,s.objects[oi].end);}
    begin=std::max(begin,original.at("startMs").get<double>());finish=std::min(finish,original.at("endMs").get<double>());
    const double phase=design.techfile().technique_rules().at("margin").at("phaseMs");
    const double nominal_begin=begin;
    // Select residence and its outgoing Gap atomically. Either edit alone
    // can be rejected: staying enters the next color, while a bare Gap leaves
    // the original oscillating route. Both clocks remain native proposals.
    if(nominal_acceptance_only&&allow_topology&&base(original)&&macro.sources.size()>1&&finish<original.at("endMs").get<double>()){
     const double q=design.techfile().judgment_rules().at("dye").at("replayStepMs");
     double up=finish-q;for(const auto &[tick,time]:macro.selected_clocks){(void)tick;up=std::max(up,time+q);}
     double down=finish+phase+q;const auto point=*macro.dwell_point;
     for(int pass=0;pass<3;++pass)down=std::max(down,up+1000*layout_detail::distance(point,layout_detail::path_at(original,down))/route_peak_speed_trigger()+q);
     down=std::ceil(down/q)*q;
     const double ingress=std::max({window.begin,original.at("startMs").get<double>(),begin-2*phase});
     bool frozen_down=false;for(const auto &event:result.seed.drc_assessment.at("timelineAudit").at("physicalInputConsumptions"))if(event.value("contact",std::string())==window.contact){double t=event.at("timeMs");frozen_down|=t>=up&&t<down;}
     if(!frozen_down&&ingress<=begin&&begin<up&&up<finish&&down<original.at("endMs").get<double>()){
      auto before=original,after=original;json path=json::array();
      for(const auto &k:original.at("path"))if(k.at("timeMs").get<double>()<ingress)path.push_back(k);
      if(ingress<begin)path.push_back({{"timeMs",ingress},{"point",layout_detail::path_at(original,ingress)}});
      path.push_back({{"timeMs",begin},{"point",point}});path.push_back({{"timeMs",up},{"point",point}});before["endMs"]=up;before["path"]=std::move(path);
      after["id"]=window.contact+"/dwell-gap-"+std::to_string(macro.id);after["startMs"]=down;after["pressSource"]=nullptr;
      path=json::array({{{"timeMs",down},{"point",layout_detail::path_at(original,down)}}});
      for(const auto &k:original.at("path"))if(k.at("timeMs").get<double>()>down)path.push_back(k);after["path"]=std::move(path);
      if(within(window,original,before)){auto candidate=result.seed.physical_layout;candidate["contacts"][index]=std::move(before);candidate["contacts"].push_back(std::move(after));try_candidate(std::move(candidate),"macro-residence-and-gap-exit",HandoffMode::Gap);}
     }
    }
    for(double entry_shoulder:{0.,2*phase}){begin=std::max(nominal_begin,original.at("startMs").get<double>()+entry_shoulder);
    begin=std::max(begin,window.begin);
    finish=std::min(finish,window.end-(window.end<original.at("endMs").get<double>()?2*phase:0));
    if(!original.at("pressSource").is_null()&&begin<=original.at("startMs").get<double>())begin=std::min(finish,original.at("startMs").get<double>()+8+phase);
    double ingress=std::max({window.begin,original.at("startMs").get<double>(),begin-2*phase}),egress=std::min({window.end,original.at("endMs").get<double>(),finish+2*phase});
    if(!original.at("pressSource").is_null())ingress=std::max(ingress,original.at("startMs").get<double>()+8);
    if(begin<finish&&ingress<=begin&&egress>=finish){auto replacement=original;json path=json::array();
     for(const auto &k:original.at("path"))if(k.at("timeMs").get<double>()<ingress)path.push_back(k);
     if(ingress<begin)path.push_back({{"timeMs",ingress},{"point",layout_detail::path_at(original,ingress)}});
     path.push_back({{"timeMs",begin},{"point",*macro.dwell_point}});path.push_back({{"timeMs",finish},{"point",*macro.dwell_point}});
     if(finish<egress)path.push_back({{"timeMs",egress},{"point",layout_detail::path_at(original,egress)}});
     for(const auto &k:original.at("path"))if(k.at("timeMs").get<double>()>egress)path.push_back(k);
     replacement["path"]=std::move(path);auto candidate=result.seed.physical_layout;candidate["contacts"][index]=std::move(replacement);try_candidate(std::move(candidate),"macro-local-serial-dwell");
    }
    }
   }
   if(macro.kind==MacroKind::Dwell){bool covers=true;for(const auto &h:result.seed.drc_assessment.at("judgmentHits"))if(h.at("contact")==window.contact){auto tick=std::find_if(s.ticks.begin(),s.ticks.end(),[&](const auto &t){return t.id==h.at("judgment");});if(tick!=s.ticks.end())covers&=std::find(macro.covers.begin(),macro.covers.end(),std::size_t(tick-s.ticks.begin()))!=macro.covers.end();}if(!covers)continue;}
   if(macro.kind==MacroKind::Corridor&&macro.sources.front()!=*duties.begin())continue;
   auto replacement=original;
   if(macro.kind==MacroKind::Down){const auto &o=s.objects[macro.sources.front()];if(o.kind=="tap"||o.kind=="sky"){
    bool stationary=true;for(const auto &k:original.at("path"))stationary&=k.at("point")==original.at("path").front().at("point");
    if(stationary){auto point=s.target(o,original.at("startMs"));for(auto &k:replacement["path"])k["point"]=point;auto proposal=result.seed.physical_layout;proposal["contacts"][index]=replacement;try_candidate(std::move(proposal),"macro-down-placement");}continue;
   }}
   if(macro.dwell_point){for(auto &k:replacement["path"])k["point"]=*macro.dwell_point;}
   else {auto routed=route_macro_contact(s,replacement,std::vector<std::size_t>(duties.begin(),duties.end()));if(!routed)continue;replacement=*routed;}
   if(within(window,original,replacement)){auto p=result.seed.physical_layout;p["contacts"][index]=replacement;try_candidate(std::move(p),"macro-physical-route");}
   for(double release:macro.exit.time.choices()){
    if(release<=replacement.at("startMs").get<double>()||release>original.at("endMs").get<double>())continue;
    auto c=replacement;auto point=layout_detail::path_at(c,release);auto &path=c["path"];while(!path.empty()&&path.back().at("timeMs").get<double>()>=release)path.erase(path.size()-1);
    path.push_back({{"timeMs",release},{"point",point}});c["endMs"]=release;
    if(!within(window,original,c))continue;auto p=result.seed.physical_layout;p["contacts"][index]=std::move(c);try_candidate(std::move(p),macro.dwell_point?"macro-dwell-placement-and-release":"macro-corridor-timing-and-release");
   }
  }

  }catch(const ContactClear &){result.attempts.push_back({{"contact",window.contact},{"reason","contact-motion-defects-cleared"},{"signoffIssued",false}});}
  active_contact.clear();
 }
 proposal_end=budget.maximum_states;
 if(!partial_write&&budget.states<budget.maximum_states){
  auto motion=review_route_motion(result.seed.physical_layout);
  std::size_t joint_windows=0;
  for(const auto &region:motion.at("yellowRegions")){
   bool writable=false;for(const auto &w:result.cone.write)if(!w.contact.empty()&&w.begin<=region.at("endMs").get<double>()&&w.end>=region.at("startMs").get<double>())for(const auto &id:region.value("contacts",json::array()))writable|=id==w.contact;
   if(!writable)continue;
   if(joint_windows++>=4||!budget.spend())break;json audit=json::array();
   if(native_limit&&work_usage.replayChecks-native_begin>=native_limit)throw NativeReplayBudget{};
   std::optional<ReplanResult> proposal;
   {
    struct ReplaySlice {
     WorkLimits saved=work_limits;
     ReplaySlice(){work_limits.replayChecks=std::min(saved.replayChecks,work_usage.replayChecks+8);work_limits.stageReplayChecks=std::min<std::size_t>(saved.stageReplayChecks,8);}
     ~ReplaySlice(){work_limits=saved;}
    } slice;
    try {proposal=replan_window(s,replan_contacts(result.seed.physical_layout),result.seed.physical_layout,result.seed.drc_assessment,{region.at("startMs"),region.at("endMs"),250,false},ReplanReason::Motion,audit);}
    catch(const RepairDeadlineReached &){audit.push_back({{"reason","joint-replay-slice-exhausted"},{"retainedCommittedComponents",result.committed_components}});}
   }
   if(proposal)try_candidate(proposal->plan,"macro-joint-placement-timing-route");
   result.attempts.push_back({{"operation","joint-proposal"},{"audit",audit},{"signoffIssued",false}});
  }
 }
 // A Gap may split one existing physical episode. Its two real clocks are
 // searched separately from the preferred Source seam, including the native
 // phase shoulder; no fifth action primitive or extra Finger grant is added.
 std::size_t indexed_version=std::numeric_limits<std::size_t>::max();
 std::map<std::string,std::set<std::string>> actual_sources,actual_contacts;
 auto index_consumers=[&]{
  if(indexed_version==result.committed_components)return;
  actual_sources.clear();actual_contacts.clear();
  for(const auto &hit:result.seed.drc_assessment.at("judgmentHits")){
   const std::string contact=hit.at("contact"),source=hit.at("source");
   actual_sources[contact].insert(source);actual_contacts[source].insert(contact);
  }
  indexed_version=result.committed_components;
 };
 // A topology proposal over a read-only contact cannot pass this cone.
 // Apply the existing write grants before materializing a route or replaying
 // it, especially for long same-color chains outside the defect regions.
 const auto editable_episode=[&](const std::string &id){
  return std::any_of(result.cone.write.begin(),result.cone.write.end(),[&](const auto &window){
   return window.contact==id&&window.permission==EditPermission::PhysicalEdit;
  });
 };
 for(const auto &macro:graph.macros)if(allow_topology&&macro.kind==MacroKind::Handoff&&macro.handoff==HandoffMode::Gap&&budget.states<budget.maximum_states){
  const auto &prior=s.objects[macro.sources[0]],&next=s.objects[macro.sources[1]];
  for(std::size_t ci=0;ci<result.seed.physical_layout.at("contacts").size();++ci){
   if(budget.states>=budget.maximum_states)break;index_consumers();
   const std::string id=result.seed.physical_layout.at("contacts")[ci].at("id");
   if(!editable_episode(id))continue;
   auto found=actual_sources.find(id);
   if(found==actual_sources.end()||!found->second.count(prior.id)||!found->second.count(next.id))continue;
   auto original=result.seed.physical_layout.at("contacts")[ci];
   const double q=design.techfile().judgment_rules().at("dye").at("replayStepMs"),phase=design.techfile().technique_rules().at("margin").at("phaseMs");
   for(double spread:{q,phase+q})for(double clock:macro.entry.time.choices()){
    if(budget.states>=budget.maximum_states)break;auto suffix=original;suffix["id"]=original.at("id").get<std::string>()+"/gap-"+std::to_string(macro.id);suffix["pressSource"]=nullptr;
    auto split=realize_handoff(design,macro,original,suffix,clock,spread);if(!split)continue;
    double begin=std::max(prior.time,original.at("startMs").get<double>());if(!original.at("pressSource").is_null())begin=std::max(begin,original.at("startMs").get<double>()+8);
    auto &prefix=split->before;json path=json::array();for(const auto &k:original.at("path"))if(k.at("timeMs").get<double>()<begin)path.push_back(k);
    if(begin>=prefix.at("endMs").get<double>())continue;
    path.push_back({{"timeMs",begin},{"point",s.target(prior,begin)}});
    for(const auto &k:original.at("path")){double t=k.at("timeMs");if(t>begin&&t<prefix.at("endMs").get<double>())path.push_back({{"timeMs",t},{"point",s.target(prior,t)}});}
    path.push_back({{"timeMs",prefix.at("endMs")},{"point",s.target(prior,prefix.at("endMs"))}});prefix["path"]=std::move(path);
    auto &after=split->after;path=json::array();double down=after.at("startMs"),end=after.at("endMs");path.push_back({{"timeMs",down},{"point",s.target(next,down)}});
    for(const auto &k:original.at("path")){double t=k.at("timeMs");if(t>down&&t<end)path.push_back({{"timeMs",t},{"point",s.target(next,t)}});}
    path.push_back({{"timeMs",end},{"point",s.target(next,end)}});after["path"]=std::move(path);
    const bool suffix_write=std::any_of(result.cone.write.begin(),result.cone.write.end(),[&](const auto &window){
     return window.contact.empty()&&window.finger==after.at("finger")&&window.begin<=down&&window.end>=end;
    });
    if(!suffix_write)continue;
    auto candidate=result.seed.physical_layout;
    candidate["contacts"][ci]=prefix;
    candidate["contacts"].push_back(after);
    try_candidate(std::move(candidate),"macro-gap-split",HandoffMode::Gap);
   }
  }
 }
 for(const auto &macro:graph.macros)if(macro.kind==MacroKind::Handoff&&budget.states<budget.maximum_states){
  index_consumers();const auto before_ids=actual_contacts[s.objects[macro.sources[0]].id],after_ids=actual_contacts[s.objects[macro.sources[1]].id];
  for(std::size_t a=0;a<result.seed.physical_layout.at("contacts").size();++a){
   if(!before_ids.count(result.seed.physical_layout.at("contacts")[a].at("id")))continue;
   for(std::size_t b=0;b<result.seed.physical_layout.at("contacts").size();++b){if(a==b||!after_ids.count(result.seed.physical_layout.at("contacts")[b].at("id")))continue;
   auto old=result.seed.physical_layout.at("contacts")[a],next=result.seed.physical_layout.at("contacts")[b];
   if(!editable_episode(old.at("id"))&&!editable_episode(next.at("id")))continue;
   for(double spread:{design.techfile().judgment_rules().at("dye").at("replayStepMs").get<double>(),design.techfile().technique_rules().at("margin").at("phaseMs").get<double>()+design.techfile().judgment_rules().at("dye").at("replayStepMs").get<double>()})for(double t:macro.entry.time.choices())if(auto handoff=realize_handoff(design,macro,old,next,t,spread)){auto p=result.seed.physical_layout;p["contacts"][a]=handoff->before;p["contacts"][b]=handoff->after;try_candidate(std::move(p),handoff->mode==HandoffMode::Overlap?"macro-overlap-handoff":"macro-gap-handoff");}
  }
  }
 }
 }catch(const NativeReplayBudget &){
  result.search_exhausted=true;
  result.attempts.push_back({{"reason","native-or-geometric-candidate-budget"},{"maximumNativeCandidateReplays",native_limit},{"geometricProposalChecks",geometric_attempts},{"retainedCommittedComponents",result.committed_components},{"signoffIssued",false}});
 }catch(const NominalClear &){
  result.attempts.push_back({{"reason","nominal-defects-cleared"},{"signoffIssued",false}});
 }catch(const RepairDeadlineReached &){
  result.search_exhausted=true;
  result.attempts.push_back({{"reason","search-budget-exhausted"},{"retainedCommittedComponents",result.committed_components},{"wholeChartImpossibility",false}});
 }
 if(result.attempts.empty())result.attempts.push_back({{"reason",budget.states>=budget.maximum_states?"search-budget-exhausted":"unsupported-no-mapped-proposal-in-authorized-domain"},{"defects",result.seed.violations},{"wholeChartImpossibility",false}});
 result.seed.state_frontier=result.cone.describe();return result;
}
}
