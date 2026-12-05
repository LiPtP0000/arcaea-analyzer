#include "arcaea/execution/eda/pnr_constraints.hpp"
#include "arcaea/execution/joint_planner.hpp"
#include "arcaea/execution/eda/eco_commit.hpp"
#include "arcaea/execution/eda/eco_pnr.hpp"
#include "arcaea/execution/eda/macro_routes.hpp"
#include "arcaea/execution/eda/layout_codec.hpp"
#include "arcaea/execution/eda/drc_oracle.hpp"
#include "arcaea/execution/robustness.hpp"
#include "arcaea/execution/event_identity.hpp"
#include "arcaea/execution/policy.hpp"
#include "arcaea/execution/repair_budget.hpp"
#include <tuple>
namespace arcaea::schedule::eda {
namespace {
std::set<std::string> hit_ids(const json &r){std::set<std::string> out;for(const auto &h:r.at("judgmentHits"))out.insert(h.at("judgment"));return out;}
auto quality(const judgment::Source &s,const json &p,const json &r){auto motion=review_route_motion(p);auto ta=nominal_acceptance_only?json{{"belowThresholdCount",0}}:measure_touch_area_stability(s,p,r);return std::tuple{r.at("issues").size()+r.at("timelineAudit").at("ambiguities").size(),s.ticks.size()-r.at("judgmentHits").size(),ta.at("belowThresholdCount").get<std::size_t>(),motion.at("yellowRegionCount").get<std::size_t>(),motion.at("route").at("peakSpeed").get<double>(),motion.at("route").at("motionDemand").get<double>()};}
bool within(const EcoWindow &w,const json &before,const json &after){
 if(w.permission==EditPermission::RemoveOnly)return false;
 if(after.at("startMs").get<double>()<w.begin||after.at("endMs").get<double>()>w.end)return false;
 // This generator writes complete contacts only. Frozen exterior paths are
 // never silently cut off to make an undersized cone appear sufficient.
 return before.at("startMs").get<double>()>=w.begin&&before.at("endMs").get<double>()<=w.end;
}
}
EcoResult repair_layout_seed(const DesignSpec &design,const MacroGraph &graph,const LayoutSeed &input,const std::vector<EcoWindow> &write,PnrBudget &budget,bool allow_topology){
 const auto &s=design.source();DrcOracle oracle(s);EcoResult result;result.seed=input;
 result.seed.drc_assessment=oracle.assess(input.physical_layout);
 result.seed.violations=result.seed.drc_assessment.at("issues");
 result.cone=derive_eco_cone(design,input.physical_layout,write);
 if(result.cone.status!=ConeStatus::Closed){result.attempts.push_back({{"reason",result.cone.describe().at("status")},{"defects",result.cone.defects}});return result;}
 // The reference is immutable until an authorized component is committed.
 // Measuring it for every rejected proposal needlessly replays the same AFF.
 auto reference_quality=quality(s,result.seed.physical_layout,result.seed.drc_assessment);
 struct NominalClear {};
 std::set<std::string> seen_proposals;
 auto try_candidate=[&](json candidate,const std::string &operation,std::optional<HandoffMode> handoff=std::nullopt){
  if(!seen_proposals.insert(physical_layout(candidate).dump()).second)return;
  if(!allow_topology){const auto &before=result.seed.physical_layout.at("contacts");bool same=before.size()==candidate.at("contacts").size();
   for(const auto &c:candidate.at("contacts")){auto old=std::find_if(before.begin(),before.end(),[&](const json &v){return v.at("id")==c.at("id");});same&=old!=before.end()&&old->at("finger")==c.at("finger")&&old->at("startMs")==c.at("startMs")&&old->at("endMs")==c.at("endMs");}
   if(!same){result.attempts.push_back({{"operation",operation},{"admitted",false},{"reason","ECO-topology-budget-exhausted"}});return;}
  }
  if(!budget.spend())return;repair_checkpoint();auto report=oracle.assess(candidate);auto old=result.seed.drc_assessment;
  auto old_hits=hit_ids(old),new_hits=hit_ids(report);auto old_events=stable_rule_events(old),new_events=stable_rule_events(report);
  bool preserve=std::includes(new_hits.begin(),new_hits.end(),old_hits.begin(),old_hits.end())&&std::includes(old_events.begin(),old_events.end(),new_events.begin(),new_events.end());
  auto input_duties=[](const json &r){auto rows=r.at("timelineAudit").at("physicalInputConsumptions");for(auto &row:rows){row.erase("contact");row.erase("finger");}return stable_event_rows(rows);};
  preserve&=input_duties(old)==input_duties(report);
  auto policy=assess_finger_scope(s,candidate,design.finger_grants(),report,oracle.responsibility(candidate).at("violations"));
  std::optional<decltype(reference_quality)> candidate_quality;
  if(preserve&&policy.value("fingerScopeSupported",false))candidate_quality=quality(s,candidate,report);
  bool admitted=candidate_quality&&*candidate_quality<reference_quality;
  json reason;if(admitted)admitted=refinement_touch_area_admitted(s,result.seed.physical_layout,old,candidate,report,&reason);
  result.attempts.push_back({{"operation",operation},{"candidateEligible",admitted},{"admitted",false},{"issues",report.at("issues")},{"taWitness",reason}});
  if(handoff)result.attempts.back()["handoffMode"]=*handoff==HandoffMode::Gap?"gap":"overlap";
  if(admitted){auto authorized=result.cone;
   // New base-Finger episodes require an explicit writable domain. Compose
   // their transaction conservatively; never infer topology permissions from
   // read context or an extra-Finger preparation interval.
   bool topology=false;std::set<std::string> old_ids;for(const auto &c:result.seed.physical_layout.at("contacts"))old_ids.insert(c.at("id"));
   for(const auto &c:candidate.at("contacts"))if(!old_ids.count(c.at("id"))){bool granted=false;for(const auto &w:authorized.write)if(w.contact.empty()&&w.finger==c.at("finger")&&w.begin<=c.at("startMs").get<double>()&&w.end>=c.at("endMs").get<double>()){EcoWindow explicit_write{c.at("id"),c.at("finger"),c.at("startMs"),c.at("endMs")};authorized.components.front().write.push_back(explicit_write);granted=true;break;}if(!granted){result.attempts.back()["admitted"]=false;result.attempts.back()["reason"]="needs-wider-topology-write-domain";return;}topology=true;}
   if(topology){EcoComponent whole;for(const auto &c:authorized.components){whole.contacts.insert(whole.contacts.end(),c.contacts.begin(),c.contacts.end());whole.write.insert(whole.write.end(),c.write.begin(),c.write.end());}authorized.components={whole};}
   auto committed=commit_eco_components(design,result.seed.physical_layout,candidate,authorized);admitted=committed.committed>0;result.attempts.back()["components"]=committed.components;result.attempts.back()["admitted"]=admitted;if(!admitted)return;candidate=std::move(committed.layout);report=oracle.assess(candidate);
   auto committed_quality=quality(s,candidate,report);
   if(!(committed_quality<reference_quality)){result.attempts.back()["admitted"]=false;result.attempts.back()["reason"]="no-progress-in-authorized-components";return;}
   reference_quality=committed_quality;
   result.committed_components+=committed.committed;candidate["report"]=report;result.seed.physical_layout=std::move(candidate);result.seed.drc_assessment=std::move(report);result.seed.violations=result.seed.drc_assessment.at("issues");result.improved=true;
   // This engine clears nominal defects. Absolute corners remain the
   // independent Signoff authority; unused nominal work cannot certify them.
   if(std::get<0>(committed_quality)==0&&std::get<1>(committed_quality)==0&&std::get<2>(committed_quality)==0&&std::get<3>(committed_quality)==0)throw NominalClear{};
  }
 };
 try {
 bool partial_write=false;
 for(const auto &w:result.cone.write)for(const auto &c:input.physical_layout.at("contacts"))if(c.at("id")==w.contact)partial_write|=w.begin>c.at("startMs").get<double>()||w.end<c.at("endMs").get<double>();
 if(!partial_write&&budget.states<budget.maximum_states){
  auto motion=review_route_motion(result.seed.physical_layout);
  for(const auto &region:motion.at("yellowRegions")){
   bool writable=false;for(const auto &w:result.cone.write)if(!w.contact.empty()&&w.begin<=region.at("endMs").get<double>()&&w.end>=region.at("startMs").get<double>())for(const auto &id:region.value("contacts",json::array()))writable|=id==w.contact;
   if(!writable)continue;
   if(budget.states>=budget.maximum_states)break;json audit=json::array();
   auto proposal=replan_window(s,replan_contacts(result.seed.physical_layout),result.seed.physical_layout,result.seed.drc_assessment,{region.at("startMs"),region.at("endMs"),250,false},ReplanReason::Motion,audit);
   if(proposal)try_candidate(proposal->plan,"macro-joint-placement-timing-route");
   result.attempts.push_back({{"operation","joint-proposal"},{"audit",audit},{"signoffIssued",false}});
  }
 }
 for(const auto &window:result.cone.write){
  auto &contacts=result.seed.physical_layout.at("contacts");auto it=std::find_if(contacts.begin(),contacts.end(),[&](const json &c){return c.at("id")==window.contact;});if(it==contacts.end())continue;
  const std::size_t index=std::size_t(it-contacts.begin());const auto original=*it;
  std::set<std::size_t> duties;for(const auto &hit:result.seed.drc_assessment.at("judgmentHits"))if(hit.at("contact")==window.contact)for(std::size_t oi=0;oi<s.objects.size();++oi)if(s.objects[oi].id==hit.at("source"))duties.insert(oi);
  for(std::size_t oi=0;oi<s.objects.size();++oi){const auto &o=s.objects[oi];
   if(o.kind!="arc"&&o.kind!="hold")continue;
   for(auto ti:o.ticks)for(auto w:s.windows(s.ticks[ti]))if(w[1]>=window.begin&&w[0]<=window.end)for(const auto &k:original.at("path"))if(s.accepts(o,k.at("point"),k.at("timeMs")))duties.insert(oi);
  }
  // Release and airborne transfer are one physical timing problem. A real
  // unobserved tail can spend a bounded egress before up while its last duty
  // retains the original TA floor. No scoring down or other contact moves.
  if(window.permission==EditPermission::PhysicalEdit){
   double last=-INFINITY;std::optional<std::size_t> source;
   for(const auto &h:result.seed.drc_assessment.at("judgmentHits"))if(h.at("contact")==window.contact&&h.at("timeMs").get<double>()>last){last=h.at("timeMs");for(std::size_t oi=0;oi<s.objects.size();++oi)if(s.objects[oi].id==h.at("source"))source=oi;}
   const json *following=nullptr;for(const auto &c:result.seed.physical_layout.at("contacts"))if(c.at("finger")==original.at("finger")&&c.at("id")!=original.at("id")&&c.at("startMs").get<double>()>=original.at("endMs").get<double>()&&(!following||c.at("startMs")<following->at("startMs")))following=&c;
   if(source&&following&&s.objects[*source].kind=="arc"){
    const auto &o=s.objects[*source];const double phase=judgment::definition("techniques").at("margin").at("phaseMs"),quantum=design.techfile().judgment_rules().at("dye").at("replayStepMs");
    const auto &ta=design.techfile().execution_rules().at("motionReview").at("touchAreaStability");double radius=ta.at("radiusFraction"),floor=ta.at("minimumStability");auto from=layout_detail::path_at(original,last),target=following->at("path").front().at("point").get<judgment::Point>();
    for(double up:{last+phase+quantum,last+2*phase+quantum})if(up<original.at("endMs").get<double>()&&up<=window.end&&last>=window.begin&&(nominal_acceptance_only||touch_area_stability(s,o,from,up,radius)>=floor)){
     double low=0,high=1;for(int pass=0;pass<40;++pass){double f=(low+high)/2;judgment::Point p{from[0]+f*(target[0]-from[0]),from[1]+f*(target[1]-from[1])};if(nominal_acceptance_only||touch_area_stability(s,o,p,up,radius)>=floor)low=f;else high=f;}
     low*=1-1e-6;judgment::Point point{from[0]+low*(target[0]-from[0]),from[1]+low*(target[1]-from[1])};auto replacement=original;auto &path=replacement["path"];while(!path.empty()&&path.back().at("timeMs").get<double>()>last)path.erase(path.size()-1);
     if(path.empty()||path.back().at("timeMs").get<double>()<last)path.push_back({{"timeMs",last},{"point",from}});path.push_back({{"timeMs",up},{"point",point}});replacement["endMs"]=up;
     auto p=result.seed.physical_layout;p["contacts"][index]=std::move(replacement);try_candidate(std::move(p),"macro-release-with-airborne-egress");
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
  std::vector<const RegionMacro*> mapped;for(const auto &m:graph.macros)mapped.push_back(&m);
  // Rank proposals by robust geometric coverage of the actual local duties.
  // This is a search hint only; stateful replay still decides every edit.
  std::map<const RegionMacro*,std::pair<std::size_t,std::size_t>> rank;
  const auto &ta_rules=design.techfile().execution_rules().at("motionReview").at("touchAreaStability");
  for(auto m:mapped)if(m->kind==MacroKind::Dwell&&m->dwell_point){std::size_t stable_ticks=0;
   for(auto ti:m->covers){const auto &tick=s.ticks[ti];if(!duties.count(tick.object))continue;
    bool local=false;for(auto w:s.windows(tick))local|=w[0]<=window.end&&w[1]>=window.begin;if(!local)continue;
    if(nominal_acceptance_only){stable_ticks+=geometric_support_clock(s,ti,*m->dwell_point).has_value();continue;}
    const auto &o=s.objects[tick.object];double best=touch_area_stability(s,o,*m->dwell_point,tick.time,ta_rules.at("radiusFraction"));
    if(m->selected_clocks.count(ti))best=std::max(best,touch_area_stability(s,o,*m->dwell_point,m->selected_clocks.at(ti),ta_rules.at("radiusFraction")));
    stable_ticks+=best>=ta_rules.at("minimumStability").get<double>();
   }rank[m]={stable_ticks,m->sources.size()};
  }
  std::stable_sort(mapped.begin(),mapped.end(),[&](auto a,auto b){return rank[a]>rank[b];});
  for(const auto *mapped_macro:mapped){const auto &macro=*mapped_macro;
   if(budget.states>=budget.maximum_states)break;if(macro.kind==MacroKind::Handoff)continue;
   if(!std::any_of(macro.sources.begin(),macro.sources.end(),[&](auto oi){return duties.count(oi);}))continue;
   if(macro.kind==MacroKind::Dwell&&macro.dwell_point&&window.permission==EditPermission::PhysicalEdit){
    double begin=INFINITY,finish=-INFINITY;for(auto oi:macro.sources){begin=std::min(begin,s.objects[oi].time);finish=std::max(finish,s.objects[oi].end);}
    begin=std::max(begin,original.at("startMs").get<double>());finish=std::min(finish,original.at("endMs").get<double>());
    const double phase=design.techfile().technique_rules().at("margin").at("phaseMs");
    const double nominal_begin=begin;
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
  using namespace pnr_detail;
  if(window.permission==EditPermission::PhysicalEdit&&!duties.empty()){
   std::map<std::string,const judgment::Object*> objects;for(const auto &o:s.objects)objects[o.id]=&o;
   std::map<std::string,const judgment::Tick*> ticks;for(const auto &t:s.ticks)ticks[t.id]=&t;
   json region={{"startMs",window.begin},{"endMs",window.end},{"finger",window.finger},{"contacts",{window.contact}}};
   const double phase=judgment::definition("techniques").at("margin").at("phaseMs");
   for(auto clock:{ClockPolicy::Aligned,ClockPolicy::Source,ClockPolicy::Independent})for(auto shape:{RouteShape::Smooth,RouteShape::Stationary}){
    if(budget.states>=budget.maximum_states)break;ConstraintMode mode{clock,shape,SafeBox|Transit|TAClock,false,false};json evidence;
    auto fit=window_recipe(s,result.seed.physical_layout,result.seed.drc_assessment,region,1,"mapped-region-fit",mode,0,phase,route_peak_speed_trigger(),finger_route(result.seed.physical_layout,window.finger),objects,ticks,evidence);
    if(fit)try_candidate(apply_recipe(result.seed.physical_layout,*fit,contact_index(result.seed.physical_layout)),"macro-selected-clock-fit");
    else result.attempts.push_back({{"operation","macro-selected-clock-fit"},{"admitted",false},{"defect",{{"kind","selected-clock-region"},{"contact",window.contact},{"clockPolicy",int(clock)},{"shape",int(shape)},{"evidence",evidence},{"wholeChartImpossibility",false}}}});
   }
  }

 }
 // A Gap may split one existing physical episode. Its two real clocks are
 // searched separately from the preferred Source seam, including the native
 // phase shoulder; no fifth action primitive or extra Finger grant is added.
 for(const auto &macro:graph.macros)if(allow_topology&&macro.kind==MacroKind::Handoff&&macro.handoff==HandoffMode::Gap&&budget.states<budget.maximum_states){
  const auto &prior=s.objects[macro.sources[0]],&next=s.objects[macro.sources[1]];
  for(std::size_t ci=0;ci<result.seed.physical_layout.at("contacts").size();++ci){auto original=result.seed.physical_layout.at("contacts")[ci];bool a=false,b=false;
   for(const auto &h:result.seed.drc_assessment.at("judgmentHits"))if(h.at("contact")==original.at("id")){a|=h.at("source")==prior.id;b|=h.at("source")==next.id;}
   if(!a||!b)continue;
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
    auto candidate=result.seed.physical_layout;candidate["contacts"][ci]=prefix;candidate["contacts"].push_back(after);try_candidate(std::move(candidate),"macro-gap-split",HandoffMode::Gap);
   }
  }
 }
 for(const auto &macro:graph.macros)if(macro.kind==MacroKind::Handoff&&budget.states<budget.maximum_states){
  std::set<std::string> before_ids,after_ids;for(const auto &h:result.seed.drc_assessment.at("judgmentHits")){if(h.at("source")==s.objects[macro.sources[0]].id)before_ids.insert(h.at("contact"));if(h.at("source")==s.objects[macro.sources[1]].id)after_ids.insert(h.at("contact"));}
  for(std::size_t a=0;a<result.seed.physical_layout.at("contacts").size();++a)for(std::size_t b=0;b<result.seed.physical_layout.at("contacts").size();++b){if(a==b)continue;auto old=result.seed.physical_layout.at("contacts")[a],next=result.seed.physical_layout.at("contacts")[b];if(!before_ids.count(old.at("id"))||!after_ids.count(next.at("id")))continue;
   for(double spread:{design.techfile().judgment_rules().at("dye").at("replayStepMs").get<double>(),design.techfile().technique_rules().at("margin").at("phaseMs").get<double>()+design.techfile().judgment_rules().at("dye").at("replayStepMs").get<double>()})for(double t:macro.entry.time.choices())if(auto handoff=realize_handoff(design,macro,old,next,t,spread)){auto p=result.seed.physical_layout;p["contacts"][a]=handoff->before;p["contacts"][b]=handoff->after;try_candidate(std::move(p),handoff->mode==HandoffMode::Overlap?"macro-overlap-handoff":"macro-gap-handoff");}
  }
 }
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
