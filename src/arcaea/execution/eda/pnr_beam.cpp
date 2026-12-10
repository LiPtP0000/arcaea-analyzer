#include "arcaea/execution/eda/pnr_beam.hpp"
#include "arcaea/execution/eda/hand_geometry.hpp"
#include "arcaea/execution/eda/live_telemetry.hpp"
#include "arcaea/execution/eda/phrase_macros.hpp"
#include "arcaea/execution/eda/pnr_cost.hpp"
#include "arcaea/execution/motion_frame.hpp"
#include "arcaea/execution/robustness.hpp"
#include "arcaea/execution/repair_budget.hpp"
#include "arcaea/execution/planning_budget.hpp"
#include "arcaea/execution/work_budget.hpp"

#include "arcaea/execution/schedule.hpp"
#include "arcaea/execution/eda/layout_codec.hpp"
#include "arcaea/execution/eda/drc_oracle.hpp"
#include "arcaea/execution/aff_identify.hpp"
#include "arcaea/execution/invocations.hpp"
#include "arcaea/execution/solver_profile.hpp"
#include "arcaea/execution/timeline.hpp"
#include "arcaea/execution/prefix_replay.hpp"
#include "arcaea/execution/contact_scope.hpp"
#include "arcaea/execution/entries.hpp"
#include "arcaea/execution/event_identity.hpp"
#include "arcaea/execution/policy.hpp"
#include "arcaea/execution/motion.hpp"
#include "arcaea/execution/control_roles.hpp"
#include "arcaea/execution/eda/macro_routes.hpp"
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <deque>
#include <functional>
#include <limits>
#include <iostream>
#include <memory>
#include <numeric>
#include <optional>
#include <set>
#include <tuple>
#include <type_traits>
#include <unordered_map>
#include <unordered_set>

namespace arcaea::schedule::eda::global_detail {
using namespace eda::layout_detail;
constexpr double schedule_solve_reserve=2.;
thread_local PnrBudget *mapped_budget=nullptr;
// Ranking/encoding already generated rows and independently replaying them
// must finish even when optional candidate construction spent its last probe.
struct PnrFinalization {
  PnrBudget *previous=mapped_budget;
  explicit PnrFinalization(bool enabled=true){if(enabled)mapped_budget=nullptr;}
  ~PnrFinalization(){mapped_budget=previous;}
};
struct ScheduleProbeBudget;
thread_local ScheduleProbeBudget *schedule_probe_budget=nullptr;
struct ScheduleProbeBudget {
  ScheduleProbeBudget *previous=schedule_probe_budget;
  std::size_t probes=0;
  ScheduleProbeBudget(){schedule_probe_budget=this;}
  ~ScheduleProbeBudget(){schedule_probe_budget=previous;}
};
void schedule_checkpoint(){
  if(mapped_budget&&!mapped_budget->spend())throw ScheduleProbeLimit{false};
  if(!schedule_probe_budget)return;
  auto &n=schedule_probe_budget->probes;
  if((++work_usage.probeChecks,++n)>maximum_schedule_probes)throw ScheduleProbeLimit{false};
  if((n&255)==1&&solve_expired(schedule_solve_reserve))throw ScheduleProbeLimit{true};
}
class DiagnosticTimings {
  using Clock=std::chrono::steady_clock;
  bool enabled;std::string operation;int mode;Clock::time_point previous=Clock::now();json stages=json::array();
public:
  DiagnosticTimings(const json &settings,std::string name,int search_mode=-1):enabled(settings.value("diagnosticTimings",false)),operation(std::move(name)),mode(search_mode){}
  void mark(const char *name){if(!enabled)return;auto now=Clock::now();stages.push_back({{"stage",name},{"seconds",std::chrono::duration<double>(now-previous).count()}});previous=now;}
  ~DiagnosticTimings(){if(enabled)std::cerr<<json{{"format","execution-diagnostic-timings/1"},{"operation",operation},{"searchMode",mode},{"stages",stages}}.dump()<<'\n';}
};
double proposal_parameter(const std::string &key){return judgment::definition("execution").at("search").at("proposal").at(key);}
// Retain existing middle/ring identities and L/R parity. Preference comes
// from the profile, not the numeric storage slot or an output relabeling.
const std::vector<int> &generation_order(){
  static const auto order=[](){std::vector<int> result{0,1};std::set<int> seen{0,1};
    const auto &profile=judgment::definition("execution").at("profile");
    for(const auto &name:profile.at("extraFingers")){
      int f=finger(name.get<std::string>());
      if(f<2||!seen.insert(f).second)throw std::invalid_argument("Execution profile contains an unknown, base or duplicate extra finger");
      result.push_back(f);
    }return result;
  }();return order;
}
unsigned duty_layers(const Source &s,const Contact &c) {
  unsigned layers=0;
  for(auto oi:c.objects){
    const auto &kind=s.objects[oi].kind;
    layers|=(kind=="arc"||kind=="sky")?2u:1u;
  }
  return layers;
}
std::size_t duty_exchanges(const Source &s,const Contact &c) {
  const auto layers=duty_layers(s,c);
  // An index can carry a stable Arc, and an auxiliary digit can stay on
  // ground duty. Mixed episodes and auxiliary aerial control need a swap.
  return (layers==3u)+(c.owner>=2&&(layers&2u));
}
std::multiset<std::string> prefix_defect_keys(const json &events,const json &contacts){
  std::map<std::string,json> identities;
  for(const auto &c:contacts)identities[c.at("id")]=json::array({"physical-contact",c.at("finger"),c.at("startMs")});
  std::function<json(const json &)> normalized=[&](const json &v)->json{
    if(v.is_string()){auto found=identities.find(v.get<std::string>());return found==identities.end()?v:found->second;}
    auto result=v;
    if(result.is_array()||result.is_object())for(auto &part:result)part=normalized(part);
    return result;
  };
  std::multiset<std::string> result;for(const auto &event:events)result.insert(normalized(event).dump());return result;
}
thread_local NoteDomain *note_domain=nullptr;
double proposal_scalar_key(double value){return std::isfinite(value)?std::nearbyint(value/eps):std::numeric_limits<double>::infinity();}
WorkMetric episode_work(const Source &s,const Contact &c,const std::optional<Finalized> &before) {
  static const double repeat_reference=cost_parameter("repeatReferenceSeconds");
  static const double minimum_transfer=cost_parameter("minimumTransferSeconds");
  static const double extra_press=cost_parameter("extraPressCost");
  static const double moving_repeat_weight=cost_parameter("movingRepeatWeight");
  static const double moving_repeat_deadzone=cost_parameter("movingRepeatDeadzone");
  static const double movement_time_offset=cost_parameter("movementTimeOffsetSeconds");
  double dt=before?(c.start-before->start)/1000:1e6;
  double r=std::pow(repeat_reference/std::max(minimum_transfer,dt),2.);
  double value=1+profile_repeat(r,dt)+entry_reach(c.owner,at(s,c,c.start));
  double excess=0,trigger=route_peak_speed_trigger();
  if(c.owner>=2)value+=extra_press;
  if(before){
    double dist=distance(before->point,at(s,c,c.start));
    value+=profile_moving_repeat(moving_repeat_weight*std::max(0.,r-1.)*std::max(0.,dist-moving_repeat_deadzone));
    value+=dist/std::sqrt(std::max(minimum_transfer,(c.start-before->end)/1000)+movement_time_offset);
    excess+=screen_speed_excess(before->point,before->end,at(s,c,c.start),c.start,trigger,true);
  }
  if(c.stationary)excess+=screen_speed_excess(at(s,c,c.start),c.start,at(s,c,c.end),c.end,trigger);
  if(!c.stationary){
    auto times=route_times(s,c);
    auto previous=at(s,c,times.front());
    for(std::size_t i=1;i<times.size();++i){auto point=at(s,c,times[i]);double d=distance(previous,point);value+=d;excess+=screen_speed_excess(previous,times[i-1],point,times[i],trigger);previous=point;}
  }
  return {value,excess};
}
WorkMetric cached_work(const Source &s,WorkCache &cache,const Contact &c,const std::optional<Finalized> &before){
  static const int limit=judgment::definition("execution").at("search").value("workCacheEntries",0);
  if(limit<=0)return episode_work(s,c,before);
  WorkKey key{c.owner,c.start,c.end,c.stationary,c.point,c.offset,c.objects,c.ticks,c.press,c.entry_return,
              bool(before),before?before->start:0,before?before->end:0,before?before->point:Point{},c.frozen_route,c.frozen_through};
  auto found=cache.entries.find(key);if(found!=cache.entries.end())return found->second;
  auto value=episode_work(s,c,before);if(cache.entries.size()>=std::size_t(limit))cache.entries.clear();cache.entries.emplace(std::move(key),value);return value;
}
std::size_t cached_hand_touches(WorkCache &cache,const Contact &c){
  WorkKey key{c.owner,c.start,c.end,c.stationary,c.point,c.offset,c.objects,c.ticks,c.press,c.entry_return,false,0,0,Point{},c.frozen_route,c.frozen_through};
  auto it=cache.hand_touches.find(key);if(it!=cache.hand_touches.end())return it->second;
  auto count=incidental_wrong_hand_touches(cache.preparation,c);if(cache.hand_touches.size()>=16384)cache.hand_touches.clear();
  cache.hand_touches.emplace(std::move(key),count);return count;
}
std::size_t cached_endpoint_down_risk(const Source &s,WorkCache &cache,const Contact &c){
  if(!c.press||!c.stationary||c.objects.size()!=1||!discrete(s.objects[*c.press])||c.end>c.start+8+eps)return 0;
  WorkKey key{c.owner,c.start,c.end,c.stationary,c.point,c.offset,c.objects,c.ticks,c.press,c.entry_return,false,0,0,Point{},c.frozen_route,c.frozen_through};
  auto found=cache.endpoint_down_risks.find(key);if(found!=cache.endpoint_down_risks.end())return found->second;
  std::size_t risk=0;
  const auto &preparation=cache.preparation;
  const auto &groups=preparation.groups_by_end;
  auto group=std::lower_bound(groups.begin(),groups.end(),c.start,
    [](const auto *value,double start){return start-value->end>eps;});
  for(;group!=groups.end()&&(*group)->end-c.start<=eps;++group){
    const auto times=preparation.arc_starts_by_color.find((*group)->color);
    if(times==preparation.arc_starts_by_color.end())continue;
    const auto next=std::upper_bound(times->second.begin(),times->second.end(),c.end);
    if(next==times->second.end()||*next>=c.end+preparation.timeline.cooldown)continue;
    if(std::any_of((*group)->members.begin(),(*group)->members.end(),[&](auto oi){
      const auto &o=s.objects[oi];return s.present(o,c.start)&&s.accepts(o,c.point,c.start);
    }))++risk;
  }
  if(cache.endpoint_down_risks.size()>=16384)cache.endpoint_down_risks.clear();
  cache.endpoint_down_risks.emplace(std::move(key),risk);return risk;
}
std::size_t unowned_arc_head_down_risk(const Source &s,const WorkCache &cache,const State &state,const Contact &c){
  if(!c.press||!c.stationary||c.objects.size()!=1||!discrete(s.objects[*c.press])||c.end>c.start+8+eps)return 0;
  std::size_t risk=0;
  for(auto ai:cache.preparation.point_lock_arcs[*c.press]){
    const auto &arc=s.objects[ai];
    if(arc.kind!="arc"||arc.auxiliary||arc.ticks.empty()||c.end>=arc.end-eps||
       !s.present(arc,c.start)||!s.accepts(arc,c.point,c.start))continue;
    bool already_owned=false;
    for(int g:cache.fingers)if(g!=c.owner&&state.active[g]&&state.active[g]->start<c.start-eps&&state.active[g]->end>=c.start){
      for(auto oi:state.active[g]->objects)if(s.objects[oi].kind=="arc"&&s.objects[oi].arc.color==arc.arc.color){already_owned=true;break;}
      if(already_owned)break;
    }
    if(!already_owned)for(auto t=state.trace;t&&t->max_end>=c.start;t=t->previous){
      if(t->contact.owner==c.owner||t->contact.start>=c.start-eps||t->contact.end<c.start)continue;
      for(auto oi:t->contact.objects)if(s.objects[oi].kind=="arc"&&s.objects[oi].arc.color==arc.arc.color){already_owned=true;break;}
      if(already_owned)break;
    }
    if(!already_owned)++risk;
  }
  return risk;
}
double pair_posture(const Source &s,const State &state,const Contact &a,const Contact &b){
  const int f=a.owner,g=b.owner;
  const double clock=std::max(a.start,b.start);
  if(clock>=std::min(a.end,b.end))return 0;
  if(f%2==g%2){
    // Owners are index, middle, ring, thumb in alternating hand slots.
    const auto height_rank=[](int owner){return (owner/2+1)%4;};
    const auto &lower=height_rank(f)<height_rank(g)?a:b;
    const auto &upper=height_rank(f)<height_rank(g)?b:a;
    auto inversion=[&](double t){return std::max(0.,at(s,lower,t)[1]-at(s,upper,t)[1]);};
    if(lower.owner<6)return 20*inversion(clock);
    const double end=std::min(a.end,b.end);
    const double mid=.5*(clock+end);
    return 40*std::max({inversion(clock),inversion(mid),inversion(end)});
  }
  if(!a.press||!b.press||std::abs(s.objects[*a.press].time-s.objects[*b.press].time)>2)return 0;
  const auto &left=f%2?b:a,&right=f%2?a:b;
  const auto l=at(s,left,clock),r=at(s,right,clock);
  double penalty=16*std::max(0.,l[0]-r[0]-.15);
  if(f<2&&g<2&&state.finalized[0]&&state.finalized[1]){
    const double dl=l[0]-state.finalized[0]->point[0],dr=r[0]-state.finalized[1]->point[0];
    if(dl*dr>0&&((l[0]<.25&&r[0]<.25)||(l[0]>.75&&r[0]>.75)))
      penalty+=8*std::max(0.,std::min(std::abs(dl),std::abs(dr))-.5);
  }
  if(penalty==0)return 0;
  // A simultaneous colored carrier can dictate which hand approaches
  // either down, even when both downs are colorless.
  for(const auto &slot:state.active)if(slot&&slot->start<=clock&&slot->end>clock)
    for(auto oi:slot->objects){
      const auto &o=s.objects[oi];
      if(o.kind=="arc"&&s.present(o,clock)&&!s.color_released(o,clock))return 0;
    }
  return penalty;
}
double contact_posture(const Source &s,const WorkCache &cache,const Contact &c,bool initial){
  const bool under_sky=!cache.low_under_sky.empty()&&std::any_of(c.objects.begin(),c.objects.end(),
    [&](auto oi){return oi<cache.low_under_sky.size()&&cache.low_under_sky[oi];});
  if(c.owner<2){
    const double base=(initial&&c.press)?8.*std::max(0.,c.owner==0?at(s,c,c.start)[0]-.75:.25-at(s,c,c.start)[0]):0.;
    return base+(under_sky?12.5:0.);
  }
  const double ring_ground=c.owner/2==2&&c.press&&s.objects[*c.press].kind=="tap"?4.:0.;
  const double aux=auxiliary_posture(c.owner,at(s,c,c.start))+ring_ground;
  return (c.owner>=6&&under_sky)?std::max(0.,aux-.5):aux;
}
void rank(const Source &s,WorkCache &cache,State &state) {
  static const double side_weight=proposal_parameter("initialSideWeight");
  static const double carry_weight=proposal_parameter("mixedColorCarryWeight");
  static const double finger_weight=proposal_parameter("fingerTieWeight");
  state.wrong_hand_touches=state.closed_wrong_hand_touches;
  state.posture=state.closed_posture;
  state.index_thumb_order.reset();
  state.physical_work=state.closed_work;state.speed_excess=state.closed_speed_excess;double prior=0;
  for(int f:cache.fingers)if(state.active[f]){
    const auto &c=*state.active[f];state.wrong_hand_touches+=cached_hand_touches(cache,c)>0;auto work=cached_work(s,cache,c,state.finalized[f]);state.physical_work+=work.work;state.speed_excess+=work.speed_excess;
    if(cache.rank_posture){
      state.posture+=contact_posture(s,cache,c,!state.finalized[f]);
      for(int g=0;g<f;++g)if(state.active[g])state.posture+=pair_posture(s,state,c,*state.active[g]);
    }
    if(!state.finalized[f])prior+=side_weight*std::abs(at(s,c,c.start)[0]-(f%2));
    // Mirror-invariant proposal prior: long mixed-color carries are more
    // likely to retain a stale global owner. Only full replay admits a plan.
    auto &colors=cache.seen_arc_colors;
    std::fill(colors.begin(),colors.end(),0);
    std::size_t distinct_colors=0;
    for(auto oi:c.objects){
      const int slot=cache.preparation.arc_color_slots[oi];
      if(slot>=0&&!colors[slot]){colors[slot]=1;++distinct_colors;}
    }
    if(distinct_colors>1)prior+=carry_weight*(distinct_colors-1)*(1+std::min(20.,(c.end-c.start)/1000.));
    prior+=finger_weight*cache.finger_preference[f];
  }
  state.cost=state.physical_work+prior+20.*state.unsafe_lifts;
  // A short discrete-only down at a completed color group's endpoint can
  // reacquire that color and cool it on up. Rank its untouched alternatives
  // before it; this is a proposal prior, never a replacement for dye replay.
  state.acquisition_risk=state.closed_endpoint_down_risks;
  for(int f:cache.fingers)if(state.active[f]){
    const auto &c=*state.active[f];
    state.acquisition_risk+=cached_endpoint_down_risk(s,cache,c)+unowned_arc_head_down_risk(s,cache,state,c);
  }
  if(cache.joint)for(int f:cache.fingers)if(state.active[f]){const auto &c=*state.active[f];
    for(auto oi:c.objects)for(auto peer:cache.coupled_peers[oi]){const auto &other=s.objects[peer];
      if(schedule_hand_allowed(s,other,owners[f],c.start)||!s.present(other,c.start)||!s.accepts(other,at(s,c,c.start),c.start))continue;
      bool already_owned=false;
      for(int g:cache.fingers)if(g!=f&&state.active[g]&&schedule_hand_allowed(s,other,owners[g],c.start)){const auto &holder=*state.active[g];
        if(holder.start<c.start-margin_ms()&&holder.end>=c.start&&std::find(holder.objects.begin(),holder.objects.end(),peer)!=holder.objects.end())already_owned=true;
      }
      if(!already_owned)state.acquisition_risk+=1;
    }
  }
}
void append(const Source &s,WorkCache &cache,State &state,Contact c) {
  if(cache.rank_posture){
    state.closed_posture+=contact_posture(s,cache,c,!state.finalized[c.owner]);
    for(int g=0;g<int(finger_count);++g)
      if(g!=c.owner&&state.active[g])state.closed_posture+=pair_posture(s,state,c,*state.active[g]);
  }
  state.closed_endpoint_down_risks+=cached_endpoint_down_risk(s,cache,c)+unowned_arc_head_down_risk(s,cache,state,c);
  state.closed_wrong_hand_touches+=cached_hand_touches(cache,c)>0;
  auto work=cached_work(s,cache,c,state.finalized[c.owner]);state.closed_work+=work.work;state.closed_speed_excess+=work.speed_excess;
  state.finalized[c.owner]=Finalized{c.start,c.end,at(s,c,c.end)};
  // A Hold's started flag persists after up; an expired contact must still
  // count, including with special scroll. Cache the earliest matching down.
  auto point=at(s,c,c.start);
  for(auto oi:s.hold_objects)if(s.accepts(s.objects[oi],point,c.start)){
    auto [it,inserted]=state.started_hold_times.emplace(oi,c.start);
    if(!inserted)it->second=std::min(it->second,c.start);
  }
  auto node=std::make_shared<Trace>();node->previous=state.trace;
  if(cache.state_aware){
    // Exact interning: different past downs/ups may carry different dye or
    // cooldown, even when the currently drawn contacts look identical.
    WorkKey key{c.owner,c.start,c.end,c.stationary,c.point,c.offset,c.objects,c.ticks,c.press,c.entry_return,false,0,0,Point{},c.frozen_route,c.frozen_through};
    auto causal_key=std::make_pair(state.trace?state.trace->causal_id:0,std::move(key));
    if(cache.causal_states.size()>=16384)cache.causal_states.clear();
    auto [it,inserted]=cache.causal_states.emplace(std::move(causal_key),cache.next_causal_id);
    if(inserted)++cache.next_causal_id;
    node->causal_id=it->second;
  }
  if(cache.diverse_beam){
    if(cache.topologies.size()>=16384)cache.topologies.clear();
    auto key=std::pair{
      node->previous?node->previous->topology_id:0,
      EpisodeTopology{c.owner,c.press,c.stationary,cache.episode_phase(c),c.objects,c.ticks}
    };
    auto [it,inserted]=cache.topologies.emplace(std::move(key),cache.next_topology_id);
    if(inserted)++cache.next_topology_id;
    node->topology_id=it->second;
    node->duty_exchanges=(node->previous?node->previous->duty_exchanges:0)+duty_exchanges(s,c);
  }
  if(node->previous){
    node->extra_counts=node->previous->extra_counts;
    node->latest_auxiliary_up=node->previous->latest_auxiliary_up;
  }
  if(c.owner>=2){
    ++node->extra_counts[c.owner/2==2?0:c.owner/2==1?1:2];
    node->latest_auxiliary_up=std::max(node->latest_auxiliary_up,c.end);
  }
  node->contact=std::move(c);
  node->max_end=node->previous?std::max(node->contact.end,node->previous->max_end):node->contact.end;state.trace=std::move(node);
}
namespace {
struct EpisodeView {
  const Contact *contact;
  const Trace *closed=nullptr;

  TimelineContact materialize(const Source &s,std::size_t ordinal) const {
    if(!closed)return native_contact(s,*contact,ordinal);
    if(!closed->replay_contact)
      closed->replay_contact=std::make_unique<const TimelineContact>(native_contact(s,*contact,ordinal));
    auto result=*closed->replay_contact;
    result.id="contact-"+std::to_string(ordinal);
    return result;
  }
};

std::vector<EpisodeView> contact_view(const State &state,bool mirror) {
  std::vector<EpisodeView> out;
  for(auto p=state.trace.get();p;p=p->previous.get())out.push_back({&p->contact,p});
  for(const auto &c:state.active)if(c)out.push_back({&*c});
  std::stable_sort(out.begin(),out.end(),[&](const auto &a,const auto &b){
    return a.contact->start!=b.contact->start?a.contact->start<b.contact->start:
      (a.contact->owner^int(mirror))<(b.contact->owner^int(mirror));
  });
  return out;
}
}
std::vector<Contact> contacts(const State &state,bool mirror) {
  const auto refs=contact_view(state,mirror);
  std::vector<Contact> out;out.reserve(refs.size());
  for(const auto &view:refs)out.push_back(*view.contact);
  return out;
}
void search_with_proposals(const Source &s,const json &settings,int mode,const Necessity &necessity){
  const auto &preparation=*note_domain->preparation;
  const auto &design=*preparation.design;

  const auto &macro_graph=*preparation.graph->whole_note_actions;
  const bool replay_quota=settings.value("_replayContinuousQuota",false);
  const bool motion_first=settings.value("_multiMotionFirst",false);
  const bool dwell_uses_source_end=settings.value("_arcDwellUsesSourceEnd",false);
  std::set<std::size_t> owned(note_domain->phrase->notes.begin(),note_domain->phrase->notes.end());
  std::set<std::size_t> local_context=owned;
  for(const auto &entry:note_domain->entries)for(const auto &c:entry->state.active)
    if(c&&c->end>=note_domain->phrase->begin-margin_ms())
      for(auto oi:c->objects)
        if(s.objects[oi].end>=note_domain->phrase->begin-judgment_parameter("earlyLostMs")-margin_ms())local_context.insert(oi);
  std::vector<std::vector<MappedPlacement>> mapped(s.objects.size());
  if(!note_domain->skip_notes)for(auto oi:owned){
    for(const auto &choice:preparation.dwell[oi]){
      const auto &sources=macro_graph.macros.at(choice.macro).sources;
      if(!std::all_of(sources.begin(),sources.end(),[&](auto source){return owned.count(source);}))continue;
      mapped[oi].push_back(choice);
      if(mapped[oi].size()==4)break;
    }
  }
  DiagnosticTimings timings(settings,"search",mode);
  WorkCache work_cache(preparation);
  const auto planning=judgment::definition("execution").at("search").value("upstreamPlanning",json::object());
  const bool state_aware=mode==1||planning.value("stateAwareRetention",false);
  const bool reserve_future=planning.value("futureReservation",false);
  work_cache.state_aware=state_aware;
  const bool congestion_enabled=settings.value("congestion",false)&&!note_domain->skip_notes;
  const double recovery_shoulder=judgment_parameter("earlyLostMs")+judgment_parameter("lateWindowMs");
  auto risks_for=[&](std::size_t oi){
    const auto &o=s.objects[oi];
    unsigned risks=preparation.congestion.risks(o.time-recovery_shoulder,o.end);
    // The direct Down proposals are still offered. Keep the full portfolio
    // wherever a separate incidental Arc acquisition can compete for them.
    if(discrete(o)&&!preparation.input_arcs[oi].empty())risks|=1u<<static_cast<unsigned>(CongestionReason::proximity);
    return risks;
  };
  const bool joint=planning.value("jointConflictWindows",false)&&!note_domain->skip_notes&&
    (!congestion_enabled||std::any_of(owned.begin(),owned.end(),[&](auto oi){return risks_for(oi)!=0;}));
  work_cache.joint=joint;
  work_cache.coupled_peers.resize(s.objects.size());
  std::vector<std::vector<Point>> conflict_offsets(s.objects.size());
  std::vector<std::size_t> window_roots(s.objects.size()),window_members(s.objects.size(),1);std::iota(window_roots.begin(),window_roots.end(),0);
  auto &window_budgets=planning_windows;
  double &joint_seconds=planning_chart_seconds;std::size_t joint_proposals=0,joint_added=0,joint_timeouts=0,release_gap_added=0;
  const double chart_joint_max=std::max(0.,planning.value("maximumChartJointSeconds",.250));
  // Actual available acquisition windows, rather than a chart/time recipe.
  // Constant translation retains every authored bend; no moving snake is
  // replaced by a stationary chord or a reduced-amplitude route.
  if(joint&&!s.objects.empty()){
    struct Query{double time;std::size_t object;};
    const auto &changes=preparation.arc_presence;
    std::vector<Query> queries;
    PlanningWindowBudget geometry_budget;geometry_budget.maximum=1.0;
    try{PlanningCandidateBudget preparation_budget(geometry_budget,joint_seconds,chart_joint_max);
      for(std::size_t oi=0;oi<s.objects.size();++oi){planning_checkpoint();const auto &o=s.objects[oi];if(o.auxiliary||o.ticks.empty())continue;
        if(note_domain&&!local_context.count(oi))continue;
        queries.push_back({o.time,oi});
        if(o.kind=="arc"){
          queries.push_back({o.time-margin_ms(),oi});
          for(double f:{.25,.5,.75,1.})queries.push_back({o.time+f*(o.end-o.time),oi});
        }
      }
      auto frame=[&](Point p){auto x=static_cast<long long>(std::nearbyint(p[0]*1e9));p[0]=double(work_cache.mirror?1000000000LL-x:x)/1e9;return p;};
      const auto &geometry=judgment::definition("judgment").at("geometry");
      const double release=geometry.at("colorReleaseDistanceUnits").get<double>()/geometry.at("analyzerUnitScale").get<double>();
      std::vector<std::vector<double>> calendars(s.objects.size());
      for(auto oi:s.arc_objects){const auto &o=s.objects[oi];if(o.auxiliary)continue;
        if(note_domain&&!local_context.count(oi))continue;
        auto &times=calendars[oi];times={o.time-margin_ms(),o.time,o.end};
        times.insert(times.end(),o.target_times.begin(),o.target_times.end());
        const auto &ends=preparation.group_endings[oi];
        times.insert(times.end(),ends.begin(),ends.end());
        for(auto pi:preparation.intersecting_arcs[oi]){
          const auto &peer=s.objects[pi];
          double lo=std::max(o.time,peer.time),hi=std::min(o.end,peer.end);std::vector<double> cuts{lo,hi};
          for(const auto *obj:{&o,&peer})for(double v:obj->target_times)if(v>lo&&v<hi)cuts.push_back(v);
          // Small deterministic cells bracket curved authored crossings.
          for(double v=lo+margin_ms()/5;v<hi;v+=margin_ms()/5)cuts.push_back(v);
          std::sort(cuts.begin(),cuts.end());
          times.insert(times.end(),cuts.begin(),cuts.end());
          auto separation=[&](double v){return distance(frame(s.target(o,v)),frame(s.target(peer,v)))-release;};
          for(std::size_t k=1;k<cuts.size();++k){planning_checkpoint();double a=cuts[k-1],b=cuts[k],va=separation(a);
            if((va<0)==(separation(b)<0))continue;
            for(int n=0;n<64;++n){double m=(a+b)/2;if((separation(m)<0)==(va<0))a=m;else b=m;}
            double root=(a+b)/2;for(double shift:{-margin_ms(),0.,margin_ms()})times.push_back(root+shift);
          }
        }
        std::sort(times.begin(),times.end());times.erase(std::unique(times.begin(),times.end()),times.end());
        for(double v:times)queries.push_back({v,oi});
      }
      std::stable_sort(queries.begin(),queries.end(),[](const auto &x,const auto &y){return std::tie(x.time,x.object)<std::tie(y.time,y.object);});
      planning_checkpoint();
      std::map<std::size_t,int> active;std::size_t next_change=0;
      for(const auto &query:queries){
        if(optional_work_exhausted())break;
        planning_checkpoint();auto oi=query.object;const auto &own=s.objects[oi];
          while(next_change<changes.size()&&changes[next_change].time<=query.time){planning_checkpoint();const auto &change=changes[next_change++];
            auto &count=active[change.object];count+=change.delta;if(count==0)active.erase(change.object);
          }
          if(own.kind=="arc"&&!s.present(own,query.time))continue;
          auto center=s.target(own,query.time);
          for(const auto &[peer,count]:active){planning_checkpoint();(void)count;const auto &other=s.objects[peer];
            if(peer==oi||(own.kind=="arc"&&own.arc.color==other.arc.color)||!s.present(other,query.time))continue;
            auto q=s.target(other,query.time);
            if(std::abs(center[0]-q[0])>2*rx||std::abs(center[1]-q[1])>2*ry)continue;
            auto &peers=work_cache.coupled_peers[oi];
            if(std::find(peers.begin(),peers.end(),peer)==peers.end()){
              if(peers.size()>=8)continue;peers.push_back(peer);
            }
          }
      }
      for(auto oi:s.arc_objects){const auto &own=s.objects[oi];if(own.auxiliary||work_cache.coupled_peers[oi].empty())continue;
        const Point radius{rx,ry},margin{rx*margin_fraction(),ry*margin_fraction()};const double sky=5.5/8.5;
        std::vector<const judgment::Object*> peers;
        for(auto pi:work_cache.coupled_peers[oi])peers.push_back(&s.objects[pi]);
        auto project=[&](double begin,double end,bool exclude_released){
          std::vector<double> times{begin,end};for(double v:calendars[oi])if(v>=begin&&v<=end)times.push_back(v);
  std::vector<Point> out;
  Point low{-std::numeric_limits<double>::infinity(),-std::numeric_limits<double>::infinity()},high{-low[0],-low[1]};
  for(int axis:{0,1}){low[axis]=-radius[axis]*(1-margin_fraction());high[axis]=radius[axis]*(1-margin_fraction());}
  struct Box {Point low,high;};std::vector<Box> forbidden;
  for(double t:times){planning_checkpoint();auto base=frame(s.target(own,t));
    for(double shift:{-margin_ms(),0.,margin_ms()}){double actual=t+shift;if(!s.present(own,actual))continue;
      auto q=frame(s.target(own,actual));
      for(int axis=0;axis<2;++axis){low[axis]=std::max(low[axis],q[axis]-radius[axis]+margin[axis]-base[axis]);
        if(axis==0||q[1]>sky||sky-q[1]>ry)high[axis]=std::min(high[axis],q[axis]+radius[axis]-margin[axis]-base[axis]);}
      for(auto other:peers)if(s.present(*other,actual)&&(!exclude_released||!s.color_released(*other,actual))){
        auto p=frame(s.target(*other,actual));Box box;
        for(int axis=0;axis<2;++axis){box.low[axis]=p[axis]-radius[axis]-margin[axis]-base[axis];box.high[axis]=p[axis]+radius[axis]+margin[axis]-base[axis];}
        if(p[1]<=sky&&sky-p[1]<=ry)box.high[1]=std::numeric_limits<double>::infinity();
        forbidden.push_back(box);
      }
    }
  }
  if(low[0]>high[0]||low[1]>high[1]||forbidden.empty())return out;

  for(int axis:{0,1}){
    int other=1-axis;if(low[other]>0||high[other]<0)continue;
    std::vector<judgment::Interval> intervals,merged;
    for(const auto &box:forbidden)if(box.low[other]<=0&&box.high[other]>=0)intervals.push_back({box.low[axis],box.high[axis]});
    std::sort(intervals.begin(),intervals.end());
    for(const auto &v:intervals){if(!merged.empty()&&v[0]<=merged.back()[1])merged.back()[1]=std::max(merged.back()[1],v[1]);else merged.push_back(v);}
    for(int sign:{-1,1}){
    double value=sign<0?std::min(0.,high[axis]):std::max(0.,low[axis]);
    // Project away from the union of competing boxes along this direction.
    // The epsilon grid is an inward construction margin, never a relaxed rule.
    for(std::size_t n=0;n<merged.size();++n){const auto &box=merged[sign<0?merged.size()-1-n:n];
      if(value<box[0]||value>box[1])continue;
      double edge=box[sign<0?0:1];if(!std::isfinite(edge)){value=edge;break;}
      value=(sign<0?std::floor(edge/eps)-1:std::ceil(edge/eps)+1)*eps;
    }
    if(!std::isfinite(value)||value<low[axis]||value>high[axis])continue;
    Point delta{};delta[axis]=value;if(work_cache.mirror)delta[0]=-delta[0];
    if(std::none_of(out.begin(),out.end(),[&](const auto &v){return v==delta;}))out.push_back(delta);
    }
  }
          return out;
        };
        conflict_offsets[oi]=project(own.time,own.end,false);
        if(conflict_offsets[oi].empty())conflict_offsets[oi]=project(own.time,own.end,true);
        if(conflict_offsets[oi].empty())conflict_offsets[oi]=project(own.time-margin_ms(),std::min(own.end,own.time+3*margin_ms()),false);
        if(conflict_offsets[oi].empty())conflict_offsets[oi]=project(own.time-margin_ms(),std::min(own.end,own.time+3*margin_ms()),true);
      }
      for(auto &offsets:conflict_offsets){
        planning_checkpoint();std::stable_sort(offsets.begin(),offsets.end(),[&](Point a,Point b){
          auto canonical=[&](Point p){if(work_cache.mirror)p[0]=-p[0];return std::tuple{proposal_scalar_key(distance(p,Point{})),proposal_scalar_key(p[0]),proposal_scalar_key(p[1])};};return canonical(a)<canonical(b);
        });
        if(offsets.size()>4)offsets.resize(4);
      }
      auto root_of=[&](std::size_t i){while(window_roots[i]!=i)i=window_roots[i];return i;};
      // Both mutable controllers in one acquisition window share one cap.
      // Ongoing controllers outside that window remain fixed boundary state.
      for(std::size_t oi=0;oi<s.objects.size();++oi){planning_checkpoint();if(s.objects[oi].kind!="arc")continue;
        for(auto peer:work_cache.coupled_peers[oi])if(std::abs(s.objects[oi].time-s.objects[peer].time)<=2*margin_ms()){
          auto x=root_of(oi),y=root_of(peer);if(x!=y)window_roots[std::max(x,y)]=std::min(x,y);
        }
      }
      std::fill(window_members.begin(),window_members.end(),0);
      for(std::size_t i=0;i<window_roots.size();++i){window_roots[i]=root_of(i);++window_members[window_roots[i]];}
      planning_checkpoint();
    }catch(const PlanningBudgetExpired &){++joint_timeouts;for(auto &v:conflict_offsets)v.clear();for(auto &v:work_cache.coupled_peers)v.clear();std::iota(window_roots.begin(),window_roots.end(),0);std::fill(window_members.begin(),window_members.end(),1);}
    for(std::size_t i=0;i<window_roots.size();++i)if(!work_cache.coupled_peers[i].empty()||window_members[window_roots[i]]>1){
      auto &budget=window_budgets[window_roots[i]];budget.members.insert(i);
      const auto allowance=planning.value("maximumWindowStates",64u)*settings.value("workScale",1u);
      // Native feedback changes the proposals, but retains the first pass's
      // counters and elapsed time. Permit one additional bounded window batch
      // inside the unchanged shared chart work/time limits; an exhausted
      // first pass must not silently suppress every feedback proposal.
      budget.limit=(note_domain&&settings.contains("_nativeAcquisitionSources")?budget.states:0)+allowance;
      budget.maximum=planning.value("maximumWindowSeconds",.020);
    }
  }
  const auto &source_keys=preparation.source_keys;
  const auto &source_lock=preparation.source_locks;
  const auto &source_lookup=preparation.source_lookup;
  const auto &controller_entry_distance=preparation.controller_entry_distance;
  const double packet_quantum=preparation.timeline.quantum;
  auto coupled_lock=[&](std::size_t down,std::size_t head){
    const auto &arc=s.objects[head];
    const auto position=s.target(arc,arc.time);
    const auto &locks=preparation.point_lock_arcs[down];
    return std::any_of(locks.begin(),locks.end(),[&](auto other){
      const auto &peer=s.objects[other];
      return owned.count(other)&&peer.arc.color!=arc.arc.color&&
        std::abs(peer.time-arc.time)<=packet_quantum&&
        distance(position,s.target(peer,peer.time))>eps;
    });
  };
  std::vector<std::size_t> order;
  std::map<double,std::size_t> simultaneous_downs;
  std::map<double,std::vector<std::size_t>> simultaneous_holds;
  std::set<std::size_t> simultaneous_lock_downs;
  if(!note_domain->skip_notes)for(auto oi:preparation.mapped_order)if(owned.count(oi)){
    order.push_back(oi);
    if(s.objects[oi].kind=="hold")simultaneous_holds[s.objects[oi].time].push_back(oi);
    if(discrete(s.objects[oi])){
      const double time=s.objects[oi].time;
      ++simultaneous_downs[time];
      for(auto ai:preparation.point_lock_arcs[oi])
        if(owned.count(ai)&&s.objects[ai].time==time&&coupled_lock(oi,ai))simultaneous_lock_downs.insert(oi);
    }
  }
  std::set<std::size_t> shared_activations;
  for(const auto &[time,holds]:simultaneous_holds)if(holds.size()==2&&
    (mode==0||(!necessity.eligible_extra_sources.count(holds[0])&&!necessity.eligible_extra_sources.count(holds[1])))){
    std::array<std::set<int>,2> colors;
    for(std::size_t h=0;h<holds.size();++h){
      const auto hold=holds[h];
      for(auto ai:preparation.input_arcs[hold]){
        const auto &arc=s.objects[ai];
        if(!owned.count(ai)||arc.time!=time||arc.ticks.empty()||
           !s.accepts(arc,s.objects[hold].point,time)||!s.accepts(s.objects[hold],arc.point,time))continue;
        colors[h].insert(arc.arc.color);
      }
    }
    if(colors[0].size()==1&&colors[1].size()==1&&colors[0]!=colors[1])
      shared_activations.insert(holds.begin(),holds.end());
  }
  std::stable_sort(order.begin(),order.end(),[&](auto a,auto b){
    const auto &x=s.objects[a],&y=s.objects[b];
    if(x.time!=y.time)return x.time<y.time;
    if(simultaneous_downs.count(x.time)&&simultaneous_downs.at(x.time)<3&&
       simultaneous_lock_downs.count(a)!=simultaneous_lock_downs.count(b))
      return simultaneous_lock_downs.count(a)>simultaneous_lock_downs.count(b);
    if(discrete(x)!=discrete(y)){
      // Build a chord's actual downs before asking which can stay on the
      // screen as the simultaneous continuous controllers.
      return simultaneous_downs.at(x.time)>=3?discrete(x):!discrete(x);
    }
    if(discrete(x)&&controller_entry_distance[a]!=controller_entry_distance[b])return controller_entry_distance[a]<controller_entry_distance[b];
    if(discrete(x)&&x.kind!=y.kind)return x.kind=="sky";
    if(!discrete(x)&&x.kind!=y.kind){
      if(shared_activations.count(a)||shared_activations.count(b))return shared_activations.count(a)>0;
      // The Macro's colored controllers establish hand geometry before a
      // simultaneous ground Hold chooses its authorized extra finger.
      if(note_domain)return x.kind=="arc";
      return x.kind=="hold";
    }
    return source_keys[a]!=source_keys[b]?source_keys[a]<source_keys[b]:a<b;
  });
  std::size_t width=std::clamp(settings.value("beamWidth",judgment::definition("execution").at("search").at("beamWidth").get<int>()),1,judgment::definition("execution").at("search").at("maximumBeamWidth").get<int>());
  const std::size_t base_width=width;
  const auto mf_segments=mode==1?coarse_windows(s,necessity,source_lookup,work_cache.coupled_peers):
    std::vector<Interval>{};
  const bool required=std::any_of(necessity.certificates.begin(),necessity.certificates.end(),required_multifinger);
  work_cache.rank_posture=!mf_segments.empty()&&!note_domain->window_fingers;
  if(mode==1&&work_cache.rank_posture&&!necessity.low_carrier_under_sky_sources.empty()){
    work_cache.low_under_sky.assign(s.objects.size(),false);
    for(auto oi:necessity.low_carrier_under_sky_sources)
      if(oi<work_cache.low_under_sky.size())work_cache.low_under_sky[oi]=true;
  }
  auto high_fingers=work_cache.fingers;
  if(work_cache.rank_posture)
    std::stable_partition(high_fingers.begin(),high_fingers.end(),[](int f){return f<6;});
  work_cache.diverse_beam=!mf_segments.empty()&&base_width>1&&
    (required||!solve_tool_invocations().empty());
  auto segment_at=[&](double t){
    auto it=std::upper_bound(mf_segments.begin(),mf_segments.end(),t,[](double t,const Interval &v){return t<v[0];});
    if(it==mf_segments.begin())return -1;
    --it;
    return t<=(*it)[1]+eps?int(it-mf_segments.begin()):-1;
  };
  if(mode==2)width=std::min<std::size_t>(width,4);
  // Build input-box alternatives once per Source/finger, outside the beam.
  // The same projection/grid is used by the independently replayed entry
  // refinement; fixed Arc hands constrain which upcoming head is relevant.
  const bool local_hold_profile=settings.value("_nativeHoldProfile",0)==1;
  std::vector<std::array<std::vector<MappedPlacement>,finger_count>> placements(s.objects.size());
  bool placement_deadline=false;
  for(auto oi:order){if(solve_expired(schedule_solve_reserve)){placement_deadline=true;break;}
    ScheduleProbeBudget probes;
    try {
    const auto &o=s.objects[oi];
    const auto &input_arcs=preparation.input_arcs[oi];
    for(std::size_t f=0;f<finger_count;++f){auto &points=placements[oi][f];
      if(f/2==2&&preparation.ring_windows[oi][f%2].empty())continue;
      for(auto point:press_points(o,note_domain&&mode==1&&local_hold_profile&&necessity.eligible_extra_sources.count(oi))){
        MappedPlacement corridor(point);
        corridor.macro=preparation.primary_actions[oi];
        points.push_back(corridor);
      }
      if(o.kind=="arc"||o.kind=="hold")points.insert(points.end(),mapped[oi].begin(),mapped[oi].end());
      if(discrete(o)&&(f<2||(mode==1&&necessity.eligible_extra_sources.count(oi)))){
      for(auto ai:input_arcs){schedule_checkpoint();const auto &arc=s.objects[ai];if(arc.auxiliary||arc.time>o.time+margin_ms()||!schedule_hand_allowed(s,arc,owners[f],std::max(o.time,arc.time)))continue;
        bool ongoing=arc.time<o.time-margin_ms();if(ongoing&&!s.present(arc,o.time))continue;
        for(auto q:input_entry_points(o,o.point,s.target(arc,ongoing?o.time:arc.time)))if(std::none_of(points.begin(),points.end(),[&](Point p){return distance(p,q)<=eps;}))points.push_back(q);
      }
      }
      if(mode==1&&f>=2&&f<6&&o.kind=="sky"&&necessity.eligible_extra_sources.count(oi)){
        const auto region=s.region(o,o.time);
        Point point{o.point[0]+.90*region.radius_x*(f%2?1.:-1.),o.point[1]};
        point[0]=f%2?std::max(point[0],0.):std::min(point[0],1.);
        if(s.accepts(o,point,o.time)&&
           std::none_of(points.begin(),points.end(),[&](Point p){return distance(p,point)<=eps;}))points.push_back(point);
      }
      if(discrete(o)||o.kind=="hold"){
        std::map<Point,std::size_t> touch_cache;
        auto touches=[&](Point q){auto found=touch_cache.find(q);if(found!=touch_cache.end())return found->second;
          std::size_t n=0;for(auto ai:input_arcs){schedule_checkpoint();const auto &arc=s.objects[ai];
          if(arc.auxiliary)continue;
          bool bad=false;for(double t:{o.time,discrete(o)?o.time+8:o.time})if(!schedule_hand_allowed(s,arc,owners[f],t)&&s.present(arc,t)&&s.accepts(arc,q,t))bad=true;
          n+=bad;
        }touch_cache.emplace(q,n);return n;};
        if(touches(o.point))for(double dx:{-.18,-.10,.10,.18})for(double dy:{0.,-.08,.08}){
          if(o.kind!="sky"&&dy!=0)continue;
          Point q{o.point[0]+(work_cache.mirror?-dx:dx),o.point[1]+dy};
          if(s.accepts(o,q,o.time)&&!touches(q)&&std::none_of(points.begin(),points.end(),[&](Point p){return distance(p,q)<=eps;}))points.push_back(q);
        }
        auto key=[&](Point p){return std::tuple{touches(p),proposal_scalar_key(distance(p,o.point)),proposal_scalar_key(work_cache.mirror?1-p[0]:p[0]),proposal_scalar_key(p[1])};};
        std::stable_sort(points.begin(),points.end(),[&](Point a,Point b){return key(a)<key(b);});
      }
    }
    }catch(const ScheduleProbeLimit &limit){
      if(limit.deadline)placement_deadline=true;
    }
    if(placement_deadline)break;
  }
  const auto prefix_rules=judgment::definition("execution").at("search").at("prefixReplay");
  const int maximum_prefix=prefix_rules.at("maximumCheckpoints").get<int>();
  const int requested_prefix=std::clamp(settings.value("prefixCheckpoints",mode==1?
    std::min(int(mf_segments.size()),maximum_prefix):prefix_rules.at("checkpoints").get<int>()),0,maximum_prefix);
  std::size_t point_lock_packets=0;
  std::vector<std::size_t> packet_end(order.size());
  std::vector<bool> coupled_packet(order.size());
  std::vector<std::optional<double>> four_down_carry_clock(order.size());
  std::vector<unsigned> packet_risks(order.size());
  if(note_domain)for(std::size_t begin=0;begin<order.size();){
    const double clock=s.objects[order[begin]].time;
    std::size_t end=begin,downs=0,ground_downs=0,holds=0,arcs=0;
    bool embedded_hold=false;
    unsigned risks=0;
    while(end<order.size()&&s.objects[order[end]].time<=clock+packet_quantum){
      const auto oi=order[end++];
      const auto &source=s.objects[oi];
      downs+=discrete(source);arcs+=source.kind=="arc";holds+=source.kind=="hold";
      ground_downs+=source.kind=="tap";
      if(source.kind=="hold")for(auto ai:preparation.input_arcs[oi]){
        const auto &arc=s.objects[ai];
        if(arc.time>=source.time||!s.present(arc,source.time))continue;
        const auto point=s.target(arc,source.time);
        embedded_hold|=s.accepts(source,point,source.time)||s.accepts(arc,source.point,source.time);
      }
    }
    // A nearby continuous head can use the very same physical down. Keep
    // it in the decision before committing an allocation of those downs.
    std::size_t continuation=end;
    if(downs>=2)while(continuation<order.size()){
      const auto &source=s.objects[order[continuation]];
      if(source.time>clock+margin_ms()||(source.kind!="arc"&&source.kind!="hold"))break;
      ++continuation;
    }
    bool point_lock=false,coupled_point_lock=false;
    // A fork with distinct head positions needs a joint choice of which
    // head uses the down. Coincident heads leave that choice to native dye
    // replay, using the usual Arc-entry and discrete-input ordering.
    for(auto k=begin;k<end;++k){
      for(auto ai:preparation.point_lock_arcs[order[k]]){
        auto head=std::find(order.begin()+begin,order.begin()+continuation,ai);
        if(head!=order.begin()+continuation){
          point_lock=true;
          coupled_point_lock|=coupled_lock(order[k],ai);
        }else if(continuation<order.size()&&order[continuation]==ai&&coupled_lock(order[k],ai)){
          ++continuation;
          point_lock=coupled_point_lock=true;
        }
      }
    }
    if(point_lock)++point_lock_packets;
    if(coupled_point_lock){
      const double head_clock=s.objects[order[continuation-1]].time;
      while(continuation<order.size()&&s.objects[order[continuation]].kind=="arc"&&
            s.objects[order[continuation]].time<=head_clock+packet_quantum)++continuation;
    }
    const bool coupled=coupled_point_lock||downs>=3||embedded_hold||(arcs&&holds)||
      (downs>=2&&(arcs||holds||continuation>end));
    end=continuation;
    std::set<int> carry_colors;
    if(downs>=4&&ground_downs>=2)for(auto k=begin;k<end;++k){
      const auto &source=s.objects[order[k]];
      if(source.kind=="arc")carry_colors.insert(int(source.arc.color));
    }
    for(auto k=begin;k<end;++k)if(congestion_enabled)risks|=risks_for(order[k]);
    if(coupled)risks|=1u<<static_cast<unsigned>(CongestionReason::proximity);
    for(auto k=begin;k<end;++k){
      packet_end[k]=end;coupled_packet[k]=coupled;packet_risks[k]=risks;
      if(carry_colors.size()>=2)four_down_carry_clock[k]=clock;
    }
    begin=end;
  }
  std::set<std::size_t> acquisition_checkpoints,shared_checkpoints,transfer_checkpoints;
  const bool causal_risk=settings.contains("_nativeRiskFeedbackMs");
  const bool risk_directed=note_domain&&requested_prefix>0&&(causal_risk||
    (settings.value("phraseRiskCheckpoints",false)&&!settings.contains("_nativeAcquisitionSources")));
  json risk_checkpoint_plan;
  const auto feedback_sources=settings.contains("_nativeAcquisitionSources")?
    settings.at("_nativeAcquisitionSources").get<std::set<std::size_t>>():std::set<std::size_t>{};
  const auto closed_tail=settings.value("_nativeClosedArcTail",json::object());
  const auto closed_tail_source=closed_tail.value("source",s.objects.size());
  const double closed_tail_clock=closed_tail.value("clock",std::numeric_limits<double>::infinity());
  const auto closed_tail_judgment=closed_tail.value("judgment",std::string());
  if(note_domain&&requested_prefix>0&&!risk_directed)for(std::size_t begin=0;begin<order.size();){
    std::size_t end=begin+1;while(end<order.size()&&s.objects[order[end]].time==s.objects[order[begin]].time)++end;
    bool shared=false;
    for(auto i=begin;i<end&&!shared;++i)for(auto j=i+1;j<end;++j){
      const auto &a=s.objects[order[i]],&b=s.objects[order[j]];
      if(a.kind!="arc"||b.kind!="arc"||a.arc.color==b.arc.color)continue;
      const auto x=s.region(a,a.time),y=s.region(b,b.time);
      shared|=x.active&&y.active&&std::abs(x.center[0]-y.center[0])<=x.radius_x+y.radius_x&&
        std::abs(x.center[1]-y.center[1])<=x.radius_y+y.radius_y;
    }
    if(shared)shared_checkpoints.insert(end-1);
    for(auto i=begin;i<end;++i){const auto &o=s.objects[order[i]];if(o.kind!="arc"||o.auxiliary)continue;
      double previous_end=-std::numeric_limits<double>::infinity();
      for(auto pi:s.arc_objects){const auto &p=s.objects[pi];if(!p.auxiliary&&p.arc.color==o.arc.color&&p.time<o.time)previous_end=std::max(previous_end,p.end);}
      if(!std::isfinite(previous_end)||o.time-previous_end<=judgment_parameter("earlyLostMs")+judgment_parameter("lateWindowMs"))continue;
      if(std::any_of(s.arc_objects.begin(),s.arc_objects.end(),[&](auto pi){const auto &p=s.objects[pi];return !p.auxiliary&&p.arc.color!=o.arc.color&&p.time<o.time&&p.end>previous_end;}))
        transfer_checkpoints.insert(end-1);
    }
    begin=end;
  }
  // Re-entering after a real color gap can edit a long transit through an
  // opposite-color head. Spend the same two checkpoint slots there first,
  // before ordinary shared heads that still have a continuous owner.
  for(auto step:transfer_checkpoints){if(acquisition_checkpoints.size()>=2)break;acquisition_checkpoints.insert(step);}
  for(auto step:shared_checkpoints){if(acquisition_checkpoints.size()>=2)break;acquisition_checkpoints.insert(step);}
  if(risk_directed&&!order.empty()){
    const auto started=std::chrono::steady_clock::now();
    const double cooldown=judgment::definition("judgment").at("dye").at("maximumCooldownMs");
    const double first=s.objects[order.front()].time,last=s.objects[order.back()].time;
    std::vector<std::size_t> arcs,active;
    for(auto oi:s.arc_objects){
      const auto &arc=s.objects[oi];
      if(!arc.auxiliary&&(arc.arc.color==0||arc.arc.color==1)&&arc.end>=first-cooldown&&arc.time<=last)arcs.push_back(oi);
    }
    std::stable_sort(arcs.begin(),arcs.end(),[&](auto a,auto b){return s.objects[a].time<s.objects[b].time;});
    std::vector<double> grant_edges;
    for(const auto &proof:necessity.certificates)if(required_multifinger(proof)){
      grant_edges.push_back(proof.at("startMs"));
      grant_edges.push_back(proof.at("endMs"));
    }
    std::sort(grant_edges.begin(),grant_edges.end());
    enum Risk:unsigned { ColorOverlap=1, CooldownTransfer=2, HoldCompetition=4, DualArcHold=8, GrantEdge=16 };
    std::vector<std::pair<std::size_t,unsigned>> marked;
    std::array<double,2> last_end{-INFINITY,-INFINITY};
    std::size_t cursor=0;
    for(std::size_t begin=0;begin<order.size();){
      const auto end=packet_end[begin];
      unsigned risks=0;
      for(auto step=begin;step<end;++step){
        const auto id=order[step];
        const auto &o=s.objects[id];
        while(cursor<arcs.size()&&s.objects[arcs[cursor]].time<=o.time)active.push_back(arcs[cursor++]);
        active.erase(std::remove_if(active.begin(),active.end(),[&](auto oi){
          const auto &a=s.objects[oi];
          if(a.end>=o.time)return false;
          const auto color=std::size_t(a.arc.color);
          last_end[color]=std::max(last_end[color],a.end);
          return true;
        }),active.end());
        auto grant=std::lower_bound(grant_edges.begin(),grant_edges.end(),o.time-packet_quantum);
        if((grant!=grant_edges.end()&&*grant<=o.time+packet_quantum)||necessity.necessary_extra_sources.count(id))risks|=GrantEdge;
        if(o.kind!="hold"&&(o.kind!="arc"||(o.arc.color!=0&&o.arc.color!=1)))continue;
        const auto region=s.region(o,o.time);
        std::array<bool,2> occupied{};
        for(auto oi:active)if(oi!=id){
          const auto &a=s.objects[oi];
          const auto view=s.region(a,o.time);
          if(!view.active)continue;
          occupied[std::size_t(a.arc.color)]=true;
          if(o.kind=="arc"&&a.arc.color!=o.arc.color&&region.active&&
             std::abs(region.center[0]-view.center[0])<=region.radius_x+view.radius_x&&
             std::abs(region.center[1]-view.center[1])<=region.radius_y+view.radius_y)risks|=ColorOverlap;
        }
        if(o.kind=="hold"){
          if(occupied[0]||occupied[1])risks|=HoldCompetition;
          if(occupied[0]&&occupied[1])risks|=DualArcHold;
        }else{
          const auto color=std::size_t(o.arc.color);
          if(!occupied[color]&&occupied[1-color]&&o.time-last_end[color]<=cooldown)risks|=CooldownTransfer;
        }
      }
      if(risks)marked.emplace_back(end-1,risks);
      begin=end;
    }
    auto severity=[](unsigned risks){
      return 8*bool(risks&ColorOverlap)+6*bool(risks&DualArcHold)+3*bool(risks&HoldCompetition)+
        2*bool(risks&CooldownTransfer)+bool(risks&GrantEdge);
    };
    const double focus=settings.value("_nativeRiskFeedbackMs",first);
    std::stable_sort(marked.begin(),marked.end(),[&](const auto &a,const auto &b){
      if(causal_risk){
        const auto da=std::abs(s.objects[order[a.first]].time-focus),db=std::abs(s.objects[order[b.first]].time-focus);
        if(da!=db)return da<db;
      }
      return severity(a.second)>severity(b.second);
    });
    json chosen=json::array();
    for(const auto &[step,flags]:marked){
      if(acquisition_checkpoints.size()>=2)break;
      acquisition_checkpoints.insert(step);
      json reasons=json::array();
      if(flags&ColorOverlap)reasons.push_back("opposite-color-acquisition-overlap");
      if(flags&CooldownTransfer)reasons.push_back("color-reentry-within-cooldown-scale");
      if(flags&HoldCompetition)reasons.push_back("hold-down-during-arc-control");
      if(flags&DualArcHold)reasons.push_back("hold-down-during-dual-arc-control");
      if(flags&GrantEdge)reasons.push_back("necessary-multifinger-boundary");
      chosen.push_back({{"step",step},{"source",s.objects[order[step]].id},{"reasons",std::move(reasons)}});
    }
    risk_checkpoint_plan={{"markedPackets",marked.size()},{"chosen",std::move(chosen)},
      {"seconds",std::chrono::duration<double>(std::chrono::steady_clock::now()-started).count()}};
  }
  if(note_domain&&settings.contains("_nativeAcquisitionSources")){
    auto ranked_risks=acquisition_checkpoints;
    acquisition_checkpoints.clear();
    if(causal_risk){
      const double clock=settings.at("_nativeRiskFeedbackMs").get<double>();
      // A late acquisition can happen well after its authored Source group.
      // Use the first existing packet whose replay reaches the observed
      // defect rather than spending both slots before it.
      for(std::size_t begin=0;begin<order.size();){
        const auto end=packet_end[begin];
        if(end==order.size()||s.objects[order[end]].time-packet_quantum>=clock){
          acquisition_checkpoints.insert(end-1);
          break;
        }
        begin=end;
      }
    }
    if(std::isfinite(closed_tail_clock))for(std::size_t begin=0;begin<order.size();){
      const auto end=packet_end[begin];
      if(end==order.size()||s.objects[order[end]].time-packet_quantum>=closed_tail_clock){
        acquisition_checkpoints.insert(end-1);
        break;
      }
      begin=end;
    }
    if(acquisition_checkpoints.size()<2&&settings.contains("_nativeAcquisitionContinuation")){
      const auto continuation=settings.at("_nativeAcquisitionContinuation").get<std::size_t>();
      const auto step=std::find(order.begin(),order.end(),continuation);
      if(step!=order.end())acquisition_checkpoints.insert(packet_end[step-order.begin()]-1);
    }
    for(std::size_t begin=0;begin<order.size()&&acquisition_checkpoints.size()<2;){
      std::size_t end=causal_risk?packet_end[begin]:begin+1;
      if(!causal_risk)while(end<order.size()&&s.objects[order[end]].time==s.objects[order[begin]].time)++end;
      if(std::any_of(order.begin()+begin,order.begin()+end,[&](auto oi){return feedback_sources.count(oi)>0;}))acquisition_checkpoints.insert(end-1);
      begin=end;
    }
    if(causal_risk)for(auto step:ranked_risks){
      if(acquisition_checkpoints.size()>=2)break;
      acquisition_checkpoints.insert(step);
    }
  }
  const int prefix_limit=std::min(maximum_prefix,requested_prefix+int(acquisition_checkpoints.size()));
  const std::size_t prefix_stride=std::max(note_domain?std::size_t(1):prefix_rules.at("minimumObjects").get<std::size_t>(),
    (order.size()+std::max(1,requested_prefix)-1)/std::max(1,requested_prefix));
  double prefix_seconds=0;
  std::vector<State> beam(1);std::size_t searched=0,prefix_calls=0,checkpoints=0,last_checkpoint=0;
  if(note_domain->skip_notes)beam=std::move(note_domain->prepared);
  else if(!note_domain->entries.empty()){
    beam.clear();
    for(const auto &entry:note_domain->entries){
      auto &state=beam.emplace_back(entry->state);
      state.replay_identity_class=0;
    }
  }
  for(auto &state:beam){
    state.entry_checkpoint=state.replay_checkpoint;
    state.index_thumb_order.reset();
  }
  if(note_domain)for(const auto &state:beam){
    for(auto trace=state.trace;trace;trace=trace->previous){
      work_cache.next_causal_id=std::max(work_cache.next_causal_id,trace->causal_id+1);
      work_cache.next_topology_id=std::max(work_cache.next_topology_id,trace->topology_id+1);
    }
  }
  if(!closed_tail_judgment.empty())for(auto &state:beam)state.prefix_tail_judged=false;
  bool prefix_ranking=false;
  std::size_t prefix_steps=0,prefix_reused_steps=0,prefix_without_reuse=0,aborted_checkpoints=0;
  std::size_t prefix_fallbacks=0;
  bool in_multi_region=false,retain_pools=false;
  std::set<std::pair<std::size_t,int>> continuation_diagnostics,release_diagnostics;
  std::size_t conservative_kept=0,exchange_kept=0,shared_kept=0,clock_variants_skipped=0,next_dye_history=1;
  for(const auto &state:beam)next_dye_history=std::max(next_dye_history,state.dye_history+1);
  const bool prefer_base=mode==1&&solve_tool_invocations().empty()&&
    std::none_of(necessity.certificates.begin(),necessity.certificates.end(),required_multifinger);
  auto uses_auxiliary=[](const State &state){
    return std::any_of(state.active.begin()+2,state.active.end(),[](const auto &slot){return slot.has_value();})||
      (state.trace&&std::any_of(state.trace->extra_counts.begin(),state.trace->extra_counts.end(),[](auto n){return n!=0;}));
  };
  auto prefer=[&](const State &a,const State &b){
    // Only history before every still-mutable contact and future down window
    // is settled. Tentative coverage must not eliminate a viable continuation.
    if(a.prefix_retained_judgments_missing!=b.prefix_retained_judgments_missing)
      return a.prefix_retained_judgments_missing<b.prefix_retained_judgments_missing;
    if(a.fixed_prefix_errors!=b.fixed_prefix_errors)return a.fixed_prefix_errors<b.fixed_prefix_errors;
    if(a.unresolved!=b.unresolved)return a.unresolved<b.unresolved;
    // The parent cohort's hand events remain a proposal-risk heuristic, not
    // a fresh legality claim about this child's mutable contacts.
    if(a.prefix_hand_events!=b.prefix_hand_events)return a.prefix_hand_events<b.prefix_hand_events;
    // Retain the last completed common-horizon replay as a proposal-risk
    // heuristic, like the hand history above. A known cold/dye-defective
    // ancestor must not evict a clean carrier merely on estimated cost.
    // Child edits remain provisional until the next fresh native replay.
    if(a.prefix_errors!=b.prefix_errors)return a.prefix_errors<b.prefix_errors;
    // The targeted judgment may still be nominally open at the shared
    // checkpoint. Keep an observed hit ahead of equally clean guesses.
    if(!closed_tail_judgment.empty()&&a.prefix_tail_judged!=b.prefix_tail_judged)
      return a.prefix_tail_judged;
    // Retain a two-index witness when ergonomic capacity adds no coverage.
    // Competing auxiliary routes can still survive and improve native replay.
    if(prefer_base&&uses_auxiliary(a)!=uses_auxiliary(b))return !uses_auxiliary(a);
    if(a.unsafe_lifts!=b.unsafe_lifts)return a.unsafe_lifts<b.unsafe_lifts;
    if(!motion_first&&a.acquisition_risk!=b.acquisition_risk)return a.acquisition_risk<b.acquisition_risk;
    if(in_multi_region){
      // Continuous travel outranks digit economy inside certified windows.
      auto motion=[](const State &v){return proposal_scalar_key(v.speed_excess);};
      if(motion(a)!=motion(b))return motion(a)<motion(b);
      auto index_thumb_order=[&](const State &v){
        if(v.index_thumb_order)return *v.index_thumb_order;
        double pose=0;
        for(int hand=0;hand<2;++hand)if(v.active[hand]&&v.active[hand+6]){
          const auto &i=*v.active[hand],&thumb=*v.active[hand+6];
          double lo=std::min(i.start,thumb.start),hi=std::max(i.end,thumb.end);
          // Include entry, source corners, separation and recovery. Endpoint
          // extension is only a proposal estimate; replay decides legality.
          ClockSamples times;
          for(double t:{lo,hi,i.start,i.end,thumb.start,thumb.end})times.push_back(t);
          for(const auto *c:{&i,&thumb})for(auto oi:c->objects)
            for(double t:s.objects[oi].target_times)if(t>lo&&t<hi)times.push_back(t);
          times.sort_unique(std::equal_to<double>{});
          auto penalty=[&](double t){auto p=at(s,i,std::clamp(t,i.start,i.end)),q=at(s,thumb,std::clamp(t,thumb.start,thumb.end));
            return std::max(0.,q[1]-p[1])*(1+std::abs(p[0]-q[0]));};
          for(std::size_t k=1;k<times.size();++k)pose+=(times[k]-times[k-1])*(penalty(times[k-1])+4*penalty((times[k-1]+times[k])/2)+penalty(times[k]))/6000.;
        }
        return *(v.index_thumb_order=proposal_scalar_key(pose));
      };
      const auto x=index_thumb_order(a),y=index_thumb_order(b);
      if(x!=y)return x<y;
    }
    if(motion_first&&a.acquisition_risk!=b.acquisition_risk)return a.acquisition_risk<b.acquisition_risk;
    const bool a_fast=proposal_scalar_key(a.speed_excess)>0,b_fast=proposal_scalar_key(b.speed_excess)>0;
    if(a_fast!=b_fast)return !a_fast;
    if(a.wrong_hand_touches!=b.wrong_hand_touches)return a.wrong_hand_touches<b.wrong_hand_touches;
    // Quantize only this proposal-ranking scalar at the existing numerical
    // guard. The emitted path and full continuous meter remain unchanged.
    const auto rank_work=[&](const State &v){
      const double posture=work_cache.rank_posture?.1*v.posture:0.;
      return std::tuple{proposal_scalar_key(v.speed_excess),proposal_scalar_key(v.cost+v.future_risk/1000+posture)};
    };
    const auto x=rank_work(a),y=rank_work(b);
    if(x!=y)return x<y;
    if(prefix_ranking&&a.prefix_errors!=b.prefix_errors)return a.prefix_errors<b.prefix_errors;
    return work_cache.rank_posture&&a.posture<b.posture;
  };
  auto missing_retained_judgments=[&](const auto &checkpoint,double closed_before){
    if(note_domain->retained_judgments.empty())return std::size_t(0);
    const auto ledger=checkpoint?std::optional<TimelineLedgerView>(replay_ledger(*checkpoint)):std::nullopt;
    return std::size_t(std::count_if(note_domain->retained_judgments.begin(),note_domain->retained_judgments.end(),
      [&](auto tick){return s.ticks[tick].end<closed_before-eps&&(!ledger||!ledger->completed[tick]);}));
  };
  struct BeamSignature {
    std::uint64_t value=0xcbf29ce484222325ULL;
    void add(std::uint64_t word){
      word^=word>>33;
      word*=0xff51afd7ed558ccdULL;
      value=(value^(word^(word>>33)))*0x100000001b3ULL;
    }
    std::uint64_t finish() const {
      auto key=value^(value>>33);
      key*=0xc4ceb9fe1a85ec53ULL;
      return key^(key>>33);
    }
  };
  auto signature=[&](const State &state,bool include_state=true,bool exact=false){
    BeamSignature key;
    auto field=[&](const auto &value){
      using Field=std::decay_t<decltype(value)>;
      static_assert(std::is_arithmetic<Field>::value&&sizeof(Field)<=sizeof(std::uint64_t));
      if constexpr(std::is_floating_point<Field>::value){
        std::uint64_t bits=0;
        std::memcpy(&bits,&value,sizeof(value));
        key.add(bits);
      }else key.add(static_cast<std::uint64_t>(value));
    };
    auto sequence=[&](const auto &values){
      field(values.size());
      for(const auto &value:values)field(value);
    };
    auto point=[&](const Point &value){for(double axis:value)field(axis);};
    if(exact&&!state_aware)field(reinterpret_cast<std::uintptr_t>(state.trace.get()));
    for(const auto &active:state.active){
      field(bool(active));
      if(!active)continue;
      const auto &contact=*active;
      field(contact.stationary);
      sequence(contact.objects);
      field(contact.press.value_or(std::numeric_limits<std::size_t>::max()));
      if(contact.stationary||contact.press)point(contact.point);
      point(contact.offset);
      field(contact.frozen_route?work_cache.geometry(contact).id:std::size_t(0));
      if((state_aware&&include_state)||exact){
        field(contact.start);field(contact.end);field(contact.entry_return);
        sequence(contact.ticks);
        if(exact){field(contact.macro);field(contact.frozen_at);field(contact.frozen_through);}
      }
    }
    if((state_aware&&include_state)||exact){
      field(state.trace?state.trace->causal_id:std::size_t(0));
      sequence(state.last_press);sequence(state.nominal_press);sequence(state.covered_press);
      field(state.started_hold_times.size());
      for(const auto &[object,clock]:state.started_hold_times){field(object);field(clock);}
      sequence(state.missing);
      field(state.hold_tails.size());
      for(const auto &tail:state.hold_tails){field(tail.hold);field(tail.earliest);field(tail.end);sequence(tail.ticks);}
      field(state.replay_identity_class);
      if(exact)field(reinterpret_cast<std::uintptr_t>(state.replay_checkpoint.get()));
    }
    return key.finish();
  };
  auto allocation_signature=[](const State &state){
    BeamSignature key;
    for(const auto &slot:state.active){
      key.add(slot?slot->objects.size():0);
      if(slot)for(auto object:slot->objects)key.add(object);
      key.add(slot&&slot->press?*slot->press+1:0);
    }
    return key.finish();
  };
  auto topology_signature=[&](const State &state){
    BeamSignature key;
    auto field=[&](std::size_t n){key.add(n);};
    auto sequence=[&](const auto &values){field(values.size());for(auto n:values)field(n);};
    field(state.trace?state.trace->topology_id:0);
    field(state.dye_history);
    if(!state.hidden_holds.empty()){
      std::size_t pending=0;
      for(const auto &h:state.hidden_holds)if(!h.verified)++pending;
      if(pending>0){
        field(pending);
        for(const auto &h:state.hidden_holds)if(!h.verified)field(h.hold);
      }
    }
    if(!state.hold_tails.empty()){
      field(state.hold_tails.size());
      for(const auto &tail:state.hold_tails)field(tail.hold);
    }
    sequence(state.missing);
    sequence(state.covered_press);
    field(state.started_hold_times.size());
    for(const auto &entry:state.started_hold_times)field(entry.first);
    std::array<const Contact*,finger_count> active;
    std::size_t count=0;
    for(const auto &c:state.active)if(c){
      auto i=count++;
      while(i>0&&c->start<active[i-1]->start){active[i]=active[i-1];--i;}
      active[i]=&*c;
    }
    for(std::size_t i=0;i<count;++i){
      const auto &c=*active[i];
      field(i>0&&std::abs(c.start-active[i-1]->start)<=eps);
      field(c.owner);
      field(c.stationary);
      field(c.press?*c.press+1:0);
      for(auto phase:work_cache.episode_phase(c))field(phase);
      sequence(c.objects);
      sequence(c.ticks);
    }
    return key.finish();
  };
  // Apply the same source, quota and span contract to fresh downs and every
  // carry/continuation, including continuous contacts with no new down.
  // The Oracle already permits an uninterrupted ergonomic thumb carrier's
  // same-color successor closure. Offer that SAME existing episode here;
  // these proposal limits do not modify the authoritative finger grants.
  std::map<std::size_t,std::map<std::size_t,std::size_t>> carrier_closure;
  std::vector<double> carrier_root_expiry(s.objects.size(),-std::numeric_limits<double>::infinity());
  std::vector<double> necessary_source_end(s.objects.size(),-std::numeric_limits<double>::infinity());
  std::vector<bool> sustained_ergonomic_source(s.objects.size(),false);
  std::map<std::size_t,std::vector<Interval>> concurrent_hold_windows;
  auto middle_allowed_at=[&](std::size_t oi,int finger,double lo,double hi){
    if((finger!=2&&finger!=3)||!necessity.shared_middle_hold_sources.count(oi))return false;
    auto mw=necessity.shared_middle_hold_windows.find(oi);
    if(mw==necessity.shared_middle_hold_windows.end())return false;
    for(const auto &w:mw->second)if(lo>=w[0]-eps&&hi<=w[1]+eps)return true;
    return false;
  };
  auto continuous_segments_for=[&](std::size_t oi,int finger){
    std::vector<Interval> out;
    for(const auto &span:preparation.continuous_quotas.at(oi)){
      if(span.thumb_only&&finger!=6&&finger!=7&&!middle_allowed_at(oi,finger,span.begin,span.end))continue;
      out.push_back({span.begin,span.end});
    }
    std::sort(out.begin(),out.end(),[](const auto &a,const auto &b){return a[0]<b[0];});
    std::vector<Interval> merged;
    for(const auto &iv:out){
      if(!merged.empty()&&iv[0]<=merged.back()[1]+2*eps)merged.back()[1]=std::max(merged.back()[1],iv[1]);
      else merged.push_back(iv);
    }
    return merged;
  };
  auto continuous_limit_at=[&](std::size_t oi,int finger,double clock,std::size_t fallback){
    const auto &quotas=preparation.continuous_quotas.at(oi);
    if(quotas.empty())return fallback;
    std::size_t limit=0;
    for(const auto &span:quotas){
      if(clock<span.begin||clock>span.end)continue;
      if(span.thumb_only&&finger!=6&&finger!=7&&!middle_allowed_at(oi,finger,clock,clock))continue;
      limit=std::max(limit,span.limit);
    }
    return limit;
  };
  for(const auto &proof:necessity.certificates){
    const auto basis=proof.value("basis",std::string());
    const auto kind=proof.value("kind",std::string());
    const double lo=proof.value("startMs",0.),hi=proof.value("endMs",0.);
    if(basis=="necessary"){
      for(const auto &id:proof.value("sources",json::array()))
        if(auto it=source_lookup.find(id.get<std::string>());it!=source_lookup.end())
          necessary_source_end[it->second]=std::max(necessary_source_end[it->second],hi);
      for(const auto &id:proof.value("continuousSources",json::array()))
        if(auto it=source_lookup.find(id.get<std::string>());it!=source_lookup.end())
          necessary_source_end[it->second]=std::max(necessary_source_end[it->second],hi);
    }else if(basis=="ergonomic"){
      if(kind=="ergonomic-sustained-overlap"){
        for(const auto &id:proof.value("continuousSources",json::array()))
          if(auto it=source_lookup.find(id.get<std::string>());it!=source_lookup.end())
            sustained_ergonomic_source[it->second]=true;
      }else if(kind=="ergonomic-concurrent-occupancy"){
        for(const auto &id:proof.value("holdActivationSources",json::array()))
          if(auto it=source_lookup.find(id.get<std::string>());it!=source_lookup.end())
            concurrent_hold_windows[it->second].push_back({lo,hi});
      }
    }
  }
  for(const auto &proof:necessity.certificates)if(proof.value("basis",std::string())=="ergonomic")
    for(const auto &root:proof.value("continuousSources",json::array())){
      auto found=source_lookup.find(root.get<std::string>());if(found==source_lookup.end())continue;
      const auto ri=found->second;if(s.objects[ri].kind!="arc")continue;
      carrier_root_expiry[ri]=s.objects[ri].end;
      for(auto ti:s.objects[ri].ticks)for(auto w:s.windows(s.ticks[ti]))carrier_root_expiry[ri]=std::max(carrier_root_expiry[ri],w[1]);
      std::vector<std::size_t> pending{ri};std::set<std::size_t> seen;
      for(std::size_t i=0;i<pending.size();++i){const auto oi=pending[i];if(!seen.insert(oi).second)continue;
        const auto &o=s.objects[oi];if(o.kind!="arc"||o.arc.color!=s.objects[ri].arc.color)continue;
        carrier_closure[ri][oi]=std::max(carrier_closure[ri][oi],proof.at("extraBeyondTwo").get<std::size_t>());
        for(auto next:o.successors)pending.push_back(next);
      }
    }
  auto source_quota=[&](const Contact &contact,std::size_t oi)->std::optional<std::size_t>{
    auto direct=necessity.extra_limit.find(oi);if(direct!=necessity.extra_limit.end())return direct->second;
    if(contact.owner!=6&&contact.owner!=7)return std::nullopt;
    if(contact.press){
      auto found=necessity.ground_arc_carry_limits.find({*contact.press,oi});
      if(found!=necessity.ground_arc_carry_limits.end())return found->second;
    }
    std::optional<std::size_t> result;
    for(auto root:contact.objects){
      // Historical references survive split/restarted Hold episodes. A new
      // physical down after every native support window of the root cannot
      // inherit that root's uninterrupted carrier entitlement.
      if(contact.start>carrier_root_expiry[root]+eps)continue;
      auto closure=carrier_closure.find(root);if(closure==carrier_closure.end())continue;
      auto successor=closure->second.find(oi);if(successor!=closure->second.end())result=std::max(result.value_or(0),successor->second);
    }return result;
  };
  auto ground_carry_end=[&](const Contact &contact)->std::optional<double>{
    if((contact.owner!=6&&contact.owner!=7)||!contact.press)return {};
    for(const auto oi:contact.objects)
      if(necessity.ground_arc_carry_limits.count({*contact.press,oi}))return s.objects[oi].end;
    return {};
  };
  auto down_limit_at=[&](std::size_t oi,int finger,double clock,std::size_t fallback){
    std::optional<std::size_t> local,registered;
    for(const auto &span:preparation.down_quotas.at(oi)){
      if(span.thumb_only&&finger!=6&&finger!=7)continue;
      registered=std::max(registered.value_or(0),span.limit);
      if(clock>=span.begin-eps&&clock<=span.end+eps)local=std::max(local.value_or(0),span.limit);
    }
    return std::min(fallback,local.value_or(registered.value_or(fallback)));
  };
  auto ring_window=[&](std::size_t oi,int finger,double begin,double end){
    const auto &windows=preparation.ring_windows[oi][finger%2];
    return std::any_of(windows.begin(),windows.end(),[&](const auto &w){return w[0]<=end+eps&&w[1]>=begin-eps;});
  };
  auto scoped_contact=[&](const State &state,const Contact &c){
    if(mode!=1)return true;
    if(c.owner/2==2&&!std::any_of(c.objects.begin(),c.objects.end(),[&](auto oi){
      return ring_window(oi,c.owner,c.start,c.press&&*c.press==oi?c.start:c.end);
    }))return false;
    double quota_begin=c.start;
    if(c.owner<2){
      // Extending the same base episode changes occupancy only after its
      // previous up. Reapplying a single minimum quota to its whole history
      // merges unrelated three/four-control intervals and rejects legal
      // continuations. Actual past consumption is still checked by replay.
      if(state.active[c.owner]&&c.start==state.active[c.owner]->start&&c.end>=state.active[c.owner]->end)
        quota_begin=state.active[c.owner]->end;
      bool auxiliary=state.trace&&state.trace->latest_auxiliary_up>quota_begin+eps;
      for(std::size_t f=2;f<finger_count&&!auxiliary;++f){
        const auto &peer=state.active[f];
        auxiliary=peer&&std::min(c.end,peer->end)>std::max(quota_begin,peer->start)+eps;
      }
      if(!auxiliary)return true;
    }
    auto live_duty=[&](const Contact &contact,std::size_t oi,double begin,double end){
      if(contact.press&&*contact.press==oi&&contact.start>=begin-eps&&contact.start<=end+eps)return true;
      const auto &o=s.objects[oi];if(o.time<=end+eps&&o.end>=begin-eps)return true;
      for(auto ti:contact.ticks)if(s.ticks[ti].object==oi)for(auto w:s.windows(s.ticks[ti]))if(w[0]<=end+eps&&w[1]>=begin-eps)return true;
      return false;
    };
    // Split/continued episodes retain historical Source references. Only
    // duties that can occur in this actual span constrain its proposal quota;
    // the unchanged fresh finger policy remains the admission authority.
    std::optional<std::size_t> quota;
    if(c.owner>=2){quota=finger_count;for(auto oi:c.objects){
      if(!live_duty(c,oi,c.start,c.end))continue;
      auto allowed=source_quota(c,oi);if(!allowed)return false;
      bool middle_allowed=false;
      if((c.owner==2||c.owner==3)&&necessity.shared_middle_hold_sources.count(oi)){
        if(auto mw=necessity.shared_middle_hold_windows.find(oi);mw!=necessity.shared_middle_hold_windows.end()){
          for(const auto &w:mw->second)if(c.start>=w[0]-eps&&c.end<=w[1]+eps){middle_allowed=true;break;}
        }
      }
      if(c.owner!=6&&c.owner!=7&&!middle_allowed&&necessity.thumb_only_extra_sources.count(oi)&&!necessity.necessary_extra_sources.count(oi))return false;
      if(!replay_quota&&s.objects[oi].kind=="hold"){
        if(!necessity.necessary_extra_sources.count(oi)&&!sustained_ergonomic_source[oi]){
          if(auto cw=concurrent_hold_windows.find(oi);cw!=concurrent_hold_windows.end()){
            bool in_window=false;
            for(const auto &w:cw->second)if(c.start>=w[0]-5.-eps&&c.end<=w[1]+5.+eps){in_window=true;break;}
            if(!in_window)return false;
          }
        }
        if(c.owner!=6&&c.owner!=7&&!middle_allowed&&necessity.necessary_extra_sources.count(oi)&&
           std::isfinite(necessary_source_end[oi])&&c.end>necessary_source_end[oi]+12.+eps)return false;
      }
      if(!replay_quota&&!c.press&&preparation.tool_fingers[oi]<0&&!preparation.continuous_quotas.at(oi).empty()){
        if(continuous_limit_at(oi,c.owner,c.start+eps,0)<1)return false;
      }
      quota=std::min(*quota,*allowed);
    }}
    if(!replay_quota&&(c.owner>=2||state.trace||std::any_of(state.active.begin()+2,state.active.end(),[](const auto &p){return bool(p);}))){
      auto active_beyond_base_at=[&](double t){
        std::array<bool,finger_count> on{};
        if(c.owner>=0)on[c.owner]=true;
        for(int fi=0;fi<int(finger_count);++fi)if(fi!=c.owner&&state.active[fi]){
          const auto &p=*state.active[fi];
          if(t>=p.start-eps&&t<=p.end+eps)on[fi]=true;
        }
        for(auto tr=state.trace;tr&&tr->max_end>=t-eps;tr=tr->previous){
          const auto &p=tr->contact;
          if(p.owner>=0&&t>=p.start-eps&&t<=p.end+eps)on[p.owner]=true;
        }
        return contacts_beyond_base(std::size_t(std::count(on.begin(),on.end(),true)));
      };
      auto check_continuous_quotas=[&](const Contact &ct,double t0,double t1){
        if(ct.owner<2)return true;
        std::vector<double> cuts{t0,t1};
        std::vector<PnrContext::DownQuota> selected;
        auto add_q=[&](const PnrContext::DownQuota &q){
          if(q.end<ct.start-eps||q.begin>ct.end+eps)return;
          if(q.thumb_only&&ct.owner!=6&&ct.owner!=7&&!middle_allowed_at(ct.objects.front(),ct.owner,std::max(ct.start,q.begin),std::min(ct.end,q.end)))return;
          selected.push_back(q);
          for(double x:{q.begin,q.end})if(x>t0&&x<t1)cuts.push_back(x);
        };
        bool has_quotas=false;
        if(ct.press&&!preparation.down_quotas.at(*ct.press).empty()){
          has_quotas=true;
          for(const auto &q:preparation.down_quotas.at(*ct.press))add_q(q);
        }
        for(auto obj:ct.objects){
          if(preparation.tool_fingers[obj]>=0||preparation.continuous_quotas.at(obj).empty())continue;
          has_quotas=true;
          for(const auto &q:preparation.continuous_quotas.at(obj))add_q(q);
        }
        if(!has_quotas)return true;
        if(ct.press&&discrete(s.objects[*ct.press])&&ct.objects.size()>1&&
           preparation.tool_fingers[*ct.press]<0&&!necessity.necessary_extra_sources.count(*ct.press)&&
           !ground_carry_end(ct)&&!preparation.down_quotas.at(*ct.press).empty()){
          std::sort(cuts.begin(),cuts.end());
          for(std::size_t k=1;k<cuts.size();++k){
            if(cuts[k]-cuts[k-1]<=2*eps)continue;
            const double mid=(cuts[k-1]+cuts[k])/2;
            const bool gap_covered=std::any_of(selected.begin(),selected.end(),[&](const auto &q){
              return mid>=q.begin-margin_ms()-eps&&mid<=q.end+margin_ms()+eps;
            });
            if(!gap_covered)return false;
          }
        }
        std::size_t common_limit=0;
        for(const auto &q:selected)if(ct.start>=q.begin-eps&&ct.start<=q.end+eps)common_limit=std::max(common_limit,q.limit);
        if(common_limit==0)return false;
        std::sort(cuts.begin(),cuts.end());
        for(std::size_t k=1;k<cuts.size();++k){
          if(cuts[k]-cuts[k-1]<=2*eps)continue;
          const double mid=(cuts[k-1]+cuts[k])/2;
          std::size_t lim=0;
          for(const auto &q:selected)if(mid>=q.begin-eps&&mid<=q.end+eps)lim=std::max(lim,q.limit);
          if(lim==0)lim=common_limit;
          if(active_beyond_base_at(mid)>lim)return false;
        }
        return true;
      };
      if(c.owner>=2&&!check_continuous_quotas(c,c.start,c.end))return false;
      for(int fi=2;fi<int(finger_count);++fi)if(fi!=c.owner&&state.active[fi]){
        const auto &p=*state.active[fi];
        const double lo=std::max(c.start,p.start),hi=std::min(c.end,p.end);
        if(hi>lo+2*eps&&!check_continuous_quotas(p,lo,hi))return false;
      }
      for(auto tr=state.trace;tr&&tr->max_end>c.start;tr=tr->previous){
        const auto &p=tr->contact;
        if(p.owner<2||p.owner==c.owner)continue;
        const double lo=std::max(c.start,p.start),hi=std::min(c.end,p.end);
        if(hi>lo+2*eps&&!check_continuous_quotas(p,lo,hi))return false;
      }
    }
    std::vector<ContactQuotaSpan> spans{{quota_begin,c.end,c.owner,quota}};
    std::vector<const Contact*> span_contacts{&c};
    auto add=[&](const Contact &other){
      if(other.owner==c.owner)return;
      double lo=std::max(quota_begin,other.start),hi=std::min(c.end,other.end);
      if(hi<=lo+eps)return;
      std::optional<std::size_t> limit;
      if(other.owner>=2){limit=finger_count;bool any=false;for(auto oi:other.objects){
        if(!live_duty(other,oi,lo,hi))continue;any=true;
        limit=std::min(*limit,source_quota(other,oi).value_or(0));}
        if(!any)for(auto oi:other.objects)limit=std::min(*limit,source_quota(other,oi).value_or(0));
      }
      spans.push_back({lo,hi,other.owner,limit});
      span_contacts.push_back(&other);
    };
    for(const auto &active:state.active)if(active)add(*active);
    for(auto trace=state.trace;trace&&trace->max_end>quota_begin;trace=trace->previous)add(trace->contact);
    // A discrete-only episode cannot borrow the quota of a different
    // interval that happens to register the same Source.
    std::vector<ContactQuotaSpan> timed_spans;
    std::vector<const Contact *> timed_contacts;
    for(std::size_t i=0;i<spans.size();++i){
      const auto &span=spans[i];
      const auto *contact=span_contacts[i];
      if(!span.additional_limit||!contact->press||contact->objects.size()!=1||
         preparation.down_quotas.at(*contact->press).empty()){
        timed_spans.push_back(span);timed_contacts.push_back(contact);continue;
      }
      std::vector<double> cuts{span.begin,span.end};
      for(const auto &certificate:preparation.down_quotas.at(*contact->press))
        for(const double edge:{certificate.begin,certificate.end})
          if(edge>span.begin&&edge<span.end)cuts.push_back(edge);
      std::sort(cuts.begin(),cuts.end());cuts.erase(std::unique(cuts.begin(),cuts.end()),cuts.end());
      for(std::size_t part=1;part<cuts.size();++part){
        const double lo=cuts[part-1],hi=cuts[part];
        timed_spans.push_back({lo,hi,span.finger,down_limit_at(*contact->press,span.finger,(lo+hi)/2,*span.additional_limit)});
        timed_contacts.push_back(contact);
      }
    }
    spans=std::move(timed_spans);span_contacts=std::move(timed_contacts);
    const auto invoked=[&](const Contact &contact){
      return std::any_of(contact.objects.begin(),contact.objects.end(),[&](auto oi){
        return preparation.tool_fingers[oi]==contact.owner;
      });
    };
    if(!preparation.tool_arcs.empty()&&std::any_of(span_contacts.begin(),span_contacts.end(),[&](const auto *contact){
      return contact->owner>=2&&invoked(*contact);
    })){
      std::vector<ContactQuotaSpan> combined;
      for(std::size_t i=0;i<spans.size();++i){const auto &span=spans[i];const auto &contact=*span_contacts[i];
        if(!span.additional_limit||!invoked(contact)){combined.push_back(span);continue;}
        struct Override{double a,b;std::size_t limit;};std::vector<Override> overrides;
        std::vector<double> cuts{span.begin,span.end};
        for(const auto &proof:necessity.certificates){
          const auto limit=proof.at("extraBeyondTwo").get<std::size_t>();
          if(limit<=*span.additional_limit||proof.value("requiresExplicitInvocation",false))continue;
          const double a=std::max(span.begin,proof.at("startMs").get<double>()-margin_ms()-4),
                       b=std::min(span.end,proof.at("endMs").get<double>()+margin_ms()+4);
          if(a>=b)continue;
          for(std::size_t j=0;j<spans.size();++j){const auto &peer=*span_contacts[j];
            if(peer.owner<2||peer.owner==contact.owner)continue;
            bool witness=false;for(auto oi:peer.objects)
              witness|=std::find(proof.at("sources").begin(),proof.at("sources").end(),json(s.objects[oi].id))!=proof.at("sources").end();
            const double lo=std::max(a,spans[j].begin),hi=std::min(b,spans[j].end);
            if(witness&&lo<hi){overrides.push_back({lo,hi,limit});cuts.push_back(lo);cuts.push_back(hi);}
          }
        }
        std::sort(cuts.begin(),cuts.end());cuts.erase(std::unique(cuts.begin(),cuts.end()),cuts.end());
        for(std::size_t k=1;k<cuts.size();++k){auto limit=*span.additional_limit;const double t=(cuts[k-1]+cuts[k])/2;
          for(const auto &v:overrides)if(v.a<=t&&t<v.b)limit=std::max(limit,v.limit);
          combined.push_back({cuts[k-1],cuts[k],span.finger,limit});
        }
      }
      return contact_quota_allows(combined);
    }
    return contact_quota_allows(spans);
  };
  std::vector<std::array<double,2>> down_color_risk(s.objects.size());
  if(reserve_future)for(auto oi:order){const auto &o=s.objects[oi];if(!discrete(o))continue;
    for(int f=0;f<2;++f)for(auto ai:s.arc_objects){const auto &arc=s.objects[ai];
      if(arc.auxiliary||schedule_hand_allowed(s,arc,owners[f],o.time)||!s.present(arc,o.time))continue;
      bool all_colored=true;for(auto p:placements[oi][f])if(!s.accepts(arc,p,o.time))all_colored=false;
      if(all_colored)down_color_risk[oi][f]+=margin_ms();
    }
  }
  std::vector<std::size_t> future_duties;
  std::size_t reservation_evaluations=0;
  auto reservation_risk=[&](const State &state){
    double risk=0;
    for(auto oi:future_duties){const auto &o=s.objects[oi];
      if(discrete(o)&&state.covered(oi))continue;
      double deadline=o.time+judgment_parameter("bigPureMs")-margin_ms();
      if(!discrete(o)){auto windows=s.windows(s.ticks[o.ticks.front()]);if(windows.empty())continue;deadline=windows.back()[1]-margin_ms();}
      double best=std::numeric_limits<double>::infinity();
      for(int f:work_cache.fingers){if(f>=2||!schedule_hand_allowed(s,o,owners[f],o.time))continue;
        double ready=-1e9;Point point=o.point;
        if(state.finalized[f]){ready=state.finalized[f]->end;point=state.finalized[f]->point;}
        if(state.active[f]){const auto &c=*state.active[f];
          if(std::find(c.objects.begin(),c.objects.end(),oi)!=c.objects.end()){best=0;continue;}
          // Last outstanding nominal responsibility supplies a conservative
          // reservation clock. It ranks proposals; it never proves no solution.
          ready=c.start+(c.press?8.:0.);
          for(auto ti:c.ticks)if(s.ticks[ti].time<=o.time-margin_ms())ready=std::max(ready,s.ticks[ti].time+margin_ms());
          point=at(s,c,std::min(c.end,ready));
        }
        double late=std::max(0.,ready+1000*distance(point,o.point)/route_peak_speed_trigger()-deadline);
        if(discrete(o))late+=down_color_risk[oi][f];
        best=std::min(best,late);
      }
      if(std::isfinite(best))risk+=best;
    }
    ++reservation_evaluations;return risk;
  };
  auto rank_pool=[&](std::vector<State> &pool,std::size_t limit){
    for(auto &state:pool)state.future_risk=0;
    std::stable_sort(pool.begin(),pool.end(),prefer);
    if(reserve_future&&!future_duties.empty()){
      auto count=std::min(pool.size(),std::max<std::size_t>(limit,4*width));
      for(std::size_t i=0;i<count;++i)pool[i].future_risk=reservation_risk(pool[i]);
      std::stable_sort(pool.begin(),pool.begin()+count,prefer);
    }
  };
  constexpr std::size_t maximum_variants=2;
  bool retain_feedback_pair=false;
  bool tail_checkpoint_completed=false;
  std::size_t deferred_ups=0;
  std::size_t tail_replayed_hits=0;
  auto separate_feedback_downs=[&](const State &state){
    for(auto oi:feedback_sources){
      const auto &arc=s.objects[oi];
      const auto &other=s.objects[oi==*feedback_sources.begin()?*feedback_sources.rbegin():*feedback_sources.begin()];
      bool separate=false;
      for(const auto &contact:state.active)if(contact){
        const auto &c=*contact;
        if(c.start<arc.time||!arc_hand_allowed(arc,owners[c.owner])||
           std::find(c.objects.begin(),c.objects.end(),oi)==c.objects.end())continue;
        const auto point=at(s,c,c.start);
        if(s.accepts(arc,point,c.start)&&(!s.present(other,c.start)||!s.accepts(other,point,c.start))){
          separate=true;
          break;
        }
      }
      if(!separate)return false;
    }
    return true;
  };
  auto prune=[&](std::vector<State> next,std::size_t limit){
    PnrFinalization completion(note_domain!=nullptr);
    std::vector<State> stable;
    if(retain_pools){
      std::vector<State> exchange;
      exchange.reserve(next.size());
      for(auto &state:next){
        if(state.pool==BeamPool::Shared)stable.push_back(state);
        if(state.pool==BeamPool::Conservative)stable.push_back(std::move(state));
        else exchange.push_back(std::move(state));
      }
      next=std::move(exchange);
    }
    rank_pool(next,limit);
    std::unordered_set<std::uint64_t> routes,states;
    routes.reserve(std::min(next.size(),limit));
    states.reserve(std::min(next.size(),limit));
    std::vector<State> diverse;
    std::vector<bool> used(next.size());
    std::unordered_map<std::uint64_t,std::size_t> variants;
    auto admit=[&](State &state,BeamPool pool){
      if(retain_pools){
        auto &count=variants[topology_signature(state)];
        if(count>=maximum_variants){++clock_variants_skipped;return false;}
        ++count;
        state.pool=pool;
        if(pool==BeamPool::Conservative)++conservative_kept;
        else ++exchange_kept;
      }
      diverse.push_back(std::move(state));
      return true;
    };
    if(!next.empty()){
      auto take=[&](std::size_t i){
        if(used[i])return;
        used[i]=true;
        admit(next[i],BeamPool::Exchange);
      };
      const auto &best=next.front();
      const auto best_prefix=best.prefix_hand_events,best_fixed=best.fixed_prefix_errors;
      const auto best_errors=best.prefix_errors;
      const auto best_touches=best.wrong_hand_touches;
      const int minimum_unresolved=best.unresolved;
      if(tail_checkpoint_completed&&limit>1){
        // Preserve one actual tail hit while later downs are still being
        // expanded. The ordinary beam and final native comparison remain
        // available if that history cannot complete its other duties.
        for(std::size_t i=0;i<next.size();++i){
          const auto &candidate=next[i];
          if(!candidate.prefix_tail_judged||candidate.fixed_prefix_errors!=best_fixed)continue;
          states.insert(signature(candidate));
          routes.insert(in_multi_region?allocation_signature(candidate):signature(candidate,false));
          take(i);
          break;
        }
      }
      // Reserve half the finite beam for ordinary-macro histories. A single
      // survivor loses all ordinary hand/clock alternatives after the first
      // cheap composite Dwell. Both shapes still share one native timeline.
      const auto ordinary_limit=std::max<std::size_t>(1,limit/2);
      for(std::size_t i=0;i<next.size()&&diverse.size()<ordinary_limit;++i)if(!used[i]&&!next[i].used_dwell&&next[i].fixed_prefix_errors==best_fixed&&next[i].unresolved==minimum_unresolved){
        auto key=signature(next[i]);if(!states.insert(key).second)continue;
        routes.insert(allocation_signature(next[i]));take(i);
      }
      if(mode==1&&diverse.size()<limit){
        auto layer_key=[&](const State &st){
          unsigned key=0;
          for(const auto &c:st.active)
            key=3*key+(!c?0:(duty_layers(s,*c)&2u)?1:2);
          return key;
        };
        std::unordered_set<unsigned> layers;
        for(const auto &kept:diverse)layers.insert(layer_key(kept));
        const std::size_t layer_cap=std::min(limit,diverse.size()+std::max<std::size_t>(2,limit/3));
        for(std::size_t i=0;i<next.size()&&diverse.size()<layer_cap;++i){
          if(used[i])continue;
          if(next[i].fixed_prefix_errors!=best_fixed||next[i].unresolved!=minimum_unresolved)continue;
          if(layers.insert(layer_key(next[i])).second){
            states.insert(signature(next[i]));
            routes.insert(allocation_signature(next[i]));
            take(i);
          }
        }
      }
      // A same-contact carry can outrank both fresh downs until the next
      // connected Arc is expanded. Reserve existing retry slots for distinct
      // entry geometry while native scores are tied. Replay still decides.
      if(retain_feedback_pair&&limit>=4){
        std::size_t reserved=0;
        for(std::size_t i=0;i<next.size()&&reserved<limit/4&&diverse.size()<limit;++i){
          const auto &candidate=next[i];
          if(used[i]||candidate.fixed_prefix_errors!=best_fixed||candidate.unresolved!=minimum_unresolved||
             candidate.prefix_errors!=best_errors||candidate.prefix_hand_events!=best_prefix||
             !separate_feedback_downs(candidate))continue;
          if(!states.insert(signature(candidate)).second)continue;
          routes.insert(in_multi_region?allocation_signature(candidate):signature(candidate,false));
          take(i);
          ++reserved;
        }
      }
      if(closed_tail_source<s.objects.size()&&!tail_checkpoint_completed&&diverse.size()<limit){
        const auto &arc=s.objects[closed_tail_source];
        auto reaches_clearance=[&](const auto &active){
          return active&&active->start<=closed_tail_clock&&active->end>closed_tail_clock&&
            arc_hand_allowed(arc,owners[active->owner])&&
            std::find(active->objects.begin(),active->objects.end(),closed_tail_source)!=active->objects.end()&&
            s.accepts(arc,at(s,*active,closed_tail_clock),closed_tail_clock);
        };
        if(std::none_of(diverse.begin(),diverse.end(),[&](const auto &candidate){
          return std::any_of(candidate.active.begin(),candidate.active.end(),reaches_clearance);
        }))for(std::size_t i=0;i<next.size()&&diverse.size()<limit;++i){
          const auto &candidate=next[i];
          if(used[i]||candidate.fixed_prefix_errors!=best_fixed||candidate.unresolved!=minimum_unresolved||
             candidate.prefix_errors!=best_errors||candidate.prefix_hand_events!=best_prefix||
             !std::any_of(candidate.active.begin(),candidate.active.end(),reaches_clearance))continue;
          if(!states.insert(signature(candidate)).second)continue;
          const auto size=diverse.size();
          take(i);
          if(diverse.size()>size)break;
        }
      }
      for(std::size_t i=0;i<next.size()&&diverse.size()<limit;++i){
        if(used[i]||next[i].fixed_prefix_errors!=best_fixed||next[i].unresolved!=minimum_unresolved)continue;
        if(!in_multi_region&&(next[i].prefix_hand_events!=best_prefix||next[i].wrong_hand_touches!=best_touches))break;
        if(routes.insert(in_multi_region?allocation_signature(next[i]):signature(next[i],false)).second){
          states.insert(signature(next[i]));
          take(i);
        }
      }
      if(state_aware)for(std::size_t i=0;i<next.size()&&diverse.size()<limit;++i)
        if(!used[i]&&states.insert(signature(next[i])).second)take(i);
      for(std::size_t i=0;i<next.size()&&diverse.size()<limit;++i)take(i);
    }
    if(!stable.empty()){
      const auto stable_limit=std::max<std::size_t>(1,limit/4);
      rank_pool(stable,stable_limit);
      auto stability=[&](const State &v){
        auto exchanges=v.trace?v.trace->duty_exchanges:0;
        auto extras=v.trace?v.trace->extra_counts:std::array<int,3>{};
        for(const auto &c:v.active)if(c){
          exchanges+=duty_exchanges(s,*c);
          if(c->owner>=2)++extras[c->owner/2==2?0:c->owner/2==1?1:2];
        }
        return std::tuple{v.fixed_prefix_errors,v.unresolved,v.prefix_hand_events,
                          v.wrong_hand_touches,v.acquisition_risk,
                          work_cache.rank_posture?v.prefix_retained_judgments_missing:0,
                          work_cache.rank_posture?v.prefix_errors:0,
                          work_cache.rank_posture?proposal_scalar_key(v.speed_excess):0.,
                          proposal_scalar_key(v.posture),extras,exchanges,v.unsafe_lifts};
      };
      std::vector<decltype(stability(stable.front()))> ranks;
      ranks.reserve(stable.size());
      for(const auto &state:stable)ranks.push_back(stability(state));
      std::vector<std::size_t> order(stable.size());
      std::iota(order.begin(),order.end(),0);
      std::stable_sort(order.begin(),order.end(),[&](auto a,auto b){return ranks[a]<ranks[b];});
      const auto exchange_size=diverse.size();
      const auto max_size=limit+stable_limit;
      for(auto i:order){
        if(diverse.size()>=max_size)break;
        admit(stable[i],BeamPool::Conservative);
      }
      if(diverse.size()==exchange_size){
        // At a forced prefix both pools can want the same topology. Reuse
        // its existing state as a parent for both pools at the next Source.
        // This consumes neither another slot nor another clock variant.
        const auto preferred=topology_signature(stable[order.front()]);
        auto it=std::find_if(diverse.begin(),diverse.end(),[&](const auto &state){
          return topology_signature(state)==preferred;
        });
        if(it!=diverse.end()){it->pool=BeamPool::Shared;++shared_kept;}
      }
    }
    return diverse;
  };
  const auto detected_hold_covers=detect_arc_hold_covers(s);
  std::size_t hidden_holds_detected=0,hidden_holds_verified=0;
  for(auto oi:order)if(detected_hold_covers.count(oi))++hidden_holds_detected;
  auto verify_hidden_holds=[&](State &state,double horizon,bool final_pass){
    for(auto &hidden:state.hidden_holds){
      if(hidden.verified)continue;
      while(hidden.next_tick<hidden.hidden_ticks.size()){
        const auto ti=hidden.hidden_ticks[hidden.next_tick];
        const auto &tick=s.ticks[ti];
        if(!final_pass&&tick.end>=horizon)break;
        const auto &hold_obj=s.objects[hidden.hold];
        const auto act=state.started_hold_times.find(hidden.hold);
        bool activated=act!=state.started_hold_times.end()&&act->second<=tick.end+eps;
        if(!activated)for(const auto &c:state.active)
          if(c&&c->start<=tick.end+eps&&s.accepts(hold_obj,at(s,*c,c->start),c->start)){activated=true;break;}
        bool covered=false;
        if(activated){
          for(const auto &c:state.active)
            if(c&&c->end>=tick.time-eps&&c->start<=tick.end+eps&&hit(s,*c,ti)){covered=true;break;}
          for(auto t=state.trace;!covered&&t&&t->max_end>=tick.time-eps;t=t->previous)
            if(t->contact.end>=tick.time-eps&&t->contact.start<=tick.end+eps&&hit(s,t->contact,ti)){covered=true;break;}
        }
        if(!covered){
          hidden.failed=true;
          ++state.unresolved;
          state.cost+=proposal_parameter("unresolvedPenalty");
        }
        ++hidden.next_tick;
      }
      if(hidden.next_tick==hidden.hidden_ticks.size()){
        hidden.verified=true;
        if(!hidden.failed)++hidden_holds_verified;
      }
    }
  };
  std::size_t visited_objects=0;
  std::size_t hold_gap_proposals=0,native_hold_gaps_admitted=0,hold_handoffs_replayed=0,hold_handoffs_admitted=0;
  std::size_t reacquisitions_replayed=0,reacquisitions_admitted=0;
  std::size_t duplicate_arc_continuations=0,packet_replays_deferred=0;
  std::size_t maximum_packet_width=congestion_enabled?0:base_width;
  std::size_t low_risk_sources=0,full_search_sources=0,low_risk_packets=0,full_search_packets=0;
  std::array<std::size_t,static_cast<std::size_t>(CongestionReason::count)> risk_packets{};
  bool generation_deadline=placement_deadline;
  auto expand_source=[&](std::size_t step,const std::vector<State> &beam){
    const auto oi=order[step];
    const auto &o=s.objects[oi];
    const bool low_risk=congestion_enabled&&!packet_risks[step];
    std::vector<State> next;
    if(causal_risk&&feedback_sources.size()==2){
      const auto &first=s.objects[*feedback_sources.begin()],&second=s.objects[*feedback_sources.rbegin()];
      retain_feedback_pair=first.kind=="arc"&&second.kind=="arc"&&first.arc.color!=second.arc.color&&
        o.time>=std::max(first.time,second.time)&&o.time<=std::max(first.end,second.end);
    }
    struct GapProposal {State state;std::vector<std::size_t> retained_ticks;double horizon;bool serial_hold=false;int owner=-1;bool late_hold=false;std::shared_ptr<const State> baseline;};
    std::vector<GapProposal> relaxed_gaps;
    auto replay_candidate=[&](const State &state,double horizon){
      std::vector<TimelineContact> actual;
      for(const auto &episode:contact_view(state,work_cache.mirror))
        actual.push_back(episode.materialize(s,actual.size()));
      ++work_usage.replayChecks;
      return replay_timeline_checkpoint(preparation.timeline,actual,horizon,state.replay_checkpoint,state.entry_checkpoint);
    };
    const auto wrong_hand=[&](const TimelineLedgerView &ledger){
      std::set<std::size_t> wrong;
      for(const auto &hit:ledger.hits){
        const auto &object=s.objects[s.ticks[hit.tick].object];
        if(object.kind=="arc"&&!hit.released.value_or(false)&&
           !schedule_hand_allowed(s,object,ledger.contacts[hit.contact].finger,hit.time))wrong.insert(hit.tick);
      }
      return wrong;
    };
    auto retains_native_ledger=[&](const TimelineLedgerView &previous,const TimelineLedgerView &current,
                             const std::shared_ptr<const TimelineReplayState> &checkpoint){
      if(previous.consumed!=current.consumed||current.ambiguities.size()>previous.ambiguities.size()||
         current.issues.size()>previous.issues.size())return false;
      auto physical_downs=[](const TimelineLedgerView &ledger){
        std::set<std::tuple<std::size_t,std::string,double,bool>> downs;
        for(const auto &down:ledger.downs)
          downs.emplace(down.source,ledger.contacts[down.contact].finger,down.time,down.hit);
        return downs;
      };
      if(physical_downs(previous)!=physical_downs(current))return false;
      for(std::size_t i=0;i<previous.completed.size();++i)
        if(previous.completed[i]&&!current.completed[i])return false;
      return std::all_of(previous.hold_activations.begin(),previous.hold_activations.end(),[&](const auto &a){
        return replay_hold_started(checkpoint,a.source);
      });
    };
    const int mf_segment=mode==1?segment_at(o.time):-1;
    in_multi_region=mf_segment>=0;
    const bool has_pending_hidden=detected_hold_covers.count(oi)>0||std::any_of(beam.begin(),beam.end(),[](const State &st){
      return std::any_of(st.hidden_holds.begin(),st.hidden_holds.end(),[](const auto &h){return !h.verified;});
    });
    retain_pools=(in_multi_region&&work_cache.diverse_beam)||(has_pending_hidden&&base_width>1);
    if(mode==1)width=!note_domain&&in_multi_region?std::min<std::size_t>(base_width,10):base_width;
    if(note_domain){width=low_risk?std::min<std::size_t>(base_width,discrete(o)?4:6):base_width;
      maximum_packet_width=std::max(maximum_packet_width,width);
    }
    try {
    future_duties.clear();
    if(reserve_future){double group=note_domain?o.time:-1e99;int groups=0;
      const auto maximum=planning.value("maximumFutureSources",8u),cap=maximum+(note_domain?contact_limit():0);
      for(std::size_t j=step+1;maximum&&j<order.size()&&future_duties.size()<cap;++j){
        const auto &future=s.objects[order[j]];
        if(future.time>group+(note_domain?packet_quantum:0.)){
          if(future_duties.size()>=maximum)break;
          group=future.time;if(++groups>planning.value("futureGroups",2))break;
        }
        future_duties.push_back(order[j]);
      }
    }
    const bool feedback_coupled=feedback_sources.count(oi)||std::any_of(work_cache.coupled_peers[oi].begin(),work_cache.coupled_peers[oi].end(),[&](auto pi){return feedback_sources.count(pi)&&std::abs(s.objects[pi].time-o.time)<=judgment_parameter("earlyLostMs")+judgment_parameter("lateWindowMs");});
    auto joint_offsets=conflict_offsets[oi];
    if(note_domain&&nominal_acceptance_only&&feedback_coupled&&o.kind=="arc"){
      // Existing whole-window avoidance can be empty even though ownership
      // makes an earlier crossing harmless. Keep four bounded native-box
      // placements for the actual release/reacquisition cohort to decide.
      for(Point offset:{Point{-.75*rx,0},Point{.75*rx,0},Point{0,-.75*ry},Point{0,.75*ry}}){
        if(work_cache.mirror)offset[0]=-offset[0];
        if(std::find(joint_offsets.begin(),joint_offsets.end(),offset)==joint_offsets.end())joint_offsets.push_back(offset);
      }
    }
    if(joint&&!low_risk&&o.kind=="arc"&&!joint_offsets.empty()){
      auto windows=s.windows(s.ticks[o.ticks.front()]);
      bool release_gap=false;
      if(note_domain&&nominal_acceptance_only&&feedback_coupled&&!windows.empty()){
        const double end=windows.front()[1];
        for(int sample=0;sample<=64&&!release_gap;++sample){schedule_checkpoint();
          const double clock=o.time+(end-o.time)*sample/64.;
          release_gap=s.color_released(o,clock);
        }
      }
      if(note_domain&&settings.value("diagnosticPhraseStates",false)&&feedback_coupled)
        std::cerr<<json{{"stage","phrase-native-release-window"},{"phrase",note_domain->phrase->id},{"source",oi},{"release",release_gap},{"windows",windows},{"offsets",joint_offsets}}.dump()<<'\n';
      std::vector<double> arrivals{o.time-margin_ms(),o.time};
      if(!windows.empty()&&windows.front()[0]+margin_ms()<=o.time)arrivals.push_back(windows.front()[0]+margin_ms());
      bool simultaneous=std::any_of(work_cache.coupled_peers[oi].begin(),work_cache.coupled_peers[oi].end(),[&](auto pi){return s.objects[pi].arc.color!=o.arc.color&&std::abs(s.objects[pi].time-o.time)<=2*margin_ms();});
      if(simultaneous)for(double delay:{40.,60.}){double arrival=o.time+delay;
        if(arrival<o.end&&std::any_of(windows.begin(),windows.end(),[&](auto w){return arrival>=w[0]+margin_ms()&&arrival<=w[1]-margin_ms();}))arrivals.push_back(arrival);
      }
      // A rigid whole-Arc control cannot take a fresh down. Preserve the
      // two-index chord's real downs at this onset before offering such paths.
      std::size_t entry_downs=0;for(auto di:s.discrete_order)if(std::abs(s.objects[di].time-o.time)<=2)++entry_downs;
      auto offer=[&](const State &state,Point offset,double start,std::optional<std::pair<int,Point>> peer_shift){
        if(entry_downs>=2)return;
        auto &budget=window_budgets[window_roots[oi]];
        const auto source_limit=std::max<std::size_t>(1,budget.limit/std::max<std::size_t>(1,window_members[window_roots[oi]]));
        if(budget.source_states[oi]>=source_limit)return;
        try{PlanningCandidateBudget candidate_budget(budget,joint_seconds,chart_joint_max);++budget.source_states[oi];++joint_proposals;
          for(int f:work_cache.fingers){planning_checkpoint();if(f>=2||!schedule_hand_allowed(s,o,owners[f],std::max(start,o.time)))continue;
            auto candidate=state;bool provisional_gap=false;
            if(release_gap&&candidate.active[f]&&std::any_of(candidate.active[f]->objects.begin(),candidate.active[f]->objects.end(),[&](auto pi){return s.objects[pi].kind=="arc"&&s.objects[pi].arc.color==o.arc.color;})){
              auto retired=*candidate.active[f];
              const double quantum=judgment::definition("judgment").at("dye").at("replayStepMs");
              retired.end=std::min(retired.end,std::max(earliest_release(s,retired)+quantum,retired.frozen_through));
              if(valid(s,retired)&&stable_after_valid(s,retired))candidate.active[f]=retired;
              // This is a provisional candidate, not a release certificate.
              // The shared native cohort must establish every old duty and
              // the actual release/reacquisition before the Macro may exit.
              provisional_gap=true;
            }
            if(candidate.active[f]&&candidate.active[f]->end>start)continue;
            Contact c;c.owner=f;c.start=start;c.end=o.end;c.objects={oi};c.ticks=o.ticks;c.point=o.point;c.offset=offset;
            if(note_domain&&settings.value("diagnosticPhraseStates",false)&&feedback_coupled&&release_diagnostics.insert({oi,f}).second)
              std::cerr<<json{{"stage","phrase-native-release-admission"},{"phrase",note_domain->phrase->id},{"source",oi},{"finger",owners[f]},{"provisional",provisional_gap},{"oldUp",candidate.active[f]?json(candidate.active[f]->end):json(nullptr)},{"start",start},{"shape",valid(s,c)},{"connected",reserves_connected_control(s,c)}}.dump()<<'\n';
            if(c.end<=c.start||!valid(s,c)||!stable_after_valid(s,c)||!reserves_connected_control(s,c))continue;
            if(candidate.active[f]&&start-candidate.active[f]->end<eps&&distance(at(s,*candidate.active[f],candidate.active[f]->end),at(s,c,start))>eps)continue;
            // Jointly move only an otherwise independent peer controller in
            // the same acquisition window. Its entire authored shape stays
            // rigid; discrete inputs and unrelated normal duties stay fixed.
            if(peer_shift){auto [g,shift]=*peer_shift;
              if(g==f||!candidate.active[g])continue;
              auto &peer=*candidate.active[g];peer.offset=shift;
              if(!valid(s,peer)||!stable_after_valid(s,peer)||!reserves_connected_control(s,peer)||!(capacity(s,candidate,peer,g)&&(mode!=1||same_hand_span_ok(s,candidate,peer,g)))||(!down_safe(s,candidate,peer)||!holds_activated(s,candidate,peer)||!scoped_contact(candidate,peer)))continue;
            }
            if(candidate.active[f]){
              if(!safe_color_lift(s,*candidate.active[f],candidate.active[f]->end,note_domain?&candidate:nullptr)&&!provisional_gap)continue;
              append(s,work_cache,candidate,*candidate.active[f]);
              candidate.active[f].reset();
            }
            if((!down_safe(s,candidate,c)||!holds_activated(s,candidate,c)||!scoped_contact(candidate,c))||c.press||!(capacity(s,candidate,c,f)&&(mode!=1||same_hand_span_ok(s,candidate,c,f))))continue;
            candidate.active[f]=c;candidate.last_press[f]=start;rank(s,work_cache,candidate);
            planning_checkpoint();next.push_back(std::move(candidate));++joint_added;++searched;release_gap_added+=provisional_gap;
          }
        }catch(const PlanningBudgetExpired &){++joint_timeouts;}
      };
      auto offer_variants=[&](const State &state,Point offset,double start){
        if(state.pool==BeamPool::Conservative)return;
        auto &budget=window_budgets[window_roots[oi]];
        if(solve_expired(schedule_solve_reserve)||budget.states>=budget.limit||budget.source_states[oi]>=std::max<std::size_t>(1,budget.limit/std::max<std::size_t>(1,window_members[window_roots[oi]])))return;
        offer(state,offset,start,std::nullopt);
        for(int g:work_cache.fingers)if(g<2&&state.active[g]){const auto &peer=*state.active[g];
          if(peer.press||peer.objects.size()!=1||std::abs(peer.start-o.time)>2*margin_ms())continue;
          const auto &peer_source=s.objects[peer.objects.front()];
          if(peer.start>peer_source.time||peer.end<peer_source.end)continue;
          auto pi=peer.objects.front();
          if(std::find(work_cache.coupled_peers[oi].begin(),work_cache.coupled_peers[oi].end(),pi)==work_cache.coupled_peers[oi].end())continue;
          for(auto shift:conflict_offsets[pi]){
            if(budget.states>=budget.limit)break;
            offer(state,offset,start,std::make_pair(g,shift));
          }
        }
      };
      // Share the bounded feedback batch across retained entry geometries.
      // Enumerating every phase of the first parent can otherwise consume
      // the entire window before a complementary peer reentry is expanded.
      if(feedback_coupled){for(auto offset:joint_offsets)for(double start:arrivals)for(const auto &state:beam)offer_variants(state,offset,start);}
      else for(const auto &state:beam)for(auto offset:joint_offsets)for(double start:arrivals)offer_variants(state,offset,start);
    }
    const auto first_down=std::lower_bound(s.discrete_order.begin(),s.discrete_order.end(),o.time,[&](auto index,double time){
      return time-s.objects[index].time>2;
    });
    const auto last_down=std::upper_bound(first_down,s.discrete_order.end(),o.time,[&](double time,auto index){
      return s.objects[index].time-time>2;
    });
    const auto packet=last_down-first_down;
    for(const auto &state:beam){
      std::shared_ptr<const State> hold_gap_baseline;
      std::map<std::tuple<WorkKey,double,std::size_t,bool>,bool> continuation_admissions;
      if(discrete(o)&&state.covered(oi)){next.push_back(state);continue;}
      if(!discrete(o)){
        auto covered=[&](const Contact &c){return c.macro<macro_graph.macros.size()&&macro_graph.macros[c.macro].kind==MacroKind::Dwell&&std::find(c.objects.begin(),c.objects.end(),oi)!=c.objects.end()&&std::all_of(o.ticks.begin(),o.ticks.end(),[&](auto ti){return std::find(c.ticks.begin(),c.ticks.end(),ti)!=c.ticks.end();});};
        bool mapped=false;for(const auto &c:state.active)if(c)mapped|=covered(*c);
        for(auto t=state.trace;!mapped&&t;t=t->previous)mapped|=covered(t->contact);
        if(mapped){next.push_back(state);continue;}
      }
      std::vector<double> starts{o.time};double required=o.time,last_end=o.end;
      const double late_acquisition_start=oi==closed_tail_source?closed_tail_clock-packet_quantum:INFINITY;
      if(!discrete(o)) {
        auto first=s.windows(s.ticks[o.ticks.front()]);auto last=s.windows(s.ticks[o.ticks.back()]);
        if(first.empty()||last.empty())continue;
        starts.push_back(o.time-margin_ms());
        if(o.kind=="arc")starts.push_back(o.time-judgment_parameter("earlyLostMs")-margin_ms());
        starts.push_back(std::min(first.front()[0]+margin_ms(),first.front()[1]));
        starts.push_back((first.front()[0]+first.front()[1])/2);
        if(std::isfinite(late_acquisition_start)&&std::find(starts.begin(),starts.end(),late_acquisition_start)==starts.end())
          starts.push_back(late_acquisition_start);
        // A preceding Macro can leave a native protection/cooldown calendar.
        // Its successor may need the late side of the SAME first window.
        if(nominal_acceptance_only&&!note_domain->entries.empty()&&o.kind=="arc"&&o.time<=note_domain->phrase->begin+2*margin_ms()){
          const double q=judgment::definition("judgment").at("dye").at("replayStepMs");
          starts.push_back(std::max(first.front()[0],first.front()[1]-q));
        }
        required=last.front()[0];last_end=last.back()[1];
        if(o.kind=="hold"){
          const double shoulder=(nominal_acceptance_only&&local_hold_profile)||shared_activations.count(oi)?0.:margin_ms();
          const double earliest=o.time+shoulder,latest=std::min(o.end,first.front()[1])-shoulder;
          // Search the real activation clock inside its two-sided native
          // phase shoulder when that domain exists. Very short unsatisfied
          // duties remain unresolved seeds rather than changing game rules.
          if(earliest<=latest){starts.push_back(earliest);starts.erase(std::remove_if(starts.begin(),starts.end(),[&](double a){return a<earliest||a>latest;}),starts.end());}
        }
      }
      // A certified extra carrier cannot defer onset into a shared color
      // box: an already-down opposite-hand index would judge that color first.
      bool shared_onset=false;
      if(o.kind=="arc")for(int other=0;other<int(finger_count);++other){
        if(!state.active[other]||state.active[other]->start>o.time||state.active[other]->end<=o.time)continue;
        if(!schedule_hand_allowed(s,o,owners[other],o.time)&&s.accepts(o,at(s,*state.active[other],o.time),o.time))shared_onset=true;
      }
      bool possible=false,base_available=false;
      std::array<bool,finger_count> offered_ground_carry{};
      for(int fallback=0;fallback<(in_multi_region?1:2)&&!possible;++fallback){
        auto coarse_valid=[&](const Contact &v,const State *retained=nullptr){
          if(!valid(s,v)||!holds_activated(s,retained?*retained:state,v))return false;
          const auto &calendar=retained?*retained:state;
          if(v.owner>=0&&calendar.finalized[v.owner]){
            const auto &previous=*calendar.finalized[v.owner];
            auto transfer=assess_air_transfer(design,{owners[v.owner],previous.point,at(s,v,v.start),previous.end,v.start});
            if(transfer.zero_time_displacement)return false;
          }
          if(v.press)for(auto ai:preparation.tool_arcs){
            const auto &arc=s.objects[ai];const int bound=preparation.tool_fingers[ai];
            if(bound==v.owner||!s.present(arc,v.start)||!s.accepts(arc,at(s,v,v.start),v.start))continue;
            bool held=false;auto holder=[&](const Contact &peer){
              return peer.owner==bound&&peer.start<v.start-eps&&peer.end>v.start&&
                std::find(peer.objects.begin(),peer.objects.end(),ai)!=peer.objects.end();};
            for(const auto &peer:calendar.active)if(peer)held|=holder(*peer);
            for(auto t=calendar.trace;t&&t->max_end>v.start;t=t->previous)held|=holder(t->contact);
            if(!held)return false;
          }
          // A down carried into an Arc must not acquire the other hand's
          // color during its entry. That ownership can poison an entire
          // connected family even though every local tick has geometry.
          const bool carrier=std::any_of(v.objects.begin(),v.objects.end(),[&](auto oi){return s.objects[oi].kind=="arc";});
          return !in_multi_region||!v.press||!carrier||cached_hand_touches(work_cache,v)==0;
        };
        auto coarse_down_safe=[&](State &v,Contact &c){
          // down_safe can bind an incidental real down and append its Source.
          // Check the final object set, including that down's extra quota.
          return down_safe(s,v,c)&&holds_activated(s,v,c)&&scoped_contact(v,c);
        };
        const auto &fingers=work_cache.rank_posture&&o.point[1]>=.50&&state.pool==BeamPool::Conservative
          ?high_fingers:work_cache.fingers;
        for(int f:fingers) {
        if(note_domain->window_fingers&& !note_domain->window_fingers->count(f))continue;
        if(f/2==2&&!ring_window(oi,f,o.time-margin_ms(),o.end+margin_ms()))continue;
        const auto inherited=(f>=2&&state.active[f])?source_quota(*state.active[f],oi):std::nullopt;
        const bool carrier_only=mode==1&&f>=2&&!necessity.eligible_extra_sources.count(oi)&&bool(inherited);
        // An Arc may become colorless at its actual visit. valid() checks
        // every constructed hit clock after its contact has been built.
        if(o.kind!="arc"&&!schedule_hand_allowed(s,o,owners[f],o.time))continue;
        const bool middle_allowed=(f==2||f==3)&&necessity.shared_middle_hold_sources.count(oi);
        if(mode==1&&f>=2&&f!=6&&f!=7&&!middle_allowed&&necessity.thumb_only_extra_sources.count(oi)&&!necessity.necessary_extra_sources.count(oi))continue;
        if(f>=2&&(mode==0||(mode==1&&!carrier_only&&(mf_segment<0||!necessity.eligible_extra_sources.count(oi)))))continue;
        if(f>=2&&base_available&&packet<=2&&!carrier_only&&!(mode==1&&necessity.eligible_extra_sources.count(oi)))continue;
        if(discrete(o)&&std::abs(state.nominal_press[f]-o.time)<=2)continue;
        if(source_lock[oi]>=0){
          bool other_owner=false;
          for(int existing=0;existing<int(finger_count);++existing)if(existing!=f&&state.active[existing])
            for(auto previous:state.active[existing]->objects)
              if(source_lock[previous]==source_lock[oi])other_owner=true;
          if(other_owner)continue;
        }
        if(!replay_quota&&o.kind=="arc"&&f>=2){
          bool base_owns_predecessor=false;
          for(int bf=0;bf<2;++bf)if(state.active[bf]&&state.active[bf]->end>=o.time-eps&&arc_hand_allowed(o,owners[bf]))
            for(auto prev_oi:state.active[bf]->objects){
              const auto &prev=s.objects[prev_oi];
              if(prev.kind=="arc"&&prev.arc.color==o.arc.color&&
                 std::find(prev.successors.begin(),prev.successors.end(),oi)!=prev.successors.end()){
                if((f==6||f==7)&&necessity.low_carrier_under_sky_sources.count(oi)&&
                   earliest_release(s,*state.active[bf])<o.time-eps)continue;
                base_owns_predecessor=true;break;
              }
            }
          if(base_owns_predecessor)continue;
        }
        for(auto a:starts)for(auto placement:placements[oi][f]) {
          if(discrete(o)&&f>=2&&f<6&&step+1==order.size()&&preparation.tool_fingers[oi]<0){
            const int index=f%2;
            const auto &active_index=state.active[index];
            const auto &prior=state.finalized[index];
            // Earlier in a packet the index contact can still be generated.
            // At the last action there is no unplaced successor to reserve it.
            bool unavailable=active_index&&((active_index->start<=a&&a<active_index->end)||
              grant_detail::index_transfer_unreachable(s,o,at(s,*active_index,active_index->end),
                active_index->end,a,a-active_index->end));
            if(!unavailable&&prior&&(!active_index||prior->end>active_index->end))
              unavailable=grant_detail::index_transfer_unreachable(s,o,prior->point,prior->end,a,a-prior->end);
            if(!unavailable)continue;
          }
          auto detected_cover=o.kind=="hold"&&!placement.dwell?detected_hold_covers.find(oi):detected_hold_covers.end();
          if(detected_cover!=detected_hold_covers.end()&&f>=2&&detected_cover->second.fully_covered&&
             !necessity.necessary_extra_sources.count(oi))detected_cover=detected_hold_covers.end();
          for(int hide_mode=0;hide_mode<=(detected_cover!=detected_hold_covers.end()?1:0);++hide_mode){
          const bool hide_hold=hide_mode==1;
          if(hide_hold&&a!=starts.front())continue;
          const bool tail_acquisition=a==late_acquisition_start;
          if(tail_acquisition&&(placement.dwell||!arc_hand_allowed(o,owners[f])))continue;
          if(mode==1&&f>=2&&o.kind=="arc"&&shared_onset&&a>o.time&&!s.color_released(o,o.time))continue;
          if(mode==1&&f>=2){
            std::set<int> active{f};
            for(int owner=0;owner<int(finger_count);++owner)if(state.active[owner]&&state.active[owner]->start<=a&&state.active[owner]->end>a)active.insert(owner);
            for(auto trace=state.trace;trace&&trace->max_end>a;trace=trace->previous)if(trace->contact.start<=a&&trace->contact.end>a)active.insert(trace->contact.owner);
            const auto limit=carrier_only?*inherited:necessity.extra_limit.at(oi);
            const auto local_limit=discrete(o)?down_limit_at(oi,f,a,limit):
              (!replay_quota&&f>=2&&!carrier_only&&preparation.tool_fingers[oi]<0&&!preparation.continuous_quotas.at(oi).empty()?continuous_limit_at(oi,f,a,0):limit);
            if(preparation.tool_fingers[oi]<0&&contacts_beyond_base(active.size())>local_limit)continue;
          }
          Contact c;c.owner=f;c.start=a;c.end=discrete(o)?a+8:std::max(a,std::min(last_end,required+margin_ms()+1));
          if(placement.release&&!(dwell_uses_source_end&&o.kind=="arc"&&placement.dwell))c.end=*placement.release;
          else if(o.kind=="arc")c.end=std::max(c.end,o.end);
          c.macro=placement.macro;
          c.objects={oi};c.ticks=discrete(o)?std::vector<std::size_t>{}:o.ticks;c.point=placement;c.stationary=o.kind!="arc"||placement.dwell;
          if(hide_hold){
            const auto &cover=detected_cover->second;
            c.ticks=cover.kept_ticks;
            c.end=cover.kept_ticks.empty()?std::min(o.end,a+8.):std::min(o.end,std::max(a+8.,earliest_release(s,c)+packet_quantum));
          }
          if(c.end<=c.start+eps)continue;
          if(placement.dwell&&placement.macro<macro_graph.macros.size()){
            const auto &macro=macro_graph.macros[placement.macro];c.objects=macro.sources;c.ticks=macro.covers;
          }
          if(discrete(o))c.press=oi;
          // Avoid incidental opposite-color Arc capture when placing a non-Arc
          // contact inside its own native box.
          if(o.kind!="arc"&&!placement.dwell&&f<2){
            for(auto ai:s.arc_objects){
              const auto &arc=s.objects[ai];
              if(arc.auxiliary||arc.ticks.empty()||arc.time>c.end+50.||arc.end<c.start-50.)continue;
              if(arc_hand_allowed(arc,owners[f]))continue;
              const double probe_t=std::clamp(c.start,arc.time,arc.end);
              if(!s.accepts(arc,c.point,probe_t))continue;
              const auto ap=geometry::position(arc.arc,probe_t);
              const double dir=c.point[0]>=ap[0]?1.:-1.;
              for(double dx:{0.12,0.20,0.24}){
                Point shifted{c.point[0]+dir*dx,c.point[1]};
                if(s.accepts(o,shifted,c.start)&&!s.accepts(arc,shifted,probe_t)){c.point=shifted;break;}
                Point shifted_opp{c.point[0]-dir*dx,c.point[1]};
                if(s.accepts(o,shifted_opp,c.start)&&!s.accepts(arc,shifted_opp,probe_t)){c.point=shifted_opp;break;}
              }
              break;
            }
          }
          if(tail_acquisition){
            c.end=std::max(c.end,closed_tail_clock+packet_quantum);
            c.point=s.target(o,closed_tail_clock);
            c.stationary=true;
          }
          if(f>=6&&thumb_carrier_arc(o)){
            auto down=at(s,c,c.start);
            if(down[1]>=thumb_contact_height_limit()){
              // A high Arc can have a reachable lower edge. Enter there and
              // rejoin its route continuously while the same thumb stays down.
              down[1]=thumb_contact_height_limit()-.02;
              if(!s.accepts(o,down,c.start))continue;
              if(c.stationary)c.point=down;
              else{
                const auto rejoin=std::min(c.end,c.start+40.);
                const auto join_point=at(s,c,rejoin);
                if(screen_speed_excess(down,c.start,join_point,rejoin,route_peak_speed_trigger())>eps)continue;
                TimelineContact prefix;
                prefix.finger=owners[f];prefix.start=c.start;prefix.end=c.end;
                prefix.path={{c.start,down},{rejoin,join_point}};
                c.frozen_route=std::make_shared<const TimelineContact>(std::move(prefix));
                c.frozen_at=c.start;c.frozen_through=rejoin;
                c.frozen_route=work_cache.geometry(c).canonical;
              }
            }
          }
          // Retain a clock shoulder for a mapped Dwell, using the unchanged
          // native margin probes. A cheaper but fragile prefix must not evict
          // the viable parent of a later real down/Hold continuation.
          if(placement.dwell&&!stable(s,c))continue;
          State candidate=state;candidate.used_dwell|=placement.dwell;
          if(!replay_quota&&o.kind=="hold"&&f>=2&&!hide_hold&&c.objects.size()==1&&preparation.tool_fingers[oi]<0&&!preparation.continuous_quotas.at(oi).empty()){
            const auto segs=continuous_segments_for(oi,f);
            bool clipped=false;
            for(const auto &w:segs)if(c.start>=w[0]-eps&&c.start<=w[1]+eps){
              const std::size_t entry_lim=continuous_limit_at(oi,f,c.start+eps,0);
              const bool need_clip=std::any_of(preparation.continuous_quotas.at(oi).begin(),preparation.continuous_quotas.at(oi).end(),[&](const auto &q){
                return q.end>w[1]+eps||(q.begin>c.start&&q.begin<o.end&&q.limit<entry_lim);
              });
              if(need_clip&&c.end>w[1]+eps){
                std::vector<std::size_t> kept,rem;
                for(auto ti:c.ticks)(s.ticks[ti].time<=w[1]+eps?kept:rem).push_back(ti);
                c.ticks=std::move(kept);c.end=w[1];
                if(!rem.empty())candidate.hold_tails.push_back({oi,std::move(rem),w[1]-margin_ms(),o.end,c.point});
              }
              clipped=true;break;
            }
            if(!clipped||c.end<=c.start+eps)continue;
          }
          if(hide_hold){
            const auto &cover=detected_cover->second;
            candidate.hidden_holds.push_back({oi,cover.hidden_ticks,cover.verify_horizon,0,false,false});
            candidate.pool=BeamPool::Exchange;
          }
          if(candidate.active[f]) {
            auto old=*candidate.active[f];bool applied=false;
            // A Macro may time-share an existing base index between an Arc
            // and a short Hold. Keep every old tick assigned to a surviving
            // prefix or suffix; a fresh down must activate the Hold. These
            // proposals enter the beam only after actual native replay below.
            if(note_domain&&nominal_acceptance_only&&o.kind=="hold"&&f<2&&
               !old.ticks.empty()&&old.offset==Point{}&&old.end>c.end){
              const double minimum=1000*cost_parameter("minimumTransferSeconds");
              const double ground_top=(1+4.5*.4)/8.5;
              auto near=at(s,old,a);near[0]=std::clamp(near[0],o.point[0]-.25+2e-12,o.point[0]+.25-2e-12);near[1]=std::min(near[1],ground_top);
              const auto &window=s.windows(s.ticks[o.ticks.front()]);
              const double late=std::min(o.end,window.back()[1])-8.;
              for(auto point:std::vector<Point>{c.point,near})for(double scale:{1.,1.5})for(double clock:std::vector<double>{a,late}){
                if(clock<o.time||clock>=c.end)continue;
                auto middle=c;middle.start=clock;middle.point=point;
                const double quantum=judgment::definition("judgment").at("dye").at("replayStepMs");
                double up=middle.start+8.;bool complete=true;
                for(auto ti:middle.ticks){auto time=hit(s,middle,ti);if(!time){complete=false;break;}up=std::max(up,*time+quantum);}
                if(!complete)continue;middle.end=std::min(middle.end,up);
                const bool serial=old.start>middle.start&&!old.press&&!old.frozen_route;
                auto lead=[&](bool before){double duration=minimum;
                  for(int pass=0;pass<3;++pass){
                    const double clock=before?middle.start-duration:middle.end+duration;
                    const auto prior=at(s,old,clock);
                    const auto motion=before?assess_air_transfer(design,{owners[f],prior,point,clock,middle.start}):assess_air_transfer(design,{owners[f],point,prior,middle.end,clock});
                    if(motion.speed<=route_peak_speed_trigger())break;
                    duration*=motion.speed/route_peak_speed_trigger();
                  }
                  return duration*scale+judgment::definition("judgment").at("dye").at("replayStepMs").get<double>();
                };
                auto prefix=old,resumed=old;prefix.end=middle.start-lead(true);resumed.start=middle.end+lead(false);
                if(resumed.start>=resumed.end||(!serial&&(prefix.end<=prefix.start+(prefix.press?8.:0.)||prefix.end<old.frozen_through)))continue;
                if(serial&&state.finalized[f]){const auto &prior=*state.finalized[f];
                  if(assess_air_transfer(design,{owners[f],prior.point,point,prior.end,middle.start}).speed>route_peak_speed_trigger())continue;
                }
                prefix.ticks.clear();resumed.ticks.clear();resumed.press.reset();resumed.entry_return=0;
                resumed.frozen_route.reset();resumed.frozen_through=resumed.frozen_at=-std::numeric_limits<double>::infinity();
                resumed.objects.erase(std::remove_if(resumed.objects.begin(),resumed.objects.end(),[&](auto index){return discrete(s.objects[index]);}),resumed.objects.end());
                for(auto ti:old.ticks)if(!serial&&hit(s,prefix,ti))prefix.ticks.push_back(ti);else resumed.ticks.push_back(ti);
                if((!serial&&!coarse_valid(prefix))||!stable(s,resumed))continue;
                auto excursion=state;excursion.active[f].reset();if(!serial)append(s,work_cache,excursion,prefix);
                if(!coarse_valid(middle,&excursion)||!coarse_down_safe(excursion,middle)||!capacity(s,excursion,middle,f)||(mode==1&&!same_hand_span_ok(s,excursion,middle,f)))continue;
                append(s,work_cache,excursion,middle);
                if(middle.press){excursion.record_press(*middle.press);excursion.nominal_press[f]=s.objects[*middle.press].time;}
                if(!coarse_valid(resumed,&excursion)||!coarse_down_safe(excursion,resumed)||!capacity(s,excursion,resumed,f)||(mode==1&&!same_hand_span_ok(s,excursion,resumed,f)))continue;
                excursion.active[f]=resumed;excursion.last_press[f]=resumed.start;
                if(resumed.press){excursion.record_press(*resumed.press);excursion.nominal_press[f]=s.objects[*resumed.press].time;}
                rank(s,work_cache,excursion);auto retained=old.ticks;retained.insert(retained.end(),c.ticks.begin(),c.ticks.end());
                if(!hold_gap_baseline)hold_gap_baseline=std::make_shared<const State>(state);
                relaxed_gaps.push_back({std::move(excursion),std::move(retained),std::max(resumed.end,o.end)+margin_ms(),serial,f,clock==late,hold_gap_baseline});++hold_gap_proposals;
              }
            }
            // A continuous source need not own this index as one indivisible
            // object. Release, consume a fresh down and return to its remaining
            // ticks when the common windows permit. No extra finger is bought.
            if(discrete(o)&&!old.ticks.empty()){
              auto prefix=old,resumed=old;double release=a-1000*cost_parameter("minimumTransferSeconds");
              prefix.end=std::min(old.end,release);prefix.ticks.clear();
              resumed.start=a;resumed.press=oi;resumed.point=placement;resumed.entry_return=a+8+margin_ms();resumed.stationary=false;
              resumed.objects.erase(std::remove_if(resumed.objects.begin(),resumed.objects.end(),[&](auto index){return discrete(s.objects[index]);}),resumed.objects.end());
              resumed.objects.push_back(oi);resumed.ticks=old.ticks;
              bool omit=!old.press&&coarse_valid(resumed)&&stable_after_valid(s,resumed);
              if(!omit){
                resumed.ticks.clear();
                for(auto ti:old.ticks)if(hit(s,prefix,ti))prefix.ticks.push_back(ti);else resumed.ticks.push_back(ti);
              }
              // A prior real down may have been tentatively extended into a
              // future Arc. If it has earned no continuous duty before this
              // new down, retain its actual press as a closed episode. Keeping
              // the speculative approach curve would acquire color before the
              // gap, then make the new down fail the native cooldown replay.
              bool pre_acquisition_gap=!omit&&prefix.press&&prefix.ticks.empty();
              if(pre_acquisition_gap){
                prefix.objects={*prefix.press};prefix.stationary=true;
                prefix.point=s.objects[*prefix.press].point;prefix.entry_return=0;
                prefix.end=std::min(prefix.end,prefix.start+8.+margin_ms());
              }
              // An unstarted future Source in a serial Dwell cannot itself
              // prove that the current color is locked. Offer the real gap in
              // nominal search; the shared native replay decides protection,
              // release/cooldown and every retained judgment.
              const bool conservative_lift=omit||pre_acquisition_gap||safe_color_lift(s,old,prefix.end);
              bool lift=conservative_lift||nominal_acceptance_only;
              if(lift&&!omit&&!pre_acquisition_gap&&!nominal_acceptance_only)for(auto previous:old.objects)if(s.objects[previous].kind=="arc"&&s.objects[previous].end>prefix.end){
                for(double delta:{-margin_ms(),0.,margin_ms()})if(!s.color_released(s.objects[previous],prefix.end+delta))lift=false;
              }
              if(resumed.ticks.empty())resumed=c;
              bool prefix_valid=omit||(prefix.end>prefix.start+(prefix.press?8.:0.)&&coarse_valid(prefix)&&stable_after_valid(s,prefix));
              if(lift&&prefix_valid&&stable(s,resumed)){
                auto excursion=state;excursion.active[f].reset();
                if(!omit)append(s,work_cache,excursion,prefix);
                if(coarse_valid(resumed,&excursion)&&coarse_down_safe(excursion,resumed)&&(capacity(s,excursion,resumed,f)&&(mode!=1||same_hand_span_ok(s,excursion,resumed,f)))){
                  excursion.active[f]=resumed;excursion.record_press(oi);excursion.last_press[f]=a;excursion.nominal_press[f]=o.time;
                  rank(s,work_cache,excursion);
                  if(!conservative_lift){
                    relaxed_gaps.push_back({std::move(excursion),old.ticks,std::max(resumed.end,a+8.)+margin_ms()});
                  }else{next.push_back(std::move(excursion));possible=true;if(f<2)base_available=true;++searched;}
                }
              }
            }
            // Holds have no dye lock. Partition ticks across a real release,
            // follow the new continuous source, then return to the Hold.
            bool color_free=std::none_of(old.objects.begin(),old.objects.end(),[&](auto index){return s.objects[index].kind=="arc";});
            if(!discrete(o)&&color_free&&!old.ticks.empty()){
              auto prefix=old,resumed=c;prefix.end=std::min(old.end,a-1000*cost_parameter("minimumTransferSeconds"));prefix.ticks.clear();
              resumed.stationary=false;resumed.end=std::max(c.end,old.end);
              for(auto index:old.objects)if(!discrete(s.objects[index]))resumed.objects.push_back(index);
              for(auto ti:old.ticks)if(hit(s,prefix,ti))prefix.ticks.push_back(ti);else resumed.ticks.push_back(ti);
              bool omit=!old.press&&prefix.ticks.empty();
              if((omit||(coarse_valid(prefix)&&stable_after_valid(s,prefix)))&&stable(s,resumed)){
                auto excursion=state;excursion.active[f].reset();if(!omit)append(s,work_cache,excursion,prefix);
                if(coarse_valid(resumed,&excursion)&&coarse_down_safe(excursion,resumed)&&(capacity(s,excursion,resumed,f)&&(mode!=1||same_hand_span_ok(s,excursion,resumed,f)))){
                  excursion.active[f]=resumed;rank(s,work_cache,excursion);next.push_back(std::move(excursion));possible=true;if(f<2)base_available=true;++searched;
                }
              }
            }
            // Index -> Thumb Hold handoff inside a certified extra window: release the
            // Hold prefix on this index finger before taking the new duty, and move
            // remaining ticks onto the same-hand thumb bounded by continuous_quotas.
            if(f<2&&color_free&&!old.ticks.empty()&&old.end>a+eps&&old.objects.size()==1&&s.objects[old.objects.front()].kind=="hold"){
              const auto hi=old.objects.front();
              const int thumb=f+6;
              if(preparation.tool_fingers[hi]<0&&!preparation.continuous_quotas.at(hi).empty()){
                const auto segs=continuous_segments_for(hi,thumb);
                const double min_tx=1000*cost_parameter("minimumTransferSeconds");
                std::optional<double> last_before;
                for(auto ti:old.ticks)if(s.ticks[ti].time<a-eps)last_before=s.ticks[ti].time;
                const double r_min=std::max(old.frozen_through,last_before?*last_before+packet_quantum:(old.press?old.start+8.:old.start));
                for(const auto &seg:segs){
                  if(seg[1]<=a+eps||seg[0]>a+margin_ms())continue;
                  for(double lead:{min_tx,std::max(min_tx,35.),packet_quantum}){
                    const double r=std::min(old.end,a-lead);
                    if(r<r_min-eps||r>=a-eps)continue;
                    const double t_down=std::max(seg[0],r);
                    if(t_down>=std::min(old.end,seg[1])-eps)continue;
                    if(continuous_limit_at(hi,thumb,t_down+eps,0)<1)continue;
                    if(state.active[thumb]&&state.active[thumb]->end>=t_down-eps)continue;
                    std::vector<std::size_t> p_ticks,th_ticks,rem_ticks;
                    bool gap_missed=false;
                    for(auto ti:old.ticks){
                      const double tt=s.ticks[ti].time;
                      if(tt<=r+eps)p_ticks.push_back(ti);
                      else if(tt>=t_down-eps&&tt<=seg[1]+eps)th_ticks.push_back(ti);
                      else if(tt>seg[1]+eps)rem_ticks.push_back(ti);
                      else{gap_missed=true;break;}
                    }
                    if(gap_missed||(th_ticks.empty()&&rem_ticks.empty()))continue;
                    auto handoff=state;
                    handoff.active[f].reset();
                    if(handoff.active[thumb]){append(s,work_cache,handoff,*handoff.active[thumb]);handoff.active[thumb].reset();}
                    auto prefix=old;prefix.end=r;prefix.ticks=std::move(p_ticks);
                    const bool omit_prefix=!old.press&&prefix.ticks.empty();
                    if(!omit_prefix){
                      if(prefix.end<=prefix.start+(prefix.press?8.:eps)||!coarse_valid(prefix,&handoff)||!stable_after_valid(s,prefix))continue;
                      append(s,work_cache,handoff,prefix);
                    }
                    Contact tc;
                    tc.owner=thumb;tc.start=t_down;tc.end=std::min(old.end,seg[1]);
                    tc.stationary=true;tc.point=at(s,old,t_down);
                    tc.objects={hi};tc.ticks=std::move(th_ticks);
                    if(!tc.ticks.empty()){
                      if(!coarse_valid(tc,&handoff)||!scoped_contact(handoff,tc)||!capacity(s,handoff,tc,thumb))continue;
                      handoff.active[thumb]=tc;handoff.last_press[thumb]=tc.start;
                    }
                    if(!rem_ticks.empty())handoff.hold_tails.push_back({hi,std::move(rem_ticks),seg[1]-margin_ms(),old.end,tc.point});
                    auto next_c=c;
                    if(!coarse_valid(next_c,&handoff)||!coarse_down_safe(handoff,next_c)||!capacity(s,handoff,next_c,f)||(mode==1&&!same_hand_span_ok(s,handoff,next_c,f)))continue;
                    handoff.active[f]=next_c;handoff.last_press[f]=next_c.start;
                    if(next_c.press){handoff.record_press(*next_c.press);handoff.nominal_press[f]=s.objects[*next_c.press].time;}
                    rank(s,work_cache,handoff);next.push_back(std::move(handoff));possible=true;if(f<2)base_available=true;++searched;
                    break;
                  }
                }
              }
            }
            // A connected same-color Arc is a continuation of the same real
            // control episode, even when the earlier last tick was already hit.
            if(o.kind=="arc") {
              // A co-carried Hold can keep the finger down across a gap
              // between separate same-color Arcs. Its up clock does not
              // define the end of the preceding Arc duty.
              const bool hold_bridge=replay_quota&&std::any_of(old.objects.begin(),old.objects.end(),
                [&](auto index){return s.objects[index].kind=="hold";})&&
                std::none_of(old.objects.begin(),old.objects.end(),[&](auto index){
                  return s.objects[index].kind=="arc"&&s.objects[index].end>a;
                });
              bool continuation=false;
              for(auto previous:old.objects)if(s.objects[previous].kind=="arc"&&s.objects[previous].arc.color==o.arc.color&&
                (std::find(o.predecessors.begin(),o.predecessors.end(),previous)!=o.predecessors.end()||old.end<=a||hold_bridge))continuation=true;
              if(continuation) {
                auto joined=old;joined.end=std::max(old.end,c.end);for(auto source:c.objects)if(std::find(joined.objects.begin(),joined.objects.end(),source)==joined.objects.end())joined.objects.push_back(source);
                joined.ticks.insert(joined.ticks.end(),c.ticks.begin(),c.ticks.end());joined.stationary=old.stationary&&c.stationary&&old.point==c.point;
                WorkKey geometry_key{joined.owner,joined.start,joined.end,joined.stationary,joined.point,joined.offset,joined.objects,joined.ticks,joined.press,joined.entry_return,false,0,0,Point{},joined.frozen_route,joined.frozen_through};
                auto continuation_key=std::make_tuple(geometry_key,old.end,old.macro);
                const auto [admission,first_clock]=continuation_admissions.try_emplace(
                  std::make_tuple(geometry_key,old.end,old.macro,candidate.used_dwell),false);
                // Different proposed downs can produce exactly the same
                // already-down continuation of this parent. Check and emit
                // it once, while still trying each distinct air transfer.
                if(first_clock){
                  auto cached=work_cache.continuations.find(continuation_key);
                  std::vector<Contact> continuations=cached==work_cache.continuations.end()?std::vector<Contact>{joined}:cached->second;
                  if(cached==work_cache.continuations.end()&&note_domain&&nominal_acceptance_only&&old.offset==Point{}&&joined.offset==Point{}){
                    const auto head=s.region(o,o.time);const auto windows=s.windows(s.ticks[o.ticks.front()]);
                    for(auto pi:work_cache.coupled_peers[oi]){
                      const auto &peer=s.objects[pi];if(peer.arc.color==o.arc.color||std::abs(peer.time-o.time)>2)continue;
                      const auto other=s.region(peer,o.time);if(!head.active||!other.active||
                        std::abs(head.center[0]-other.center[0])>head.radius_x+other.radius_x||
                        std::abs(head.center[1]-other.center[1])>head.radius_y+other.radius_y)continue;
                      const double fixed=std::max(old.frozen_through,earliest_release(s,old)+1e-6);
                      if(!std::isfinite(fixed)||fixed>=o.time||windows.empty())break;
                      // Stay down outside the shared head, then enter the own
                      // color's separated body. Old actual duties and the
                      // immutable boundary prefix cannot be moved or relabeled.
                      for(double arrival:{(windows.front()[0]+windows.front()[1])/2,windows.front()[1]-1}){
                        if(arrival<=o.time||arrival>=joined.end)continue;
                        auto own=s.target(o,arrival),foreign=s.target(peer,arrival);
                        int axis=std::abs(own[0]-foreign[0])>=std::abs(own[1]-foreign[1])?0:1;
                        const double direction=own[axis]-foreign[axis];if(std::abs(direction)<=eps)continue;
                        const double r=axis?head.radius_y:head.radius_x,pr=axis?other.radius_y:other.radius_x;
                        auto escape=head.center;escape[axis]=direction<0?std::min(head.center[axis]-r,other.center[axis]-pr)-1e-5:std::max(head.center[axis]+r,other.center[axis]+pr)+1e-5;
                        auto route=native_contact(s,joined,0);route.path.clear();
                        const auto prior=native_contact(s,old,0);
                        for(const auto &k:prior.path)if(k.time<fixed)route.path.push_back(k);
                        route.path.push_back({fixed,at(s,old,fixed)});
                        route.path.push_back({o.time,escape});
                        route.path.push_back({arrival,at(s,joined,arrival)});
                        auto delayed=joined;
                        delayed.frozen_route=std::make_shared<const TimelineContact>(std::move(route));
                        delayed.frozen_through=arrival;
                        delayed.frozen_route=work_cache.geometry(delayed).canonical;
                        continuations.push_back(std::move(delayed));
                      }break;
                    }
                  }
                  if(cached==work_cache.continuations.end()){
                    if(work_cache.continuations.size()>=512)work_cache.continuations.clear();
                    work_cache.continuations.emplace(std::move(continuation_key),continuations);
                  }
                  for(auto &route:continuations){
                    const bool valid_route=coarse_valid(route),scope_ok=valid_route&&scoped_contact(candidate,route),capacity_ok=scope_ok&&capacity(s,candidate,route,f),geometry_ok=capacity_ok&&(mode!=1||same_hand_span_ok(s,candidate,route,f));
                    if(settings.value("diagnosticPhraseStates",false)&&note_domain&&f<2&&continuation_diagnostics.insert({oi,f}).second)
                      std::cerr<<json{{"stage","phrase-continuation-admission"},{"phrase",note_domain->phrase->id},{"source",oi},{"finger",owners[f]},{"shape",valid(s,route)},{"coarse",valid_route},{"scope",scope_ok},{"capacity",capacity_ok},{"geometry",geometry_ok},{"oldFrozenThrough",std::isfinite(old.frozen_through)?json(old.frozen_through):json(nullptr)}}.dump()<<'\n';
                    if(!geometry_ok)continue;
                    auto carried=candidate;carried.active[f]=std::move(route);rank(s,work_cache,carried);next.push_back(std::move(carried));possible=true;admission->second=true;
                    if(f<2)base_available=true;++searched;
                  }
                }else ++duplicate_arc_continuations;
                // A legal continuous extension does not exclude an air
                // transfer. A long gray carry can otherwise brush a later
                // opposite-color head before its intended owner arrives.
                // Keep the old duties and frozen prefix, then offer a real
                // up/down pair on an already authorized base index.
                if(note_domain&&f<2&&!carrier_only){
                  auto retired=old;
                  retired.end=old.end;
                  if(retired.end+margin_ms()<c.start&&coarse_valid(retired)&&
                     safe_color_lift(s,retired,retired.end,&candidate)){
                    auto reentered=candidate;reentered.active[f].reset();append(s,work_cache,reentered,retired);
                    if(coarse_valid(c,&reentered)&&coarse_down_safe(reentered,c)&&scoped_contact(reentered,c)&&
                       capacity(s,reentered,c,f)&&(mode!=1||same_hand_span_ok(s,reentered,c,f))){
                      reentered.active[f]=c;reentered.last_press[f]=c.start;
                      rank(s,work_cache,reentered);next.push_back(std::move(reentered));possible=true;base_available=true;++searched;
                    }
                  }
                }
                if(admission->second)continue;
              }
            }
            // A sky/tap down may remain on screen and become a later Arc/Hold
            // control. Do not invent a fresh down in an approaching sky's Far
            // window. The original press and every continuous tick remain.
            const bool same_packet_ground=f>=6&&o.kind=="arc"&&four_down_carry_clock[step]&&old.press&&
              s.objects[*old.press].kind=="tap"&&
              std::abs(s.objects[*old.press].time-*four_down_carry_clock[step])<=packet_quantum&&
              old.start<=o.time&&old.ticks.empty();
            const bool offer_ground=same_packet_ground&&!offered_ground_carry[f];
            if(offer_ground)offered_ground_carry[f]=true;
            const bool point_lock=o.kind=="arc"&&f<2&&old.press&&old.ticks.empty()&&old.start<=o.time&&
              o.time-old.start<=judgment_parameter("bigPureMs")&&
              std::find(preparation.point_lock_arcs[*old.press].begin(),preparation.point_lock_arcs[*old.press].end(),oi)!=
                preparation.point_lock_arcs[*old.press].end()&&s.accepts(o,at(s,old,old.start),o.time);
            const bool middle_or_ring=f>=2&&f!=6&&f!=7;
            if(!discrete(o)&&old.press&&(!middle_or_ring||necessity.necessary_extra_sources.count(oi))&&(point_lock||offer_ground||(!carrier_only&&old.end<=a))&&discrete_carry_clear(s,old,c)){
              auto joined=old;joined.end=std::max(old.end,c.end);for(auto source:c.objects)if(std::find(joined.objects.begin(),joined.objects.end(),source)==joined.objects.end())joined.objects.push_back(source);
              joined.ticks.insert(joined.ticks.end(),c.ticks.begin(),c.ticks.end());joined.stationary=old.stationary&&c.stationary&&old.point==c.point;
              const auto carry_end=ground_carry_end(joined);
              auto offer_carry=[&](const Contact &route){
                if(!coarse_valid(route)||!stable_after_valid(s,route)||!scoped_contact(candidate,route)||
                   !capacity(s,candidate,route,f)||(mode==1&&!same_hand_span_ok(s,candidate,route,f)))return;
                auto carried=candidate;carried.active[f]=route;rank(s,work_cache,carried);next.push_back(std::move(carried));
                possible=true;if(f<2)base_available=true;++searched;
              };
              offer_carry(joined);
              if(carry_end){
                auto handoff=joined;
                handoff.end=std::min(joined.end,*carry_end);
                if(handoff.end<joined.end-eps)offer_carry(handoff);
                auto released=handoff;
                released.end=std::max({old.end,old.frozen_through,earliest_release(s,handoff)+packet_quantum});
                if(released.end<handoff.end-eps&&safe_color_lift(s,released,released.end,&candidate))offer_carry(released);
              }
            }
            if(carrier_only)continue;
            // Merge a new down into the entry of a continuous control. One down
            // consumes one discrete object while supporting continuous ticks.
            if(discrete(o)&&!old.press) {
              auto joined=old;joined.start=a;joined.press=oi;for(auto source:c.objects)if(std::find(joined.objects.begin(),joined.objects.end(),source)==joined.objects.end())joined.objects.push_back(source);
              // Normal moving snakes keep their following geometry. A cheap
              // whole-contact stationary alternative is not a local yellow
              // exemption; simplification belongs to the verified local pass.
              joined.stationary=!moving_arc(s,joined);joined.point=placement;
              if(coarse_valid(joined)&&reserves_connected_control(s,joined)&&stable_after_valid(s,joined)&&coarse_down_safe(candidate,joined)&&(capacity(s,candidate,joined,f)&&(mode!=1||same_hand_span_ok(s,candidate,joined,f)))) {
                candidate.active[f]=joined;candidate.record_press(oi);candidate.last_press[f]=a;candidate.nominal_press[f]=o.time;
                rank(s,work_cache,candidate);next.push_back(std::move(candidate));possible=true;if(f<2)base_available=true;++searched;applied=true;
              }
            }
            if(applied)continue;
            // Two long sources can share one real continuous contact, with all
            // original ticks retained and independently replayed.
            if(!discrete(o)&&!old.press&&old.end>=a&&(!middle_or_ring||necessity.necessary_extra_sources.count(oi))) {
              auto joined=old;joined.start=std::min(old.start,a);joined.end=std::max(old.end,c.end);
              for(auto source:c.objects)if(std::find(joined.objects.begin(),joined.objects.end(),source)==joined.objects.end())joined.objects.push_back(source);joined.ticks.insert(joined.ticks.end(),c.ticks.begin(),c.ticks.end());
              // Preserve the ordinary moving prefix and share only the later
              // compatible control. Whole-episode stationarity is not required.
              joined.stationary=old.stationary&&c.stationary&&old.point==c.point;
              if(coarse_valid(joined)&&reserves_connected_control(s,joined)&&stable_after_valid(s,joined)&&coarse_down_safe(candidate,joined)&&(capacity(s,candidate,joined,f)&&(mode!=1||same_hand_span_ok(s,candidate,joined,f)))) {
                auto merged=candidate;merged.active[f]=joined;rank(s,work_cache,merged);next.push_back(std::move(merged));possible=true;
                if(f<2)base_available=true;++searched;applied=true;
              }
              auto choices=seeds(s,oi);choices.push_back(at(s,old,a));
              const auto cover=moving_arc(s,joined)?stationary_cover(s,joined.objects):std::nullopt;
              const bool identified_cover=cover&&!cover->mixed_colors;
              const auto stationary_choices=!moving_arc(s,joined)?choices:identified_cover?cover->points:std::vector<Point>{};
              if(identified_cover)for(auto source:joined.objects){
                joined.start=std::min(joined.start,s.objects[source].time);
                joined.end=std::max(joined.end,s.objects[source].end);
              }
              for(auto p:stationary_choices) {
                joined.stationary=true;joined.point=p;
                if(identified_cover&&!scoped_contact(candidate,joined))continue;
                if(coarse_valid(joined)&&reserves_connected_control(s,joined)&&stable_after_valid(s,joined)&&coarse_down_safe(candidate,joined)&&(capacity(s,candidate,joined,f)&&(mode!=1||same_hand_span_ok(s,candidate,joined,f)))) {
                  auto merged=candidate;merged.active[f]=joined;rank(s,work_cache,merged);next.push_back(std::move(merged));possible=true;if(f<2)base_available=true;++searched;applied=true;
                  if(!identified_cover)break;
                }
              }
            }
            bool keep_fresh_down_for_hold=false;
            if(applied&&o.kind=="arc"&&old.end<=o.time+eps){
              for(auto hi:s.hold_objects){
                const auto &h=s.objects[hi];
                if(!h.auxiliary&&!h.ticks.empty()&&std::abs(h.time-o.time)<=margin_ms()&&!state.started_hold_times.count(hi)){
                  keep_fresh_down_for_hold=true;break;
                }
              }
            }
            if(applied&&!keep_fresh_down_for_hold)continue;
            if(old.end>a) {
              double release=earliest_release(s,old);
              double gap=distance(at(s,old,release),at(s,c,a))>eps?margin_ms():0.;
              if(release+gap<=a&&(fallback||safe_color_lift(s,old,std::min(old.end,a-gap))))old.end=std::min(old.end,a-gap);
              else if(discrete(o)&&!old.press) {
                // Jointly postpone a control entry after a press; recheck every
                // earlier tick instead of combining independent time bounds.
                auto delayed=old;delayed.start=c.end+1;
                if(stable(s,delayed)&&(capacity(s,candidate,c,f)&&(mode!=1||same_hand_span_ok(s,candidate,c,f)))) {
                  auto inserted=candidate;inserted.active[f].reset();append(s,work_cache,inserted,c);
                  if(!coarse_valid(delayed,&inserted)||!coarse_down_safe(inserted,delayed)||(mode==1&&!same_hand_span_ok(s,inserted,delayed,f)))continue;
                  inserted.active[f]=delayed;
                  inserted.record_press(oi);inserted.last_press[f]=a;inserted.nominal_press[f]=o.time;
                  rank(s,work_cache,inserted);next.push_back(std::move(inserted));possible=true;if(f<2)base_available=true;++searched;
                }
                continue;
              } else continue;
            }
            if(!coarse_valid(old))continue;
            if(note_domain&&old.end<=a&&assess_air_transfer(design,{owners[f],at(s,old,old.end),at(s,c,a),old.end,a}).yellow){
              auto released=old;
              released.end=std::max(old.frozen_through,earliest_release(s,old)+packet_quantum);
              if(released.end<old.end&&
                 !assess_air_transfer(design,{owners[f],at(s,released,released.end),at(s,c,a),released.end,a}).yellow&&
                 coarse_valid(released)&&safe_color_lift(s,released,released.end,&candidate)){
                auto lifted=candidate;
                lifted.active[f].reset();
                append(s,work_cache,lifted,released);
                auto down=c;
                if(coarse_valid(down,&lifted)&&coarse_down_safe(lifted,down)&&capacity(s,lifted,down,f)&&
                   (mode!=1||same_hand_span_ok(s,lifted,down,f))){
                  lifted.active[f]=down;lifted.last_press[f]=down.start;
                  if(down.press){lifted.record_press(*down.press);lifted.nominal_press[f]=s.objects[*down.press].time;}
                  if(fallback)++lifted.unsafe_lifts;
                  rank(s,work_cache,lifted);next.push_back(std::move(lifted));possible=true;if(f<2)base_available=true;++searched;
                }
              }
            }
            candidate.active[f]=old;
            if(c.start-old.end<eps&&distance(at(s,old,old.end),at(s,c,c.start))>eps)continue;
          }
          if(candidate.active[f]){
            // A nominal unit tail does not finish its connected color family.
            // Previously only cuts strictly inside an episode checked this,
            // allowing a later down to silently close a still-needed owner.
            if(!fallback&&!safe_color_lift(s,*candidate.active[f],candidate.active[f]->end,note_domain?&candidate:nullptr))continue;
            append(s,work_cache,candidate,*candidate.active[f]);
            candidate.active[f].reset();
          }
          if(!coarse_valid(c,&candidate)||!coarse_down_safe(candidate,c)||!(capacity(s,candidate,c,f)&&(mode!=1||same_hand_span_ok(s,candidate,c,f))))continue;
          candidate.active[f]=c;candidate.last_press[f]=c.start;
          if(c.press){candidate.record_press(*c.press);candidate.nominal_press[f]=s.objects[*c.press].time;}
          if(fallback)++candidate.unsafe_lifts;rank(s,work_cache,candidate);next.push_back(std::move(candidate));possible=true;if(f<2)base_available=true;++searched;
          }
        }
      }
      }
      if(!possible) {auto missing=state;++missing.unresolved;missing.missing.push_back(oi);missing.cost+=proposal_parameter("unresolvedPenalty");next.push_back(std::move(missing));}
    }
    // Keep both real downs through a gray fork. Bias the two existing paths
    // toward their own regions before the first colored replay frame.
    if(mode==0&&o.kind=="arc"&&step>0&&!optional_work_exhausted()){
      const auto peer_index=order[step-1];
      const auto &peer=s.objects[peer_index];
      const int owner=arc_hand_allowed(o,owners[0])?0:1;
      if(peer.kind=="arc"&&peer.arc.color!=o.arc.color&&o.time-peer.time<=packet_quantum&&
         !arc_hand_allowed(o,owners[owner^1])&&arc_hand_allowed(peer,owners[owner^1])&&
         !arc_hand_allowed(peer,owners[owner])&&
         s.color_released(o,o.time)&&s.color_released(peer,o.time)){
        const double end=std::min(o.end,peer.end);
        const double stride=8*packet_quantum;
        double separation=o.time;
        while(separation+stride<end&&s.color_released(o,separation)&&s.color_released(peer,separation)){
          schedule_checkpoint();
          separation+=stride;
        }
        const double before_bias=std::max(o.time,separation-stride);
        const double after_bias=std::min(end,separation+stride);
        const double lead=std::max(o.time,before_bias-2*stride);
        const double join=std::min(end,after_bias+2*stride);
        const auto a=s.target(o,separation),b=s.target(peer,separation);
        const int axis=std::abs(a[0]-b[0])*ry>=std::abs(a[1]-b[1])*rx?0:1;
        const double direction=a[axis]>b[axis]?1.:-1.;
        const double bias=.8*(axis?ry:rx);
        if(lead<before_bias&&after_bias<join&&!s.color_released(o,separation)&&
           !s.color_released(peer,separation)&&std::abs(a[axis]-b[axis])>eps){
          std::size_t checked=0;
          for(const auto &parent:next){
            if(checked>=2||optional_work_exhausted()||work_limits.replayChecks-work_usage.replayChecks<2)break;
            if(!parent.active[0]||!parent.active[1])continue;
            auto split=parent;
            bool ready=true;
            for(int f:{0,1}){
              const bool own=f==owner;
              const auto &arc=own?o:peer;
              const auto id=own?oi:peer_index;
              auto &contact=*split.active[f];
              if(contact.start+(contact.press?8.:0.)>=lead||contact.frozen_at>=lead||contact.end<join||
                 std::find(contact.objects.begin(),contact.objects.end(),id)==contact.objects.end()){
                ready=false;
                break;
              }
              auto biased=[&](double time){
                auto p=s.target(arc,time);
                p[axis]+=(own?direction:-direction)*bias;
                return p;
              };
              if(!s.accepts(arc,biased(separation),separation)||
                 s.accepts(own?peer:o,biased(separation),separation)){
                ready=false;
                break;
              }
              auto route=native_contact(s,contact,0);
              const auto start=timeline_contact_point(route,lead),finish=timeline_contact_point(route,join);
              const auto from=std::lower_bound(route.path.begin(),route.path.end(),lead,[](const auto &k,double t){return k.time<t;});
              const auto to=std::upper_bound(from,route.path.end(),join,[](double t,const auto &k){return t<k.time;});
              const auto insert_at=route.path.erase(from,to);
              route.path.insert(insert_at,{{lead,start},{before_bias,biased(before_bias)},
                                           {after_bias,biased(after_bias)},{join,finish}});
              contact.frozen_route=std::make_shared<const TimelineContact>(std::move(route));
              contact.frozen_through=contact.end;
              contact.stationary=false;
              if(!valid(s,contact)){ready=false;break;}
            }
            if(!ready)continue;
            ++checked;
            const double horizon=std::max(o.end,peer.end);
            auto before=replay_candidate(parent,horizon);
            if(!before.checkpoint)continue;
            const auto previous=replay_ledger(*before.checkpoint);
            const auto old_wrong=wrong_hand(previous);
            auto damaged=[&](const Object &arc){
              return std::any_of(arc.ticks.begin(),arc.ticks.end(),[&](auto ti){
                return !previous.completed[ti]||old_wrong.count(ti);
              });
            };
            if(!damaged(o)&&!damaged(peer))continue;
            ++reacquisitions_replayed;
            auto after=replay_candidate(split,horizon);
            if(!after.checkpoint)continue;
            const auto current=replay_ledger(*after.checkpoint);
            if(!retains_native_ledger(previous,current,after.checkpoint))continue;
            const auto new_wrong=wrong_hand(current);
            if(!std::includes(old_wrong.begin(),old_wrong.end(),new_wrong.begin(),new_wrong.end()))continue;
            auto gained=[&](const Object &arc){
              return std::any_of(arc.ticks.begin(),arc.ticks.end(),[&](auto ti){
                return !previous.completed[ti]&&current.completed[ti];
              });
            };
            if(old_wrong.size()==new_wrong.size()&&!gained(o)&&!gained(peer))continue;
            rank(s,work_cache,split);
            next.push_back(std::move(split));
            ++reacquisitions_admitted;
            ++searched;
            break;
          }
        }
      }
    }
    // Spend native gap replays only when the ordinary cohort cannot consume
    // this real down. Replaying every clock/placement variant would exhaust
    // the chart's checkpoint budget before later musical domains are visited.
    const bool serial_hold=std::any_of(relaxed_gaps.begin(),relaxed_gaps.end(),[](const auto &p){return p.serial_hold;});
    if(!relaxed_gaps.empty()&&(serial_hold||std::none_of(next.begin(),next.end(),[&](const auto &state){return discrete(o)?state.covered(oi):std::find(state.missing.begin(),state.missing.end(),oi)==state.missing.end();}))){
      std::stable_sort(relaxed_gaps.begin(),relaxed_gaps.end(),[&](const auto &a,const auto &b){return a.serial_hold!=b.serial_hold?a.serial_hold:prefer(a.state,b.state);});
      std::size_t checked_gaps=0;std::set<std::pair<int,bool>> hold_boundaries;
      std::map<const State*,json> actual_hold_baselines;
      for(auto &proposal:relaxed_gaps){
        if(o.kind=="hold"&&!hold_boundaries.insert({proposal.owner,proposal.late_hold}).second)continue;
        if(checked_gaps++>=std::min<std::size_t>(width,4)||optional_work_exhausted())break;
        auto &excursion=proposal.state;
        const auto episodes=contact_view(excursion,work_cache.mirror);
        std::vector<TimelineContact> actual;actual.reserve(episodes.size());
        for(const auto &episode:episodes)actual.push_back(episode.materialize(s,actual.size()));
        ++work_usage.replayChecks;
        auto replay=replay_timeline_checkpoint(preparation.timeline,actual,proposal.horizon,excursion.replay_checkpoint,excursion.entry_checkpoint);
        if(!replay.checkpoint)continue;
        const auto observed=replay_ledger(*replay.checkpoint);
        bool retained=o.kind=="hold"?replay_hold_started(replay.checkpoint,oi):observed.consumed[oi];
        for(auto ti:proposal.retained_ticks)retained&=observed.completed[ti];
        if(!retained)continue;
        if(o.kind=="hold"){
          auto physical=[&](const State &value){json plan={{"format","execution-plan/2"},{"contacts",json::array()}};
            for(const auto &episode:contact_view(value,work_cache.mirror))
              plan["contacts"].push_back(encoded(s,*episode.contact,episode.materialize(s,plan["contacts"].size())));
            if(!solve_tool_invocations().empty())plan["techniqueInvocations"]=solve_tool_invocations();return plan;
          };
          DrcOracle native(s);auto plan=physical(excursion),report=native.assess(plan);
          auto supported=[&](const json &plan,const json &report){
            auto scope=assess_finger_scope(s,plan,necessity,report,arc_hand_violations(s,plan,report));
            return scope.value("fingerScopeSupported",false)&&scope.value("sameHandGeometryCompliant",false)&&scope.at("arcHandAssignment").value("accepted",false);
          };
          if(!supported(plan,report)){
            // A certified opening press may still carry a speculative Arc
            // tail. Release that tail before it steals an ungranted credit;
            // the unchanged opening down survives. No auxiliary duty or
            // permission is added, and fresh replay must retain every hit.
            auto released=excursion;bool changed=false;
            for(int g:work_cache.fingers)if(g>=2&&released.active[g]){
              auto press=*released.active[g];const double up=press.start+8.;
              if(!press.press||!discrete(s.objects[*press.press])||up>=press.end||up>o.time||press.frozen_through>up)continue;
              press.end=up;press.objects={*press.press};press.ticks.clear();press.stationary=true;press.entry_return=0;press.offset=Point{};
              if(!valid(s,press))continue;released.active[g].reset();append(s,work_cache,released,press);changed=true;
            }
            if(!changed)continue;auto trial=physical(released),checked=native.assess(trial);
            auto ids=[](const json &rows,const char *key){std::set<std::string> out;for(const auto &row:rows)out.insert(row.at(key));return out;};
            const auto before_hits=ids(report.at("judgmentHits"),"judgment"),after_hits=ids(checked.at("judgmentHits"),"judgment");
            const auto before_downs=ids(report.at("timelineAudit").at("physicalInputConsumptions"),"source"),after_downs=ids(checked.at("timelineAudit").at("physicalInputConsumptions"),"source");
            bool clean=checked.at("timelineAudit").at("ambiguities").empty();
            for(const auto &issue:checked.at("issues"))clean&=issue.at("rule")=="E001"||issue.at("rule")=="E006"||issue.at("rule")=="J007";
            if(!clean||!std::includes(after_hits.begin(),after_hits.end(),before_hits.begin(),before_hits.end())||!std::includes(after_downs.begin(),after_downs.end(),before_downs.begin(),before_downs.end())||!supported(trial,checked))continue;
            excursion=std::move(released);report=std::move(checked);
          }
          // Preserve actual incidental Arc credits as well as assigned ticks.
          // Source claims alone miss a gray duty earned by another controller
          // before the gap; recomposition must retain that native obligation.
          auto found=actual_hold_baselines.find(proposal.baseline.get());
          if(found==actual_hold_baselines.end())found=actual_hold_baselines.emplace(proposal.baseline.get(),native.assess(physical(*proposal.baseline))).first;
          auto ids=[](const json &rows,const char *key){std::set<std::string> out;for(const auto &row:rows)out.insert(row.at(key));return out;};
          const auto before_hits=ids(found->second.at("judgmentHits"),"judgment"),after_hits=ids(report.at("judgmentHits"),"judgment");
          const auto before_downs=ids(found->second.at("timelineAudit").at("physicalInputConsumptions"),"source"),after_downs=ids(report.at("timelineAudit").at("physicalInputConsumptions"),"source");
          if(!std::includes(after_hits.begin(),after_hits.end(),before_hits.begin(),before_hits.end())||!std::includes(after_downs.begin(),after_downs.end(),before_downs.begin(),before_downs.end()))continue;
        }
        next.push_back(std::move(excursion));++searched;if(o.kind=="hold")++native_hold_gaps_admitted;
      }
    }
    if(oi==closed_tail_source){
      // A carry that already reaches the native clearance point can keep its
      // authored path and real down. Offer an up just beyond the event.
      const auto count=next.size();
      for(std::size_t i=0;i<count&&deferred_ups<2;++i)for(int f:work_cache.fingers){
        const auto &active=next[i].active[f];
        if(deferred_ups>=2||!active||active->end!=closed_tail_clock||active->end<=active->frozen_at||
           !arc_hand_allowed(o,owners[f])||
           std::find(active->objects.begin(),active->objects.end(),oi)==active->objects.end())continue;
        const auto point=at(s,*active,closed_tail_clock);
        if(!s.accepts(o,point,closed_tail_clock))continue;
        auto delayed=*active;
        auto route=native_contact(s,delayed,0);
        delayed.end+=packet_quantum;
        route.end=delayed.end;
        route.path.push_back({delayed.end,point});
        delayed.frozen_through=delayed.end;
        delayed.frozen_route=std::make_shared<const TimelineContact>(std::move(route));
        delayed.frozen_route=work_cache.geometry(delayed).canonical;
        if(!valid(s,delayed)||!scoped_contact(next[i],delayed)||!capacity(s,next[i],delayed,f)||
           (mode==1&&!same_hand_span_ok(s,next[i],delayed,f)))continue;
        auto variant=next[i];
        variant.active[f]=std::move(delayed);
        rank(s,work_cache,variant);
        next.push_back(std::move(variant));
        ++deferred_ups;
        ++searched;
      }
    }
    }catch(const ScheduleProbeLimit &limit){
      if(limit.deadline)generation_deadline=true;
    }
    if(next.empty()&&!generation_deadline){
      next=beam;
      for(auto &state:next){++state.unresolved;state.missing.push_back(oi);}
    }
    for(auto &state:next)verify_hidden_holds(state,o.time,false);
    return next;
  };
  auto flush_hold_tails=[&](std::vector<State> pool,double horizon,std::size_t limit){
    for(int iter=0;iter<12;++iter){
      const bool due=std::any_of(pool.begin(),pool.end(),[&](const State &st){
        return std::any_of(st.hold_tails.begin(),st.hold_tails.end(),[&](const HoldTail &ht){return ht.earliest<=horizon;});
      });
      if(!due)break;
      std::vector<State> next_pool;
      const double min_tx=1000*cost_parameter("minimumTransferSeconds");
      for(auto &st:pool){
        auto it=std::find_if(st.hold_tails.begin(),st.hold_tails.end(),[&](const HoldTail &ht){return ht.earliest<=horizon;});
        if(it==st.hold_tails.end()){next_pool.push_back(std::move(st));continue;}
        const HoldTail tail=*it;
        State base_state=st;
        base_state.hold_tails.erase(base_state.hold_tails.begin()+(it-st.hold_tails.begin()));
        const auto &o_hold=s.objects[tail.hold];
        const double first_tick_t=tail.ticks.empty()?tail.end:s.ticks[tail.ticks.front()].time;
        bool produced=false;
        // (A) Re-press tail on a free (or cleanly finished) finger
        for(int fi:work_cache.fingers){
          if(fi>=2&&necessity.eligible_extra_sources.count(tail.hold)==0)continue;
          const bool middle_ok=fi==2||fi==3;
          if(middle_ok&&!necessity.shared_middle_hold_sources.count(tail.hold)&&!necessity.necessary_extra_sources.count(tail.hold))continue;
          if(fi>=2&&fi!=6&&fi!=7&&!middle_ok&&necessity.thumb_only_extra_sources.count(tail.hold)&&!necessity.necessary_extra_sources.count(tail.hold))continue;
          if(fi>=2&&!mode)continue;
          std::vector<Interval> segs;
          if(fi>=2&&preparation.tool_fingers[tail.hold]<0&&!preparation.continuous_quotas.at(tail.hold).empty())
            segs=continuous_segments_for(tail.hold,fi);
          double seg_lo=tail.earliest,seg_hi=tail.end;
          if(!segs.empty()){
            bool found_seg=false;
            for(const auto &w:segs)if(w[1]>first_tick_t-eps&&w[0]<=first_tick_t+margin_ms()&&w[1]>=tail.earliest-eps){
              seg_lo=std::max(tail.earliest,w[0]);seg_hi=std::min(tail.end,w[1]);found_seg=true;break;
            }
            if(!found_seg)continue;
          }
          auto try_press=[&](State cand,double t_down){
            if(t_down>first_tick_t-eps||t_down>=seg_hi-eps)return;
            if(fi>=2&&preparation.tool_fingers[tail.hold]<0&&!preparation.continuous_quotas.at(tail.hold).empty()){
              if(continuous_limit_at(tail.hold,fi,t_down+eps,0)<1)return;
            }
            Contact tc;tc.owner=fi;tc.start=t_down;tc.end=seg_hi;tc.stationary=true;
            tc.point=s.accepts(o_hold,tail.point,t_down)?tail.point:o_hold.point;
            tc.objects={tail.hold};
            std::vector<std::size_t> rem_ticks;
            for(auto ti:tail.ticks)(s.ticks[ti].time<=tc.end+eps?tc.ticks:rem_ticks).push_back(ti);
            if(tc.ticks.empty()||!valid(s,tc)||!scoped_contact(cand,tc)||!capacity(s,cand,tc,fi))return;
            if(mode==1&&!same_hand_span_ok(s,cand,tc,fi))return;
            cand.active[fi]=tc;cand.last_press[fi]=tc.start;
            if(!rem_ticks.empty())cand.hold_tails.push_back({tail.hold,std::move(rem_ticks),tc.end-margin_ms(),tail.end,tail.point});
            rank(s,work_cache,cand);next_pool.push_back(std::move(cand));produced=true;
          };
          if(!base_state.active[fi]){
            double t_down=std::min(first_tick_t-1.,std::max(seg_lo,base_state.finalized[fi]?base_state.finalized[fi]->end+min_tx:seg_lo));
            try_press(base_state,t_down);
          }else{
            const auto &old=*base_state.active[fi];
            if(old.end<=seg_lo+eps){
              auto cand=base_state;append(s,work_cache,cand,old);cand.active[fi].reset();
              try_press(std::move(cand),std::min(first_tick_t-1.,std::max(seg_lo,old.end+(fi<2?min_tx:0.))));
            }else if(fi<2&&!old.ticks.empty()&&s.ticks[old.ticks.back()].time<=first_tick_t-min_tx){
              const double r=std::max(old.frozen_through,earliest_release(s,old)+packet_quantum);
              if(r<old.end&&r+min_tx<first_tick_t&&safe_color_lift(s,old,r,&base_state)){
                auto lifted=old;lifted.end=r;
                if(valid(s,lifted)){
                  auto cand=base_state;cand.active[fi].reset();append(s,work_cache,cand,lifted);
                  try_press(std::move(cand),std::min(first_tick_t-1.,std::max(seg_lo,r+min_tx)));
                }
              }
            }
          }
        }
        // (B) Cover tail gap via an active base Arc/Hold contact with smooth box-clamp path
        for(int fi=0;fi<2;++fi){
          if(!base_state.active[fi])continue;
          const auto &old=*base_state.active[fi];
          if(old.start>tail.earliest+eps||old.end<first_tick_t-eps)continue;
          double next_lo=tail.end+1.;
          for(const auto &w:continuous_segments_for(tail.hold,fi+6))
            if(w[0]>tail.earliest+margin_ms()&&w[0]<next_lo)next_lo=w[0];
          const double gap_lo=tail.earliest,gap_hi=std::min(old.end,next_lo);
          if(gap_hi<=gap_lo+eps)continue;
          std::vector<std::size_t> gap_ticks,after_ticks;
          for(auto ti:tail.ticks)(s.ticks[ti].time<=gap_hi+eps?gap_ticks:after_ticks).push_back(ti);
          if(gap_ticks.empty())continue;
          const double ramp_in=std::max(std::max(old.start,old.frozen_through+eps),gap_lo-25.);
          const double ramp_out=std::min(old.end,gap_hi+25.);
          auto clamp_hold=[&](Point p){
            return Point{std::clamp(p[0],o_hold.point[0]-.25+2e-12,o_hold.point[0]+.25-2e-12),std::min(p[1],5.5/8.5-2e-12)};
          };
          auto pt_at=[&](double t){
            const Point base_p=at(s,old,t);
            const Point held_p=clamp_hold(base_p);
            double u=1.;
            if(t<gap_lo)u=(gap_lo>ramp_in+eps)?std::clamp((t-ramp_in)/(gap_lo-ramp_in),0.,1.):1.;
            else if(t>gap_hi)u=(ramp_out>gap_hi+eps)?std::clamp(1.-(t-gap_hi)/(ramp_out-gap_hi),0.,1.):1.;
            return Point{base_p[0]+u*(held_p[0]-base_p[0]),base_p[1]+u*(held_p[1]-base_p[1])};
          };
          bool ok=true;
          for(double t=ramp_in;t<=ramp_out+eps&&ok;t+=10.){
            const double tc=std::min(t,ramp_out);const Point pt=pt_at(tc);
            for(auto obj:old.objects)if(s.present(s.objects[obj],tc)&&!s.accepts(s.objects[obj],pt,tc)){ok=false;break;}
            if(ok&&tc>=gap_lo-eps&&tc<=gap_hi+eps&&!s.accepts(o_hold,pt,tc))ok=false;
          }
          for(auto ti:gap_ticks){const double tt=s.ticks[ti].time;if(!s.accepts(o_hold,pt_at(tt),tt))ok=false;}
          for(auto ti:old.ticks){const double tt=s.ticks[ti].time;if(tt>=ramp_in-eps&&tt<=ramp_out+eps&&!s.accepts(s.objects[s.ticks[ti].object],pt_at(tt),tt))ok=false;}
          if(!ok)continue;
          Contact merged=old;
          if(std::find(merged.objects.begin(),merged.objects.end(),tail.hold)==merged.objects.end())merged.objects.push_back(tail.hold);
          merged.ticks.insert(merged.ticks.end(),gap_ticks.begin(),gap_ticks.end());
          merged.stationary=false;
          TimelineContact route=native_contact(s,merged,0);
          route.path.clear();
          if(old.frozen_route)for(const auto &k:old.frozen_route->path){if(k.time>=ramp_in-eps)break;route.path.push_back(k);}
          else for(double t=old.start;t<ramp_in-eps;t+=packet_quantum)route.path.push_back({t,at(s,old,t)});
          for(double t=ramp_in;t<ramp_out-eps;t+=packet_quantum)route.path.push_back({t,pt_at(t)});
          route.path.push_back({ramp_out,pt_at(ramp_out)});
          merged.frozen_through=ramp_out;
          merged.frozen_route=std::make_shared<const TimelineContact>(std::move(route));
          merged.frozen_route=work_cache.geometry(merged).canonical;
          if(!valid(s,merged)||!scoped_contact(base_state,merged)||!capacity(s,base_state,merged,fi))continue;
          if(mode==1&&!same_hand_span_ok(s,base_state,merged,fi))continue;
          auto cand=base_state;cand.active[fi]=merged;
          if(!after_ticks.empty())cand.hold_tails.push_back({tail.hold,std::move(after_ticks),gap_hi,tail.end,tail.point});
          rank(s,work_cache,cand);next_pool.push_back(std::move(cand));produced=true;
        }
        if(!produced){
          double next_clock=tail.end+1.;
          for(int fi=0;fi<2;++fi)if(base_state.active[fi]&&base_state.active[fi]->end>tail.earliest+eps)
            next_clock=std::min(next_clock,base_state.active[fi]->end);
          for(const auto &w:continuous_segments_for(tail.hold,6))if(w[0]>tail.earliest+eps)next_clock=std::min(next_clock,w[0]);
          if(first_tick_t>tail.earliest+eps&&first_tick_t+packet_quantum<next_clock)
            next_clock=first_tick_t+packet_quantum;
          std::vector<std::size_t> skipped,rem;
          for(auto ti:tail.ticks)(s.ticks[ti].time<=next_clock+eps?skipped:rem).push_back(ti);
          if(skipped.empty()&&!rem.empty()){skipped.push_back(rem.front());rem.erase(rem.begin());}
          if(!skipped.empty()){++base_state.unresolved;base_state.missing.push_back(tail.hold);}
          if(!rem.empty())base_state.hold_tails.push_back({tail.hold,std::move(rem),next_clock,tail.end,tail.point});
          next_pool.push_back(std::move(base_state));
        }
      }
      if(next_pool.empty())break;
      pool=prune(std::move(next_pool),limit);
    }
    return pool;
  };
  const auto candidate_multiplier=prefix_rules.at("candidateMultiplier").get<std::size_t>();
  for(std::size_t step=0;step<order.size();++step){
    if(live_telemetry_enabled()){
      const auto &note=s.objects[order[step]];
      live_set_note_progress(step+1,order.size(),note.id,note.kind,note.time,beam.size());
    }
    beam=flush_hold_tails(std::move(beam),s.objects[order[step]].time,base_width);
    prefix_ranking=false;
    if(solve_expired(schedule_solve_reserve)||(mapped_budget&&mapped_budget->states>=mapped_budget->maximum_states)){
      generation_deadline=true;
      break;
    }
    const auto begin=step;
    const bool coupled=note_domain&&coupled_packet[begin];
    const auto end=coupled?packet_end[begin]:begin+1;
    const bool low_risk=congestion_enabled&&!packet_risks[begin];
    std::vector<State> next;
    if(!coupled){
      ScheduleProbeBudget probes;
      next=expand_source(step,beam);
    }else{
      // A packet schedules complete branches under the existing checkpoint
      // and probe allowances. Only a single branch's children are live at
      // each depth, so four downs plus continuous heads cannot multiply the
      // chart frontier or fill memory with unfinished combinations.
      {
        ScheduleProbeBudget probes;
        const auto allowance=base_width*candidate_multiplier;
        std::unordered_set<std::uint64_t> completed;
        std::vector<State> incomplete;
        auto expand_packet=[&](auto &&expand,std::size_t action,State parent,std::size_t stop,int unresolved_on_entry)->void{
          if(next.size()>=stop||generation_deadline||probes.probes>=maximum_schedule_probes)return;
          if(action==end){
            if(!completed.insert(signature(parent,true,true)).second)return;
            if(parent.unresolved==unresolved_on_entry)next.push_back(std::move(parent));
            else if(incomplete.size()<allowance)incomplete.push_back(std::move(parent));
            return;
          }
          std::vector<State> entry;
          entry.push_back(std::move(parent));
          auto children=expand_source(action,entry);
          rank_pool(children,stop-next.size());
          if(four_down_carry_clock[action]){
            const auto oi=order[action];
            const auto &source=s.objects[oi];
            auto carry_allocation=[&](const State &row){
              if(source.kind=="sky")
                return std::any_of(row.active.begin(),row.active.begin()+2,[&](const auto &contact){
                  return contact&&contact->press==oi;
                });
              if(source.kind=="tap")
                return std::any_of(row.active.begin()+6,row.active.end(),[&](const auto &contact){
                  return contact&&contact->press==oi;
                });
              if(source.kind!="arc")return false;
              return std::any_of(row.active.begin()+6,row.active.end(),[&](const auto &contact){
                return contact&&contact->press&&s.objects[*contact->press].kind=="tap"&&
                  std::abs(s.objects[*contact->press].time-*four_down_carry_clock[action])<=packet_quantum&&
                  std::find(contact->objects.begin(),contact->objects.end(),oi)!=contact->objects.end();
              });
            };
            std::stable_partition(children.begin(),children.end(),carry_allocation);
          }
          std::unordered_set<std::uint64_t> identical,allocations;
          std::vector<std::size_t> distinct,phases;
          for(std::size_t i=0;i<children.size();++i)if(identical.insert(signature(children[i],true,true)).second){
            auto &queue=allocations.insert(allocation_signature(children[i])).second?distinct:phases;
            queue.push_back(i);
          }
          for(const auto *queue:{&distinct,&phases})for(auto i:*queue){
            if(next.size()>=stop||generation_deadline||probes.probes>=maximum_schedule_probes)return;
            expand(expand,action+1,std::move(children[i]),stop,unresolved_on_entry);
          }
        };
        try{
          for(std::size_t i=0;i<beam.size()&&next.size()<allowance&&!generation_deadline;++i){
            const auto remaining=beam.size()-i;
            const auto share=(allowance-next.size()+remaining-1)/remaining;
            // A dead-end allocation must leave room for another finger
            // assignment of the same packet before spending the exit quota.
            expand_packet(expand_packet,begin,beam[i],next.size()+share,beam[i].unresolved);
          }
        }catch(const ScheduleProbeLimit &limit){
          if(limit.deadline)generation_deadline=true;
        }
        if(next.size()>=allowance||probes.probes>=maximum_schedule_probes)++packet_replays_deferred;
        if(next.empty())next=std::move(incomplete);
      }
      if(next.empty()&&!generation_deadline){
        // The optional packet can spend its probe allowance before finding
        // a complete leaf. Keep the ordinary chronology for those Sources.
        next=beam;
        for(auto action=begin;action<end&&!generation_deadline;++action){
          std::vector<State> fallback;
          {
            ScheduleProbeBudget fallback_probes;
            fallback=expand_source(action,next);
          }
          next=prune(std::move(fallback),width);
        }
      }
      step=end-1;
    }
    if(generation_deadline||next.empty())break;
    const auto oi=order[step];
    const auto &o=s.objects[oi];
    const int mf_segment=mode==1?segment_at(o.time):-1;
    in_multi_region=mf_segment>=0;
    bool group_end=coupled||step+1==order.size()||s.objects[order[step+1]].time!=o.time;
    const bool mf_exit=mode==1&&mf_segment>=0&&(step+1==order.size()||segment_at(s.objects[order[step+1]].time)!=mf_segment);
    bool mf_checkpoint=false;
    if(mf_exit&&prefix_limit>0)for(int k=0;k<prefix_limit;++k){
      auto selected=prefix_limit==1?mf_segments.size()-1:std::size_t(k)*(mf_segments.size()-1)/std::size_t(prefix_limit-1);
      if(selected==std::size_t(mf_segment)){mf_checkpoint=true;break;}
    }
    // The owning musical Macro has its own calendar. A whole-chart MF
    // segment may end several Macros later and must not suppress its checks.
    const bool acquisition_due=acquisition_checkpoints.count(step)>0;
    const bool prefix_due=note_domain?(acquisition_due||step+1-last_checkpoint>=prefix_stride||step+1==order.size()):
      (mode==1?mf_checkpoint:step+1-last_checkpoint>=prefix_stride);
    const bool regular_checkpoint=prefix_limit>0&&group_end&&prefix_due&&checkpoints<std::size_t(prefix_limit);
    const auto replay_allowance=width*candidate_multiplier;
    if((coupled||regular_checkpoint)&&!solve_expired(schedule_solve_reserve)){
      if(!coupled)next=prune(std::move(next),replay_allowance);
      if(mode==1&&!coupled)std::stable_sort(next.begin(),next.end(),prefer);
      // All simultaneous heads have been offered. Replay their acquisition
      // before pruning the choices needed by the next real input group.
      const double acquisition_shoulder=(risk_directed||settings.contains("_nativeAcquisitionSources"))?
        judgment::definition("judgment").at("dye").at("replayStepMs").get<double>():judgment_parameter("earlyLostMs")+margin_ms();
      const double raw_horizon=acquisition_due?(step+1<order.size()?s.objects[order[step+1]].time-acquisition_shoulder:note_domain->phrase->end):
        mode==1&&!note_domain?mf_segments[mf_segment][1]:o.time-judgment_parameter("earlyLostMs")-margin_ms();
      const double replay_through=coupled?std::max(raw_horizon,o.time+judgment_parameter("bigPureMs")+packet_quantum):raw_horizon;
      const double horizon=note_domain?std::min(replay_through,note_domain->phrase->end):replay_through;
      const auto safe_before=std::min(horizon,o.time-judgment_parameter("earlyLostMs")-margin_ms());
      double fixed_before=safe_before,stable_fixed_before=safe_before;
      for(const auto &v:next){
        auto &before=v.pool==BeamPool::Conservative?stable_fixed_before:fixed_before;
        for(const auto &active:v.active)if(active)before=std::min(before,
          active->frozen_route?std::max(active->start,active->frozen_at):active->start);
      }
      // Commit a checkpoint atomically: comparing different replay horizons
      // would favor states that happened to escape the shared deadline.
      auto prefix_started=std::chrono::steady_clock::now();bool complete=true;
      const double remaining=std::max(0.,64.-schedule_solve_reserve);
      const double slice=mode==1?std::min(remaining,std::max(.75,remaining/std::max(1,prefix_limit-int(checkpoints)))):remaining;
      std::map<std::string,std::size_t> dye_histories,replay_histories;
      std::map<int,std::string> required_hands;
      try{RepairBudget budget(slice);
      replay_prefix_cohort(next,horizon,[&](State &state,double horizon){
        repair_checkpoint();
        const auto route=contact_view(state,work_cache.mirror);
        std::vector<TimelineContact> actual;actual.reserve(route.size());
        for(const auto &episode:route)actual.push_back(episode.materialize(s,actual.size()));
        const bool had_checkpoint=bool(state.replay_checkpoint);
        ++prefix_calls;++work_usage.replayChecks;
        auto result=replay_timeline_checkpoint(preparation.timeline,actual,horizon,state.replay_checkpoint,state.entry_checkpoint);
        const auto before=state.pool==BeamPool::Conservative?stable_fixed_before:fixed_before;
        prefix_steps+=result.steps;prefix_reused_steps+=result.reusedSteps;
        prefix_without_reuse+=had_checkpoint&&result.reusedSteps==0;
        prefix_fallbacks+=result.reusedFallback;
        state.replay_checkpoint=result.checkpoint;
        if(retain_pools){
          auto [it,inserted]=dye_histories.emplace(replay_identity(state.replay_checkpoint,true),next_dye_history);
          if(inserted)++next_dye_history;
          state.dye_history=it->second;
        }
        if(state_aware){
          // Each cohort shares one horizon. Intern exact native ledgers once;
          // its descendants only need the resulting identity class.
          const auto id=replay_histories.size()+1;
          state.replay_identity_class=replay_histories.emplace(replay_identity(state.replay_checkpoint,false),id).first->second;
        }
        const auto facts=replay_prefix_facts(preparation.timeline,result,before,horizon);
        const auto witnessed=preparation.witnessed_tools(facts,actual);
        state.prefix_errors=facts.errors;
        state.fixed_prefix_errors=facts.fixed_errors;
        state.prefix_retained_judgments_missing=missing_retained_judgments(result.checkpoint,horizon);
        state.prefix_hand_events=0;
        if(!closed_tail_judgment.empty())
          state.prefix_tail_judged=replay_judgment_before(state.replay_checkpoint,closed_tail_judgment,horizon);
        std::set<std::pair<int,int>> seen;
        auto observe=[&](const auto &event){
          if(event.color_released)return;
          const auto color=int(s.objects[event.object].arc.color);
          auto hand=required_hands.find(color);
          if(hand==required_hands.end())hand=required_hands.emplace(color,required_arc_hand(color)).first;
          if(hand->second.empty()||event.finger.substr(0,1)==hand->second||preparation.tool_exempts(event,witnessed))return;
          ++state.prefix_hand_events;
          if(!seen.emplace(event.contact,color).second)return;
          ++state.prefix_errors;
          if(event.time<before-eps)++state.fixed_prefix_errors;
        };
        for(const auto &event:facts.arc_judgments)observe(event);
        if(mode==1&&state.replay_checkpoint){
          const auto scope=assess_prefix_finger_scope(s,necessity,actual,*state.replay_checkpoint,horizon,
            preparation.witnessed_certificates(witnessed));
          state.prefix_errors+=!scope.supported+!scope.geometry_compliant;
        }
      });
      }catch(const RepairDeadlineReached &){complete=false;}
      prefix_seconds+=std::chrono::duration<double>(std::chrono::steady_clock::now()-prefix_started).count();
      if(complete){
        prefix_ranking=true;
        tail_checkpoint_completed|=horizon>closed_tail_clock;
        if(tail_checkpoint_completed)
          tail_replayed_hits+=std::count_if(next.begin(),next.end(),[](const State &candidate){return candidate.prefix_tail_judged;});
      }else ++aborted_checkpoints;
      if(regular_checkpoint){++checkpoints;last_checkpoint=step+1;}
    }
    if(settings.value("diagnosticPhraseStates",false)&&note_domain&&o.kind=="hold"){
      json counts=json::object();for(int f:work_cache.fingers){std::size_t n=0;for(const auto &v:next)if(v.active[f]&&std::find(v.active[f]->objects.begin(),v.active[f]->objects.end(),oi)!=v.active[f]->objects.end())++n;counts[owners[f]]=n;}
      std::cerr<<json{{"stage","phrase-hold-candidates-before-prune"},{"phrase",note_domain->phrase->id},{"source",oi},{"fingers",counts},{"beamWidth",width}}.dump()<<'\n';
    }
    beam=prune(std::move(next),width);
    if(settings.value("diagnosticPhraseStates",false)){
      json rows=json::array();for(const auto &v:beam){json active=json::array();
        for(const auto &c:v.active)if(c)active.push_back({{"finger",owners[c->owner]},{"start",c->start},{"end",c->end},{"press",c->press?json(*c->press):json(nullptr)},{"objects",c->objects},{"point",c->point}});
        std::vector<std::size_t> covered;
        for(auto i:s.discrete_order)if(v.covered(i))covered.push_back(i);
        std::sort(covered.begin(),covered.end());
        rows.push_back({{"covered",covered},{"unresolved",v.unresolved},{"prefixErrors",v.prefix_errors},{"fixedErrors",v.fixed_prefix_errors},{"active",active}});
      }
      std::cerr<<(json{{"stage","phrase-note-states"},{"phrase",note_domain?json(note_domain->phrase->id):json(nullptr)},{"source",oi},{"rows",rows}}.dump()+"\n");
    }
    visited_objects=step+1;
    if(low_risk)low_risk_sources+=end-begin;
    else full_search_sources+=end-begin;
    if(begin==0||packet_end[begin-1]==begin){
      if(low_risk)++low_risk_packets;
      else ++full_search_packets;
      if(congestion_enabled)for(std::size_t i=0;i<risk_packets.size();++i)
        if(packet_risks[begin]&(1u<<i))++risk_packets[i];
    }
  }
  beam=flush_hold_tails(std::move(beam),std::numeric_limits<double>::infinity(),base_width);
  for(auto &state:beam)verify_hidden_holds(state,std::numeric_limits<double>::infinity(),true);
  timings.mark("beam-generation");
  json planning_windows_audit=json::array();std::size_t max_window_states=0;double max_window_seconds=0;
  if(joint)for(const auto &[oi,budget]:window_budgets){
    max_window_states=std::max(max_window_states,budget.states);max_window_seconds=std::max(max_window_seconds,budget.seconds);
    json members=json::array(),peers=json::array(),shares=json::array();std::set<std::size_t> boundary;
    double lo=std::numeric_limits<double>::infinity(),hi=-lo;
    for(auto source:budget.members){members.push_back(s.objects[source].id);lo=std::min(lo,s.objects[source].time-margin_ms());hi=std::max(hi,s.objects[source].end);
      for(auto peer:work_cache.coupled_peers[source])if(!budget.members.count(peer))boundary.insert(peer);
    }
    for(auto peer:boundary)peers.push_back(s.objects[peer].id);
    for(const auto &[source,count]:budget.source_states)shares.push_back({{"source",s.objects[source].id},{"states",count}});
    if(budget.members.empty())continue;
    planning_windows_audit.push_back({{"source",s.objects[oi].id},{"plannedSources",members},{"boundaryControllers",peers},{"windowMs",{lo,hi}},
      {"closure","whole-Source span of coupled head controllers; ongoing peers fixed; one shared state/time cap"},{"sourceStates",shares},
      {"states",budget.states},{"seconds",budget.seconds},{"stateLimit",budget.limit},{"secondLimit",budget.maximum},
      {"shapePolicy","complete authored curve; only rigid translation; no stationarity or amplitude reduction"}});
  }
  if(note_domain){
    const bool probe_budget_exhausted=generation_deadline||placement_deadline||
      optional_work_exhausted()||(mapped_budget&&mapped_budget->states>=mapped_budget->maximum_states);
    PnrFinalization completion;
    auto &domain=*note_domain;const auto &phrase=*domain.phrase;
    const double seam=phrase.end-std::max(judgment_parameter("bigPureMs"),judgment_parameter("earlyLostMs"))-margin_ms();
    using Quality=std::tuple<std::size_t,std::size_t,std::size_t,bool,bool,std::size_t,double,double,double>;
    std::vector<std::pair<Quality,PhraseAlternative>> checked;
    std::size_t boundary_steps=0,boundary_reused_steps=0,boundary_fallbacks=0;
    bool deferred_at_boundary=false;
    if(closed_tail_source<s.objects.size()&&beam.size()>1&&!solve_expired(schedule_solve_reserve)){
      const auto &arc=s.objects[closed_tail_source];
      // A late continuation can recreate the old up after an earlier
      // checkpoint earned the tail. Reserve one existing final replay for
      // the same finished route with its up moved past clearance.
      const auto &parent=beam.front();
      const auto chronological=contacts(parent,work_cache.mirror);
      auto editable=[&](const Contact &contact){
        if(contact.end!=closed_tail_clock||contact.end<=contact.frozen_at||
           !arc_hand_allowed(arc,owners[contact.owner])||
           std::find(contact.objects.begin(),contact.objects.end(),closed_tail_source)==contact.objects.end()||
           !s.accepts(arc,at(s,contact,closed_tail_clock),closed_tail_clock))return false;
        return std::none_of(chronological.begin(),chronological.end(),[&](const auto &peer){
          return peer.owner==contact.owner&&peer.start>=contact.end&&peer.start<contact.end+packet_quantum;
        });
      };
      const auto contact=std::find_if(chronological.begin(),chronological.end(),editable);
      if(contact!=chronological.end()){
        auto delayed=*contact;
        const auto point=at(s,delayed,delayed.end);
        auto route=native_contact(s,delayed,0);
        delayed.end+=packet_quantum;
        route.end=delayed.end;
        route.path.push_back({delayed.end,point});
        delayed.frozen_through=delayed.end;
        delayed.frozen_route=std::make_shared<const TimelineContact>(std::move(route));
        if(valid(s,delayed)){
          auto variant=parent;
          auto same_episode=[&](const Contact &value){
            return value.owner==contact->owner&&value.start==contact->start&&value.end==contact->end;
          };
          if(auto &active=variant.active[contact->owner];active&&same_episode(*active))active=delayed;
          else{
            variant.trace.reset();
            variant.finalized={};
            variant.closed_work=variant.closed_speed_excess=0;
            variant.closed_wrong_hand_touches=variant.closed_endpoint_down_risks=0;
            variant.closed_posture=0;
            std::vector<const Contact*> closed;
            for(auto trace=parent.trace;trace;trace=trace->previous)closed.push_back(&trace->contact);
            for(auto it=closed.rbegin();it!=closed.rend();++it)
              append(s,work_cache,variant,same_episode(**it)?delayed:**it);
          }
          rank(s,work_cache,variant);
          beam.back()=std::move(variant);
          deferred_at_boundary=true;
        }
      }
    }
    for(auto &state:beam){
      const auto actual=contact_view(state,work_cache.mirror);
      std::vector<TimelineContact> replay_contacts;
      replay_contacts.reserve(actual.size());
      json cs=json::array();
      for(const auto &episode:actual){
        replay_contacts.push_back(episode.materialize(s,replay_contacts.size()));
        cs.push_back(encoded(s,*episode.contact,replay_contacts.back()));
      }
      json plan={{"format","execution-plan/2"},{"contacts",cs}};
      if(!solve_tool_invocations().empty())plan["techniqueInvocations"]=solve_tool_invocations();
      ++work_usage.replayChecks;auto boundary=replay_timeline_checkpoint(preparation.timeline,replay_contacts,seam,state.replay_checkpoint,state.entry_checkpoint);
      const double checked_until=phrase.end+margin_ms();
      ++work_usage.replayChecks;
      auto replay=replay_timeline_checkpoint(preparation.timeline,replay_contacts,checked_until,boundary.checkpoint);
      boundary_steps+=boundary.steps+replay.steps;
      boundary_reused_steps+=boundary.reusedSteps+replay.reusedSteps;
      boundary_fallbacks+=boundary.reusedFallback;
      const auto observed=replay.checkpoint?std::optional<TimelineLedgerView>(replay_ledger(*replay.checkpoint)):std::nullopt;
      std::size_t missed=0,errors=0,closed_missing=0;json missing=json::array(),defects=json::array();std::set<std::string> missed_duties;
      double earliest_blocker=std::numeric_limits<double>::infinity();
      double earliest_closed_time=std::numeric_limits<double>::infinity();
      std::optional<std::size_t> earliest_closed_source;
      auto closed_duty=[&](bool closed,double nominal,std::size_t object){
        if(closed){
          ++closed_missing;
          earliest_blocker=std::min(earliest_blocker,nominal);
          if(nominal<earliest_closed_time){earliest_closed_time=nominal;earliest_closed_source=object;}
        }
      };
      for(std::size_t ti=0;ti<s.ticks.size();++ti)if(s.ticks[ti].time<phrase.end&&(!domain.entries.empty()||s.ticks[ti].time>=phrase.begin)&&(!observed||!observed->completed[ti])){
        ++missed;missed_duties.insert("tick:"+s.ticks[ti].id);if(missing.size()<12)missing.push_back({{"tick",s.ticks[ti].id},{"source",s.objects[s.ticks[ti].object].id},{"nominal",s.ticks[ti].time}});
        const auto windows=s.windows(s.ticks[ti]);
        closed_duty(std::none_of(windows.begin(),windows.end(),[&](auto w){return w[1]>=checked_until;}),s.ticks[ti].time,s.ticks[ti].object);
      }
      for(const auto &o:s.objects)if(o.time<phrase.end&&(!domain.entries.empty()||o.time>=phrase.begin)){
        if(discrete(o)&&(!observed||!observed->consumed[&o-s.objects.data()])){++missed;missed_duties.insert("down:"+o.id);closed_duty(o.time+judgment_parameter("lateWindowMs")<checked_until,o.time,&o-s.objects.data());}
        else if(o.kind=="hold"&&!replay_hold_started(replay.checkpoint,&o-s.objects.data())){++missed;missed_duties.insert("hold:"+o.id);closed_duty(o.end<checked_until,o.time,&o-s.objects.data());}
      }
      std::set<std::string> local_sources;for(auto oi:phrase.notes)local_sources.insert(s.objects[oi].id);
      for(auto oi:phrase.incoming_carry)local_sources.insert(s.objects[oi].id);
      auto record_issue=[&](const TimelineIssue &issue){
        if(std::string_view(issue.rule)=="J007"||issue.end>=phrase.end)return;
        if(domain.entries.empty()&&std::none_of(issue.sources.begin(),issue.sources.end(),[&](const auto &id){return local_sources.count(id);}))return;
        ++errors;
        defects.push_back({{"rule",issue.rule},{"reason",issue.reason},{"startMs",issue.start},{"endMs",issue.end},{"sources",issue.sources}});
      };
      if(observed)for(const auto &issue:observed->issues)record_issue(issue);
      json causal_issues=json::array(),causal_dye=json::array();
      if(observed&&earliest_closed_source&&s.objects[*earliest_closed_source].kind=="arc"){
        const int color=s.objects[*earliest_closed_source].arc.color;
        for(const auto &event:observed->dye)if(event.color==color&&
            (std::string_view(event.kind)=="cooldown-start"||std::string_view(event.kind)=="group-cooldown-clear"))
          causal_dye.push_back({{"color",color},{"kind",event.kind},{"timeMs",event.time}});
      }
      for(auto ti:preparation.timeline.tick_order){
        const auto &tick=s.ticks[ti];
        if(tick.time>=phrase.end)break;
        if(tick.end>=checked_until-eps||(observed&&observed->completed[ti]))continue;
        const auto &source=s.objects[tick.object];
        const bool blocked=observed&&source.kind=="arc"&&observed->spatially_seen[ti];
        if(blocked&&earliest_closed_source==tick.object)causal_issues.push_back({{"rule","E006"},{"sources",{source.id,tick.id}}});
        record_issue({blocked?"E006":"E001",blocked?"Continuous geometry was available but global dye/cooldown prevented the judgment":
          replay_contacts.empty()?"Missing judgment":"Missing judgment on the common timeline",tick.time,tick.end,{source.id,tick.id}});
      }
      const auto facts=replay_prefix_facts(preparation.timeline,replay,checked_until,checked_until+2*eps);
      const auto witnessed=preparation.witnessed_tools(facts,replay_contacts);
      std::set<std::pair<int,int>> wrong;
      std::set<int> wrong_acquisitions;
      json causal_events=json::array();
      auto observe=[&](const TimelineArcObservation &event,const char *evidence){
        const auto &source=s.objects[event.object];
        const int color=int(source.arc.color);
        const auto &hand=required_arc_hand(color);
        if(event.color_released||hand.empty()||event.finger.substr(0,1)==hand||
           preparation.tool_exempts(event,witnessed))return;
        json observation={{"contact",replay_contacts[event.contact].id},{"finger",event.finger},{"color",color},
          {"requiredHand",hand},{"timeMs",event.time},{"source",source.id},{"evidence",evidence}};
        if(std::string_view(evidence)=="actual-dye-acquisition"){
          if(wrong_acquisitions.insert(event.contact).second)causal_events.push_back(std::move(observation));
          return;
        }
        if(!wrong.emplace(event.contact,color).second)return;
        ++errors;
        causal_events.push_back(observation);
        defects.push_back(std::move(observation));
      };
      for(const auto &event:facts.arc_acquisitions)observe(event,"actual-dye-acquisition");
      for(const auto &event:facts.arc_judgments)observe(event,"actual-arc-judgment");
      if(observed)for(const auto &event:observed->ambiguities){
        ++errors;
        const auto &c=observed->contacts;
        if(event.other_source)
          defects.push_back({{"kind","simultaneous-color-priority"},{"timeMs",event.time},
            {"sources",{s.objects[event.source].id,s.objects[*event.other_source].id}},{"contact",c[event.contact].id}});
        else
          defects.push_back({{"kind","simultaneous-touch-priority"},{"timeMs",event.time},{"source",s.objects[event.source].id},
            {"color",event.color},{"contacts",{c[event.contact].id,c[event.other_contact].id}}});
        causal_events.push_back(defects.back());
      }
      json causal_inputs=json::array();
      if(observed&&!wrong_acquisitions.empty())for(const auto &down:observed->downs)if(wrong_acquisitions.count(down.contact))
        causal_inputs.push_back({{"contact",observed->contacts[down.contact].id},{"source",s.objects[down.source].id},{"timeMs",down.time}});
      for(const auto &event:defects)
        earliest_blocker=std::min(earliest_blocker,event.value("timeMs",event.value("startMs",earliest_blocker)));
      // Both scope predicates are true when the observed prefix has no
      // auxiliary episode. Its hand events are checked separately above.
      bool scoped=true;
      if(std::any_of(replay_contacts.begin(),replay_contacts.end(),[&](const auto &c){
        return c.start<checked_until&&c.finger!="L.index"&&c.finger!="R.index";
      })){
        const auto actual_scope=replay.checkpoint?assess_prefix_finger_scope(s,necessity,replay_contacts,*replay.checkpoint,
          checked_until,preparation.witnessed_certificates(witnessed)):PrefixFingerScope{false,true};
        const bool supported=actual_scope.supported,geometry=actual_scope.geometry_compliant;
        scoped=supported&&geometry;
        if(!scoped){++errors;defects.push_back({{"rule","macro-actual-finger-scope"},{"fingerScopeSupported",supported},{"sameHandGeometryCompliant",geometry}});}
      }
      auto motion=review_route_motion(plan);errors+=motion.at("invalidRouteConditions").get<std::size_t>()+motion.at("route").at("untimedDisplacements").get<std::size_t>();
      const auto &peak=motion.at("route").at("peakSpeed");const double speed=peak.is_number()?peak.get<double>():std::numeric_limits<double>::infinity();
      auto continuation=std::make_shared<NotesContinuation>();continuation->state=state;
      continuation->owner=preparation.design;continuation->graph=preparation.graph;continuation->phrase=phrase.id;
      if(domain.templated&&phrase.reuse)continuation->state.adopted_templates.push_back({
        {"targetPhrase",phrase.id},{"fromPhrase",phrase.reuse->source},
        {"transform",phrase_transform_name(phrase.reuse->transform)},{"notes",phrase.notes.size()}});
      continuation->motion=motion;
      continuation->missed_duties=std::move(missed_duties);continuation->defects=prefix_defect_keys(defects,cs);
      if(domain.templated)continuation->template_entry_checkpoint=state.entry_checkpoint;
      continuation->state.replay_checkpoint=std::move(boundary.checkpoint);
      continuation->state.entry_checkpoint.reset();
      const auto native=replay_state_view(continuation->state.replay_checkpoint);
      const double frozen=native.value("timeMs",-std::numeric_limits<double>::infinity());
      for(std::size_t f=0;f<finger_count;++f)if(continuation->state.active[f]){
        auto &c=*continuation->state.active[f];
        for(std::size_t i=0;i<actual.size();++i)if(actual[i].contact->owner==c.owner&&
            actual[i].contact->start==c.start&&actual[i].contact->end==c.end){
          if(c.start>frozen)break;
          c.frozen_route=std::make_shared<const TimelineContact>(std::move(replay_contacts[i]));c.frozen_through=std::min(frozen,c.end);c.frozen_at=frozen;
          for(const auto &k:c.frozen_route->path)if(k.time>frozen){c.frozen_through=k.time;break;}
          break;
        }
      }
      auto view=native;view["requestedSeamMs"]=phrase.end;view["boundaryStripBeginMs"]=seam;
      if(domain.templated&&phrase.reuse){
        view["templateFromPhrase"]=phrase.reuse->source;
        view["templateTransform"]=phrase_transform_name(phrase.reuse->transform);
      }
      view["adoptedPhraseTemplates"]=continuation->state.adopted_templates;
      view["motion"]=motion;view["conditionalTransferRow"]=true;view["signoffIssued"]=false;
      view["actualFingerScopeSupported"]=scoped;
      view["closedMissingObligations"]=closed_missing;
      if(earliest_closed_source){
        view["earliestClosedSource"]=*earliest_closed_source;
        view["earliestClosedSourceMs"]=earliest_closed_time;
      }
      if(std::isfinite(earliest_blocker))view["firstTimedBlockingDefectMs"]=earliest_blocker;
      view["unfinishedObligations"]=continuation->missed_duties;
      if(settings.value("diagnosticTimings",false))view["diagnosticMissing"]=missing;
      plan["search"]={{"method","phrase-conditioned-note-beam/1"},{"phrase",phrase.id},{"candidates",searched},{"ownedNotesVisited",visited_objects},{"ownedNotesExpected",order.size()},{"generationCompleted",visited_objects==order.size()}};
      plan["search"]["congestion"]={{"enabled",settings.value("congestion",false)},
        {"lowRiskPackets",low_risk_packets},{"fullSearchPackets",full_search_packets},
        {"lowRiskSources",low_risk_sources},{"fullSearchSources",full_search_sources},
        {"riskPackets",{{"oppositeColorProximity",risk_packets[0]},{"cooldownReentry",risk_packets[1]},
          {"hold",risk_packets[2]},{"fingerGrant",risk_packets[3]},{"tool",risk_packets[4]}}}};
      plan["search"]["packetsAtWorkAllowance"]=packet_replays_deferred;
      if(settings.value("diagnosticTimings",false))
        plan["search"]["duplicateArcContinuationsSkipped"]=duplicate_arc_continuations;
      if(closed_tail_source<s.objects.size()&&settings.value("diagnosticTimings",false))
        plan["search"]["nativeTailReplay"]={{"deferredUps",deferred_ups},{"checkpointReached",tail_checkpoint_completed},
          {"replayedHits",tail_replayed_hits},{"deferredAtBoundary",deferred_at_boundary}};
      plan["search"]["upstreamPlanning"]={{"stateAwareRetention",state_aware},{"futureReservation",reserve_future},
        {"reservationEvaluations",reservation_evaluations},{"causalStatesInterned",work_cache.next_causal_id-1},
        {"jointAddedStates",joint_added},{"jointSeconds",joint_seconds},{"nativeReleaseGapCandidates",release_gap_added},
        {"holdGapProposals",hold_gap_proposals},{"nativeHoldGapsAdmitted",native_hold_gaps_admitted},
        {"pointLockPackets",point_lock_packets},
        {"holdHandoffsReplayed",hold_handoffs_replayed},{"holdHandoffsAdmitted",hold_handoffs_admitted},
        {"hiddenHoldCoversDetected",hidden_holds_detected},{"hiddenHoldCoversVerified",hidden_holds_verified},
        {"reacquisitionsReplayed",reacquisitions_replayed},{"reacquisitionsAdmitted",reacquisitions_admitted},
        {"windowBudgetScope","shared-coupled-acquisition-component"},{"windows",planning_windows_audit}};
      plan["search"]["probeBudgetExhausted"]=probe_budget_exhausted;
      plan["search"]["nativePrefixReplay"]={{"scope","owning-musical-macro"},{"checkpoints",checkpoints},{"calls",prefix_calls},{"beamWidth",width},{"maximumPacketWidth",maximum_packet_width},{"objectStride",prefix_stride},{"acquisitionCheckpoints",acquisition_checkpoints.size()},{"acquisitionSteps",acquisition_checkpoints},{"transferSteps",transfer_checkpoints},{"maximumAdditionalAcquisitionCheckpoints",2}};
      if(settings.value("diagnosticTimings",false))plan["search"]["nativePrefixReplay"]["work"]={
        {"seconds",prefix_seconds},{"freshSteps",prefix_steps},{"reusedSteps",prefix_reused_steps},
        {"callsWithCheckpointButNoReusedSteps",prefix_without_reuse},{"abortedCheckpoints",aborted_checkpoints},
        {"entryCheckpointFallbacks",prefix_fallbacks}};
      if(risk_directed)plan["search"]["nativePrefixReplay"]["riskCheckpointPlan"]=risk_checkpoint_plan;
      LayoutSeed seed{std::move(plan),json::array(),
        {{"causalEvents",std::move(causal_events)},{"causalInputs",std::move(causal_inputs)},
         {"causalIssues",std::move(causal_issues)},{"causalDye",std::move(causal_dye)}},json::array(),view};
      bool complete=visited_objects==order.size()&&missed==0&&errors==0;
      const bool yellow=!motion.at("yellowLineClear").get<bool>();
      // When required packets already fit, preserve a base controller before
      // preferring a faster route that moved it onto another auxiliary digit.
      const std::size_t auxiliary_episodes=required&&preparation.tool_invocations.empty()?
        std::count_if(actual.begin(),actual.end(),[](const EpisodeView &episode){return episode.contact->owner>=2;}):0;
      const auto retained_missing=missing_retained_judgments(replay.checkpoint,checked_until);
      if(!domain.retained_judgments.empty())seed.physical_layout["search"]["retainedJudgmentsMissedAtExit"]=retained_missing;
      checked.push_back({{retained_missing,missed,errors,yellow,prefer_base&&uses_auxiliary(state),auxiliary_episodes,
        yellow?speed:0.,proposal_scalar_key(state.posture),speed},
        {std::move(seed),continuation,view,missed,errors,complete}});
    }
    if(settings.value("diagnosticTimings",false))for(auto &candidate:checked)
      candidate.second.layout.physical_layout["search"]["nativeBoundaryReplayWork"]={
        {"freshSteps",boundary_steps},{"reusedSteps",boundary_reused_steps},{"entryCheckpointFallbacks",boundary_fallbacks}};
    std::stable_sort(checked.begin(),checked.end(),[](const auto &a,const auto &b){return a.first<b.first;});
    // Local ECO prescreens against the existing ledger and frozen suffix.
    // Finish the small beam here so globally invalid exits cannot fill all
    // four musical Macro slots before that window-specific comparison.
    const auto limit=domain.window_fingers&&!settings.contains("phraseExitAlternatives")?checked.size():
      std::size_t(std::clamp(settings.value("phraseExitAlternatives",4),1,16));
    for(auto &candidate:checked){domain.rows.push_back(std::move(candidate.second));if(domain.rows.size()>=limit)break;}
    timings.mark("native-boundary-validation");
    return;
  }
}

}
