#include "arcaea/execution/eda/global_pnr.hpp"
#include "arcaea/execution/eda/phrase_macros.hpp"
#include "arcaea/execution/eda/pnr_cost.hpp"
#include "arcaea/execution/motion_frame.hpp"
#include "arcaea/execution/robustness.hpp"
#include "arcaea/execution/repair_budget.hpp"
#include "arcaea/execution/planning_budget.hpp"

#include "arcaea/execution/schedule.hpp"
#include "arcaea/execution/eda/layout_codec.hpp"
#include "arcaea/execution/eda/drc_oracle.hpp"
#include "arcaea/execution/aff_identify.hpp"
#include "arcaea/execution/invocations.hpp"
#include "arcaea/execution/solver_profile.hpp"
#include "arcaea/execution/timeline.hpp"
#include "arcaea/execution/prefix_replay.hpp"
#include "arcaea/execution/contact_scope.hpp"
#include "arcaea/execution/policy.hpp"
#include "arcaea/execution/repair.hpp"
#include "arcaea/execution/roles.hpp"
#include "arcaea/execution/refine.hpp"
#include "arcaea/execution/motion.hpp"
#include "arcaea/execution/control_roles.hpp"
#include "arcaea/execution/joint_planner.hpp"
#include "arcaea/execution/eda/macro_routes.hpp"
#include "arcaea/execution/stage2_transactions.hpp"
#include "arcaea/execution/terminal_motion.hpp"
#include "arcaea/execution/stage2_historical_integration.hpp"
#include "arcaea/execution/alternatives.hpp"
#include "arcaea/execution/entries.hpp"
#include "arcaea/execution/legalize.hpp"
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <deque>
#include <functional>
#include <limits>
#include <iostream>
#include <memory>
#include <numeric>
#include <optional>
#include <set>
#include <tuple>

namespace arcaea::schedule::eda::global_detail {
using judgment::Source;using judgment::Object;using judgment::Tick;using judgment::Point;using judgment::Interval;
namespace {
using namespace eda::layout_detail;
constexpr double eps=1e-7,rx=1.9/8.5,ry=2.5/8.5;
constexpr double wrong_hand_proposal_penalty=10000.,idle_repeat_proposal_penalty=100.;
thread_local double schedule_solve_reserve=2.;
struct ScheduleSolveReserve {
  double previous=schedule_solve_reserve;
  explicit ScheduleSolveReserve(double seconds){schedule_solve_reserve=seconds;}
  ~ScheduleSolveReserve(){schedule_solve_reserve=previous;}
};
struct ScheduleProbeLimit:std::exception {
  bool deadline;
  explicit ScheduleProbeLimit(bool exhausted):deadline(exhausted){}
  const char *what() const noexcept override{return "PnR optional probe budget exhausted";}
};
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
  // Deterministic first: reject pathological expansion before its cost can
  // depend on machine load. The wall clock is only the emergency exit.
  static constexpr std::size_t maximum_probes=4*1024*1024;
  ScheduleProbeBudget(){schedule_probe_budget=this;}
  ~ScheduleProbeBudget(){schedule_probe_budget=previous;}
};
void schedule_checkpoint(){
  if(mapped_budget&&!mapped_budget->spend())throw ScheduleProbeLimit{false};
  if(!schedule_probe_budget)return;
  auto &n=schedule_probe_budget->probes;
  if((++work_usage.probeChecks,++n)>ScheduleProbeBudget::maximum_probes)throw ScheduleProbeLimit{false};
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
double judgment_parameter(const std::string &key){return judgment::definition("judgment").at("parameters").at(key);}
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
int preference_rank(int f){const auto &order=generation_order();auto i=std::find(order.begin(),order.end(),f);return i==order.end()?int(order.size())+f:int(i-order.begin());}
bool discrete(const Object &o){return o.kind=="tap"||o.kind=="sky";}
// Rule decks are immutable in a native worker, including custom color maps.
// Cache the rule lookup used by every tick/route validity probe.
bool schedule_hand_allowed(const Source &s,const Object &o,const std::string &owner,double clock){
  const auto bound=solve_tool_finger(o);if(!bound.empty())return bound==owner;
  if(o.kind!="arc")return true;
  static thread_local std::map<int,std::string> hands;
  auto color=int(o.arc.color);auto it=hands.find(color);
  if(it==hands.end())it=hands.emplace(color,required_arc_hand(color)).first;
  if(it->second.empty()||(!owner.empty()&&owner.substr(0,1)==it->second))return true;
  return arc_hand_candidate_allowed(s,o,owner,clock);
}
std::size_t constraint_errors(const json &report){
  return report.at("issues").size()+report.at("sourceIssues").size()+
         report.at("timelineAudit").at("ambiguities").size();
}
struct Contact {
  struct EntryCache {
    double start,end,entry_return;
    Point point;
    std::size_t first_tick;
    double value;
  };
  struct ControlCache {
    double start,end,entry;
    bool pressed;
    std::vector<std::size_t> objects,ticks;
    std::vector<eda::MacroRouteClock> clocks;
    bool ordered_departures=false;
  };
  int owner=-1;
  double start=0,end=0;
  double entry_return=0;
  bool stationary=false;
  std::size_t macro=std::numeric_limits<std::size_t>::max();
  Point point{},offset{};
  std::vector<std::size_t> objects,ticks;
  std::optional<std::size_t> press;
  // Copies may share a calendar, but every input is checked before reuse:
  // beam proposals freely mutate their copied contact's span and duties.
  mutable std::shared_ptr<const ControlCache> control_cache;
  mutable std::optional<EntryCache> entry_cache;
  // The phrase adapter freezes committed interpolation. A local acquisition
  // candidate may also retain its own constructed Corridor as a fixed prefix.
  std::shared_ptr<const json> frozen_route;
  double frozen_through=-std::numeric_limits<double>::infinity();
  double frozen_at=-std::numeric_limits<double>::infinity();
};
// One physical down/up episode and its assigned obligations. Clock and
// placement variants share this key but keep their own causal replay state.
using EpisodeTopology=std::tuple<int,std::optional<std::size_t>,bool,
                                 std::array<std::size_t,3>,std::vector<std::size_t>,
                                 std::vector<std::size_t>>;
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
bool moving_arc(const Source &s,const Contact &c){
  for(auto oi:c.objects){const auto &o=s.objects[oi];if(o.kind=="arc"&&(o.arc.x0!=o.arc.x1||o.arc.y0!=o.arc.y1))return true;}return false;
}
struct Trace {
  Contact contact;
  std::shared_ptr<Trace> previous;
  double max_end=0;
  std::size_t causal_id=0,topology_id=0,duty_exchanges=0;
  std::array<int,3> extra_counts{};
};
enum class BeamPool { Shared, Conservative, Exchange };
struct Finalized {double start,end;Point point;};
struct State {
  std::array<std::optional<Contact>,finger_count> active;
  std::shared_ptr<Trace> trace;
  std::array<double,finger_count> last_press=initial_clocks();
  std::array<double,finger_count> nominal_press=initial_clocks();
  std::array<std::optional<Finalized>,finger_count> finalized;
  double closed_work=0,physical_work=0;
  double closed_speed_excess=0,speed_excess=0;
  double cost=0;int unsafe_lifts=0;int unresolved=0;std::vector<std::size_t> missing;
  std::size_t prefix_errors=0;
  std::size_t fixed_prefix_errors=0;
  std::size_t prefix_hand_events=0;
  std::size_t wrong_hand_touches=0,closed_wrong_hand_touches=0;
  std::size_t closed_endpoint_down_risks=0;
  double future_risk=0,acquisition_risk=0;
  std::size_t closed_idle_repeats=0,idle_repeats=0;
  std::array<std::optional<std::size_t>,2> closed_discrete_sources;
  std::shared_ptr<const std::string> actual_state_key;
  std::shared_ptr<const TimelineReplayState> replay_checkpoint;
  std::size_t dye_history=0;
  bool used_dwell=false;
  BeamPool pool=BeamPool::Shared;
  std::set<std::size_t> covered_press;
  std::map<std::size_t,double> started_hold_times;
};
struct NotesContinuation final:PhraseContinuation {
  State state;
  std::shared_ptr<const DesignSpec> owner;
  std::shared_ptr<const PhraseActionGraph> graph;
  std::size_t phrase=0;
  bool templated=false;
  json adopted_templates=json::array();
  json motion=json::object();
  std::set<std::string> missed_duties;
  std::multiset<std::string> defects;
};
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
json scope_prefix_plan(const json &plan,double horizon){
  auto prefix=plan;prefix["contacts"]=json::array();
  for(const auto &c:plan.at("contacts")){
    if(c.at("startMs").get<double>()>=horizon)continue;
    auto observed=c;
    if(c.at("endMs").get<double>()>horizon){
      observed["endMs"]=horizon;observed["path"]=json::array();
      for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()<horizon)observed["path"].push_back(k);
      observed["path"].push_back({{"timeMs",horizon},{"point",layout_detail::path_at(c,horizon)}});
    }
    prefix["contacts"].push_back(std::move(observed));
  }return prefix;
}
struct NoteDomain {
  std::shared_ptr<const DesignSpec> owner;
  std::shared_ptr<const PhraseActionGraph> graph;
  const PhraseMacro *phrase=nullptr;
  std::shared_ptr<const NotesContinuation> entry;
  std::vector<PhraseAlternative> rows;
  std::vector<State> prepared;
  bool skip_notes=false;
  bool templated=false;
};
thread_local NoteDomain *note_domain=nullptr;
double entry_time(const Source &s,const Contact &c){
  double result=c.entry_return;
  if(!c.press||c.stationary||c.ticks.empty())return result;
  const auto &cached=c.entry_cache;
  if(cached&&cached->start==c.start&&cached->end==c.end&&cached->entry_return==c.entry_return&&
     cached->point==c.point&&cached->first_tick==c.ticks.front())return cached->value;
  auto compute=[&](){
  const auto &windows=s.windows(s.ticks[c.ticks.front()]);if(windows.empty())return result;
  // If the down can rejoin the actual Source gently, follow it promptly.
  // Waiting for the middle of a wide scoring window can erase an otherwise
  // ordinary snake prefix solely to save work.
  const auto &source=s.objects[s.ticks[c.ticks.front()].object];
  double early=std::max({result,c.start+8+margin_ms(),source.time});
  if(early<c.end&&early<=windows.back()[1]-margin_ms()&&s.present(source,early)){
    double duration=early-c.start-8;
    if(duration>0&&distance(c.point,s.target(source,early))*1000/duration<=route_peak_speed_trigger())return early;
  }
  double lo=std::max(c.start+8+margin_ms(),windows.front()[0]+margin_ms());
  double hi=std::min(c.end,windows.front()[1])-margin_ms();
  // The interior of the actual first outstanding window supplies motion
  // time. It is never an assumed compulsory visit at the nominal Arc head.
  return std::min(c.end,std::max(result,hi>=lo?(lo+hi)/2:lo));
  };
  result=compute();
  c.entry_cache=Contact::EntryCache{c.start,c.end,c.entry_return,c.point,c.ticks.front(),result};
  return result;
}
using ControlClock=eda::MacroRouteClock;
const std::vector<ControlClock> &control_clocks(const Source &s,const Contact &c){
  const double entry=entry_time(s,c);
  const auto &cached=c.control_cache;
  if(!cached||cached->start!=c.start||cached->end!=c.end||cached->entry!=entry||
     cached->pressed!=bool(c.press)||cached->objects!=c.objects||cached->ticks!=c.ticks){
    auto value=std::make_shared<Contact::ControlCache>(Contact::ControlCache{
      c.start,c.end,entry,bool(c.press),c.objects,c.ticks,
      eda::macro_route_clocks(s,c.objects,c.ticks,c.start,c.end,c.start+(c.press?8.:0.),entry)});
    value->ordered_departures=std::is_sorted(value->clocks.begin(),value->clocks.end(),
      [](const auto &a,const auto &b){return a.depart<b.depart;});
    c.control_cache=std::move(value);
  }
  return c.control_cache->clocks;
}
Point unshifted_at(const Source &s,const Contact &c,double t,bool entry=true) {
  schedule_checkpoint();
  planning_checkpoint();
  double return_time=entry?entry_time(s,c):c.entry_return;
  if(entry&&c.press&&return_time>c.start&&t<return_time){
    if(t<=c.start+8)return c.point;
    auto target=unshifted_at(s,c,return_time,false);
    double r=std::clamp((t-c.start-8)/std::max(eps,return_time-c.start-8),0.,1.);
    return {c.point[0]+r*(target[0]-c.point[0]),c.point[1]+r*(target[1]-c.point[1])};
  }
  if(c.stationary)return c.point;
  // One clock per unit couples its incoming and outgoing transitions.
  // A previous rejoin must never cover a later departure: the complete
  // authored span is followed once between its own arrival and departure.
  const auto &clocks=control_clocks(s,c);
  if(!clocks.empty()){
    // Preserve the calendar evaluator's arithmetic and boundary ownership.
    // A long connected chain used to scan every earlier unit at every probe.
    // Near-overlapping departures admitted by its epsilon retain that scan.
    if(!c.control_cache->ordered_departures)return eda::macro_route_point(s,clocks,t);
    auto it=std::lower_bound(clocks.begin(),clocks.end(),t,
      [](const auto &clock,double time){return clock.depart<time;});
    if(it==clocks.end())return s.target(s.objects[clocks.back().object],clocks.back().source_end);
    const auto &clock=*it;const auto &o=s.objects[clock.object];
    if(t<clock.arrive){
      if(it==clocks.begin())return s.target(o,clock.source_begin);
      const auto &previous=*std::prev(it);
      auto a=s.target(s.objects[previous.object],previous.source_end),b=s.target(o,clock.source_begin);
      double f=std::clamp((t-previous.depart)/std::max(eps,clock.arrive-previous.depart),0.,1.);
      return {a[0]+f*(b[0]-a[0]),a[1]+f*(b[1]-a[1])};
    }
    double u=clock.source_begin+(clock.source_end-clock.source_begin)*std::clamp((t-clock.arrive)/std::max(eps,clock.depart-clock.arrive),0.,1.);
    return s.target(o,u);
  }
  // A completed Hold tick does not require staying at its centre until the
  // authored tail. Spend the common tick-window slack on a continuous bridge.
  auto first_control=std::find_if(c.objects.begin(),c.objects.end(),[&](auto oi){return !discrete(s.objects[oi]);});
  if(first_control!=c.objects.end()&&s.objects[*first_control].kind=="hold"){const auto &hold=s.objects[*first_control];if(!hold.ticks.empty()){
    double depart=s.ticks[hold.ticks.back()].time+margin_ms();
    if(c.press)depart=std::max(depart,c.start+8);
    for(auto next:c.objects){const auto &arc=s.objects[next];if(arc.kind!="arc"||arc.ticks.empty()||arc.time>hold.end||arc.time<hold.time)continue;
      double arrive=std::max(arc.time,s.ticks[arc.ticks.front()].time+margin_ms());
      if(arrive<=depart||t<depart||t>hold.end)continue;
      if(t>=arrive)return s.target(arc,t);
      double r=std::clamp((t-depart)/(arrive-depart),0.,1.);auto q=s.target(arc,arrive);
      return {hold.point[0]+r*(q[0]-hold.point[0]),hold.point[1]+r*(q[1]-hold.point[1])};
    }
  }}
  for(auto oi:c.objects) {
    auto &o=s.objects[oi];if(discrete(o))continue;
    if(s.present(o,t))return s.target(o,t);
  }
  // A carried down is not a command to wait on its original target until the
  // next Arc suddenly appears. Use the source-free interval for the actual
  // transfer, anchored after the real down and at the next continuous head.
  std::optional<std::pair<double,Point>> before,after;
  for(auto oi:c.objects){
    const auto &o=s.objects[oi];
    if(discrete(o)){
      if(c.press&&*c.press==oi){
        double end=c.start+8;
        if(end<=t&&(!before||end>before->first))before={{end,c.point}};
        if(t<end&&t>=c.start)return c.point;
      }
      continue;
    }
    if(o.end<=t&&(!before||o.end>before->first))before={{o.end,s.target(o,o.end)}};
    if(o.time>=t&&(!after||o.time<after->first))after={{o.time,s.target(o,o.time)}};
  }
  if(before&&after&&after->first>before->first){
    double ratio=std::clamp((t-before->first)/(after->first-before->first),0.,1.);
    return {before->second[0]+ratio*(after->second[0]-before->second[0]),
            before->second[1]+ratio*(after->second[1]-before->second[1])};
  }
  if(before)return before->second;
  if(after)return after->second;
  return c.point;
}
Point at(const Source &s,const Contact &c,double t,bool entry=true){
  if(c.frozen_route&&t<=c.frozen_through)return path_at(*c.frozen_route,t,true);
  auto p=unshifted_at(s,c,t,entry);return {p[0]+c.offset[0],p[1]+c.offset[1]};
}
std::size_t incidental_wrong_hand_touches(const Source &s,const Contact &c){
  bool has_arc=false,conditional_role=false;for(auto oi:c.objects)if(s.objects[oi].kind=="arc"){
    has_arc=true;conditional_role|=!arc_hand_allowed(s.objects[oi],owners[c.owner]);
  }
  if(has_arc&&!c.press&&!conditional_role)return 0;
  std::size_t count=0;
  // A colorless visit may be followed by a colored unscored tail. Keep that
  // future acquisition in the existing proposal-risk score, including pure
  // Arc controllers. Final replay remains the actual hand constraint.
  const double end_check=has_arc&&!conditional_role?std::min(c.end,c.start+8):c.end;
  for(auto oi:s.arc_objects){const auto &arc=s.objects[oi];
    if(arc.auxiliary||arc.end<c.start||arc.time>end_check)continue;
    const double lo=std::max(c.start,arc.time),hi=std::min(end_check,arc.end);
    auto touches=[&](double t){return t>=lo&&t<=hi&&!schedule_hand_allowed(s,arc,owners[c.owner],t)&&s.present(arc,t)&&s.accepts(arc,at(s,c,t),t);};
    bool touched=false;
    for(double t:{lo,hi,c.start,std::min(hi,c.start+8),arc.time,arc.end})if(touches(t)){touched=true;break;}
    if(!touched&&!has_arc)for(double t=lo+15;t<hi;t+=15)if(touches(t)){touched=true;break;}
    if(touched)++count;
  }return count;
}
// Geometry-only proposal penalty, including incidental Arc visits. A geometric
// crossing is never itself a rejection or a substitute for actual dye replay.
long long proposal_coordinate(double x){return static_cast<long long>(std::nearbyint(x*1e9));}
bool proposal_arc_touch(const Source &s,const Object &arc,Point point,double time){
  if(!s.present(arc,time))return false;
  auto target=s.target(arc,time);constexpr double sky=5.5/8.5;
  double y=target[1]<=sky?std::min(point[1],sky):point[1];
  return std::abs(proposal_coordinate(point[0])-proposal_coordinate(target[0]))<=proposal_coordinate(rx+eps)&&
    std::abs(proposal_coordinate(y)-proposal_coordinate(target[1]))<=proposal_coordinate(ry+eps);
}
std::size_t alternative_wrong_hand_touches(const Source &s,const Contact &c){
  // Integer geometry is for proposal ranking only. It gives the two AFF
  // reflections identical boundary comparisons without changing replay.
  auto coordinate=proposal_coordinate;
  const auto radius=coordinate(rx+eps);
  bool has_arc=false;for(auto oi:c.objects)if(s.objects[oi].kind=="arc"){has_arc=true;break;}
  auto min_x=coordinate(c.point[0]+c.offset[0]),max_x=min_x;
  if(has_arc)for(auto oi:c.objects){const auto &o=s.objects[oi];
    for(double t:{o.time,o.end}){auto x=coordinate(s.target(o,t)[0]+c.offset[0]);min_x=std::min(min_x,x);max_x=std::max(max_x,x);}
  }
  std::size_t count=0;
  const double end_check=c.end;
  for(auto oi:s.arc_objects){const auto &arc=s.objects[oi];
    if(arc.auxiliary||arc.end<c.start||arc.time>end_check)continue;
    if(has_arc){auto a=coordinate(s.target(arc,arc.time)[0]),b=coordinate(s.target(arc,arc.end)[0]);
      if(max_x<std::min(a,b)-radius||min_x>std::max(a,b)+radius)continue;
    }
    const double lo=std::max(c.start,arc.time),hi=std::min(end_check,arc.end);
    auto touches=[&](double t){
      return t>=lo&&t<=hi&&!schedule_hand_allowed(s,arc,owners[c.owner],t)&&proposal_arc_touch(s,arc,at(s,c,t),t);
    };
    bool touched=false;
    for(double t:{lo,hi,c.start,std::min(hi,c.start+8),arc.time,arc.end})if(touches(t)){touched=true;break;}
    // Arc crossings are legal. This is only a finite proposal penalty;
    // actual dye ownership and every judgment are decided by full replay.
    if(!touched)for(double t=lo+margin_ms();t<hi;t+=margin_ms())if(touches(t)){touched=true;break;}
    if(touched)++count;
  }return count;
}


std::vector<double> route_times(const Source &s,const Contact &c){
  std::vector<double> times{c.start,c.end};
  auto add=[&](double t){if(t>c.start&&t<c.end)times.push_back(t);};
  if(!c.stationary){
    if(c.press)add(c.start+8);add(entry_time(s,c));
    for(double t=c.start+20;t<c.end;t+=20){schedule_checkpoint();times.push_back(t);}
    for(auto oi:c.objects){const auto &o=s.objects[oi];add(o.time);add(o.end);
      if(o.kind=="hold"&&!o.ticks.empty())add(s.ticks[o.ticks.back()].time+margin_ms());
      if(o.kind=="arc"&&!o.ticks.empty())add(s.ticks[o.ticks.front()].time+margin_ms());
    }
    for(const auto &clock:control_clocks(s,c)){add(clock.arrive);add(clock.depart);}

  }
  std::sort(times.begin(),times.end());times.erase(std::unique(times.begin(),times.end(),[](double a,double b){return std::abs(a-b)<=eps;}),times.end());return times;
}
bool inside(const std::vector<Interval> &windows,double t) {for(auto w:windows)if(t>=w[0]-eps&&t<=w[1]+eps)return true;return false;}
std::optional<double> hit(const Source &s,const Contact &c,std::size_t ti,double dx=0,double dy=0,double phase=0) {
  schedule_checkpoint();
  auto &tick=s.ticks[ti];auto &o=s.objects[tick.object];
  for(auto w:s.windows(tick)) {
    double lo=std::max(w[0],c.start+phase),hi=std::min(w[1],c.end+phase-1e-6);
    if(lo>hi+eps)continue;
    auto valid=[&](double t){auto p=at(s,c,t-phase);p[0]+=dx;p[1]+=dy;return s.accepts(o,p,t);};
    if(valid(lo))return lo;
    if(valid(hi)) { // Search earliest accepted contact, preserving the full window.
      for(double t=lo+1;t<hi;t+=1)if(valid(t))return t;
      return hi;
    }
    for(double t=lo+1;t<hi;t+=1)if(valid(t))return t;
  }
  return {};
}
bool discrete_carry_clear(const Source &s,const Contact &old,const Contact &next){
  if(!old.press||!old.ticks.empty()||next.start<=old.end)return true;
  auto joined=old;joined.end=std::max(old.end,next.end);joined.stationary=old.stationary&&next.stationary&&old.point==next.point;
  joined.objects.insert(joined.objects.end(),next.objects.begin(),next.objects.end());
  joined.ticks.insert(joined.ticks.end(),next.ticks.begin(),next.ticks.end());
  // This is a conservative proposal filter, not a replacement for actual
  // global dye replay. A free down carry must not enter the other color's
  // moving box while waiting for its own continuous duty.
  for(auto oi:s.arc_objects){const auto &o=s.objects[oi];
    double lo=std::max(old.end,o.time),hi=std::min(next.start,o.end);if(lo>hi)continue;
    for(double time=lo;time<hi;time+=margin_ms()/2)if(!schedule_hand_allowed(s,o,owners[old.owner],time)&&s.accepts(o,at(s,joined,time),time))return false;
    if(!schedule_hand_allowed(s,o,owners[old.owner],hi)&&s.accepts(o,at(s,joined,hi),hi))return false;
  }
  return true;
}
bool valid(const Source &s,const Contact &c) {
  if(c.frozen_route){
    if(c.start!=c.frozen_route->at("startMs").get<double>()||c.end<c.frozen_through)return false;
    const double old_end=c.frozen_route->at("endMs");
    if(old_end<=c.frozen_at&&c.end!=old_end)return false;
  }
  if(c.offset!=Point{}){
    // Later beam expansions cannot turn a rigid normal-curve alternative
    // into a clipped prefix, a down excursion or a stationary shortcut.
    if(c.press||c.entry_return!=0||control_clocks(s,c).empty())return false;
    for(auto oi:c.objects){const auto &o=s.objects[oi];
      if(o.kind!="arc"||c.start>o.time||c.end<o.end)return false;
    }
    if(c.stationary&&moving_arc(s,c))return false;
  }
  for(auto oi:c.objects)if(!solve_tool_contact_allowed(s.objects[oi],owners[c.owner],c.start,c.end))return false;
  if(c.start>c.end||c.owner<0||c.owner>=int(finger_count))return false;
  if(c.press) {
    auto &o=s.objects[*c.press];if(std::abs(c.start-o.time)>judgment_parameter("bigPureMs")+eps||!s.accepts(o,at(s,c,c.start),c.start))return false;
  }
  std::optional<int> only_color;bool mixed=false;
  for(auto oi:c.objects)if(s.objects[oi].kind=="arc") {
    int color=int(s.objects[oi].arc.color);if(only_color&&*only_color!=color)mixed=true;only_color=color;
  }
  std::vector<std::pair<double,std::size_t>> ticks;
  for(auto ti:c.ticks){auto time=hit(s,c,ti);if(!time||!schedule_hand_allowed(s,s.objects[s.ticks[ti].object],owners[c.owner],*time))return false;ticks.push_back({*time,ti});}
  if(!mixed)return true;
  std::stable_sort(ticks.begin(),ticks.end());
  std::optional<int> color;double previous=c.start;
  auto released=[&](int value,double time){
    for(const auto &o:s.objects)if(o.kind=="arc"&&int(o.arc.color)==value&&s.color_released(o,time))return true;
    return false;
  };
  for(auto [time,ti]:ticks) {
    const auto &o=s.objects[s.ticks[ti].object];if(o.kind!="arc")continue;
    int next=int(o.arc.color);
    if(s.color_released(o,time)){if(color&&released(*color,time))color.reset();previous=time;continue;}
    if(color&&*color!=next) {
      bool exchange=released(*color,time);
      for(double t=previous;!exchange&&t<time;t+=10)exchange=released(*color,t);
      if(!exchange)return false;
    }
    color=next;previous=time;
  }
  return true;
}
bool reserves_connected_control(const Source &s,const Contact &contact) {
  Contact lookahead=contact;std::set<std::size_t> seen(contact.objects.begin(),contact.objects.end());
  std::vector<std::size_t> pending=contact.objects;
  for(std::size_t i=0;i<pending.size();++i){const auto &o=s.objects[pending[i]];if(o.kind!="arc")continue;
    for(auto next:o.successors){const auto &future=s.objects[next];
      if(future.arc.color!=o.arc.color||future.time>=contact.end||!seen.insert(next).second)continue;
      pending.push_back(next);lookahead.objects.push_back(next);
      for(auto ti:future.ticks)if(s.ticks[ti].end<contact.end-margin_ms())lookahead.ticks.push_back(ti);
    }
  }
  return valid(s,lookahead);
}
bool stable(const Source &s,const Contact &c) {
  if(nominal_acceptance_only)return valid(s,c);
  if(c.press&&std::abs(c.start-s.objects[*c.press].time)>judgment_parameter("bigPureMs")-margin_ms()+eps)return false;
  for(auto ti:c.ticks)for(auto d:std::array<std::array<double,3>,6>{{{rx*margin_fraction(),0,0},{-rx*margin_fraction(),0,0},{0,ry*margin_fraction(),0},{0,-ry*margin_fraction(),0},{0,0,margin_ms()},{0,0,-margin_ms()}}}){
    auto clock=hit(s,c,ti,d[0],d[1],d[2]);if(!clock)return false;
    const auto &o=s.objects[s.ticks[ti].object];
    // Use the same actual proposed visit for both geometric and color-role
    // stability. A gray nominal head alone cannot stabilize a foreign hand
    // if its shifted scoring visit occurs after the colors separate.
    if(!arc_hand_allowed(o,owners[c.owner])&&!schedule_hand_allowed(s,o,owners[c.owner],*clock))return false;
  }
  return true;
}
double earliest_release(const Source &s,const Contact &c) {
  double end=c.start+(c.press?8.:0.);
  for(auto ti:c.ticks){auto t=hit(s,c,ti);if(!t)return std::numeric_limits<double>::infinity();end=std::max(end,*t);}
  return end;
}
bool safe_color_lift(const Source &s,const Contact &c,double time,const State *retained=nullptr) {
  // A boundary may retain an expired active slot for bookkeeping. Its up
  // already belongs to the immutable native prefix; appending that episode
  // cannot create another lift or reserve its future connected Sources.
  if(retained&&c.frozen_route&&c.frozen_route->at("endMs").get<double>()<=c.frozen_at&&
     time==c.frozen_route->at("endMs").get<double>())return true;
  std::set<std::size_t> component;std::vector<std::size_t> pending;
  for(auto oi:c.objects)if(s.objects[oi].kind=="arc")pending.push_back(oi);
  for(std::size_t i=0;i<pending.size();++i){
    schedule_checkpoint();
    auto oi=pending[i];if(!component.insert(oi).second)continue;
    const auto &o=s.objects[oi];
    // An overlapping, already constructed peer can take this Source chain.
    // Do not make the old owner reserve unplanned descendants beyond that
    // handoff. This is proposal admission only; the common native replay
    // still decides actual dye, cooldown, coverage and finger legality.
    bool delegated=false;
    if(retained)for(const auto &peer:retained->active)if(peer&&peer->owner!=c.owner&&peer->start<=time&&peer->end>time&&
      std::find(peer->objects.begin(),peer->objects.end(),oi)!=peer->objects.end()&&valid(s,*peer))delegated=true;
    if(delegated){component.erase(oi);continue;}
    for(auto next:o.successors)if(s.objects[next].arc.color==o.arc.color)pending.push_back(next);
  }
  std::map<double,bool> released_colors;
  for(auto oi:component){const auto &o=s.objects[oi];
    if(o.end<=time+eps)continue;
    auto found=released_colors.find(o.arc.color);
    if(found==released_colors.end()){
      bool released=false;
      for(auto current:s.arc_objects)if(s.objects[current].kind=="arc"&&s.objects[current].arc.color==o.arc.color&&s.color_released(s.objects[current],time)){released=true;break;}
      found=released_colors.emplace(o.arc.color,released).first;
    }
    if(found->second)continue;
    // This is a sufficient search admission condition, not a game-law speed
    // cap or a claim that a failed alternative proves extra fingers necessary.
    for(auto ti:o.ticks)if(s.ticks[ti].time>time+eps||
      (s.ticks[ti].end>=time-eps&&std::find(c.ticks.begin(),c.ticks.end(),ti)==c.ticks.end()))return false;
  }
  return true;
}
struct WorkMetric {double work=0,speed_excess=0;};
double proposal_scalar_key(double value){return std::isfinite(value)?std::nearbyint(value/eps):std::numeric_limits<double>::infinity();}
WorkMetric episode_work(const Source &s,const Contact &c,const std::optional<Finalized> &before) {
  double dt=before?(c.start-before->start)/1000:1e6;
  double r=std::pow(cost_parameter("repeatReferenceSeconds")/std::max(cost_parameter("minimumTransferSeconds"),dt),2.);
  double value=1+profile_repeat(r,dt)+entry_reach(c.owner,at(s,c,c.start));
  double excess=0,trigger=route_peak_speed_trigger();
  if(c.owner>=2)value+=cost_parameter("extraPressCost");
  if(before){
    double dist=distance(before->point,at(s,c,c.start));
    value+=profile_moving_repeat(cost_parameter("movingRepeatWeight")*std::max(0.,r-1.)*std::max(0.,dist-cost_parameter("movingRepeatDeadzone")));
    value+=dist/std::sqrt(std::max(cost_parameter("minimumTransferSeconds"),(c.start-before->end)/1000)+cost_parameter("movementTimeOffsetSeconds"));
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
using WorkKey=std::tuple<int,double,double,bool,Point,Point,std::vector<std::size_t>,std::vector<std::size_t>,std::optional<std::size_t>,double,
                         bool,double,double,Point,const json*,double>;
struct WorkCache {
  struct FrozenGeometry {std::shared_ptr<const json> owner,canonical;std::size_t id;};
  std::map<std::pair<const json*,double>,FrozenGeometry> frozen_geometry;
  std::map<std::string,std::pair<std::shared_ptr<const json>,std::size_t>> frozen_shapes;
  std::size_t next_frozen_shape=1;
  std::map<std::tuple<WorkKey,double,std::size_t>,std::vector<Contact>> continuations;
  std::map<WorkKey,WorkMetric> entries;
  std::map<WorkKey,std::size_t> hand_touches;
  std::map<WorkKey,std::size_t> endpoint_down_risks;
  std::map<std::pair<std::size_t,WorkKey>,std::size_t> causal_states;
  std::map<std::pair<std::size_t,EpisodeTopology>,std::size_t> topologies;
  std::vector<double> topology_events;
  std::size_t next_causal_id=1,next_topology_id=1;
  bool state_aware=false,joint=false,hand_safety_fallback=false,diverse_beam=false;
  std::vector<std::vector<std::size_t>> coupled_peers;
  bool mirror;
  std::vector<int> fingers;
  explicit WorkCache(const Source &s):mirror(source_search_mirror(s)),fingers(generation_order()){
    if(mirror)for(auto &f:fingers)f^=1;
  }
  const FrozenGeometry &geometry(const Contact &c){
    auto key=std::make_pair(c.frozen_route.get(),c.frozen_through);
    auto found=frozen_geometry.find(key);if(found!=frozen_geometry.end())return found->second;
    if(frozen_geometry.size()>=512){frozen_geometry.clear();frozen_shapes.clear();}
    auto shape=json::array({c.frozen_route->at("startMs"),c.frozen_route->at("endMs"),c.frozen_through,c.frozen_route->at("path")}).dump();
    auto [interned,inserted]=frozen_shapes.emplace(std::move(shape),std::make_pair(c.frozen_route,next_frozen_shape));
    if(inserted)++next_frozen_shape;
    return frozen_geometry.emplace(key,FrozenGeometry{c.frozen_route,interned->second.first,interned->second.second}).first->second;
  }
  std::array<std::size_t,3> episode_phase(const Contact &c) const {
    auto clock=[&](double time){
      auto it=std::lower_bound(topology_events.begin(),topology_events.end(),time-eps);
      return 2*std::size_t(it-topology_events.begin())+(it!=topology_events.end()&&*it<=time+eps);
    };
    return {clock(c.start),clock(c.end),clock(c.entry_return)};
  }
};
WorkMetric cached_work(const Source &s,WorkCache &cache,const Contact &c,const std::optional<Finalized> &before){
  int limit=judgment::definition("execution").at("search").value("workCacheEntries",0);
  if(limit<=0)return episode_work(s,c,before);
  WorkKey key{c.owner,c.start,c.end,c.stationary,c.point,c.offset,c.objects,c.ticks,c.press,c.entry_return,
              bool(before),before?before->start:0,before?before->end:0,before?before->point:Point{},c.frozen_route.get(),c.frozen_through};
  auto found=cache.entries.find(key);if(found!=cache.entries.end())return found->second;
  auto value=episode_work(s,c,before);if(cache.entries.size()>=std::size_t(limit))cache.entries.clear();cache.entries.emplace(std::move(key),value);return value;
}
std::size_t cached_hand_touches(const Source &s,WorkCache &cache,const Contact &c){
  WorkKey key{c.owner,c.start,c.end,c.stationary,c.point,c.offset,c.objects,c.ticks,c.press,c.entry_return,false,0,0,Point{},c.frozen_route.get(),c.frozen_through};
  auto it=cache.hand_touches.find(key);if(it!=cache.hand_touches.end())return it->second;
  auto count=cache.hand_safety_fallback?alternative_wrong_hand_touches(s,c):incidental_wrong_hand_touches(s,c);if(cache.hand_touches.size()>=16384)cache.hand_touches.clear();
  cache.hand_touches.emplace(std::move(key),count);return count;
}
std::size_t cached_endpoint_down_risk(const Source &s,WorkCache &cache,const Contact &c){
  if(!c.press||!c.stationary||c.objects.size()!=1||!discrete(s.objects[*c.press])||c.end>c.start+8+eps)return 0;
  WorkKey key{c.owner,c.start,c.end,c.stationary,c.point,c.offset,c.objects,c.ticks,c.press,c.entry_return,false,0,0,Point{},c.frozen_route.get(),c.frozen_through};
  auto found=cache.endpoint_down_risks.find(key);if(found!=cache.endpoint_down_risks.end())return found->second;
  std::size_t risk=0;
  const double cooldown=judgment::definition("judgment").at("dye").at("maximumCooldownMs");
  for(const auto &group:s.color_groups)if(std::abs(group.end-c.start)<=eps){
    bool touches=false;for(auto oi:group.members)if(s.present(s.objects[oi],c.start)&&s.accepts(s.objects[oi],c.point,c.start))touches=true;
    if(!touches)continue;
    for(auto oi:s.arc_objects){const auto &future=s.objects[oi];
      if(!future.auxiliary&&future.arc.color==group.color&&future.time>c.end&&future.time<c.end+cooldown){++risk;break;}
    }
  }
  if(cache.endpoint_down_risks.size()>=16384)cache.endpoint_down_risks.clear();
  cache.endpoint_down_risks.emplace(std::move(key),risk);return risk;
}
std::size_t idle_index_repeat(const Source &s,const State &state,const Contact &c){
  if(c.owner>=2||!c.press)return 0;
  const auto &previous=state.closed_discrete_sources[c.owner];
  if(!previous)return 0;
  double lo=s.objects[*previous].time,hi=s.objects[*c.press].time;
  if(hi-lo<=2||hi-lo>=90)return 0;
  int opposite=c.owner^1;
  if(state.active[opposite]&&state.active[opposite]->start<=hi+eps&&state.active[opposite]->end>=lo-eps)return 0;
  for(auto trace=state.trace;trace&&trace->max_end>=lo-eps;trace=trace->previous){
    const auto &peer=trace->contact;
    if(peer.owner==opposite&&peer.start<=hi+eps&&peer.end>=lo-eps)return 0;
  }
  return 1;
}
void rank(const Source &s,WorkCache &cache,State &state) {
  state.wrong_hand_touches=state.closed_wrong_hand_touches;
  state.idle_repeats=state.closed_idle_repeats;
  state.physical_work=state.closed_work;state.speed_excess=state.closed_speed_excess;double prior=0;
  for(int f:cache.fingers)if(state.active[f]){
    const auto &c=*state.active[f];if(cache.hand_safety_fallback)state.idle_repeats+=idle_index_repeat(s,state,c);state.wrong_hand_touches+=cached_hand_touches(s,cache,c)>0;auto work=cached_work(s,cache,c,state.finalized[f]);state.physical_work+=work.work;state.speed_excess+=work.speed_excess;
    if(!state.finalized[f])prior+=proposal_parameter("initialSideWeight")*std::abs(at(s,c,c.start)[0]-(f%2));
    // Mirror-invariant proposal prior: long mixed-color carries are more
    // likely to retain a stale global owner. Only full replay admits a plan.
    std::set<int> colors;
    for(auto oi:c.objects)if(s.objects[oi].kind=="arc")colors.insert(int(s.objects[oi].arc.color));
    if(colors.size()>1)prior+=proposal_parameter("mixedColorCarryWeight")*(colors.size()-1)*(1+std::min(20.,(c.end-c.start)/1000.));
    prior+=proposal_parameter("fingerTieWeight")*preference_rank(cache.mirror?(f^1):f);
  }
  state.cost=state.physical_work+prior+20.*state.unsafe_lifts;
  // A short discrete-only down at a completed color group's endpoint can
  // reacquire that color and cool it on up. Rank its untouched alternatives
  // before it; this is a proposal prior, never a replacement for dye replay.
  state.acquisition_risk=state.closed_endpoint_down_risks;
  for(int f:cache.fingers)if(state.active[f])state.acquisition_risk+=cached_endpoint_down_risk(s,cache,*state.active[f]);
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
  state.closed_endpoint_down_risks+=cached_endpoint_down_risk(s,cache,c);
  state.closed_wrong_hand_touches+=cached_hand_touches(s,cache,c)>0;
  auto work=cached_work(s,cache,c,state.finalized[c.owner]);state.closed_work+=work.work;state.closed_speed_excess+=work.speed_excess;
  if(cache.hand_safety_fallback)state.closed_idle_repeats+=idle_index_repeat(s,state,c);
  if(cache.hand_safety_fallback&&c.owner<2&&c.press){auto &previous=state.closed_discrete_sources[c.owner];
    if(!previous||s.objects[*c.press].time>s.objects[*previous].time)previous=c.press;
  }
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
    WorkKey key{c.owner,c.start,c.end,c.stationary,c.point,c.offset,c.objects,c.ticks,c.press,c.entry_return,false,0,0,Point{},c.frozen_route.get(),c.frozen_through};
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
  if(node->previous)node->extra_counts=node->previous->extra_counts;
  if(c.owner>=2)++node->extra_counts[c.owner/2==2?0:c.owner/2==1?1:2];
  node->contact=std::move(c);
  node->max_end=node->previous?std::max(node->contact.end,node->previous->max_end):node->contact.end;state.trace=std::move(node);
}
std::vector<Contact> contacts(const State &state,bool mirror) {
  std::vector<Contact> out;for(auto p=state.trace;p;p=p->previous)out.push_back(p->contact);
  for(auto &c:state.active)if(c)out.push_back(*c);
  std::stable_sort(out.begin(),out.end(),[&](auto &a,auto &b){return a.start!=b.start?a.start<b.start:(a.owner^int(mirror))<(b.owner^int(mirror));});return out;
}
std::vector<Point> seeds(const Source &s,std::size_t oi) {
  auto &o=s.objects[oi];std::vector<Point> out{o.point};
  if(o.kind=="arc")for(double ratio:{.25,.5,.75})out.push_back(s.target(o,o.time+(o.end-o.time)*ratio));
  return out;
}
std::vector<Point> press_points(const Object &o,bool native_hold_edges=false){
  std::vector<Point> points{o.point};
  const double ground_top=(1+4.5*.4)/8.5;
  if(nominal_acceptance_only&&native_hold_edges&&o.kind=="hold"){
    // Existing MF grants need actual ground-box placements, not only the
    // drawn center. The strict-boundary guard matches the native box view.
    for(double x:{o.point[0]-.25+2e-12,o.point[0],o.point[0]+.25-2e-12})points.push_back({x,ground_top});
    return points;
  }
  const auto &rule=judgment::definition("execution").at("search").at("discretePlacement");
  if(!discrete(o)||!rule.at("enabled").get<bool>())return points;
  const double inset=ry*margin_fraction()*rule.at("interiorMarginMultiplier").get<double>();
  Point p=o.point;
  // Aim at an interior part of the actual input box, rather than charging
  // every ground/sky transfer between drawn note centres. Keep centre routes.
  if(o.kind=="tap")p[1]=ground_top-inset;
  else p[1]=std::clamp(ground_top,o.point[1]-ry+inset,o.point[1]+ry-inset);
  if(distance(p,o.point)>eps)points.push_back(p);
  return points;
}
bool hold_activated_before(const Source &s,const State &state,std::size_t oi,double deadline,const Contact &replacement,bool include_down=true){
  const auto &hold=s.objects[oi];
  if(include_down&&replacement.start<=deadline&&s.accepts(hold,at(s,replacement,replacement.start),replacement.start))return true;
  auto previous=state.started_hold_times.find(oi);
  if(previous!=state.started_hold_times.end()&&previous->second<=deadline)return true;
  // The owner's old active episode is replaced, not retained. Its down can
  // only be credited after an actual surviving prefix has been appended.
  for(const auto &peer:state.active)if(peer&&peer->owner!=replacement.owner&&peer->start<=deadline&&s.accepts(hold,at(s,*peer,peer->start),peer->start))return true;
  return false;
}
bool holds_activated(const Source &s,const State &state,const Contact &c){
  for(auto oi:c.objects)if(s.objects[oi].kind=="hold"){
    double deadline=c.end;
    for(auto ti:c.ticks)if(s.ticks[ti].object==oi)deadline=std::min(deadline,s.ticks[ti].end);
    if(!hold_activated_before(s,state,oi,deadline,c))return false;
  }
  return true;
}
bool down_safe(const Source &s,const State &state,Contact &c) {
  // Do not create an unintended early/Far press while entering a long control.
  // Full chronological consumption is checked again after the entire plan.
  std::optional<std::size_t> selected;
  const auto down_point=at(s,c,c.start);
  auto begin=std::lower_bound(s.discrete_order.begin(),s.discrete_order.end(),c.start-judgment_parameter("lateWindowMs"),[&](std::size_t i,double time){return s.objects[i].time<time;});
  for(auto it=begin;it!=s.discrete_order.end()&&s.objects[*it].time<=c.start+judgment_parameter("earlyLostMs");++it) {
    auto i=*it;const auto &o=s.objects[i];if(state.covered_press.count(i))continue;
    if(c.start<o.time-judgment_parameter("earlyLostMs")||c.start>o.time+judgment_parameter("lateWindowMs")||!s.accepts(o,down_point,c.start))continue;
    if(!selected||o.time<s.objects[*selected].time||
       (o.time==s.objects[*selected].time&&o.kind=="sky"))selected=i;
  }
  if(selected) {
    if(c.offset!=Point{})return false;
    if(s.objects[*selected].kind=="sky") {
      for(auto oi:s.hold_objects) {
        const auto &o=s.objects[oi];if(o.kind!="hold"||o.time>s.objects[*selected].time||!s.accepts(o,down_point,c.start))continue;
        bool started=hold_activated_before(s,state,oi,c.start,c,false);
        if(!started){if(c.press)return false;return true;}
      }
    }
    if(std::abs(c.start-s.objects[*selected].time)>judgment_parameter("bigPureMs")+eps)return false;
    if(c.press&&*c.press!=*selected)return false;
    c.press=selected;
    if(std::find(c.objects.begin(),c.objects.end(),*selected)==c.objects.end())c.objects.push_back(*selected);
  }
  return true;
}
bool capacity(const Source &s,const State &state,const Contact &c,int excluded) {
  if(state.finalized[c.owner]){
    const auto &last=*state.finalized[c.owner];
    if(c.start<last.end-eps)return false;
    if(std::abs(c.start-last.end)<eps&&distance(at(s,c,c.start),last.point)>eps)return false;
  }
  std::vector<std::pair<double,int>> edges{{c.start,1},{std::max(c.start+.001,c.end),-1}};
  auto add=[&](const Contact &a){
    double lo=std::max(c.start,a.start),hi=std::min(c.end,a.end);
    if(hi>lo+eps){edges.push_back({lo,1});edges.push_back({hi,-1});}
  };
  for(int f=0;f<int(finger_count);++f)if(f!=excluded&&state.active[f]) {
    add(*state.active[f]);
  }
  for(auto trace=state.trace;trace&&trace->max_end>c.start+eps;trace=trace->previous)add(trace->contact);
  std::sort(edges.begin(),edges.end());int active=0;for(auto e:edges){active+=e.second;if(active>contact_limit())return false;}return true;
}
// Calibrated axial envelopes are invariant under reflection plus hand swap.
bool same_hand_span_ok(const Source &s,const State &state,const Contact &c,int f) {
  auto peers=[&](auto visit){
    for(int g=f%2;g<int(finger_count);g+=2)if(g!=f&&state.active[g])visit(*state.active[g]);
    for(auto trace=state.trace;trace&&trace->max_end>c.start;trace=trace->previous)
      if(trace->contact.owner!=f&&trace->contact.owner%2==f%2)visit(trace->contact);
  };
  auto present=[&](int owner,double t){bool found=false;peers([&](const Contact &v){if(v.owner==owner&&v.start<=t&&v.end>t)found=true;});return found;};
  bool ok=true;
  peers([&](const Contact &other){
    int g=other.owner;double lo=std::max(c.start,other.start),hi=std::min(c.end,other.end);if(lo>=hi)return;
    std::vector<double> times{lo,hi};
    for(const auto *v:{&c,&other})for(double t:route_times(s,*v))if(t>lo&&t<hi)times.push_back(t);
    if((f/2==3&&g/2==1)||(f/2==1&&g/2==3))peers([&](const Contact &v){
      if(v.owner<2)for(double t:{v.start,v.end})if(t>lo&&t<hi)times.push_back(t);
    });
    std::sort(times.begin(),times.end());times.erase(std::unique(times.begin(),times.end()),times.end());
    for(std::size_t i=1;i<times.size();++i){
      const bool index_active=present(f%2,(times[i-1]+times[i])/2);
      for(double t:{times[i-1],times[i]})if(!same_hand_pair_geometry_compliant(owners[f],at(s,c,t),owners[g],at(s,other,t),index_active))ok=false;
    }
  });
  if(!ok)return false;
  // Evaluate real ground downs against simultaneous same-hand controllers.
  auto ground=[&](const Contact &down){
    if(!down.press||s.objects[*down.press].kind!="tap")return;
    double t=down.start;std::set<std::size_t> arcs;bool thumb_arc=false,index_ground=false,middle_ground=false;
    auto inspect=[&](const Contact &v){if(v.start>t+eps||v.end<=t+eps)return;
      for(auto oi:v.objects)if(s.objects[oi].kind=="arc"&&s.present(s.objects[oi],t)){arcs.insert(oi);if(v.owner/2==3)thumb_arc=true;}
      if(v.press&&s.objects[*v.press].kind=="tap"&&std::abs(v.start-t)<=2){index_ground|=v.owner<2;middle_ground|=v.owner/2==1;}
    };
    inspect(c);peers(inspect);
    if((down.owner/2==1&&arcs.size()>=2)||(thumb_arc&&index_ground&&middle_ground))ok=false;
  };
  ground(c);peers(ground);return ok;
}

json encoded(const Source &s,const Contact &c,std::size_t index,bool claimed_hits=true) {
  json path=json::array(),objects=json::array(),ticks=json::array();
  for(auto oi:c.objects)objects.push_back(s.objects[oi].id);
  auto times=route_times(s,c);
  for(auto t:times)path.push_back({{"timeMs",t},{"point",at(s,c,t)}});
  if(c.frozen_route){json fixed=json::array();
    for(const auto &k:c.frozen_route->at("path"))if(k.at("timeMs").get<double>()<=c.frozen_through)fixed.push_back(k);
    for(const auto &k:path)if(k.at("timeMs").get<double>()>c.frozen_through)fixed.push_back(k);
    path=std::move(fixed);
  }
  if(claimed_hits)for(auto ti:c.ticks)if(auto t=hit(s,c,ti))ticks.push_back({{"judgment",s.ticks[ti].id},{"timeMs",*t}});
  json result={{"id","contact-"+std::to_string(index)},{"finger",owners[c.owner]},{"startMs",c.start},{"endMs",c.end},
    {"method",c.entry_return>c.start?"press-excursion":c.stationary?"stationary":"obligation-window-following"},{"sources",objects},{"path",path},{"judgmentHits",ticks},
    {"pressSource",c.press?json(s.objects[*c.press].id):json(nullptr)}};
  if(c.macro!=std::numeric_limits<std::size_t>::max())result["regionMacro"]={{"id",c.macro},{"route",c.stationary?"dwell":"corridor"}};
  if(c.offset!=Point{}){
    json clocks=json::array();for(const auto &clock:control_clocks(s,c))clocks.push_back({{"source",s.objects[clock.object].id},{"arrivalMs",clock.arrive},{"departureMs",clock.depart},{"sourceBeginMs",clock.source_begin},{"sourceEndMs",clock.source_end}});
    result["upstreamShapeWitness"]={{"method","whole-authored-curve-rigid-translation"},{"offset",c.offset},{"clocks",clocks},{"flattened",false},{"amplitudeReduced",false}};
  }
  return result;
}

}
// Repair actual policy violations locally. Each contact can be reassigned once;
// every other iteration removes one offending extra, so the loop converges.
static void sanitize_scope(const Source &s,json &plan,const Necessity &necessity) {
  // Sanitizing is required finalization, including after an optional repair
  // slice expires. Do not let its stale repair deadline interrupt a replay.
  struct PolicyReplay {
    std::chrono::steady_clock::time_point saved=repair_deadline;
    PolicyReplay(){repair_deadline=std::chrono::steady_clock::time_point::max();}
    ~PolicyReplay(){repair_deadline=saved;}
  } policy_replay;
  json removed=json::array(),reassigned=json::array(),refused=json::array();
  if(plan.contains("search")&&plan.at("search").contains("scopeSanitizer")){
    removed=plan.at("search").at("scopeSanitizer").at("removedContacts");
    reassigned=plan.at("search").at("scopeSanitizer").at("reassignedContacts");
    refused=plan.at("search").at("scopeSanitizer").value("refusedRegressions",json::array());
  }
  std::set<std::string> moved;
  for(;;){
    auto policy=finger_policy(s,plan,necessity);
    if(policy.at("fingerScopeSupported").get<bool>()&&policy.at("sameHandGeometryCompliant").get<bool>()){
      plan["fingerPolicy"]=std::move(policy);break;
    }
    std::optional<std::vector<bool>> old_holds;
    auto preserves_native=[&](const json &trial,const json &report){
      auto ids=[](const json &rows,const char *key){std::set<std::string> out;for(const auto &row:rows)out.insert(row.at(key));return out;};
      const auto before=ids(plan.at("report").at("judgmentHits"),"judgment"),after=ids(report.at("judgmentHits"),"judgment");
      if(!std::includes(after.begin(),after.end(),before.begin(),before.end()))return false;
      if(ids(plan.at("report").at("timelineAudit").at("physicalInputConsumptions"),"source")!=ids(report.at("timelineAudit").at("physicalInputConsumptions"),"source"))return false;
      const auto old_events=stable_rule_events(plan.at("report")),new_events=stable_rule_events(report);
      if(!std::includes(old_events.begin(),old_events.end(),new_events.begin(),new_events.end()))return false;
      const auto old_ambiguities=stable_event_rows(plan.at("report").at("timelineAudit").at("ambiguities")),new_ambiguities=stable_event_rows(report.at("timelineAudit").at("ambiguities"));
      if(!std::includes(old_ambiguities.begin(),old_ambiguities.end(),new_ambiguities.begin(),new_ambiguities.end()))return false;
      if(!s.hold_objects.empty()){
        if(!old_holds){SupportTrace baseline(s,plan);old_holds.emplace(s.objects.size(),false);for(auto oi:s.hold_objects)(*old_holds)[oi]=baseline.hold_activated(oi);}
        SupportTrace observed(s,trial);for(auto oi:s.hold_objects)if((*old_holds)[oi]&&!observed.hold_activated(oi))return false;
      }
      return true;
    };
    std::set<std::string> rejected;
    for(const auto &e:policy.at("extraEpisodes"))if(e.at("status")=="two-index-search-unresolved")rejected.insert(e.at("contact"));
    const auto &cs=plan.at("contacts");
    if(!policy.at("sameHandGeometryCompliant").get<bool>()){
      // Include the real index calendar: a thumb/middle pair alone would
      // incorrectly reject spans constrained by their simultaneous index.
      for(std::size_t i=0;i<cs.size();++i)for(std::size_t j=i+1;j<cs.size();++j){
        if(cs[i].at("finger").get<std::string>()[0]!=cs[j].at("finger").get<std::string>()[0]||
           std::max(cs[i].at("startMs").get<double>(),cs[j].at("startMs").get<double>())>=std::min(cs[i].at("endMs").get<double>(),cs[j].at("endMs").get<double>()))continue;
        const auto f=cs[i].at("finger").get<std::string>(),g=cs[j].at("finger").get<std::string>();
        const double lo=std::max(cs[i].at("startMs").get<double>(),cs[j].at("startMs").get<double>()),hi=std::min(cs[i].at("endMs").get<double>(),cs[j].at("endMs").get<double>());
        std::vector<double> times{lo,hi};
        for(auto k:{i,j})for(const auto &point:cs[k].at("path")){double t=point.at("timeMs");if(t>lo&&t<hi)times.push_back(t);}
        const bool independent=(f.substr(2)=="thumb"&&g.substr(2)=="middle")||(f.substr(2)=="middle"&&g.substr(2)=="thumb");
        if(independent)for(const auto &c:cs)if(c.at("finger")==std::string(1,f[0])+".index")for(const char *key:{"startMs","endMs"}){double t=c.at(key);if(t>lo&&t<hi)times.push_back(t);}
        std::sort(times.begin(),times.end());times.erase(std::unique(times.begin(),times.end()),times.end());
        bool bad=false;
        for(std::size_t k=1;k<times.size();++k){double mid=(times[k-1]+times[k])/2;bool index_active=false;
          if(independent)for(const auto &c:cs)if(c.at("finger")==std::string(1,f[0])+".index"&&c.at("startMs").get<double>()<=mid&&c.at("endMs").get<double>()>mid){index_active=true;break;}
          for(double t:{times[k-1],times[k]})if(!same_hand_pair_geometry_compliant(f,path_at(cs[i],t),g,path_at(cs[j],t),index_active))bad=true;
        }
        if(bad)for(auto k:{i,j})if(finger(cs[k].at("finger"))>=2)rejected.insert(cs[k].at("id"));
      }
      // The policy also rejects middle-ground duties under two Arc controls
      // (including the other hand), and thumb-Arc/index-ground triples.
      // Test only overlapping triples with the exact policy implementation.
      for(std::size_t i=0;i<cs.size();++i)if(finger(cs[i].at("finger"))/2==1){
        std::vector<std::size_t> overlap;
        for(std::size_t j=0;j<cs.size();++j)if(j!=i&&std::max(cs[i].at("startMs").get<double>(),cs[j].at("startMs").get<double>())<std::min(cs[i].at("endMs").get<double>(),cs[j].at("endMs").get<double>()))overlap.push_back(j);
        bool bad=false;
        for(std::size_t a=0;a<overlap.size()&&!bad;++a)for(std::size_t b=a+1;b<overlap.size();++b)
          if(!same_hand_techniques_compliant(s,json{{"contacts",json::array({cs[i],cs[overlap[a]],cs[overlap[b]]})}})){bad=true;break;}
        if(bad)rejected.insert(cs[i].at("id"));
      }
    }
    // A failed ergonomic geometry check can leave episode statuses certified.
    // The exact pair/triple checks above still identify its offending extras.
    auto it=cs.end();std::size_t loss=std::numeric_limits<std::size_t>::max();
    for(auto c=cs.begin();c!=cs.end();++c)if(rejected.count(c->at("id"))){
      std::size_t hits=0;for(const auto &h:plan.at("report").at("judgmentHits"))if(h.at("contact")==c->at("id"))++hits;
      if(it==cs.end()||hits<loss){it=c;loss=hits;}
    }
    // A carrier's own hit count misses its global dye/cooldown effects on
    // later contacts. Compare a bounded set of removals on the full timeline
    // before choosing which unsupported extra to repair or remove.
    if(rejected.size()>1){
      std::vector<std::pair<std::size_t,std::size_t>> choices;
      for(std::size_t i=0;i<cs.size();++i)if(rejected.count(cs[i].at("id"))){
        std::size_t hits=0;for(const auto &h:plan.at("report").at("judgmentHits"))if(h.at("contact")==cs[i].at("id"))++hits;
        choices.emplace_back(hits,i);
      }
      std::stable_sort(choices.begin(),choices.end(),[](const auto &a,const auto &b){return a.first<b.first;});
      std::tuple<std::size_t,std::size_t,std::size_t> best_loss{~std::size_t(0),~std::size_t(0),~std::size_t(0)};
      for(std::size_t k=0;k<std::min<std::size_t>(4,choices.size());++k){
        const auto [hits,i]=choices[k];auto trial=plan;
        trial["contacts"].erase(trial["contacts"].begin()+i);
        auto replay=check(s,trial);
        auto key=std::tuple{constraint_errors(replay),s.ticks.size()-replay.at("judgmentHits").size(),hits};
        if(key<best_loss){best_loss=key;it=cs.begin()+i;}
      }
    }
    // With no extras the policy is vacuously supported; this is unreachable
    // for a well-formed plan unless a new policy family lacks diagnostics.
    if(it==cs.end())for(auto c=cs.begin();c!=cs.end();++c)if(finger(c->at("finger"))>=2){it=c;break;}
    if(it==cs.end())throw std::logic_error("unsupported policy without an extra contact");
    const std::string id=it->at("id");const int old=finger(it->at("finger"));bool changed=false;
    if(!moved.count(id))for(int kind:{0,6,2,4}){const int f=kind+old%2;if(f==old)continue;
      auto trial=plan;for(auto &c:trial["contacts"])if(c.at("id")==id)c["finger"]=owners[f];
      json local={{"contacts",json::array()}};
      for(const auto &c:trial.at("contacts"))if(c.at("id")==id||
          (c.at("startMs").get<double>()<it->at("endMs").get<double>()&&c.at("endMs").get<double>()>it->at("startMs").get<double>()))local["contacts"].push_back(c);
      if(!same_hand_geometry_compliant(local)||!same_hand_techniques_compliant(s,local))continue;
      trial["report"]=check(s,trial);auto candidate=finger_policy(s,trial,necessity);
      bool supported=true;for(const auto &e:candidate.at("extraEpisodes"))if(e.at("contact")==id&&e.at("status")=="two-index-search-unresolved")supported=false;
      if(!supported||constraint_errors(trial.at("report"))>constraint_errors(plan.at("report"))||!preserves_native(trial,trial.at("report")))continue;
      plan=std::move(trial);reassigned.push_back({{"contact",id},{"finger",owners[f]}});moved.insert(id);changed=true;break;
    }
    if(!changed){
      auto trial=plan;auto &remaining=trial["contacts"];remaining.erase(std::remove_if(remaining.begin(),remaining.end(),[&](const json &c){return c.at("id")==id;}),remaining.end());trial["report"]=check(s,trial);
      if(!preserves_native(trial,trial.at("report"))){
        // An unsupported plan remains explicitly unsupported. Deleting a
        // real down, Hold activation or judgment cannot repair its scope.
        refused.push_back({{"contact",id},{"reason","would-lose-native-obligations"},{"physicalPlanRetained",true},{"scopeAccepted",false}});
        plan["fingerPolicy"]=std::move(policy);break;
      }
      plan=std::move(trial);removed.push_back(id);
    }
  }
  if(!removed.empty()||!reassigned.empty())plan["measurements"]=demands(s,plan);
  plan["search"]["scopeSanitizer"]={{"removedContacts",removed},{"reassignedContacts",reassigned},{"refusedRegressions",refused},{"method","native-obligation-preserving-scope-repair"}};
}
static bool required_multifinger(const json &proof) {
  return proof.at("basis")=="necessary" && proof.at("minimumDistinctFingers").get<int>()>2;
}

static json first_unmet_certificate(const Necessity &necessity,const json &report) {
  std::set<std::string> consumed;
  for(const auto &down:report.at("timelineAudit").at("physicalInputConsumptions"))
    consumed.insert(down.at("source"));
  json first=nullptr;
  for(const auto &proof:necessity.certificates){
    if(!required_multifinger(proof)||(first.is_object()&&first.at("startMs")<=proof.at("startMs")))continue;
    json missing=json::array(),issues=json::array();
    for(const auto &id:proof.at("downSources"))if(!consumed.count(id))missing.push_back(id);
    for(const auto &issue:report.at("issues")){
      if(issue.at("endMs")<proof.at("startMs")||issue.at("startMs")>proof.at("endMs"))continue;
      const auto &sources=proof.at("sources");
      for(const auto &id:issue.at("sources"))if(std::find(sources.begin(),sources.end(),id)!=sources.end()){
        issues.push_back(issue);break;
      }
    }
    if(!missing.empty()||!issues.empty())
      first={{"certificate",proof.at("id")},{"startMs",proof.at("startMs")},{"endMs",proof.at("endMs")},
        {"sources",proof.at("sources")},{"missingDownSources",missing},{"issues",issues}};
  }
  return first;
}

// Merge overlapping obligations before adding preparation space. A window
// changes lookahead and beam policy; contact admission still uses Necessity.
static std::vector<Interval> coarse_windows(const Source &s,const Necessity &necessity,
    const std::map<std::string,std::size_t> &lookup,const std::vector<std::vector<std::size_t>> &peers) {
  struct Span { double begin,end; bool seed; };
  std::vector<Span> spans;
  for(const auto &p:necessity.certificates)
    spans.push_back({p.at("startMs"),p.at("endMs"),true});
  for(auto oi:necessity.eligible_extra_sources)
    spans.push_back({s.objects[oi].time,s.objects[oi].end,true});
  for(auto oi:s.hold_objects)if(!s.objects[oi].auxiliary)
    spans.push_back({s.objects[oi].time,s.objects[oi].end,false});
  auto add_group=[&](const auto &members){
    double lo=std::numeric_limits<double>::infinity(),hi=-lo;
    for(auto oi:members)if(!s.objects[oi].auxiliary){
      lo=std::min(lo,s.objects[oi].time);hi=std::max(hi,s.objects[oi].end);
    }
    if(lo<=hi)spans.push_back({lo,hi,false});
  };
  for(const auto &g:s.color_groups)add_group(g.members);
  for(const auto &lock:necessity.control_locks){
    std::vector<std::size_t> members;
    for(const auto &id:lock.at("sources"))members.push_back(lookup.at(id));
    add_group(members);
  }
  for(std::size_t i=0;i<peers.size();++i)
    for(auto j:peers[i])add_group(std::array<std::size_t,2>{i,j});
  std::sort(spans.begin(),spans.end(),[](const Span &a,const Span &b){return a.begin<b.begin;});
  std::vector<Interval> windows;
  for(std::size_t i=0;i<spans.size();){
    auto group=spans[i++];
    while(i<spans.size()&&spans[i].begin<=group.end+eps){
      group.end=std::max(group.end,spans[i].end);group.seed|=spans[i++].seed;
    }
    if(!group.seed)continue;
    Interval buffered={group.begin-500.,group.end+500.};
    if(windows.empty()||windows.back()[1]+eps<buffered[0])windows.push_back(buffered);
    else windows.back()[1]=std::max(windows.back()[1],buffered[1]);
  }
  return windows;
}

static json coarse_drc_assessment(const Source &s,const json &raw,const json &r,bool assigned){
    const auto e007=arc_hand_violations(s,raw,r).size(),events=actual_arc_hand_event_count(s,raw,r);
    bool declared=true;
    for(const auto &c:raw.at("contacts"))for(const auto &id:c.at("sources"))for(auto oi:s.arc_objects){
      const auto &o=s.objects[oi];if(o.kind!="arc"||o.id!=id)continue;
      bool observed=false;for(const auto &h:r.at("judgmentHits"))if(h.at("source")==o.id&&h.at("contact")==c.at("id")){
        observed=true;if(!arc_hand_allowed_at(o,c.at("finger"),h.value("nativeColorReleased",false))){
          bool witnessed=false;if(r.contains("arcHandExemptions"))for(const auto &e:r.at("arcHandExemptions").at("exemptedEvents"))
            if(e.at("evidence")=="actual-arc-judgment"&&e.at("contact")==h.at("contact")&&e.at("source")==h.at("source")&&
                e.value("judgment",json(nullptr))==h.at("judgment")&&e.at("timeMs")==h.at("timeMs"))witnessed=true;
          if(!witnessed)declared=false;
        }
      }
      if(!observed&&!schedule_hand_allowed(s,o,c.at("finger"),std::clamp(o.time,c.at("startMs").get<double>(),c.at("endMs").get<double>())))declared=false;
    }
    bool overlap=false;for(const auto &e:r.at("issues"))if(e.at("rule")=="E005")overlap=true;
    return {{"pendingActualE007",e007},{"pendingActualWrongHandEvents",events},
      {"beamRawE007",e007},{"beamRawWrongHandEvents",events},{"afterCoarseGateE007",e007},{"afterCoarseGateWrongHandEvents",events},
      {"e007Clear",e007==0&&events==0},{"coarseGateApplied",false},{"declaredHandCompliant",declared},
      {"allObjectsAssigned",assigned},{"noSameFingerOverlap",!overlap},{"passed",declared&&assigned&&!overlap&&e007==0&&events==0}};
}

static json search_with_proposals(const Source &s,const json &settings,int mode,const Necessity &necessity,json *native_draft,double *repair_seconds,bool hand_safety_fallback,bool prefer_fixed_arc_hands=false) {
  std::set<std::size_t> local_context;
  if(note_domain){
    local_context.insert(note_domain->phrase->notes.begin(),note_domain->phrase->notes.end());
    if(note_domain->entry)for(const auto &c:note_domain->entry->state.active)if(c&&c->end>=note_domain->phrase->begin-margin_ms())
      for(auto oi:c->objects)if(s.objects[oi].end>=note_domain->phrase->begin-judgment_parameter("earlyLostMs")-margin_ms())local_context.insert(oi);
  }
  const auto design=note_domain?*note_domain->owner:elaborate(s,explicit_tool_request(solve_tool_invocations()));
  // The musical layer has already synthesized the immutable action
  // graph once. Rebuilding the whole AFF graph for every conditional entry
  // defeats both local search and parallel reuse. Worker Sources retain the
  // same native indices; only their mutable replay caches are private. Keep
  // whole-Note routes here: a projected Dwell must not release an owned Arc
  // early merely because later Tick duties belong to the next phrase.
  std::optional<MacroGraph> constructed_graph;
  if(!note_domain)constructed_graph=synthesize_macros(design);
  else if(note_domain->skip_notes)constructed_graph=MacroGraph{std::make_shared<const DesignSpec>(design),{},{},{},{}};
  const auto &macro_graph=constructed_graph?*constructed_graph:*note_domain->graph->whole_note_actions;
  struct MappedPlacement {
    Point point{};
    bool dwell=false;
    std::size_t macro=std::numeric_limits<std::size_t>::max();
    std::optional<double> release;
    MappedPlacement()=default;
    MappedPlacement(Point p):point(p){}
    operator Point() const{return point;}
  };
  std::vector<std::vector<MappedPlacement>> mapped(s.objects.size());
  std::vector<std::size_t> mapped_order;
  std::set<std::size_t> seen_sources;
  std::vector<const RegionMacro*> mapping_order;
  for(const auto &macro:macro_graph.macros)mapping_order.push_back(&macro);
  std::map<double,std::vector<const Object*>> carrier_anchors;
  if(nominal_acceptance_only)for(const auto &o:s.objects)if(o.auxiliary)carrier_anchors[o.arc.color].push_back(&o);
  std::map<const RegionMacro*,std::pair<std::size_t,std::size_t>> mapping_rank;
  for(auto macro:mapping_order)if(macro->kind==MacroKind::Dwell&&macro->dwell_point&&!macro->sources.empty()){
    std::size_t anchored=0;const double mid=(macro->entry.time.preferred+macro->exit.time.preferred)/2;
    auto found=carrier_anchors.find(s.objects[macro->sources.front()].arc.color);
    if(found!=carrier_anchors.end())for(auto o:found->second)anchored+=o->time<=mid&&o->end>=mid&&s.accepts(*o,*macro->dwell_point,mid);
    mapping_rank[macro]={macro->sources.size(),anchored};
  }
  std::stable_sort(mapping_order.begin(),mapping_order.end(),[&](auto a,auto b){
    return mapping_rank[a]>mapping_rank[b];
  });
  // A stationary macro must have geometric room for the actual Signoff
  // offsets as well as the unchanged TA disk. Nominal keep-in alone can put
  // a shared Dwell exactly against a corner's touch-area boundary.
  const auto &ta_rules=design.techfile().execution_rules().at("motionReview").at("touchAreaStability");
  auto robust_dwell=[&](const RegionMacro &macro){
    if(nominal_acceptance_only)return true;
    for(auto ti:macro.covers){const auto &tick=s.ticks[ti];const auto &o=s.objects[tick.object];
      for(auto offset:coherent_offsets()){if(offset[2]!=0)continue;Point point=*macro.dwell_point;point[0]+=offset[0];point[1]+=offset[1];bool supported=false;
        for(auto window:s.windows(tick))for(int sample=0;sample<=16&&!supported;++sample){
          double t=window[0]+(window[1]-window[0])*sample/16.;
          supported=touch_area_stability(s,o,point,t,ta_rules.at("radiusFraction"))>=ta_rules.at("minimumStability").get<double>();
        }
        if(!supported)return false;
      }
    }return true;
  };
  for(const auto *mapped_macro:mapping_order){const auto &macro=*mapped_macro;
    if(macro.kind==MacroKind::Down||macro.kind==MacroKind::Corridor)
      for(auto oi:macro.sources)if(!s.objects[oi].ticks.empty()&&seen_sources.insert(oi).second)mapped_order.push_back(oi);
    if(macro.kind!=MacroKind::Dwell||!macro.dwell_point)continue;
    if(note_domain&&std::any_of(macro.sources.begin(),macro.sources.end(),[&](auto oi){return !local_context.count(oi);}))continue;
    if(!robust_dwell(macro))continue;
    for(auto oi:macro.sources){
      if(macro.sources.size()>1&&oi!=macro.sources.front())continue;
      auto &choices=mapped[oi];
      // Share finite beam work between action shapes. Enumerating every
      // release clock at every Dwell point can starve ordinary Corridors
      // before the native timeline reaches the next real input.
      if(choices.size()>=4)continue;
      double supported_release=macro.exit.time.earliest;
      bool outgoing_color_hazard=false;
      const double q=judgment::definition("judgment").at("dye").at("replayStepMs");
      if(nominal_acceptance_only&&mapping_rank[&macro].second)for(auto ai:s.arc_objects){const auto &other=s.objects[ai];
        if(other.arc.color!=s.objects[oi].arc.color&&std::abs(other.time-macro.exit.time.preferred)<=q&&s.accepts(other,*macro.dwell_point,macro.exit.time.preferred+q))outgoing_color_hazard=true;
      }
      if(outgoing_color_hazard&&!macro.selected_clocks.empty()){
        supported_release=-INFINITY;for(const auto &[tick,clock]:macro.selected_clocks){(void)tick;supported_release=std::max(supported_release,clock);}
        supported_release=std::min(macro.exit.time.preferred,supported_release+q);
      }
      const auto releases=outgoing_color_hazard?std::vector<double>{supported_release,macro.exit.time.preferred}:std::vector<double>{macro.exit.time.preferred,macro.exit.time.earliest};
      for(double release:releases){
        if(choices.size()>=4)break;
        if(std::any_of(choices.begin(),choices.end(),[&](const auto &p){return p.macro==macro.id&&p.release==release;}))continue;
        MappedPlacement choice(*macro.dwell_point);choice.dwell=true;choice.macro=macro.id;choice.release=release;
        choices.push_back(choice);
      }
    }
  }
  const auto search_started=std::chrono::steady_clock::now();
  DiagnosticTimings timings(settings,"search",mode);
  ScheduleSolveReserve optional_reserve(hand_safety_fallback?1.:2.);
  WorkCache work_cache(s);
  hand_safety_fallback=hand_safety_fallback&&mode==0;
  work_cache.hand_safety_fallback=hand_safety_fallback;
  const auto planning=judgment::definition("execution").at("search").value("upstreamPlanning",json::object());
  const bool state_aware=mode==1||planning.value("stateAwareRetention",false);
  const bool reserve_future=planning.value("futureReservation",false);
  work_cache.state_aware=state_aware;
  const bool joint=planning.value("jointConflictWindows",false)&&!(note_domain&&note_domain->skip_notes);work_cache.joint=joint;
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
    struct Change{double time;std::size_t object;int delta;};
    struct Query{double time;std::size_t object;};
    std::vector<Change> changes;std::vector<Query> queries;
    PlanningWindowBudget preparation;preparation.maximum=1.0;
    try{PlanningCandidateBudget preparation_budget(preparation,joint_seconds,chart_joint_max);
      double begin=std::numeric_limits<double>::infinity(),end=-begin;
      for(const auto &o:s.objects){begin=std::min(begin,o.time-margin_ms());end=std::max(end,o.end+margin_ms());}
      for(auto peer:s.arc_objects){planning_checkpoint();if(s.objects[peer].auxiliary)continue;
        auto presence=s.compute_windows(judgment::Tick{"",peer,begin,end,0,{}});planning_checkpoint();
        for(auto w:presence){changes.push_back({w[0],peer,1});changes.push_back({w[1]+2*eps,peer,-1});}
      }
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
        for(const auto &g:s.color_groups)if(std::find(g.members.begin(),g.members.end(),oi)!=g.members.end())times.push_back(g.end);
        for(auto pi:s.arc_objects){const auto &peer=s.objects[pi];if(peer.auxiliary||peer.arc.color==o.arc.color||peer.end<o.time||peer.time>o.end)continue;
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
      std::stable_sort(changes.begin(),changes.end(),[](const auto &x,const auto &y){return std::tie(x.time,x.delta,x.object)<std::tie(y.time,y.delta,y.object);});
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
            if(own.kind!="arc")continue;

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
  std::vector<json> source_keys;source_keys.reserve(s.objects.size());
  for(const auto &o:s.objects)source_keys.push_back(source_search_key(o,work_cache.mirror));
  std::vector<int> source_lock(s.objects.size(),-1);
  std::map<std::string,std::size_t> source_lookup;for(std::size_t i=0;i<s.objects.size();++i)source_lookup[s.objects[i].id]=i;
  for(std::size_t i=0;i<necessity.control_locks.size();++i)
    if(necessity.control_locks[i].value("generationBinding",true))
      for(const auto &id:necessity.control_locks[i].at("sources"))source_lock[source_lookup.at(id)]=int(i);
  std::vector<std::size_t> order=std::move(mapped_order);
  if(note_domain){
    const std::set<std::size_t> owned(note_domain->phrase->notes.begin(),note_domain->phrase->notes.end());
    order.erase(std::remove_if(order.begin(),order.end(),[&](auto oi){return !owned.count(oi);}),order.end());
    // A serial Dwell may see neighbor geometry but cannot generate its Note.
    for(auto &choices:mapped)choices.erase(std::remove_if(choices.begin(),choices.end(),[&](const auto &choice){
      for(auto oi:macro_graph.macros.at(choice.macro).sources)if(!owned.count(oi))return true;return false;
    }),choices.end());
  }
  if(note_domain&&note_domain->skip_notes)order.clear();
  // Allocate simultaneous real downs that coincide with explicit continuous
  // Tool controllers before remote downs can occupy those same fingers.
  // Proposal order grants no permission: native replay still owns actual
  // consumption, color, scope and quota admission.
  std::vector<double> controller_entry_distance(s.objects.size(),std::numeric_limits<double>::infinity());
  if(!solve_tool_invocations().empty())for(auto oi:order)if(discrete(s.objects[oi])){
    const auto &down=s.objects[oi];
    for(auto ai:s.arc_objects){const auto &arc=s.objects[ai];
      if(solve_tool_finger(arc).empty()||!s.present(arc,down.time))continue;
      controller_entry_distance[oi]=std::min(controller_entry_distance[oi],distance(down.point,s.target(arc,down.time)));
    }
  }
  std::stable_sort(order.begin(),order.end(),[&](auto a,auto b){
    const auto &x=s.objects[a],&y=s.objects[b];
    if(x.time!=y.time)return x.time<y.time;
    if(discrete(x)!=discrete(y))return !discrete(x);
    if(discrete(x)&&controller_entry_distance[a]!=controller_entry_distance[b])return controller_entry_distance[a]<controller_entry_distance[b];
    if(discrete(x)&&x.kind!=y.kind)return x.kind=="sky";
    if(!discrete(x)&&x.kind!=y.kind){
      // The Macro's colored controllers establish hand geometry before a
      // simultaneous ground Hold chooses its authorized extra finger.
      if(note_domain)return x.kind=="arc";
      return x.kind=="hold";
    }
    return source_keys[a]!=source_keys[b]?source_keys[a]<source_keys[b]:a<b;
  });
  std::size_t width=std::clamp(settings.value("beamWidth",judgment::definition("execution").at("search").at("beamWidth").get<int>()),1,judgment::definition("execution").at("search").at("maximumBeamWidth").get<int>());
  const std::size_t base_width=width;
  std::size_t identified_cover_proposals=0;
  const auto mf_segments=mode==1?coarse_windows(s,necessity,source_lookup,work_cache.coupled_peers):
    std::vector<Interval>{};
  const bool required=std::any_of(necessity.certificates.begin(),necessity.certificates.end(),required_multifinger);
  work_cache.diverse_beam=!mf_segments.empty()&&base_width>1&&
    (required||!solve_tool_invocations().empty());
  if(work_cache.diverse_beam){
    auto &events=work_cache.topology_events;
    for(const auto &o:s.objects)if(!o.auxiliary){events.push_back(o.time);events.push_back(o.end);}
    for(const auto &tick:s.ticks)for(auto window:s.windows(tick)){
      events.push_back(window[0]);events.push_back(window[1]);
    }
    const double cooldown=judgment::definition("judgment").at("dye").at("maximumCooldownMs");
    for(const auto &group:s.color_groups){events.push_back(group.end);events.push_back(group.end+cooldown);}
    std::sort(events.begin(),events.end());
    events.erase(std::unique(events.begin(),events.end()),events.end());
  }
  auto segment_at=[&](double t){
    auto it=std::upper_bound(mf_segments.begin(),mf_segments.end(),t,[](double t,const Interval &v){return t<v[0];});
    if(it==mf_segments.begin())return -1;
    --it;
    return t<=(*it)[1]+eps?int(it-mf_segments.begin()):-1;
  };
  std::size_t two_segments=0;
  if(mode==1&&!order.empty()){double lo=s.objects[order.front()].time,hi=s.objects[order.back()].time;
    for(auto span:mf_segments){if(span[0]>lo)++two_segments;lo=std::max(lo,span[1]);}if(lo<hi||mf_segments.empty())++two_segments;
  }
  if(mode==2)width=std::min<std::size_t>(width,4);
  // Build input-box alternatives once per Source/finger, outside the beam.
  // The same projection/grid is used by the independently replayed entry
  // refinement; fixed Arc hands constrain which upcoming head is relevant.
  const bool local_hold_profile=settings.value("_nativeHoldProfile",0)==1;
  std::vector<std::array<std::vector<MappedPlacement>,finger_count>> placements(s.objects.size());
  std::size_t placement_limit_stops=0,maximum_placement_probes=0;
  bool placement_deadline=false;
  for(auto oi:order){if(solve_expired(hand_safety_fallback?1.:2.)){placement_deadline=true;break;}
    ScheduleProbeBudget probes;
    try {
    const auto &o=s.objects[oi];
    std::vector<std::size_t> input_arcs;
    if(discrete(o)||o.kind=="hold")for(auto ai:s.arc_objects){
      schedule_checkpoint();const auto &arc=s.objects[ai];if(arc.auxiliary)continue;
      // These are the exact clocks used by the placement/accidental-touch
      // loops below. Filter once per input, before its finger/point variants;
      // every omitted Arc failed the original presence/onset tests anyway.
      const bool near_head=discrete(o)&&arc.time>=o.time-margin_ms()&&arc.time<=o.time+margin_ms();
      if(near_head||s.present(arc,o.time)||(discrete(o)&&s.present(arc,o.time+8)))input_arcs.push_back(ai);
    }
    for(std::size_t f=0;f<finger_count;++f){auto &points=placements[oi][f];
      for(auto point:press_points(o,note_domain&&mode==1&&local_hold_profile&&necessity.eligible_extra_sources.count(oi))){
        MappedPlacement corridor(point);
        for(const auto &macro:macro_graph.macros)if((macro.kind==MacroKind::Corridor||macro.kind==MacroKind::Down)&&macro.sources==std::vector<std::size_t>{oi}){corridor.macro=macro.id;break;}
        points.push_back(corridor);
      }
      if(o.kind=="arc"||o.kind=="hold")points.insert(points.end(),mapped[oi].begin(),mapped[oi].end());
      if(discrete(o)&&(f<2||(mode==1&&necessity.eligible_extra_sources.count(oi)))){
      for(auto ai:input_arcs){schedule_checkpoint();const auto &arc=s.objects[ai];if(arc.auxiliary||arc.time>o.time+margin_ms()||!schedule_hand_allowed(s,arc,owners[f],std::max(o.time,arc.time)))continue;
        bool ongoing=arc.time<o.time-margin_ms();if(ongoing&&!s.present(arc,o.time))continue;
        for(auto q:input_entry_points(o,o.point,s.target(arc,ongoing?o.time:arc.time)))if(std::none_of(points.begin(),points.end(),[&](Point p){return distance(p,q)<=eps;}))points.push_back(q);
      }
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
      else ++placement_limit_stops;
    }
    maximum_placement_probes=std::max(maximum_placement_probes,probes.probes);
    if(placement_deadline)break;
  }
  const auto prefix_rules=judgment::definition("execution").at("search").at("prefixReplay");
  const int maximum_prefix=prefix_rules.at("maximumCheckpoints").get<int>();
  const int requested_prefix=std::clamp(settings.value("prefixCheckpoints",mode==1?
    std::min(int(mf_segments.size()),maximum_prefix):prefix_rules.at("checkpoints").get<int>()),0,maximum_prefix);
  const double packet_quantum=judgment::definition("judgment").at("dye").at("replayStepMs");
  std::vector<std::size_t> packet_end(order.size());
  std::vector<bool> mixed_packet(order.size());
  if(note_domain)for(std::size_t begin=0;begin<order.size();){
    std::size_t end=begin,arcs=0,holds=0;
    while(end<order.size()&&s.objects[order[end]].time<=s.objects[order[begin]].time+packet_quantum){
      arcs+=s.objects[order[end]].kind=="arc";holds+=s.objects[order[end]].kind=="hold";++end;
    }
    for(auto k=begin;k<end;++k){packet_end[k]=end;mixed_packet[k]=arcs>=2&&holds>0;}
    begin=end;
  }
  std::set<std::size_t> acquisition_checkpoints,shared_checkpoints,transfer_checkpoints;
  const bool risk_directed=note_domain&&requested_prefix>0&&settings.value("phraseRiskCheckpoints",false)&&
    !settings.contains("_nativeAcquisitionSources");
  json risk_checkpoint_plan;
  const auto feedback_sources=settings.contains("_nativeAcquisitionSources")?
    settings.at("_nativeAcquisitionSources").get<std::set<std::size_t>>():std::set<std::size_t>{};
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
    std::stable_sort(marked.begin(),marked.end(),[&](const auto &a,const auto &b){return severity(a.second)>severity(b.second);});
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
    acquisition_checkpoints.clear();
    for(std::size_t begin=0;begin<order.size()&&acquisition_checkpoints.size()<2;){
      std::size_t end=begin+1;while(end<order.size()&&s.objects[order[end]].time==s.objects[order[begin]].time)++end;
      if(std::any_of(order.begin()+begin,order.begin()+end,[&](auto oi){return feedback_sources.count(oi)>0;}))acquisition_checkpoints.insert(end-1);
      begin=end;
    }
  }
  const int prefix_limit=std::min(maximum_prefix,requested_prefix+int(acquisition_checkpoints.size()));
  const std::size_t prefix_stride=std::max(note_domain?std::size_t(1):prefix_rules.at("minimumObjects").get<std::size_t>(),
    (order.size()+std::max(1,requested_prefix)-1)/std::max(1,requested_prefix));
  double prefix_seconds=0;
  std::vector<State> beam(1);std::size_t searched=0,prefix_calls=0,checkpoints=0,last_checkpoint=0;json preference_beam=json::array();
  if(note_domain&&note_domain->skip_notes)beam=note_domain->prepared;
  else if(note_domain&&note_domain->entry){
    const auto &entry=*note_domain->entry;beam.front()=entry.state;
    beam.front().replay_checkpoint=rebind_replay_state(entry.state.replay_checkpoint,entry.owner->source(),s);
    beam.front().actual_state_key.reset();
  }
  if(note_domain)for(const auto &state:beam){
    for(auto trace=state.trace;trace;trace=trace->previous){
      work_cache.next_causal_id=std::max(work_cache.next_causal_id,trace->causal_id+1);
      work_cache.next_topology_id=std::max(work_cache.next_topology_id,trace->topology_id+1);
    }
  }
  bool prefix_ranking=false;
  json prefix_audit=json::array();std::size_t prefix_steps=0,prefix_reused_steps=0,aborted_checkpoints=0;
  auto finger_stats=[&](const std::vector<State> &states){json rows=json::array();for(int f:work_cache.fingers){
    std::size_t count=0;double minimum_cost=std::numeric_limits<double>::infinity();
    for(const auto &state:states)if(state.active[f]){++count;minimum_cost=std::min(minimum_cost,state.cost);}
    rows.push_back({{"finger",owners[f]},{"activeStates",count},{"minimumCost",std::isfinite(minimum_cost)?json(minimum_cost):json(nullptr)}});
  }return rows;};
  bool in_multi_region=false,retain_pools=false;
  std::set<std::pair<std::size_t,int>> continuation_diagnostics,release_diagnostics;
  std::size_t conservative_kept=0,exchange_kept=0,shared_kept=0,clock_variants_skipped=0,next_dye_history=1;
  if(note_domain&&note_domain->entry)next_dye_history=note_domain->entry->state.dye_history+1;
  auto prefer=[&](const State &a,const State &b){
    // Only history before every still-mutable contact and future down window
    // is settled. Tentative coverage must not eliminate a viable continuation.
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
    if(in_multi_region){
      // Continuous travel outranks digit economy inside certified windows.
      auto motion=[](const State &v){return proposal_scalar_key(v.speed_excess);};
      if(motion(a)!=motion(b))return motion(a)<motion(b);
      auto posture=[&](const State &v){double pose=0;
        for(int hand=0;hand<2;++hand)if(v.active[hand]&&v.active[hand+6]){
          const auto &i=*v.active[hand],&thumb=*v.active[hand+6];
          double lo=std::min(i.start,thumb.start),hi=std::max(i.end,thumb.end);
          // Include entry, source corners, separation and recovery. Endpoint
          // extension is only a proposal estimate; replay decides legality.
          std::vector<double> times{lo,hi,i.start,i.end,thumb.start,thumb.end};
          for(const auto *c:{&i,&thumb})for(auto oi:c->objects)
            for(double t:s.objects[oi].target_times)if(t>lo&&t<hi)times.push_back(t);
          std::sort(times.begin(),times.end());times.erase(std::unique(times.begin(),times.end()),times.end());
          auto penalty=[&](double t){auto p=at(s,i,std::clamp(t,i.start,i.end)),q=at(s,thumb,std::clamp(t,thumb.start,thumb.end));
            return std::max(0.,q[1]-p[1])*(1+std::abs(p[0]-q[0]));};
          for(std::size_t k=1;k<times.size();++k)pose+=(times[k]-times[k-1])*(penalty(times[k-1])+4*penalty((times[k-1]+times[k])/2)+penalty(times[k]))/6000.;
        }
        return proposal_scalar_key(pose);
      };
      auto x=posture(a),y=posture(b);if(x!=y)return x<y;
    }
    if(hand_safety_fallback){
      const bool a_fast=proposal_scalar_key(a.speed_excess)>0,b_fast=proposal_scalar_key(b.speed_excess)>0;
      if(a_fast!=b_fast)return !a_fast;

      // Quantize only this proposal-ranking scalar at the existing numerical
      // guard. The emitted path and full continuous meter remain unchanged.
      auto score=[](const State &v){return std::tuple{
        proposal_scalar_key(v.speed_excess+wrong_hand_proposal_penalty*(v.wrong_hand_touches+v.acquisition_risk)+idle_repeat_proposal_penalty*v.idle_repeats),
        proposal_scalar_key(v.cost+v.future_risk/1000)};};
      if(score(a)!=score(b))return score(a)<score(b);
      return prefix_ranking&&a.prefix_errors<b.prefix_errors;
    }
    if(a.acquisition_risk!=b.acquisition_risk)return a.acquisition_risk<b.acquisition_risk;
    const bool a_fast=proposal_scalar_key(a.speed_excess)>0,b_fast=proposal_scalar_key(b.speed_excess)>0;
    if(a_fast!=b_fast)return !a_fast;
    if(a.wrong_hand_touches!=b.wrong_hand_touches)return a.wrong_hand_touches<b.wrong_hand_touches;
    // Quantize only this proposal-ranking scalar at the existing numerical
    // guard. The emitted path and full continuous meter remain unchanged.
    auto x=std::tuple{proposal_scalar_key(a.speed_excess),proposal_scalar_key(a.cost+a.future_risk/1000)},y=std::tuple{proposal_scalar_key(b.speed_excess),proposal_scalar_key(b.cost+b.future_risk/1000)};
    if(x!=y)return x<y;
    return prefix_ranking&&a.prefix_errors<b.prefix_errors;
  };
  auto signature=[&](const State &state,bool include_state=true){
    std::string key;
    for(int f=0;f<int(finger_count);++f){key+=std::to_string(f)+":";
      if(state.active[f]){const auto &c=*state.active[f];key+=c.stationary?"s":"m";
        for(auto oi:c.objects)key+=std::to_string(oi)+",";
        if(c.stationary||c.press)key+=json(c.point).dump();
        if(c.press)key+="p"+std::to_string(*c.press);
        if(c.offset!=Point{})key+="offset"+json(c.offset).dump();
        if(c.frozen_route)key+="route"+std::to_string(work_cache.geometry(c).id);
        if(state_aware&&include_state)key+=json::array({c.start,c.end,c.entry_return,c.ticks,c.offset}).dump();
      }key+=";";
    }
    if(state_aware&&include_state){
      key+=std::to_string(state.trace?state.trace->causal_id:0)+"/";
      key+=json::array({state.last_press,state.nominal_press,state.covered_press,state.started_hold_times,state.missing}).dump();
      if(state.actual_state_key)key+=*state.actual_state_key;
    }
    return key;
  };
  auto allocation_signature=[](const State &state){
    std::string key;
    for(int f=0;f<int(finger_count);++f){
      key+=std::to_string(f)+":";
      if(state.active[f]){const auto &c=*state.active[f];
        for(auto oi:c.objects)key+=std::to_string(oi)+",";
        if(c.press)key+="p"+std::to_string(*c.press);
      }
      key+=";";
    }
    return key;
  };
  auto topology_signature=[&](const State &state){
    std::string key;
    auto field=[&](std::size_t n){key+=std::to_string(n);key+=':';};
    auto sequence=[&](const auto &values){field(values.size());for(auto n:values)field(n);};
    field(state.trace?state.trace->topology_id:0);
    field(state.dye_history);
    sequence(state.missing);
    sequence(state.covered_press);
    field(state.started_hold_times.size());
    for(const auto &entry:state.started_hold_times)field(entry.first);
    std::vector<const Contact*> active;
    for(const auto &c:state.active)if(c)active.push_back(&*c);
    std::stable_sort(active.begin(),active.end(),[](auto a,auto b){return a->start<b->start;});
    for(std::size_t i=0;i<active.size();++i){
      const auto &c=*active[i];
      field(i>0&&std::abs(c.start-active[i-1]->start)<=eps);
      field(c.owner);
      field(c.stationary);
      field(c.press?*c.press+1:0);
      for(auto phase:work_cache.episode_phase(c))field(phase);
      sequence(c.objects);
      sequence(c.ticks);
    }
    return key;
  };
  // Apply the same source, quota and span contract to fresh downs and every
  // carry/continuation, including continuous contacts with no new down.
  // The Oracle already permits an uninterrupted ergonomic thumb carrier's
  // same-color successor closure. Offer that SAME existing episode here;
  // these proposal limits do not modify the authoritative finger grants.
  std::map<std::size_t,std::map<std::size_t,std::size_t>> carrier_closure;
  std::vector<double> carrier_root_expiry(s.objects.size(),-std::numeric_limits<double>::infinity());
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
  auto scoped_contact=[&](const State &state,const Contact &c){
    if(mode!=1)return true;
    double quota_begin=c.start;
    if(c.owner<2){
      // Extending the same base episode changes occupancy only after its
      // previous up. Reapplying a single minimum quota to its whole history
      // merges unrelated three/four-control intervals and rejects legal
      // continuations. Actual past consumption is still checked by replay.
      if(state.active[c.owner]&&c.start==state.active[c.owner]->start&&c.end>=state.active[c.owner]->end)
        quota_begin=state.active[c.owner]->end;
      bool auxiliary=state.trace&&std::any_of(state.trace->extra_counts.begin(),state.trace->extra_counts.end(),[](auto n){return n!=0;});
      for(std::size_t f=2;f<finger_count&&!auxiliary;++f)auxiliary=state.active[f].has_value();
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
      if(c.owner!=6&&c.owner!=7&&necessity.thumb_only_extra_sources.count(oi)&&!necessity.necessary_extra_sources.count(oi))return false;
      quota=std::min(*quota,*allowed);
    }}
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
    if(!solve_tool_invocations().empty()){
      std::vector<ContactQuotaSpan> combined;
      for(std::size_t i=0;i<spans.size();++i){const auto &span=spans[i];const auto &contact=*span_contacts[i];
        bool invoked=false;for(auto oi:contact.objects)invoked|=solve_tool_finger(s.objects[oi])==owners[contact.owner];
        if(!invoked||!span.additional_limit){combined.push_back(span);continue;}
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
      if(discrete(o)&&state.covered_press.count(oi))continue;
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
    std::set<std::string> routes,states;
    std::vector<State> diverse;
    std::vector<bool> used(next.size());
    std::map<std::string,std::size_t> variants;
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
      const auto best_touches=best.wrong_hand_touches;
      const int minimum_unresolved=best.unresolved;
      // Reserve half the finite beam for ordinary-macro histories. A single
      // survivor loses all ordinary hand/clock alternatives after the first
      // cheap composite Dwell. Both shapes still share one native timeline.
      const auto ordinary_limit=std::max<std::size_t>(1,limit/2);
      for(std::size_t i=0;i<next.size()&&diverse.size()<ordinary_limit;++i)if(!next[i].used_dwell&&next[i].fixed_prefix_errors==best_fixed&&next[i].unresolved==minimum_unresolved){
        auto key=signature(next[i]);if(!states.insert(key).second)continue;
        routes.insert(allocation_signature(next[i]));take(i);
      }
      if(in_multi_region){
        std::set<std::string> layers;
        for(std::size_t i=0;i<next.size()&&diverse.size()<std::max<std::size_t>(1,limit/2);++i){
          if(used[i])continue;
          if(next[i].fixed_prefix_errors!=best_fixed||next[i].unresolved!=minimum_unresolved)continue;
          std::string key;
          for(const auto &c:next[i].active)
            key+=!c?'-':(duty_layers(s,*c)&2u)?'s':'g';
          if(layers.insert(key).second){
            states.insert(signature(next[i]));
            routes.insert(allocation_signature(next[i]));
            take(i);
          }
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
                          v.wrong_hand_touches,v.acquisition_risk,extras,exchanges,v.unsafe_lifts};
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
  std::size_t visited_objects=0,probe_limit_stops=0,maximum_source_probes=0,hand_swap_states=0;
  std::size_t hold_gap_proposals=0,native_hold_gaps_admitted=0;
  std::size_t maximum_packet_width=base_width;
  bool generation_deadline=placement_deadline;
  for(std::size_t step=0;step<order.size();++step) {
    prefix_ranking=false;
    if(solve_expired(hand_safety_fallback?1.:2.)||(mapped_budget&&mapped_budget->states>=mapped_budget->maximum_states)){generation_deadline=true;break;}
    auto oi=order[step];
    const auto &o=s.objects[oi];std::vector<State> next;
    struct GapProposal {State state;std::vector<std::size_t> retained_ticks;double horizon;bool serial_hold=false;int owner=-1;bool late_hold=false;std::shared_ptr<const State> baseline;};
    std::vector<GapProposal> relaxed_gaps;
    const int mf_segment=mode==1?segment_at(o.time):-1;
    in_multi_region=mf_segment>=0;
    retain_pools|=in_multi_region&&work_cache.diverse_beam;
    if(mode==1)width=!note_domain&&in_multi_region?std::min<std::size_t>(base_width,10):base_width;
    if(note_domain){width=base_width;
      if(mixed_packet[step]&&step+1<packet_end[step])width=std::min(base_width*2,judgment::definition("execution").at("search").at("maximumBeamWidth").get<std::size_t>());
      maximum_packet_width=std::max(maximum_packet_width,width);
    }
    {
    ScheduleProbeBudget probes;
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
    if(joint&&o.kind=="arc"&&!joint_offsets.empty()){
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
            if(prefer_fixed_arc_hands&&!arc_hand_allowed(o,owners[f]))continue;
            auto candidate=state;bool provisional_gap=false;
            if(release_gap&&candidate.active[f]&&std::any_of(candidate.active[f]->objects.begin(),candidate.active[f]->objects.end(),[&](auto pi){return s.objects[pi].kind=="arc"&&s.objects[pi].arc.color==o.arc.color;})){
              auto retired=*candidate.active[f];
              const double quantum=judgment::definition("judgment").at("dye").at("replayStepMs");
              retired.end=std::min(retired.end,std::max(earliest_release(s,retired)+quantum,retired.frozen_through));
              if(valid(s,retired)&&stable(s,retired))candidate.active[f]=retired;
              // This is a provisional candidate, not a release certificate.
              // The shared native cohort must establish every old duty and
              // the actual release/reacquisition before the Macro may exit.
              provisional_gap=true;
            }
            if(candidate.active[f]&&candidate.active[f]->end>start)continue;
            Contact c;c.owner=f;c.start=start;c.end=o.end;c.objects={oi};c.ticks=o.ticks;c.point=o.point;c.offset=offset;
            if(note_domain&&settings.value("diagnosticPhraseStates",false)&&feedback_coupled&&release_diagnostics.insert({oi,f}).second)
              std::cerr<<json{{"stage","phrase-native-release-admission"},{"phrase",note_domain->phrase->id},{"source",oi},{"finger",owners[f]},{"provisional",provisional_gap},{"oldUp",candidate.active[f]?json(candidate.active[f]->end):json(nullptr)},{"start",start},{"shape",valid(s,c)},{"connected",reserves_connected_control(s,c)}}.dump()<<'\n';
            if(c.end<=c.start||!valid(s,c)||!stable(s,c)||!reserves_connected_control(s,c))continue;
            if(candidate.active[f]&&start-candidate.active[f]->end<eps&&distance(at(s,*candidate.active[f],candidate.active[f]->end),at(s,c,start))>eps)continue;
            // Jointly move only an otherwise independent peer controller in
            // the same acquisition window. Its entire authored shape stays
            // rigid; discrete inputs and unrelated normal duties stay fixed.
            if(peer_shift){auto [g,shift]=*peer_shift;
              if(g==f||!candidate.active[g])continue;
              auto &peer=*candidate.active[g];peer.offset=shift;
              if(!valid(s,peer)||!stable(s,peer)||!reserves_connected_control(s,peer)||!(capacity(s,candidate,peer,g)&&(mode!=1||same_hand_span_ok(s,candidate,peer,g)))||(!down_safe(s,candidate,peer)||!holds_activated(s,candidate,peer)||!scoped_contact(candidate,peer)))continue;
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
        if(solve_expired(hand_safety_fallback?1.:2.)||budget.states>=budget.limit||budget.source_states[oi]>=std::max<std::size_t>(1,budget.limit/std::max<std::size_t>(1,window_members[window_roots[oi]])))return;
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
    std::vector<State> ownership;
    if(hand_safety_fallback)ownership=beam;
    if(hand_safety_fallback&&o.kind=="arc")for(const auto &state:beam){
      bool relevant=false,allowed=true,changed=false;
      auto swapped=state;
      for(int f:{0,1})if(state.active[f]){
        const auto &old=*state.active[f];
        if(old.start<=o.time&&(old.end>=o.time||(old.press&&old.ticks.empty()))&&
           !schedule_hand_allowed(s,o,owners[f],o.time)&&proposal_arc_touch(s,o,at(s,old,o.time),o.time))relevant=true;
        auto exchanged=old;exchanged.owner=f^1;if(!valid(s,exchanged))allowed=false;
        if(state.finalized[f^1]&&state.finalized[f^1]->end>old.start-eps)allowed=false;
        changed=true;
      }
      if(!relevant||!allowed||!changed)continue;
      std::swap(swapped.active[0],swapped.active[1]);
      std::swap(swapped.last_press[0],swapped.last_press[1]);
      std::swap(swapped.nominal_press[0],swapped.nominal_press[1]);
      for(int f:{0,1})if(swapped.active[f])swapped.active[f]->owner=f;
      rank(s,work_cache,swapped);ownership.push_back(std::move(swapped));++hand_swap_states;
    }
    for(const auto &state:hand_safety_fallback?ownership:beam) {
      std::shared_ptr<const State> hold_gap_baseline;
      if(discrete(o)&&state.covered_press.count(oi)){next.push_back(state);continue;}
      if(!discrete(o)){
        auto covered=[&](const Contact &c){return c.macro<macro_graph.macros.size()&&macro_graph.macros[c.macro].kind==MacroKind::Dwell&&std::find(c.objects.begin(),c.objects.end(),oi)!=c.objects.end()&&std::all_of(o.ticks.begin(),o.ticks.end(),[&](auto ti){return std::find(c.ticks.begin(),c.ticks.end(),ti)!=c.ticks.end();});};
        bool mapped=false;for(const auto &c:state.active)if(c)mapped|=covered(*c);
        for(auto t=state.trace;!mapped&&t;t=t->previous)mapped|=covered(t->contact);
        if(mapped){next.push_back(state);continue;}
      }
      std::vector<double> starts{o.time};double required=o.time,last_end=o.end;
      if(!discrete(o)) {
        auto first=s.windows(s.ticks[o.ticks.front()]);auto last=s.windows(s.ticks[o.ticks.back()]);
        if(first.empty()||last.empty())continue;
        starts.push_back(o.time-margin_ms());
        if(o.kind=="arc")starts.push_back(o.time-judgment_parameter("earlyLostMs")-margin_ms());
        starts.push_back(std::min(first.front()[0]+margin_ms(),first.front()[1]));
        starts.push_back((first.front()[0]+first.front()[1])/2);
        // A preceding Macro can leave a native protection/cooldown calendar.
        // Its successor may need the late side of the SAME first window.
        if(nominal_acceptance_only&&note_domain&&note_domain->entry&&o.kind=="arc"&&o.time<=note_domain->phrase->begin+2*margin_ms()){
          const double q=judgment::definition("judgment").at("dye").at("replayStepMs");
          starts.push_back(std::max(first.front()[0],first.front()[1]-q));
        }
        required=last.front()[0];last_end=last.back()[1];
        if(o.kind=="hold"){
          const double shoulder=nominal_acceptance_only&&local_hold_profile?0.:margin_ms();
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
      std::size_t packet=0;for(auto index:s.discrete_order)if(std::abs(s.objects[index].time-o.time)<=2)++packet;
      for(int fallback=0;fallback<(in_multi_region?1:2)&&!possible;++fallback){
        auto coarse_valid=[&](const Contact &v,const State *retained=nullptr){
          if(!valid(s,v)||!holds_activated(s,retained?*retained:state,v))return false;
          const auto &calendar=retained?*retained:state;
          if(v.owner>=0&&calendar.finalized[v.owner]){
            const auto &previous=*calendar.finalized[v.owner];
            auto transfer=assess_air_transfer(design,{owners[v.owner],previous.point,at(s,v,v.start),previous.end,v.start});
            if(transfer.zero_time_displacement)return false;
          }
          if(!solve_tool_invocations().empty()&&v.press){
            const auto &calendar=retained?*retained:state;
            for(auto ai:s.arc_objects){const auto &arc=s.objects[ai];const auto bound=solve_tool_finger(arc);
              if(bound.empty()||bound==owners[v.owner]||!s.present(arc,v.start)||!s.accepts(arc,at(s,v,v.start),v.start))continue;
              bool held=false;auto holder=[&](const Contact &peer){
                return owners[peer.owner]==bound&&peer.start<v.start-eps&&peer.end>v.start&&
                  std::find(peer.objects.begin(),peer.objects.end(),ai)!=peer.objects.end();};
              for(const auto &peer:calendar.active)if(peer)held|=holder(*peer);
              for(auto t=calendar.trace;t&&t->max_end>v.start;t=t->previous)held|=holder(t->contact);
              if(!held)return false;
            }
          }
          // A down carried into an Arc must not acquire the other hand's
          // color during its entry. That ownership can poison an entire
          // connected family even though every local tick has geometry.
          const bool carrier=std::any_of(v.objects.begin(),v.objects.end(),[&](auto oi){return s.objects[oi].kind=="arc";});
          return !in_multi_region||!v.press||!carrier||incidental_wrong_hand_touches(s,v)==0;
        };
        auto coarse_down_safe=[&](State &v,Contact &c){
          // down_safe can bind an incidental real down and append its Source.
          // Check the final object set, including that down's extra quota.
          return down_safe(s,v,c)&&holds_activated(s,v,c)&&scoped_contact(v,c);
        };
        for(int f:work_cache.fingers) {
        const auto inherited=(f>=2&&state.active[f])?source_quota(*state.active[f],oi):std::nullopt;
        const bool carrier_only=mode==1&&f>=2&&!necessity.eligible_extra_sources.count(oi)&&bool(inherited);
        if(prefer_fixed_arc_hands&&!arc_hand_allowed(o,owners[f]))continue;
        // An Arc may become colorless at its actual visit. valid() checks
        // every constructed hit clock after its contact has been built.
        if(o.kind!="arc"&&!schedule_hand_allowed(s,o,owners[f],o.time))continue;
        if(mode==1&&f>=2&&f!=6&&f!=7&&necessity.thumb_only_extra_sources.count(oi)&&!necessity.necessary_extra_sources.count(oi))continue;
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
        for(auto a:starts)for(auto placement:placements[oi][f]) {
          if(mode==1&&f>=2&&o.kind=="arc"&&shared_onset&&a>o.time)continue;
          if(mode==1&&f>=2){
            std::set<int> active{f};
            for(int owner=0;owner<int(finger_count);++owner)if(state.active[owner]&&state.active[owner]->start<=a&&state.active[owner]->end>a)active.insert(owner);
            for(auto trace=state.trace;trace&&trace->max_end>a;trace=trace->previous)if(trace->contact.start<=a&&trace->contact.end>a)active.insert(trace->contact.owner);
            if(solve_tool_finger(o).empty()&&contacts_beyond_base(active.size())>(carrier_only?*inherited:necessity.extra_limit.at(oi)))continue;
          }
          Contact c;c.owner=f;c.start=a;c.end=discrete(o)?a+8:std::max(a,std::min(last_end,required+margin_ms()+1));
          if(placement.release)c.end=*placement.release;
          else if(o.kind=="arc")c.end=std::max(c.end,o.end);
          if(c.end<=c.start+eps)continue;
          c.macro=placement.macro;
          c.objects={oi};c.ticks=discrete(o)?std::vector<std::size_t>{}:o.ticks;c.point=placement;c.stationary=o.kind!="arc"||placement.dwell;
          if(placement.dwell&&placement.macro<macro_graph.macros.size()){
            const auto &macro=macro_graph.macros[placement.macro];c.objects=macro.sources;c.ticks=macro.covers;
          }
          if(discrete(o))c.press=oi;
          // Retain a clock shoulder for a mapped Dwell, using the unchanged
          // native margin probes. A cheaper but fragile prefix must not evict
          // the viable parent of a later real down/Hold continuation.
          if(placement.dwell&&!stable(s,c))continue;
          State candidate=state;candidate.used_dwell|=placement.dwell;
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
                if(middle.press){excursion.covered_press.insert(*middle.press);excursion.nominal_press[f]=s.objects[*middle.press].time;}
                if(!coarse_valid(resumed,&excursion)||!coarse_down_safe(excursion,resumed)||!capacity(s,excursion,resumed,f)||(mode==1&&!same_hand_span_ok(s,excursion,resumed,f)))continue;
                excursion.active[f]=resumed;excursion.last_press[f]=resumed.start;
                if(resumed.press){excursion.covered_press.insert(*resumed.press);excursion.nominal_press[f]=s.objects[*resumed.press].time;}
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
              bool omit=!old.press&&coarse_valid(resumed)&&stable(s,resumed);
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
              bool prefix_valid=omit||(prefix.end>prefix.start+(prefix.press?8.:0.)&&coarse_valid(prefix)&&stable(s,prefix));
              if(lift&&prefix_valid&&stable(s,resumed)){
                auto excursion=state;excursion.active[f].reset();
                if(!omit)append(s,work_cache,excursion,prefix);
                if(coarse_valid(resumed,&excursion)&&coarse_down_safe(excursion,resumed)&&(capacity(s,excursion,resumed,f)&&(mode!=1||same_hand_span_ok(s,excursion,resumed,f)))){
                  excursion.active[f]=resumed;excursion.covered_press.insert(oi);excursion.last_press[f]=a;excursion.nominal_press[f]=o.time;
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
              if((omit||(coarse_valid(prefix)&&stable(s,prefix)))&&stable(s,resumed)){
                auto excursion=state;excursion.active[f].reset();if(!omit)append(s,work_cache,excursion,prefix);
                if(coarse_valid(resumed,&excursion)&&coarse_down_safe(excursion,resumed)&&(capacity(s,excursion,resumed,f)&&(mode!=1||same_hand_span_ok(s,excursion,resumed,f)))){
                  excursion.active[f]=resumed;rank(s,work_cache,excursion);next.push_back(std::move(excursion));possible=true;if(f<2)base_available=true;++searched;
                }
              }
            }
            // A connected same-color Arc is a continuation of the same real
            // control episode, even when the earlier last tick was already hit.
            if(o.kind=="arc") {
              bool continuation=false;
              for(auto previous:old.objects)if(s.objects[previous].kind=="arc"&&s.objects[previous].arc.color==o.arc.color&&
                (std::find(o.predecessors.begin(),o.predecessors.end(),previous)!=o.predecessors.end()||old.end<=a))continuation=true;
              if(continuation) {
                auto joined=old;joined.end=std::max(old.end,c.end);for(auto source:c.objects)if(std::find(joined.objects.begin(),joined.objects.end(),source)==joined.objects.end())joined.objects.push_back(source);
                joined.ticks.insert(joined.ticks.end(),c.ticks.begin(),c.ticks.end());joined.stationary=old.stationary&&c.stationary&&old.point==c.point;
                WorkKey geometry_key{joined.owner,joined.start,joined.end,joined.stationary,joined.point,joined.offset,joined.objects,joined.ticks,joined.press,joined.entry_return,false,0,0,Point{},joined.frozen_route.get(),joined.frozen_through};
                auto continuation_key=std::make_tuple(geometry_key,old.end,old.macro);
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
                      auto route=encoded(s,joined,0,false);route["path"]=json::array();
                      const auto prior=encoded(s,old,0,false);
                      for(const auto &k:prior.at("path"))if(k.at("timeMs").get<double>()<fixed)route["path"].push_back(k);
                      route["path"].push_back({{"timeMs",fixed},{"point",at(s,old,fixed)}});
                      route["path"].push_back({{"timeMs",o.time},{"point",escape}});
                      route["path"].push_back({{"timeMs",arrival},{"point",at(s,joined,arrival)}});
                      auto delayed=joined;delayed.frozen_route=std::make_shared<const json>(std::move(route));delayed.frozen_through=arrival;
                      delayed.frozen_route=work_cache.geometry(delayed).canonical;
                      continuations.push_back(std::move(delayed));
                    }break;
                  }
                }
                if(cached==work_cache.continuations.end()){
                  if(work_cache.continuations.size()>=512)work_cache.continuations.clear();
                  work_cache.continuations.emplace(std::move(continuation_key),continuations);
                }
                bool admitted=false;
                for(auto &route:continuations){
                  const bool valid_route=coarse_valid(route),scope_ok=valid_route&&scoped_contact(candidate,route),capacity_ok=scope_ok&&capacity(s,candidate,route,f),geometry_ok=capacity_ok&&(mode!=1||same_hand_span_ok(s,candidate,route,f));
                  if(settings.value("diagnosticPhraseStates",false)&&note_domain&&f<2&&continuation_diagnostics.insert({oi,f}).second)
                    std::cerr<<json{{"stage","phrase-continuation-admission"},{"phrase",note_domain->phrase->id},{"source",oi},{"finger",owners[f]},{"shape",valid(s,route)},{"coarse",valid_route},{"scope",scope_ok},{"capacity",capacity_ok},{"geometry",geometry_ok},{"oldFrozenThrough",std::isfinite(old.frozen_through)?json(old.frozen_through):json(nullptr)}}.dump()<<'\n';
                  if(!geometry_ok)continue;
                  auto carried=candidate;carried.active[f]=std::move(route);rank(s,work_cache,carried);next.push_back(std::move(carried));possible=true;admitted=true;
                  if(f<2)base_available=true;++searched;
                }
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
                if(admitted)continue;
              }
            }
            // A sky/tap down may remain on screen and become a later Arc/Hold
            // control. Do not invent a fresh down in an approaching sky's Far
            // window. The original press and every continuous tick remain.
            if(carrier_only)continue;
            if(!discrete(o)&&old.press&&old.end<=a&&discrete_carry_clear(s,old,c)){
              auto joined=old;joined.end=std::max(old.end,c.end);for(auto source:c.objects)if(std::find(joined.objects.begin(),joined.objects.end(),source)==joined.objects.end())joined.objects.push_back(source);
              joined.ticks.insert(joined.ticks.end(),c.ticks.begin(),c.ticks.end());joined.stationary=old.stationary&&c.stationary&&old.point==c.point;
              if(coarse_valid(joined)&&stable(s,joined)&&scoped_contact(candidate,joined)&&(capacity(s,candidate,joined,f)&&(mode!=1||same_hand_span_ok(s,candidate,joined,f)))){
                auto carried=candidate;carried.active[f]=joined;rank(s,work_cache,carried);next.push_back(std::move(carried));
                possible=true;if(f<2)base_available=true;++searched;
              }
            }
            // Merge a new down into the entry of a continuous control. One down
            // consumes one discrete object while supporting continuous ticks.
            if(discrete(o)&&!old.press) {
              auto joined=old;joined.start=a;joined.press=oi;for(auto source:c.objects)if(std::find(joined.objects.begin(),joined.objects.end(),source)==joined.objects.end())joined.objects.push_back(source);
              // Normal moving snakes keep their following geometry. A cheap
              // whole-contact stationary alternative is not a local yellow
              // exemption; simplification belongs to the verified local pass.
              joined.stationary=!moving_arc(s,joined);joined.point=placement;
              if(coarse_valid(joined)&&reserves_connected_control(s,joined)&&stable(s,joined)&&coarse_down_safe(candidate,joined)&&(capacity(s,candidate,joined,f)&&(mode!=1||same_hand_span_ok(s,candidate,joined,f)))) {
                candidate.active[f]=joined;candidate.covered_press.insert(oi);candidate.last_press[f]=a;candidate.nominal_press[f]=o.time;
                rank(s,work_cache,candidate);next.push_back(std::move(candidate));possible=true;if(f<2)base_available=true;++searched;applied=true;
              }
            }
            if(applied)continue;
            // Two long sources can share one real continuous contact, with all
            // original ticks retained and independently replayed.
            if(!discrete(o)&&!old.press&&old.end>=a) {
              auto joined=old;joined.start=std::min(old.start,a);joined.end=std::max(old.end,c.end);
              for(auto source:c.objects)if(std::find(joined.objects.begin(),joined.objects.end(),source)==joined.objects.end())joined.objects.push_back(source);joined.ticks.insert(joined.ticks.end(),c.ticks.begin(),c.ticks.end());
              // Preserve the ordinary moving prefix and share only the later
              // compatible control. Whole-episode stationarity is not required.
              joined.stationary=old.stationary&&c.stationary&&old.point==c.point;
              if(coarse_valid(joined)&&reserves_connected_control(s,joined)&&stable(s,joined)&&coarse_down_safe(candidate,joined)&&(capacity(s,candidate,joined,f)&&(mode!=1||same_hand_span_ok(s,candidate,joined,f)))) {
                auto merged=candidate;merged.active[f]=joined;rank(s,work_cache,merged);next.push_back(std::move(merged));possible=true;
                if(f<2)base_available=true;++searched;applied=true;
              }
              auto choices=seeds(s,oi);choices.push_back(at(s,old,a));
              const auto cover=stationary_cover(s,joined.objects);
              const bool identified_cover=moving_arc(s,joined)&&cover&&!cover->mixed_colors;
              const auto stationary_choices=!moving_arc(s,joined)?choices:identified_cover?cover->points:std::vector<Point>{};
              if(identified_cover)for(auto source:joined.objects){
                // This family covers complete Source paths, including their
                // entries. Late independent clocks can let a peer consume a
                // gray Arc first, despite a correct geometric assignment.
                // Capacity/activation/input checks below reject an occupied
                // prefix; never borrow a finalized episode or invent a lift.
                joined.start=std::min(joined.start,s.objects[source].time);
                joined.end=std::max(joined.end,s.objects[source].end);
              }
              for(auto p:stationary_choices) {
                joined.stationary=true;joined.point=p;
                if(identified_cover&&!scoped_contact(candidate,joined))continue;
                if(coarse_valid(joined)&&reserves_connected_control(s,joined)&&stable(s,joined)&&coarse_down_safe(candidate,joined)&&(capacity(s,candidate,joined,f)&&(mode!=1||same_hand_span_ok(s,candidate,joined,f)))) {
                  auto merged=candidate;merged.active[f]=joined;rank(s,work_cache,merged);next.push_back(std::move(merged));possible=true;if(f<2)base_available=true;++searched;applied=true;
                  if(identified_cover)++identified_cover_proposals;
                  if(!identified_cover)break;
                }
              }
            }
            if(applied)continue;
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
                  inserted.covered_press.insert(oi);inserted.last_press[f]=a;inserted.nominal_press[f]=o.time;
                  rank(s,work_cache,inserted);next.push_back(std::move(inserted));possible=true;if(f<2)base_available=true;++searched;
                }
                continue;
              } else continue;
            }
            if(!coarse_valid(old))continue;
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
          if(c.press){candidate.covered_press.insert(*c.press);candidate.nominal_press[f]=s.objects[*c.press].time;}
          if(fallback)++candidate.unsafe_lifts;rank(s,work_cache,candidate);next.push_back(std::move(candidate));possible=true;if(f<2)base_available=true;++searched;
        }
      }
      }
      if(!possible) {auto missing=state;++missing.unresolved;missing.missing.push_back(oi);missing.cost+=proposal_parameter("unresolvedPenalty");next.push_back(std::move(missing));}
    }
    // Spend native gap replays only when the ordinary cohort cannot consume
    // this real down. Replaying every clock/placement variant would exhaust
    // the chart's checkpoint budget before later musical domains are visited.
    const bool serial_hold=std::any_of(relaxed_gaps.begin(),relaxed_gaps.end(),[](const auto &p){return p.serial_hold;});
    if(!relaxed_gaps.empty()&&(serial_hold||std::none_of(next.begin(),next.end(),[&](const auto &state){return discrete(o)?state.covered_press.count(oi)>0:std::find(state.missing.begin(),state.missing.end(),oi)==state.missing.end();}))){
      std::stable_sort(relaxed_gaps.begin(),relaxed_gaps.end(),[&](const auto &a,const auto &b){return a.serial_hold!=b.serial_hold?a.serial_hold:prefer(a.state,b.state);});
      std::size_t checked_gaps=0;std::set<std::pair<int,bool>> hold_boundaries;
      std::map<const State*,json> actual_hold_baselines;
      for(auto &proposal:relaxed_gaps){
        if(o.kind=="hold"&&!hold_boundaries.insert({proposal.owner,proposal.late_hold}).second)continue;
        if(checked_gaps++>=std::min<std::size_t>(width,4)||optional_work_exhausted())break;
        auto &excursion=proposal.state;json records=json::array();
        for(const auto &contact:contacts(excursion,work_cache.mirror))records.push_back(encoded(s,contact,records.size(),false));
        std::vector<const json*> actual;for(const auto &record:records)actual.push_back(&record);
        ++work_usage.replayChecks;
        auto replay=replay_timeline_incremental(s,actual,proposal.horizon,excursion.replay_checkpoint);
        bool consumed=false;
        if(o.kind=="hold"){
          const auto observed=replay_state_view(replay.checkpoint);consumed=observed.at("holdStarted").at(oi).get<bool>();
        }else for(const auto &input:replay.report.at("physicalInputConsumptions"))consumed|=input.at("source")==o.id;
        std::set<std::string> earned;
        for(const auto &hit:replay.report.at("judgmentHits"))earned.insert(hit.at("judgment"));
        bool retained=consumed;
        for(auto ti:proposal.retained_ticks)retained&=earned.count(s.ticks[ti].id)>0;
        if(!retained)continue;
        if(o.kind=="hold"){
          auto physical=[&](const State &value){json plan={{"format","execution-plan/2"},{"contacts",json::array()}};
            for(const auto &contact:contacts(value,work_cache.mirror))plan["contacts"].push_back(encoded(s,contact,plan["contacts"].size(),false));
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
    }catch(const ScheduleProbeLimit &limit){
      if(limit.deadline)generation_deadline=true;
      else ++probe_limit_stops;
    }
    maximum_source_probes=std::max(maximum_source_probes,probes.probes);
    }
    if(generation_deadline)break;
    if(next.empty()){for(auto &v:beam){++v.unresolved;v.missing.push_back(oi);}visited_objects=step+1;continue;}
    // Preserve different ownership/route choices before spending beam slots
    // on phase variants of the same choice. No source/hand recipe is stored.
    bool group_end=step+1==order.size()||s.objects[order[step+1]].time!=o.time;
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
    if(!s.arc_objects.empty()&&prefix_limit>0&&!solve_expired(schedule_solve_reserve)&&group_end&&prefix_due&&checkpoints<std::size_t(prefix_limit)){
      next=prune(std::move(next),width*prefix_rules.at("candidateMultiplier").get<std::size_t>());
      if(mode==1)std::stable_sort(next.begin(),next.end(),prefer);
      // All simultaneous heads have been offered. Replay their acquisition
      // before pruning the choices needed by the next real input group.
      const double acquisition_shoulder=(risk_directed||settings.contains("_nativeAcquisitionSources"))?
        judgment::definition("judgment").at("dye").at("replayStepMs").get<double>():judgment_parameter("earlyLostMs")+margin_ms();
      const double raw_horizon=acquisition_due?(step+1<order.size()?s.objects[order[step+1]].time-acquisition_shoulder:note_domain->phrase->end):
        mode==1&&!note_domain?mf_segments[mf_segment][1]:o.time-judgment_parameter("earlyLostMs")-margin_ms();
      const double horizon=note_domain?std::min(raw_horizon,note_domain->phrase->end):raw_horizon;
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
      std::size_t calls_before=prefix_calls,steps_before=prefix_steps,reused_before=prefix_reused_steps;
      const double remaining=std::max(0.,64.-schedule_solve_reserve);
      const double slice=mode==1?std::min(remaining,std::max(.75,remaining/std::max(1,prefix_limit-int(checkpoints)))):remaining;
      std::map<std::string,std::size_t> dye_histories;
      try{RepairBudget budget(slice);
      replay_prefix_cohort(next,horizon,[&](State &state,double horizon){
        repair_checkpoint();
        json records=json::array();for(const auto &c:contacts(state,work_cache.mirror))records.push_back(encoded(s,c,records.size(),false));
        std::vector<const json*> actual;for(const auto &c:records)actual.push_back(&c);
        ++prefix_calls;++work_usage.replayChecks;auto result=replay_timeline_incremental(s,actual,horizon,state.replay_checkpoint);
        auto &replay=result.report;state.replay_checkpoint=std::move(result.checkpoint);
        prefix_steps+=result.steps;prefix_reused_steps+=result.reusedSteps;
        state.prefix_errors=replay.at("ambiguities").size();
        const auto before=state.pool==BeamPool::Conservative?stable_fixed_before:fixed_before;
        state.fixed_prefix_errors=schedule::fixed_prefix_errors(replay,before);
        if(retain_pools){
          auto dye=replay.at("dye");
          for(auto &event:dye)event.erase("timeMs");
          auto [it,inserted]=dye_histories.emplace(dye.dump(),next_dye_history);
          if(inserted)++next_dye_history;
          state.dye_history=it->second;
        }
        if(state_aware){
          // The real simulator's acquisition/up/release/group ledger carries
          // owner, protection and cooldown transitions. Exact causal contact
          // interning above distinguishes mutations after this checkpoint.
          state.actual_state_key=std::make_shared<const std::string>(json::array({horizon,replay.at("dye"),replay.at("physicalInputConsumptions"),replay.at("judgmentHits")}).dump());
        }
        for(const auto &issue:replay.at("issues"))if(issue.at("rule")!="J007")++state.prefix_errors;
        json prefix_plan={{"contacts",std::move(records)}},prefix_report={{"status",replay.at("issues").empty()&&replay.at("ambiguities").empty()?"valid":"invalid"},{"judgmentHits",std::move(replay["judgmentHits"])},{"timelineAudit",{{"dye",std::move(replay["dye"])},{"physicalInputConsumptions",std::move(replay["physicalInputConsumptions"])}}}};
        if(!solve_tool_invocations().empty())prefix_plan["techniqueInvocations"]=solve_tool_invocations();
        auto &prefix_hits=prefix_report["judgmentHits"];prefix_hits.erase(std::remove_if(prefix_hits.begin(),prefix_hits.end(),[&](const json &h){return h.at("timeMs").get<double>()>=horizon;}),prefix_hits.end());
        auto &prefix_dye=prefix_report["timelineAudit"]["dye"];prefix_dye.erase(std::remove_if(prefix_dye.begin(),prefix_dye.end(),[&](const json &e){return e.at("timeMs").get<double>()>=horizon;}),prefix_dye.end());
        const auto hand_violations=arc_hand_violations(s,prefix_plan,prefix_report);
        state.prefix_errors+=hand_violations.size();
        for(const auto &v:hand_violations)if(v.at("timeMs").get<double>()<before-eps)++state.fixed_prefix_errors;
        state.prefix_hand_events=actual_arc_hand_event_count(s,prefix_plan,prefix_report);
        if(note_domain&&mode==1){
          auto &inputs=prefix_report["timelineAudit"]["physicalInputConsumptions"];
          inputs.erase(std::remove_if(inputs.begin(),inputs.end(),[&](const json &e){return e.at("timeMs").get<double>()>=horizon;}),inputs.end());
          const auto scope=assess_finger_scope(s,scope_prefix_plan(prefix_plan,horizon),necessity,prefix_report,hand_violations);
          state.prefix_errors+=!scope.value("fingerScopeSupported",false)+!scope.value("sameHandGeometryCompliant",false);
        }
      });
      }catch(const RepairDeadlineReached &){complete=false;}
      prefix_seconds+=std::chrono::duration<double>(std::chrono::steady_clock::now()-prefix_started).count();
      if(complete)prefix_ranking=true;else ++aborted_checkpoints;
      prefix_audit.push_back({{"horizonMs",horizon},{"fixedBeforeMs",fixed_before},{"segment",mf_segment},{"candidates",next.size()},
        {"replayCalls",prefix_calls-calls_before},{"committed",complete},
        {"steps",prefix_steps-steps_before},{"reusedSteps",prefix_reused_steps-reused_before}});
      if(complete){json errors=json::array(),fixed=json::array();for(const auto &v:next){errors.push_back(v.prefix_errors);fixed.push_back(v.fixed_prefix_errors);}prefix_audit.back()["candidateErrors"]=std::move(errors);prefix_audit.back()["candidateFixedErrors"]=std::move(fixed);}
      ++checkpoints;last_checkpoint=step+1;
    }
    json preference_step;
    if(settings.value("diagnosticFingerPreference",false))preference_step={{"source",s.objects[oi].id},{"before",finger_stats(next)}};
    if(settings.value("diagnosticPhraseStates",false)&&note_domain&&o.kind=="hold"){
      json counts=json::object();for(int f:work_cache.fingers){std::size_t n=0;for(const auto &v:next)if(v.active[f]&&std::find(v.active[f]->objects.begin(),v.active[f]->objects.end(),oi)!=v.active[f]->objects.end())++n;counts[owners[f]]=n;}
      std::cerr<<json{{"stage","phrase-hold-candidates-before-prune"},{"phrase",note_domain->phrase->id},{"source",oi},{"fingers",counts},{"beamWidth",width}}.dump()<<'\n';
    }
    beam=prune(std::move(next),width);
    if(settings.value("diagnosticPhraseStates",false)){
      json rows=json::array();for(const auto &v:beam){json active=json::array();
        for(const auto &c:v.active)if(c)active.push_back({{"finger",owners[c->owner]},{"start",c->start},{"end",c->end},{"press",c->press?json(*c->press):json(nullptr)},{"objects",c->objects},{"point",c->point}});
        rows.push_back({{"covered",v.covered_press},{"unresolved",v.unresolved},{"prefixErrors",v.prefix_errors},{"fixedErrors",v.fixed_prefix_errors},{"active",active}});
      }
      std::cerr<<(json{{"stage","phrase-note-states"},{"phrase",note_domain?json(note_domain->phrase->id):json(nullptr)},{"source",oi},{"rows",rows}}.dump()+"\n");
    }
    if(prefix_ranking){json errors=json::array(),fixed=json::array();for(const auto &v:beam){errors.push_back(v.prefix_errors);fixed.push_back(v.fixed_prefix_errors);}prefix_audit.back()["selectedErrors"]=std::move(errors);prefix_audit.back()["selectedFixedErrors"]=std::move(fixed);}
    visited_objects=step+1;
    if(settings.value("diagnosticFingerPreference",false)){preference_step["after"]=finger_stats(beam);preference_beam.push_back(std::move(preference_step));}
  }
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
    using Quality=std::tuple<std::size_t,std::size_t,bool,double>;
    std::vector<std::pair<Quality,PhraseAlternative>> checked;
    for(auto &state:beam){
      auto actual=contacts(state,work_cache.mirror);json cs=json::array();
      for(const auto &c:actual)cs.push_back(encoded(s,c,cs.size(),false));
      json plan={{"format","execution-plan/2"},{"contacts",cs}};
      if(!solve_tool_invocations().empty())plan["techniqueInvocations"]=solve_tool_invocations();
      std::vector<const json*> pointers;for(const auto &c:plan.at("contacts"))pointers.push_back(&c);
      ++work_usage.replayChecks;auto boundary=replay_timeline_incremental(s,pointers,seam,state.replay_checkpoint);
      ++work_usage.replayChecks;auto replay=replay_timeline_incremental(s,pointers,phrase.end+margin_ms(),boundary.checkpoint);
      std::set<std::string> hits,inputs;for(const auto &hit:replay.report.at("judgmentHits"))hits.insert(hit.at("judgment"));
      for(const auto &input:replay.report.at("physicalInputConsumptions"))inputs.insert(input.at("source"));
      const auto observed=replay_state_view(replay.checkpoint);
      std::size_t missed=0,errors=0,closed_missing=0;json missing=json::array(),defects=json::array();std::set<std::string> missed_duties;
      const double checked_until=phrase.end+margin_ms();
      double earliest_blocker=std::numeric_limits<double>::infinity();
      auto closed_duty=[&](bool closed,double nominal){
        if(closed){++closed_missing;earliest_blocker=std::min(earliest_blocker,nominal);}
      };
      for(std::size_t ti=0;ti<s.ticks.size();++ti)if(s.ticks[ti].time<phrase.end&&(domain.entry||s.ticks[ti].time>=phrase.begin)&&!hits.count(s.ticks[ti].id)){
        ++missed;missed_duties.insert("tick:"+s.ticks[ti].id);if(missing.size()<12)missing.push_back({{"tick",s.ticks[ti].id},{"source",s.objects[s.ticks[ti].object].id},{"nominal",s.ticks[ti].time}});
        const auto windows=s.windows(s.ticks[ti]);
        closed_duty(std::none_of(windows.begin(),windows.end(),[&](auto w){return w[1]>=checked_until;}),s.ticks[ti].time);
      }
      for(const auto &o:s.objects)if(o.time<phrase.end&&(domain.entry||o.time>=phrase.begin)){
        if(discrete(o)&&!inputs.count(o.id)){++missed;missed_duties.insert("down:"+o.id);closed_duty(o.time+judgment_parameter("lateWindowMs")<checked_until,o.time);}
        else if(o.kind=="hold"&&(!observed.contains("holdStarted")||!observed.at("holdStarted").at(&o-s.objects.data()).get<bool>())){++missed;missed_duties.insert("hold:"+o.id);closed_duty(o.end<checked_until,o.time);}
      }
      std::set<std::string> local_sources;for(auto oi:phrase.notes)local_sources.insert(s.objects[oi].id);
      for(auto oi:phrase.incoming_carry)local_sources.insert(s.objects[oi].id);
      for(const auto &e:replay.report.at("issues"))if(e.at("rule")!="J007"&&e.at("endMs").get<double>()<phrase.end){
        bool relevant=bool(domain.entry);for(const auto &id:e.at("sources"))relevant|=local_sources.count(id.get<std::string>())>0;
        errors+=relevant;if(relevant)defects.push_back(e);
      }
      json report={{"status",replay.report.at("issues").empty()&&replay.report.at("ambiguities").empty()?"valid":"invalid"},{"judgmentHits",replay.report.at("judgmentHits")},{"timelineAudit",replay.report}};
      const auto hand_events=arc_hand_violations(s,plan,report);
      errors+=hand_events.size()+replay.report.at("ambiguities").size();
      for(const auto &event:hand_events)defects.push_back(event);
      for(const auto &event:replay.report.at("ambiguities"))defects.push_back(event);
      for(const auto &event:defects)
        earliest_blocker=std::min(earliest_blocker,event.value("timeMs",event.value("startMs",earliest_blocker)));
      auto actual_scope=assess_finger_scope(s,scope_prefix_plan(plan,phrase.end+margin_ms()),necessity,report,hand_events);
      const bool scoped=actual_scope.value("fingerScopeSupported",false)&&actual_scope.value("sameHandGeometryCompliant",false);
      if(!scoped){++errors;defects.push_back({{"rule","macro-actual-finger-scope"},{"fingerScopeSupported",actual_scope.value("fingerScopeSupported",false)},{"sameHandGeometryCompliant",actual_scope.value("sameHandGeometryCompliant",false)}});}
      auto motion=review_route_motion(plan);errors+=motion.at("invalidRouteConditions").get<std::size_t>()+motion.at("route").at("untimedDisplacements").get<std::size_t>();
      const auto &peak=motion.at("route").at("peakSpeed");const double speed=peak.is_number()?peak.get<double>():std::numeric_limits<double>::infinity();
      auto continuation=std::make_shared<NotesContinuation>();continuation->state=state;
      continuation->owner=domain.owner;continuation->graph=domain.graph;continuation->phrase=phrase.id;
      continuation->templated=domain.templated;
      if(domain.entry)continuation->adopted_templates=domain.entry->adopted_templates;
      if(domain.templated&&phrase.reuse)continuation->adopted_templates.push_back({
        {"targetPhrase",phrase.id},{"fromPhrase",phrase.reuse->source},
        {"transform",phrase_transform_name(phrase.reuse->transform)},{"notes",phrase.notes.size()}});
      continuation->motion=motion;
      continuation->missed_duties=std::move(missed_duties);continuation->defects=prefix_defect_keys(defects,cs);
      continuation->state.replay_checkpoint=std::move(boundary.checkpoint);
      const auto native=replay_state_view(continuation->state.replay_checkpoint);
      const double frozen=native.value("timeMs",-std::numeric_limits<double>::infinity());
      for(std::size_t f=0;f<finger_count;++f)if(continuation->state.active[f]){
        auto &c=*continuation->state.active[f];
        for(std::size_t i=0;i<actual.size();++i)if(actual[i].owner==c.owner&&actual[i].start==c.start&&actual[i].end==c.end){
          if(c.start>frozen)break;
          c.frozen_route=std::make_shared<const json>(cs[i]);c.frozen_through=std::min(frozen,c.end);c.frozen_at=frozen;
          for(const auto &k:cs[i].at("path"))if(k.at("timeMs").get<double>()>frozen){c.frozen_through=k.at("timeMs");break;}
          break;
        }
      }
      auto view=native;view["requestedSeamMs"]=phrase.end;view["boundaryStripBeginMs"]=seam;
      if(domain.templated&&phrase.reuse){
        view["templateFromPhrase"]=phrase.reuse->source;
        view["templateTransform"]=phrase_transform_name(phrase.reuse->transform);
      }
      view["adoptedPhraseTemplates"]=continuation->adopted_templates;
      view["motion"]=motion;view["conditionalTransferRow"]=true;view["signoffIssued"]=false;
      view["actualFingerScopeSupported"]=scoped;
      view["closedMissingObligations"]=closed_missing;
      if(std::isfinite(earliest_blocker))view["firstTimedBlockingDefectMs"]=earliest_blocker;
      view["unfinishedObligations"]=continuation->missed_duties;
      if(settings.value("diagnosticTimings",false))view["diagnosticMissing"]=missing;
      plan["search"]={{"method","phrase-conditioned-note-beam/1"},{"phrase",phrase.id},{"candidates",searched},{"ownedNotesVisited",visited_objects},{"ownedNotesExpected",order.size()},{"generationCompleted",visited_objects==order.size()}};
      plan["search"]["upstreamPlanning"]={{"stateAwareRetention",state_aware},{"futureReservation",reserve_future},
        {"reservationEvaluations",reservation_evaluations},{"causalStatesInterned",work_cache.next_causal_id-1},
        {"jointAddedStates",joint_added},{"jointSeconds",joint_seconds},{"nativeReleaseGapCandidates",release_gap_added},
        {"holdGapProposals",hold_gap_proposals},{"nativeHoldGapsAdmitted",native_hold_gaps_admitted},
        {"windowBudgetScope","shared-coupled-acquisition-component"},{"windows",planning_windows_audit}};
      plan["search"]["probeBudgetExhausted"]=probe_budget_exhausted;
      plan["search"]["nativePrefixReplay"]={{"scope","owning-musical-macro"},{"checkpoints",checkpoints},{"calls",prefix_calls},{"beamWidth",width},{"maximumPacketWidth",maximum_packet_width},{"objectStride",prefix_stride},{"acquisitionCheckpoints",acquisition_checkpoints.size()},{"acquisitionSteps",acquisition_checkpoints},{"transferSteps",transfer_checkpoints},{"maximumAdditionalAcquisitionCheckpoints",2}};
      if(risk_directed)plan["search"]["nativePrefixReplay"]["riskCheckpointPlan"]=risk_checkpoint_plan;
      LayoutSeed seed{std::move(plan),json::array(),report,json::array(),view};
      bool complete=visited_objects==order.size()&&missed==0&&errors==0;
      checked.push_back({{missed,errors,!motion.at("yellowLineClear").get<bool>(),speed},{std::move(seed),continuation,view,missed,errors,complete}});
    }
    std::stable_sort(checked.begin(),checked.end(),[](const auto &a,const auto &b){return a.first<b.first;});
    const auto limit=std::clamp(settings.value("phraseExitAlternatives",4),1,16);
    for(auto &candidate:checked){domain.rows.push_back(std::move(candidate.second));if(domain.rows.size()>=std::size_t(limit))break;}
    timings.mark("native-boundary-validation");
    return domain.rows.empty()?json{{"format","execution-plan/2"},{"contacts",json::array()}}:domain.rows.front().layout.physical_layout;
  }
  json regions=json::array();
  for(std::size_t i=0;i<mf_segments.size();++i){
    const auto span=mf_segments[i];
    json certificates=json::array();
    for(const auto &proof:necessity.certificates)
      if(segment_at(proof.at("startMs"))==int(i))certificates.push_back(proof.at("id"));
    std::string boundary="unchecked";
    for(const auto &audit:prefix_audit)if(audit.at("segment")==int(i))
      boundary=audit.at("committed").get<bool>()?"replayed":"incomplete";
    regions.push_back({{"startMs",span[0]},{"endMs",span[1]},{"certificates",certificates},{"boundaryReplay",boundary}});
  }
  using PhysicalKey=std::tuple<bool,std::size_t,double,bool,double>;
  auto measured_physical_key=[&](const json &plan,const json &report,bool yellow_clear,double speed_excess)->PhysicalKey{
    if(nominal_acceptance_only)return {!yellow_clear,0,0.,!yellow_clear,proposal_scalar_key(speed_excess)};
    const auto ta=measure_touch_area_stability(s,plan,report);
    const auto unstable=ta.at("belowThresholdCount").get<std::size_t>();
    const double deficit=std::max(0.,ta.at("threshold").get<double>()-ta.at("minimumStability").get<double>());
    return {!(yellow_clear&&unstable==0),unstable,proposal_scalar_key(deficit),!yellow_clear,proposal_scalar_key(speed_excess)};
  };
  struct Candidate {json plan;std::size_t errors;double burden,tail;bool expensive=false;std::size_t hand_events=0;double speed_excess=0;bool yellow_clear=false;PhysicalKey physical{};};
  auto physical_key=[](const Candidate &c){return c.physical;};
  std::vector<Candidate> finalists;
  auto add_finalist=[&](Candidate c){c.physical=measured_physical_key(c.plan,c.plan.at("report"),c.yellow_clear,c.speed_excess);finalists.push_back(std::move(c));};
  for(auto &state:beam) {
    if(!finalists.empty()&&solve_expired(hand_safety_fallback?1.:2.))break;
    json cs=json::array();auto list=contacts(state,work_cache.mirror);for(auto &c:list)cs.push_back(encoded(s,c,cs.size()));
    json plan={{"format","execution-plan/2"},{"semantics",version},{"judgmentSemantics",judgment::version},
      {"contacts",cs},{"search",{{"beamWidth",width},{"upstreamPlanning",{{"stateAwareRetention",state_aware},{"futureReservation",reserve_future},{"reservationEvaluations",reservation_evaluations},{"causalStatesInterned",work_cache.next_causal_id-1},{"causalInterningLimit",16384},{"jointConflictWindows",joint},{"windowBudgetScope","shared-coupled-acquisition-component"},{"jointProposals",joint_proposals},{"jointAddedStates",joint_added},{"jointSeconds",joint_seconds},{"jointBudgetStops",joint_timeouts},{"maximumObservedWindowStates",max_window_states},{"maximumObservedWindowSeconds",max_window_seconds},{"windows",planning_windows_audit},{"maximumWindowStates",planning.value("maximumWindowStates",64u)*settings.value("workScale",1u)},{"maximumWindowSeconds",planning.value("maximumWindowSeconds",.020)},{"maximumChartJointSeconds",chart_joint_max}}},{"candidates",searched},{"proposalCost",state.cost},{"proposalSpeedExcess",state.speed_excess},{"proposalSpeedTrigger",route_peak_speed_trigger()},{"proposalFrame",{{"method","whole-aff-source-reflection-order/1"},{"mirrored",work_cache.mirror},{"sourceIdsUsed",false},{"fingerTiesAndActiveSumsUseFrame",true}}},{"physicalWorkBeforeReduction",state.physical_work},{"unresolvedObjects",state.missing.size()},
        {"sourceObjectsVisited",visited_objects},{"sourceObjectsExpected",order.size()},{"generationCompleted",visited_objects==order.size()},
        {"prefixReplay",{{"checkpoints",checkpoints},{"calls",prefix_calls},{"seconds",prefix_seconds},{"lastErrors",state.prefix_errors},{"actualWrongHandEvents",state.prefix_hand_events},
          {"fixedErrors",state.fixed_prefix_errors},{"steps",prefix_steps},{"reusedSteps",prefix_reused_steps},{"abortedCheckpoints",aborted_checkpoints},{"audit",prefix_audit},
          {"method","atomic-common-horizon-native-prefix-ranking"},{"proofOfIrreversibility",false}}}}}};
    plan["search"]["macroGraph"]={{"method","native-region-macro-graph/1"},{"macros",macro_graph.macros.size()},{"nativeTicks",s.ticks.size()},{"sourceUnitsDerivedFromMacros",true},{"activeReleaseSearch",true},{"handoffModes",{"overlap","gap"}}};
    plan["airTransfers"]=json::array();
    std::map<std::string,const json*> previous_contact;
    for(const auto &contact:cs){const std::string finger=contact.at("finger");
      if(auto it=previous_contact.find(finger);it!=previous_contact.end()){
        const auto &before=*it->second;
        auto transfer=assess_air_transfer(design,{finger,before.at("path").back().at("point"),contact.at("path").front().at("point"),before.at("endMs"),contact.at("startMs")});
        plan["airTransfers"].push_back({{"finger",finger},{"from",before.at("id")},{"to",contact.at("id")},{"availableMs",transfer.available_ms},{"speed",transfer.speed},{"zeroTimeDisplacement",transfer.zero_time_displacement},{"yellow",transfer.yellow}});
      }
      previous_contact[finger]=&contact;
    }
    if(mode==1)plan["search"]["segmentedCoarse"]={{"segmentCount",two_segments+mf_segments.size()},{"twoIndexSegments",two_segments},{"certifiedMultiFingerSegments",mf_segments.size()},{"prefixReplayCalls",prefix_calls},{"windows",regions}};
    if(retain_pools)plan["search"]["beamRetention"]={
      {"pool",state.pool==BeamPool::Conservative?"conservative":state.pool==BeamPool::Exchange?"role-exchange":"shared"},
      {"conservativeSelections",conservative_kept},{"exchangeSelections",exchange_kept},
      {"sharedSelections",shared_kept},{"clockVariantsSkipped",clock_variants_skipped},{"maximumVariantsPerTopology",maximum_variants}};
    if(hand_safety_fallback)plan["search"]["handSafetyProposals"]={{"wrongHandSoftPenalty",wrong_hand_proposal_penalty},
      {"idleIndexRepeatSoftPenalty",idle_repeat_proposal_penalty},{"wrongHandTouchContacts",state.wrong_hand_touches},
      {"idleIndexRepeats",state.idle_repeats},{"handSwapAddedStates",hand_swap_states},{"geometryHardPruning",false}};
    plan["search"]["identifiedStationaryCoverProposals"]=identified_cover_proposals;
    plan["search"]["generationBudget"]={{"probeLimitPerSource",ScheduleProbeBudget::maximum_probes},
      {"maximumSourceProbes",maximum_source_probes},{"deterministicStops",probe_limit_stops},
      {"maximumPlacementProbes",maximum_placement_probes},{"placementDeterministicStops",placement_limit_stops},
      {"workBudgetReached",generation_deadline}};
    if(!solve_tool_invocations().empty())plan["techniqueInvocations"]=solve_tool_invocations();
    auto report=check(s,plan);
    // Contact labels are proposals. Simultaneous downs can exchange which
    // discrete object they consume. Bind the proposal to the independently
    // replayed ledger, without changing paths, timing or any source obligation.
    bool binding_changed=false;std::set<std::string> down_ids;
    for(const auto &o:s.objects)if(discrete(o))down_ids.insert(o.id);
    std::map<std::string,std::string> consumed_by;
    for(const auto &h:report.at("judgmentHits"))if(down_ids.count(h.at("source")))consumed_by[h.at("contact")]=h.at("source");
    for(auto &contact:plan["contacts"]) {
      auto actual_hit=consumed_by.find(contact.at("id"));
      json actual=actual_hit==consumed_by.end()?json(nullptr):json(actual_hit->second);
      if(contact.at("pressSource")!=actual)binding_changed=true;
      contact["pressSource"]=actual;
      json sources=json::array();
      for(const auto &id:contact.at("sources"))if(!down_ids.count(id))sources.push_back(id);
      if(!actual.is_null())sources.push_back(actual);contact["sources"]=std::move(sources);
    }
    if(binding_changed)report=check(s,plan);
    plan["search"]["bindings"]="actual-down-replay";
    if(mode==1){plan["report"]=report;sanitize_scope(s,plan,necessity);report=plan.at("report");}

    auto measures=measure_demands(s,plan,false);double burden=measures.at("cost").at("total"),tail=measures.at("tail2s");
    plan["report"]=report;plan["measurements"]=std::move(measures);
    auto hand_events=actual_arc_hand_event_count(s,plan,report);
    auto errors=constraint_errors(report);bool clear=errors==0&&review_route_motion(plan).at("yellowLineClear").get<bool>();
    add_finalist({std::move(plan),errors,burden,tail,false,hand_events,state.speed_excess,clear});
  }
  timings.mark("finalist-replay-and-reduction");
  std::vector<std::size_t> repair_order(finalists.size());std::iota(repair_order.begin(),repair_order.end(),0);
  auto burden_key=[&](double value){return hand_safety_fallback?proposal_scalar_key(value):value;};
  auto coarse_rank=[&](std::size_t i){const auto &c=finalists[i];const auto &r=c.plan.at("report");
    return std::tuple{s.ticks.size()-r.at("judgmentHits").size(),arc_hand_violations(s,c.plan,r).size(),c.hand_events,c.errors,physical_key(c),burden_key(c.burden)};};
  std::stable_sort(repair_order.begin(),repair_order.end(),[&](auto a,auto b){return coarse_rank(a)<coarse_rank(b);});
  // Coarse exit registers actual conflicts; Detailed Placement owns repairs.
  if(!repair_order.empty()){
    auto &raw=finalists[repair_order.front()].plan;
    const bool assigned=raw.at("search").value("generationCompleted",false)&&raw.at("search").value("unresolvedObjects",1u)==0;
    raw["search"]["coarseDrcSignoff"]=coarse_drc_assessment(s,raw,raw.at("report"),assigned);
  }
  // Observe the same first finalist that would enter repair, before even the
  // internal repair portfolio. "after-native-solve" is already too late.
  if(native_draft&&!repair_order.empty()){
    const auto &raw=finalists[repair_order.front()].plan;const auto &report=raw.at("report");
    auto policy=finger_policy(s,raw,necessity);auto motion=review_route_motion(raw);
    *native_draft={{"coarseDrcSignoff",raw.at("search").at("coarseDrcSignoff")},{"format","native-initial-draft/1"},{"stage","before-internal-repair"},
      {"missedJudgments",s.ticks.size()-report.at("judgmentHits").size()},
      {"actualWrongHandEvents",actual_arc_hand_event_count(s,raw,report)},
      {"redLineClear",constraint_errors(report)==0&&report.at("coverage")==1.&&policy.value("accepted",false)&&policy.value("fingerScopeSupported",false)},
      {"motion",motion},{"search",raw.at("search")},
      {"seconds",std::chrono::duration<double>(std::chrono::steady_clock::now()-search_started).count()}};
    std::set<std::string> hit_ids;for(const auto &h:report.at("judgmentHits"))hit_ids.insert(h.at("judgment"));
    json missing_sources=json::array();for(const auto &tick:s.ticks)if(!hit_ids.count(tick.id))missing_sources.push_back(s.objects[tick.object].id);
    (*native_draft)["sourceDiagnostics"]={{"missingSources",missing_sources},{"actualWrongHandEvents",actual_arc_hand_events(s,raw,report)},{"issues",report.at("issues")},{"ambiguities",report.at("timelineAudit").at("ambiguities")}};
    (*native_draft)["touchAreaBelowThresholdCount"]=std::get<1>(finalists[repair_order.front()].physical);
    if(settings.value("captureInitialLayout",false)){
      // Keep native-rebound down labels for the check command's J007 audit.
      // Signoff independently strips and rebuilds these presentation claims.
      json snapshot={{"format",raw.at("format")},{"contacts",raw.at("contacts")}};
      if(raw.contains("techniqueInvocations"))snapshot["techniqueInvocations"]=raw.at("techniqueInvocations");
      (*native_draft)["physicalLayout"]=std::move(snapshot);
    }
    (*native_draft)["shapeWitnesses"]=json::array();for(const auto &contact:raw.at("contacts"))if(contact.contains("upstreamShapeWitness"))(*native_draft)["shapeWitnesses"].push_back(contact);
    if(settings.value("nativeDraftOnly",false)){auto result=raw;result["fingerPolicy"]=policy;result["nativeInitialDraft"]=*native_draft;return result;}
  }
  json fallback_candidate,fallback_audit;
  int repair_limit=judgment::definition("execution").at("search").at("replayRepair").at("maximumFinalists");
  const bool fresh_packet_deadline=std::any_of(necessity.certificates.begin(),necessity.certificates.end(),[](const json &proof){
    return !proof.at("downSources").empty()&&proof.at("minimumDistinctFingers").get<int>()<=contact_limit();
  });
  // Optional repair is bounded by replay work, independent of generation time.
  const double repair_max_seconds=0.; // Ignored duration argument; WorkLimits owns admission.
  int repair_attempts=0;
  if(mode==2)repair_limit=1;
  if(hand_safety_fallback)repair_limit=0;
  // Keep the motion-first path's repair opportunity when both pools still
  // have conflicts. A conservative raw draft may need fewer early edits
  // while leaving a harder downstream recovery for the same chart.
  auto retry_order=repair_order;
  if(retain_pools&&!retry_order.empty()&&finalists[retry_order.front()].errors!=0){
    auto motion=std::find_if(retry_order.begin(),retry_order.end(),[&](auto i){
      return finalists[i].plan.at("search").at("beamRetention").at("pool")!="conservative";
    });
    if(motion!=retry_order.end())std::rotate(retry_order.begin(),motion,std::next(motion));
  }
  for(std::size_t i=0;i<retry_order.size()&&int(i)<repair_limit;++i){
    const auto slot=retry_order[i];
    const auto &original=finalists[slot];if(original.errors==0||solve_expired(hand_safety_fallback?1.:2.)||optional_work_exhausted())break;
    ++repair_attempts;
    auto repair_started=std::chrono::steady_clock::now();
    auto fixed=[&]{
      double seconds=std::max(0.,std::min(mode==2?2.:i==0?repair_max_seconds:4.,1.));
      // Packet completion opens a fresh repair deadline from solve_deadline.
      // Carry this caller's allowance through that reset as well, reserving
      // the same two seconds for mandatory final replay and measurements.
      std::optional<SolveBudget> finalist_slice;
      if(fresh_packet_deadline)finalist_slice.emplace(seconds+2.);
      RepairBudget finalist_budget(seconds);
      return repair_dye_tracks(s,original.plan,i==0);
    }();
    if(repair_seconds)*repair_seconds+=std::chrono::duration<double>(std::chrono::steady_clock::now()-repair_started).count();
    finalists[slot].expensive=i==0;
    // Legacy operator logs do not describe every repair family. In particular,
    // actual hand-event repair can change the physical plan and clear E007
    // while leaving replayRepairs empty. Admission follows the real contacts
    // and the final independent report, never presence of a history string.
    // Diagnostics belong to the attempt even when its physical changes are rejected.
    for(const char *key:{"jointPlannerAudit","legacyOperatorHits","multiFingerRepairBypass"})
      if(fixed.contains(key))finalists[slot].plan[key]=fixed.at(key);
    auto peak_contract=review_repair_admission(s,original.plan,fixed);
    if(!peak_contract.at("contactsChanged").get<bool>()){
      auto &diagnostic=finalists[slot].plan;
      diagnostic["replayRepairAudit"]=fixed.at("replayRepairAudit");
      diagnostic["reacquisitionSpreadAudit"]=fixed.at("reacquisitionSpreadAudit");
      diagnostic["protectedExcursionAudit"]=fixed.at("protectedExcursionAudit");
      diagnostic["postScoreReleaseAudit"]=fixed.at("postScoreReleaseAudit");
      diagnostic["orderedReentryAudit"]=fixed.at("orderedReentryAudit");
      diagnostic["protectedRefreshAudit"]=fixed.at("protectedRefreshAudit");
      diagnostic["idleWindowRecoveryAudit"]=fixed.at("idleWindowRecoveryAudit");
      diagnostic["idleGapFollowingAudit"]=fixed.at("idleGapFollowingAudit");
      diagnostic["exclusiveAcquisitionAudit"]=fixed.at("exclusiveAcquisitionAudit");
      for(const char *key:{"jointPlannerAudit","legacyOperatorHits","localWindowReplanAudit","continuityRepairAudit","repairBudgetExhausted","multiFingerRepairBypass"})if(fixed.contains(key))diagnostic[key]=fixed.at(key);
      continue;
    }
    if(!peak_contract.at("admitted").get<bool>()){
      auto &diagnostic=finalists[slot].plan["search"];
      if(!diagnostic.contains("repairAdmissionRejections"))diagnostic["repairAdmissionRejections"]=json::array();
      peak_contract["reason"]="physical-peak-regression";peak_contract["errorsBefore"]=original.errors;peak_contract["errorsCandidate"]=constraint_errors(fixed.at("report"));
      diagnostic["repairAdmissionRejections"].push_back(std::move(peak_contract));
      continue;
    }
    fixed["search"]["repairAdmission"]="actual-contact-change-and-fresh-final-report";
    fixed["search"]["legacyRepairHistoryEmpty"]=fixed.at("replayRepairs").empty();
    double burden=fixed.at("measurements").at("cost").at("total"),tail=fixed.at("measurements").at("tail2s");
    auto errors=constraint_errors(fixed.at("report")),hand_events=actual_arc_hand_event_count(s,fixed,fixed.at("report"));double excess=measure_route_speed_excess(fixed);bool clear=errors==0&&review_route_motion(fixed).at("yellowLineClear").get<bool>();add_finalist({std::move(fixed),errors,burden,tail,i==0,hand_events,excess,clear});
    if(errors==0)break;
  }
  timings.mark("replay-directed-repair");
  json preference_diagnostics=json::array();
  if(settings.value("diagnosticFingerPreference",false))for(const auto &c:finalists){
    json names=json::array();for(const auto &contact:c.plan.at("contacts"))names.push_back(contact.at("finger"));
    preference_diagnostics.push_back({{"fingers",names},{"errors",c.errors},{"actualWrongHandEvents",c.hand_events},{"speedExcess",c.speed_excess},{"yellowClear",c.yellow_clear},{"W",c.burden},{"tail2s",c.tail},{"proposalCost",c.plan.at("search").at("proposalCost")}});
  }
  json best;std::size_t errors=std::numeric_limits<std::size_t>::max();double min_burden=std::numeric_limits<double>::infinity();
  for(auto &c:finalists)errors=std::min(errors,c.errors);
  std::size_t minimum_hand_events=std::numeric_limits<std::size_t>::max();
  for(const auto &c:finalists)if(c.errors==errors)minimum_hand_events=std::min(minimum_hand_events,c.hand_events);
  PhysicalKey minimum_physical{true,std::numeric_limits<std::size_t>::max(),std::numeric_limits<double>::infinity(),true,std::numeric_limits<double>::infinity()};
  for(const auto &c:finalists)if(c.errors==errors&&c.hand_events==minimum_hand_events)minimum_physical=std::min(minimum_physical,physical_key(c));
  for(auto &c:finalists)if(c.errors==errors&&c.hand_events==minimum_hand_events&&physical_key(c)==minimum_physical)min_burden=std::min(min_burden,c.burden);
  double best_burden=std::numeric_limits<double>::infinity();
  auto auxiliary_preference=[](const json &plan){std::array<int,3> result{};std::set<std::string> used;
    for(const auto &c:plan.at("contacts"))used.insert(c.at("finger"));
    for(const auto &name:used){if(name.find("ring")!=std::string::npos)++result[0];else if(name.find("middle")!=std::string::npos)++result[1];else if(name.find("thumb")!=std::string::npos)++result[2];}return result;};
  std::array<int,3> best_preference{999,999,999};bool best_expensive=false;
  double minimum_tail=std::numeric_limits<double>::infinity(),best_motion=std::numeric_limits<double>::infinity(),best_peak=std::numeric_limits<double>::infinity();
  for(const auto &c:finalists)if(c.errors==errors&&c.hand_events==minimum_hand_events&&physical_key(c)==minimum_physical&&c.burden<=min_burden*cost_parameter("burdenBudget")+eps)minimum_tail=std::min(minimum_tail,c.tail);
  for(auto &c:finalists)if(c.errors==errors&&c.hand_events==minimum_hand_events&&physical_key(c)==minimum_physical&&c.burden<=min_burden*cost_parameter("burdenBudget")+eps) {
    double tolerance=cost_parameter("nearTieFraction")*std::max(1.,minimum_tail);
    if(c.tail>minimum_tail+tolerance+eps)continue;
    auto motion=measure_route_motion(c.plan);
    double peak=motion.at("peakSpeed").is_null()?std::numeric_limits<double>::infinity():motion.at("peakSpeed").get<double>();
    double energy=motion.at("motionDemand").is_null()?std::numeric_limits<double>::infinity():motion.at("motionDemand").get<double>();
    auto preference=auxiliary_preference(c.plan);
    if(best.is_null()||preference<best_preference||(preference==best_preference&&std::tuple{proposal_scalar_key(peak),proposal_scalar_key(energy),proposal_scalar_key(c.burden)}<std::tuple{proposal_scalar_key(best_peak),proposal_scalar_key(best_motion),proposal_scalar_key(best_burden)})) {
      best_peak=peak;best_motion=energy;
      best_burden=c.burden;best_preference=preference;best_expensive=c.expensive;best=std::move(c.plan);
    }
  }
  if(!hand_safety_fallback&&!best.is_null()&&constraint_errors(best.at("report"))>0&&!best_expensive&&!solve_expired(hand_safety_fallback?1.:2.)&&!optional_work_exhausted()){
    auto repair_started=std::chrono::steady_clock::now();
    auto fixed=[&]{
      double seconds=std::max(0.,std::min(mode==2?1.:4.,1.));
      std::optional<SolveBudget> winner_slice;
      if(fresh_packet_deadline)winner_slice.emplace(seconds+2.);
      RepairBudget winner_budget(seconds);
      return repair_dye_tracks(s,best,true);
    }();
    if(repair_seconds)*repair_seconds+=std::chrono::duration<double>(std::chrono::steady_clock::now()-repair_started).count();auto n=constraint_errors(fixed.at("report"));
    auto events=actual_arc_hand_event_count(s,fixed,fixed.at("report"));double burden=fixed.at("measurements").at("cost").at("total");bool adopted=false;
    double excess=measure_route_speed_excess(fixed);bool clear=n==0&&review_route_motion(fixed).at("yellowLineClear").get<bool>();auto physical=measured_physical_key(fixed,fixed.at("report"),clear,excess);
    if(fixed.at("contacts")!=best.at("contacts")&&std::tuple{n,events,physical,burden_key(burden)}<std::tuple{errors,minimum_hand_events,minimum_physical,burden_key(best_burden)}){
      auto peak_contract=review_repair_admission(s,best,fixed);
      if(peak_contract.at("admitted").get<bool>()){
        fixed["search"]["repairAdmission"]="actual-contact-change-and-fresh-final-report";fixed["search"]["legacyRepairHistoryEmpty"]=fixed.at("replayRepairs").empty();
        best=std::move(fixed);errors=n;minimum_hand_events=events;minimum_physical=physical;best_burden=burden;adopted=true;
      }else{
        if(!best["search"].contains("repairAdmissionRejections"))best["search"]["repairAdmissionRejections"]=json::array();
        peak_contract["reason"]="winner-physical-peak-regression";best["search"]["repairAdmissionRejections"].push_back(std::move(peak_contract));
      }
    }
    if(!adopted)for(const char *key:{"jointPlannerAudit","legacyOperatorHits","localWindowReplanAudit","continuityRepairAudit","repairBudgetExhausted","multiFingerRepairBypass"})if(fixed.contains(key))best[key]=fixed.at(key);
    best["search"]["winnerExpensiveRepair"]=true;
  }
  if(!best.is_null())best["search"]["objective"]={{"method","actual-legality-and-absolute-physical-signoff-before-work-bands"},{"minimumActualWrongHandEvents",minimum_hand_events},{"minimumPhysicalClassYellowClear",!std::get<3>(minimum_physical)},{"minimumPhysicalClassTouchAreaClear",std::get<1>(minimum_physical)==0},{"unstableJudgmentsRankingKey",std::get<1>(minimum_physical)},{"touchAreaDeficitRankingKey",std::get<2>(minimum_physical)},{"speedExcessRankingKey",std::get<4>(minimum_physical)},{"minimumCandidateBurden",min_burden},{"burdenBudget",cost_parameter("burdenBudget")},{"minimumCandidateTail",minimum_tail},{"bandScope","Finite finalist pool after legality, actual hand events, joint motion/TA signoff, unstable judgment count and speed excess; optional winner repair evaluated independently"},{"tailWindowMs",2000},{"tailFraction",.1},{"constraintErrors",errors},{"globalOptimalityClaim",false}};
  if(!best.is_null())best["search"]["repairFinalistsAttempted"]=repair_attempts;
  if(!preference_diagnostics.empty())best["search"]["fingerPreferenceDiagnostics"]=std::move(preference_diagnostics);
  if(!preference_beam.empty())best["search"]["fingerPreferenceBeam"]=std::move(preference_beam);
  if(best.is_null())best={{"format","execution-plan/2"},{"semantics",version},{"contacts",json::array()}};
  best["dataPolicy"]={{"humanAnnotations",!solve_tool_invocations().empty()},{"manualExecutionTools",!solve_tool_invocations().empty()},{"officialConstants",false},{"difficultyHeads",false}};
  best["learnedParameters"]=0;best["jointEntryExitScheduleSolved"]=best.contains("report")&&best.at("report").at("status")=="valid";
  best["measurements"]=demands(s,best);
  if(!solve_expired(hand_safety_fallback?1.:2.)){
    auto polished=optimize_index_roles(s,best);
    if(polished.at("contacts")!=best.at("contacts")){
      std::set<std::string> moving;for(const auto &o:s.objects)if(o.kind=="arc"&&(o.arc.x0!=o.arc.x1||o.arc.y0!=o.arc.y1))moving.insert(o.id);
      bool shape_preserved=true;
      for(const auto &c:best.at("contacts")){
        bool protected_source=false;for(const auto &id:c.at("sources"))if(moving.count(id.get<std::string>()))protected_source=true;
        if(!protected_source)continue;
        auto next=std::find_if(polished.at("contacts").begin(),polished.at("contacts").end(),[&](const json &v){return v.at("id")==c.at("id");});
        if(next==polished.at("contacts").end()||next->at("path")!=c.at("path")||next->at("startMs")!=c.at("startMs")||next->at("endMs")!=c.at("endMs"))shape_preserved=false;
      }
      auto n=constraint_errors(polished.at("report")),events=actual_arc_hand_event_count(s,polished,polished.at("report"));
      double excess=measure_route_speed_excess(polished);bool clear=n==0&&review_route_motion(polished).at("yellowLineClear").get<bool>();auto physical=measured_physical_key(polished,polished.at("report"),clear,excess);
      bool admitted=shape_preserved&&std::tuple{n,events,physical}<=std::tuple{errors,minimum_hand_events,minimum_physical};
      if(admitted)best=std::move(polished);
      best["search"]["rolePhysicalAdmission"]={{"admitted",admitted},{"movingSourceShapePreserved",shape_preserved},{"reason",admitted?"legality-and-motion-not-worse":!shape_preserved?"would-edit-protected-moving-source-path":"would-undo-legality-or-time-sensitive-motion-ranking"}};
    }else best=std::move(polished);
  }
  if(hand_safety_fallback&&constraint_errors(best.at("report"))&&!solve_expired(1.)){
    // This complete secondary beam owns its six-second slice. Spend its
    // remaining optional time directly on bounded transactions, retaining
    // the parent's separate final Stage-2 reserve and finalization allowance.
    const double now=0.;
    RepairBudget budget(std::max(0.,std::min(settings.value("_repairDeadlineSeconds",now),
      std::chrono::duration<double>(solve_deadline.time_since_epoch()).count()-1.)-now));
    RedRepairPhase red(best.at("report"));json history=json::array(),audit=json::array();
    if(!arc_hand_violations(s,best,best.at("report")).empty()){
      auto seed=best;seed["repairOptions"]={{"maximumSeconds",std::max(0.,64.)}};
      auto corrected=repair_arc_hand_controls(s,seed);corrected.erase("repairOptions");
      if(corrected.at("contacts")!=best.at("contacts"))best=std::move(corrected);
    }
    for(int round=0;round<3&&!solve_expired(1.)&&constraint_errors(best.at("report"));++round){
      const auto before=best.at("contacts");
      stage2_residual_transactions_pass(s,best,history,audit,repair_deadline);
      stage2_transactions_pass(s,best,history,audit,repair_deadline);
      if(best.at("contacts")==before)break;
    }
    best["search"]["secondaryStage2Transactions"]={{"history",history},{"audit",audit}};
    best["measurements"]=demands(s,best);
  }
  // Compare only after the complete default winner has finished repair.
  // A bounded secondary keeps the parent finalization reserve intact.
  // Necessary extra-finger misses cannot be repaired by another two-index beam.
  if(mode==0&&!hand_safety_fallback&&native_draft&&!repair_order.empty()&&
     constraint_errors(best.at("report"))>0&&
     necessity.necessary_extra_sources.empty()&&
     std::none_of(necessity.certificates.begin(),necessity.certificates.end(),[](const json &p){return p.at("minimumDistinctFingers").get<int>()>=3&&p.value("basis","necessary")!="ergonomic";})&&
     !solve_expired(8.)){
    const auto &primary=best;
    const bool residual=std::any_of(primary.at("report").at("issues").begin(),primary.at("report").at("issues").end(),[](const json &e){
      const auto rule=e.at("rule").get<std::string>();return rule=="E001"||rule=="E006"||rule=="E007"||rule=="T003";
    });
    if(residual){
      auto started=std::chrono::steady_clock::now();
      double seconds=std::min(6.,64.-5.);
      auto fallback_settings=settings;
      fallback_settings["_repairDeadlineSeconds"]=std::chrono::duration<double>(started.time_since_epoch()).count()+std::max(0.,seconds-1.);
      fallback_candidate=[&]{SolveBudget fallback_budget(seconds);return search_with_proposals(s,fallback_settings,0,necessity,nullptr,repair_seconds,true);}();
      fallback_audit={{"trigger","residual-two-index-errors-without-necessary-extra-fingers"},{"maximumSeconds",seconds},
        {"seconds",std::chrono::duration<double>(std::chrono::steady_clock::now()-started).count()},
        {"reservedFinalSeconds",5.},{"primaryBeamErrors",constraint_errors(primary.at("report"))}};
      const auto before=constraint_errors(primary.at("report")),after=constraint_errors(fallback_candidate.at("report"));
      auto policy=finger_policy(s,fallback_candidate,necessity);
      auto motion=review_route_motion(fallback_candidate);
      // Complete independent beams use the primary portfolio's replay-first
      // selection. Yellow and touch-area signoff still use their unchanged
      // absolute gates; local repair transactions retain their motion contract.
      const bool admitted=after<before&&fallback_candidate.at("search").value("generationCompleted",false)&&
        policy.at("fingerScopeSupported").get<bool>()&&policy.at("sameHandGeometryCompliant").get<bool>()&&
        motion.at("invalidRouteConditions").get<int>()==0&&motion.at("route").at("untimedDisplacements").get<int>()==0;
      fallback_audit["candidateMotion"]={{"yellowLineClear",motion.at("yellowLineClear")},{"peakSpeed",motion.at("route").at("peakSpeed")},
        {"invalidRouteConditions",motion.at("invalidRouteConditions")},{"untimedDisplacements",motion.at("route").at("untimedDisplacements")}};
      fallback_audit["errorsBefore"]=before;fallback_audit["errorsAfter"]=after;fallback_audit["candidateEligible"]=admitted;
      if(admitted)fallback_candidate["fingerPolicy"]=std::move(policy);
    }
  }
  if(!fallback_audit.is_null()){
    const auto before=constraint_errors(best.at("report")),after=constraint_errors(fallback_candidate.at("report"));
    const bool adopted=fallback_audit.at("candidateEligible").get<bool>()&&before>0&&after<before;
    fallback_audit["errorsBefore"]=before;fallback_audit["errorsAfter"]=after;fallback_audit["adopted"]=adopted;
    if(adopted)best=std::move(fallback_candidate);
    fallback_audit["selectedErrors"]=constraint_errors(best.at("report"));
    best["twoIndexFailOnlyFallback"]=std::move(fallback_audit);
  }
  if(best.contains("report"))best["search"]["selectedActualWrongHandEvents"]=actual_arc_hand_event_count(s,best,best.at("report"));
  if(best.contains("report"))best["search"]["selectedSpeedExcess"]=measure_route_speed_excess(best);
  timings.mark("selection-placement-and-roles");return best;
}
json search(const Source &s,const json &settings,int mode,const Necessity &necessity,json *native_draft=nullptr,double *repair_seconds=nullptr) {
  MotionFrame motion_frame(s);
  const bool fixed_arc_hands=mode==0&&settings.value("fixedArcHandProposals",false);
  return search_with_proposals(s,settings,mode,necessity,native_draft,repair_seconds,false,fixed_arc_hands);
}


}

namespace arcaea::schedule::eda {
std::vector<PhraseAlternative> derive_phrase_template(const DesignSpec &design,
    std::shared_ptr<const PhraseActionGraph> graph,const PhraseJob &job,PnrBudget &budget,const json &settings){
  using namespace global_detail;
  if(!job.reuse_partition||!job.reuse_from||job.reuse_from->empty()||!job.phrase.reuse)return {};
  NoteDomain domain;domain.owner=std::make_shared<const DesignSpec>(design);domain.graph=graph;domain.phrase=&job.phrase;domain.skip_notes=true;domain.templated=true;
  const auto &s=design.source();WorkCache assembly(s);assembly.coupled_peers.resize(s.objects.size());
  std::map<std::string,std::size_t> objects;for(std::size_t i=0;i<s.objects.size();++i)objects[s.objects[i].id]=i;
  for(const auto &original:*job.reuse_from){
    if(!original.complete)continue;
    auto copied=transform_phrase_candidate(*job.reuse_partition,job.phrase,original.layout.physical_layout);if(!copied)continue;
    auto records=copied->at("contacts");std::stable_sort(records.begin(),records.end(),[](const json &a,const json &b){return a.at("startMs").get<double>()<b.at("startMs").get<double>();});
    State state;
    for(const auto &record:records){
      Contact c;c.owner=finger(record.at("finger"));c.start=record.at("startMs");c.end=record.at("endMs");c.point=record.at("path").front().at("point");c.stationary=true;
      c.frozen_route=std::make_shared<const json>(record);c.frozen_through=c.end;
      for(const auto &k:record.at("path"))c.stationary&=distance(k.at("point"),c.point)<=eps;
      for(const auto &id:record.at("sources")){auto oi=objects.at(id);c.objects.push_back(oi);for(auto ti:s.objects[oi].ticks)for(auto window:s.windows(s.ticks[ti]))if(window[1]>=c.start&&window[0]<=c.end){c.ticks.push_back(ti);break;}}
      std::sort(c.ticks.begin(),c.ticks.end());c.ticks.erase(std::unique(c.ticks.begin(),c.ticks.end()),c.ticks.end());
      if(!record.at("pressSource").is_null()){
        c.press=objects.at(record.at("pressSource"));state.covered_press.insert(*c.press);
        state.last_press[c.owner]=c.start;state.nominal_press[c.owner]=s.objects[*c.press].time;
      }
      if(state.active[c.owner])append(s,assembly,state,*state.active[c.owner]);
      state.used_dwell|=c.stationary&&std::any_of(c.objects.begin(),c.objects.end(),[&](auto oi){return s.objects[oi].kind=="arc";});
      state.active[c.owner]=std::move(c);
    }
    rank(s,assembly,state);domain.prepared.push_back(std::move(state));
  }
  if(domain.prepared.empty())return {};
  struct Scope {
    NoteDomain *before=note_domain;PnrBudget *previous_budget=mapped_budget;
    Scope(NoteDomain &d,PnrBudget &b){note_domain=&d;mapped_budget=&b;}
    ~Scope(){note_domain=before;mapped_budget=previous_budget;}
  } scope(domain,budget);
  MotionFrame frame(s);auto local=settings;local["prefixCheckpoints"]=0;
  try{global_detail::search(s,local,0,design.finger_grants());}
  catch(const ScheduleProbeLimit &){return {};}
  domain.rows.erase(std::remove_if(domain.rows.begin(),domain.rows.end(),[](const auto &row){
    return !row.complete||!row.boundary.at("motion").at("yellowLineClear").template get<bool>();
  }),domain.rows.end());
  return std::move(domain.rows);
}
std::vector<PhraseAlternative> reuse_phrase_notes(const DesignSpec &design,
    std::shared_ptr<const PhraseActionGraph> graph,const PhraseJob &job,PnrBudget &budget,const json &settings){
  using namespace global_detail;
  if(!job.precomputed||job.precomputed->empty()||!job.phrase.incoming_carry.empty())return {};
  auto entry=std::dynamic_pointer_cast<const NotesContinuation>(job.entry);
  if(job.entry&&(!entry||entry->graph!=graph||entry->phrase+1!=job.phrase.id))return {};
  if(!entry){
    if(job.phrase.id!=0)return {};
    std::vector<PhraseAlternative> rows;
    // Identical empty entry: retain the already evaluated physical choices,
    // including honest yellow diagnostics. Repeating the same search cannot
    // improve an unchanged interior and is not a Signoff requirement.
    for(const auto &row:*job.precomputed)if(row.complete)rows.push_back(row);
    return rows;
  }
  NoteDomain domain;domain.owner=std::make_shared<const DesignSpec>(design);domain.graph=graph;
  domain.phrase=&job.phrase;domain.entry=entry;domain.skip_notes=true;
  const auto &s=design.source();WorkCache assembly(s);assembly.coupled_peers.resize(s.objects.size());
  const std::set<std::size_t> owned(job.phrase.notes.begin(),job.phrase.notes.end());
  json intrinsic_yellow=json::array();
  auto motion_witness=[](json event){event.erase("contacts");return event;};
  for(const auto &row:*job.precomputed){
    if(!row.layout.physical_layout.at("search").value("generationCompleted",false))continue;
    auto local=std::dynamic_pointer_cast<const NotesContinuation>(row.continuation);
    if(!local||local->graph!=graph||local->phrase!=job.phrase.id)continue;
    auto generated=contacts(local->state,assembly.mirror);double first=INFINITY;bool isolated=true;
    for(const auto &c:generated){first=std::min(first,c.start);for(auto oi:c.objects)isolated&=owned.count(oi)>0;}
    if(!isolated||!std::isfinite(first))continue;
    auto past=contacts(entry->state,assembly.mirror);
    std::array<double,finger_count> first_by_finger;first_by_finger.fill(INFINITY);
    for(const auto &c:generated)first_by_finger[c.owner]=std::min(first_by_finger[c.owner],c.start);
    // Independent fingers can overlap at a musical boundary. Only an actual
    // same-finger occupation prevents concatenation; the receiving replay
    // still checks shared dye/protection/cooldown and all earlier duties.
    if(std::any_of(past.begin(),past.end(),[&](const auto &c){return c.end>first_by_finger[c.owner];}))continue;
    auto state=entry->state;
    for(auto &c:state.active)if(c){append(s,assembly,state,*c);c.reset();}
    std::vector<Contact> closed;for(auto trace=local->state.trace;trace;trace=trace->previous)closed.push_back(trace->contact);
    for(auto it=closed.rbegin();it!=closed.rend();++it)append(s,assembly,state,*it);
    state.active=local->state.active;state.covered_press.insert(local->state.covered_press.begin(),local->state.covered_press.end());
    for(auto &c:state.active)if(c&&c->frozen_route)c->frozen_through=c->end;
    for(std::size_t f=0;f<finger_count;++f){state.last_press[f]=std::max(state.last_press[f],local->state.last_press[f]);state.nominal_press[f]=std::max(state.nominal_press[f],local->state.nominal_press[f]);}
    for(auto [oi,time]:local->state.started_hold_times){auto [it,inserted]=state.started_hold_times.emplace(oi,time);if(!inserted)it->second=std::min(it->second,time);}
    state.unresolved+=local->state.unresolved;state.missing.insert(state.missing.end(),local->state.missing.begin(),local->state.missing.end());
    state.unsafe_lifts+=local->state.unsafe_lifts;rank(s,assembly,state);
    state.replay_checkpoint=rebind_replay_state(entry->state.replay_checkpoint,entry->owner->source(),s);state.actual_state_key.reset();
    for(const auto &event:local->motion.value("yellowEvents",json::array()))intrinsic_yellow.push_back(motion_witness(event));
    domain.templated=local->templated;
    domain.prepared.push_back(std::move(state));
  }
  if(domain.prepared.empty())return {};
  struct Scope {
    NoteDomain *before=note_domain;PnrBudget *previous_budget=mapped_budget;
    Scope(NoteDomain &domain,PnrBudget &budget){note_domain=&domain;mapped_budget=&budget;}
    ~Scope(){note_domain=before;mapped_budget=previous_budget;}
  } scope(domain,budget);
  MotionFrame frame(s);auto local=settings;local["prefixCheckpoints"]=0;
  try{global_detail::search(s,local,design.tools().empty()?0:1,design.finger_grants());}
  catch(const ScheduleProbeLimit &){return {};}
  std::vector<PhraseAlternative> admitted;
  auto local_motion_admitted=[&](const PhraseAlternative &row){
    const auto &motion=row.boundary.at("motion");
    if(motion.at("invalidRouteConditions")!=0||motion.at("route").at("untimedDisplacements")!=0)return false;
    if(motion.at("yellowLineClear").get<bool>())return true;
    const auto cut=replay_state_view(entry->state.replay_checkpoint);
    if(!cut.value("observed",false))return false;
    json past=json::array();
    for(const auto &event:entry->motion.value("yellowEvents",json::array()))past.push_back(motion_witness(event));
    for(const auto &event:motion.at("yellowEvents")){
      const auto witness=motion_witness(event);
      const bool unchanged_past=event.at("endMs").get<double>()<=cut.at("timeMs").get<double>()&&
        std::find(past.begin(),past.end(),witness)!=past.end();
      const bool unchanged_interior=std::find(intrinsic_yellow.begin(),intrinsic_yellow.end(),witness)!=intrinsic_yellow.end();
      if(!unchanged_past&&!unchanged_interior)return false;
    }
    return true;
  };
  for(auto &row:domain.rows){
    auto continuation=std::dynamic_pointer_cast<const NotesContinuation>(row.continuation);
    const bool inherited_only=continuation&&
      std::includes(entry->missed_duties.begin(),entry->missed_duties.end(),continuation->missed_duties.begin(),continuation->missed_duties.end())&&
      std::includes(entry->defects.begin(),entry->defects.end(),continuation->defects.begin(),continuation->defects.end());
    // An unchanged earlier defect cannot be fixed by repeating this complete
    // independent interior. Preserve its exact native inventory and honest
    // incomplete status, while continuing to search the remaining Notes.
    if(!(row.complete||inherited_only)||!local_motion_admitted(row))continue;
    row.layout.physical_layout["search"]["precomputedInteriorRevalidatedOnActualEntry"]=true;
    row.layout.physical_layout["search"]["inheritedPrefixDefectsUnchanged"]=inherited_only&&!row.complete;
    row.layout.physical_layout["search"]["ownedNotesVisited"]=job.phrase.notes.size();
    admitted.push_back(std::move(row));
  }
  return admitted;
}
std::vector<PhraseAlternative> search_phrase_notes(const DesignSpec &design,
    std::shared_ptr<const PhraseActionGraph> graph,const PhraseMacro &phrase,
    std::shared_ptr<const PhraseContinuation> entry,PnrBudget &budget,const json &settings){
  using namespace global_detail;
  auto previous=std::dynamic_pointer_cast<const NotesContinuation>(entry);
  if(entry&&(!previous||previous->graph!=graph||previous->phrase+1!=phrase.id))
    throw std::invalid_argument("Note-kernel entry belongs to another musical boundary");
  if(!graph||graph->graph.design->source().input()!=design.source().input())
    throw std::invalid_argument("Note-kernel action graph belongs to another AFF");
  NoteDomain domain;domain.owner=std::make_shared<const DesignSpec>(design);domain.graph=std::move(graph);domain.phrase=&phrase;domain.entry=std::move(previous);
  struct Scope {
    NoteDomain *before=note_domain;PnrBudget *previous_budget=mapped_budget;
    Scope(NoteDomain &domain,PnrBudget &budget){note_domain=&domain;mapped_budget=&budget;}
    ~Scope(){note_domain=before;mapped_budget=previous_budget;}
  } scope(domain,budget);
  MotionFrame frame(design.source());bool extras=!design.tools().empty();
  for(const auto &proof:design.finger_grants().certificates)
    extras|=proof.at("minimumDistinctFingers").get<int>()>2;
  auto local=settings;local["nativeDraftOnly"]=true;local["prefixCheckpoints"]=settings.value("phrasePrefixCheckpoints",1);
  const auto mode=settings.value("_phraseGenerationMode",extras?1:0);
  auto run=[&](int profile){
    local["_nativeHoldProfile"]=profile;domain.rows.clear();
    try{global_detail::search(design.source(),local,mode,design.finger_grants());}catch(const ScheduleProbeLimit &){}
    auto rows=std::move(domain.rows);for(auto &row:rows)row.layout.physical_layout["search"]["holdPlacementProfile"]=profile?"native-box-window":"center-calendar";
    return rows;
  };
  // The richer profile remains explicit until real-AFF quality and time
  // justify enabling it. It never changes the independent acceptance rules.
  const int requested=std::clamp(settings.value("phraseHoldProfile",0),0,2);
  auto baseline=run(requested==1?1:0);
  if(domain.entry&&!baseline.empty()&&baseline.front().errors&&settings.value("phraseNativeFeedback",true)&&!optional_work_exhausted()){
    const auto &source=design.source();const auto &plan=baseline.front().layout.physical_layout;
    const auto &report=baseline.front().layout.drc_assessment;
    auto events=arc_hand_violations(source,plan,report);
    for(const auto &event:report.at("timelineAudit").at("ambiguities"))events.push_back(event);
    std::stable_sort(events.begin(),events.end(),[](const auto &a,const auto &b){return a.at("timeMs").template get<double>()<b.at("timeMs").template get<double>();});
    const std::set<std::size_t> owned(phrase.notes.begin(),phrase.notes.end());
    std::set<std::size_t> causes;std::set<double> clocks;
    const auto native_entry=replay_state_view(domain.entry->state.replay_checkpoint);
    const double frozen_through=native_entry.value("timeMs",phrase.begin);
    for(const auto &event:events){
      const double clock=event.at("timeMs");
      // The musical split can follow the exact native cut. The receiver's
      // new down or extension can cause an acquisition in that mutable strip.
      if((clock<phrase.begin&&clock<=frozen_through)||clock>=phrase.end||clocks.size()>=2)continue;
      auto contact=std::find_if(plan.at("contacts").begin(),plan.at("contacts").end(),[&](const auto &c){return c.at("id")==event.at("contact");});
      if(contact==plan.at("contacts").end())continue;
      std::optional<std::size_t> current,future;
      for(const auto &id:contact->at("sources")){
        auto found=std::find_if(source.objects.begin(),source.objects.end(),[&](const auto &o){return o.id==id;});
        if(found==source.objects.end())continue;const auto oi=std::size_t(found-source.objects.begin());
        if(!owned.count(oi)||found->kind!="arc")continue;
        if(found->time<=clock&&found->end>=clock&&(!current||source.objects[*current].time<found->time))current=oi;
        if(found->time>clock&&(!future||source.objects[*future].time>found->time))future=oi;
      }
      const auto cause=current?current:future;if(cause&&clocks.insert(source.objects[*cause].time).second)causes.insert(*cause);
    }
    if(!causes.empty()){
      // Re-search only this owning Macro at the exact same native entry.
      // Actual acquisition feedback relocates the same two checkpoint slots;
      // both attempts spend the caller's existing shared work allowance.
      local["_nativeAcquisitionSources"]=causes;auto retry=run(requested==1?1:0);local.erase("_nativeAcquisitionSources");
      const auto missed=baseline.front().missed,errors=baseline.front().errors;
      const bool use_retry=!retry.empty()&&std::tie(retry.front().missed,retry.front().errors)<std::tie(missed,errors);
      if(use_retry)baseline=std::move(retry);
      for(auto &row:baseline)row.layout.physical_layout["search"]["nativeAcquisitionFeedback"]={{"attempts",2},{"causalSources",causes},{"defectClocksMs",clocks},{"nativeEntryCutMs",frozen_through},{"beforeMissing",missed},{"beforeErrors",errors},{"selectedFeedback",use_retry},{"sameNativeEntry",true},{"sharedWorkBudget",true},{"wholeChartRetry",false}};
    }
  }
  if(requested!=2||baseline.empty()||mode!=1||optional_work_exhausted()||
     !std::any_of(phrase.notes.begin(),phrase.notes.end(),[&](auto oi){return design.source().objects[oi].kind=="hold";}))return baseline;
  auto observed=std::dynamic_pointer_cast<const NotesContinuation>(baseline.front().continuation);
  bool novel=false;
  if(observed){
    for(const auto &key:observed->missed_duties)novel|=!domain.entry||!domain.entry->missed_duties.count(key);
    for(const auto &key:observed->defects)novel|=!domain.entry||!domain.entry->defects.count(key);
  }
  if(!novel)return baseline;
  // Compare complete independent beams at the owning Macro's actual entry.
  // Never let new point/time samples evict center histories mid-search, and
  // never retry an unchanged inherited whole-chart defect in later Macros.
  auto native=run(1);
  const bool use_native=!native.empty()&&std::tie(native.front().missed,native.front().errors)<std::tie(baseline.front().missed,baseline.front().errors);
  auto &chosen=use_native?native:baseline;
  for(auto &row:chosen)row.layout.physical_layout["search"]["holdProfileComparison"]={{"profiles",2},{"centerMissed",baseline.front().missed},{"centerErrors",baseline.front().errors},{"nativeMissed",native.empty()?json(nullptr):json(native.front().missed)},{"nativeErrors",native.empty()?json(nullptr):json(native.front().errors)},{"selected",use_native?"native-box-window":"center-calendar"},{"wholeChartRetry",false},{"signoffIssued",false}};
  return std::move(chosen);
}
std::vector<std::string> default_generation_fingers(){
  std::vector<std::string> out;
  for(int f:global_detail::generation_order())out.push_back(layout_detail::owners[f]);
  return out;
}
json run_global_pnr(const judgment::Source &s,const json &settings,int mode,const Necessity &grants,json *draft,double *seconds){
  const bool phrases=settings.value("phraseMacroSearch",!settings.value("macroGraphSearch",false));
  if(phrases||settings.value("macroGraphSearch",false)){
    auto started=std::chrono::steady_clock::now();
    auto design=elaborate(s,explicit_tool_request(solve_tool_invocations()));auto graph=synthesize_macros(design);DrcOracle oracle(design.source());
    PnrBudget budget;budget.maximum_states=work_usage.probeChecks<work_limits.probeChecks?work_limits.probeChecks-work_usage.probeChecks:0;
    auto seed=[&]{
      if(phrases){
        PhrasePartitionOptions options;options.target_bars=settings.value("phraseTargetBars",4);
        options.maximum_bars=settings.value("phraseMaximumBars",16);
        auto partition=partition_phrases(design,options);
        auto config=settings;config["_phraseGenerationMode"]=mode;
        return search_phrase_layout(design,partition,project_phrase_actions(partition,graph),budget,config);
      }
      return search_macro_graph(design,graph,oracle,budget,settings);
    }();auto plan=std::move(seed.physical_layout);
    // Mode 2 is the existing unaccepted physical-demand diagnostic. Preserve
    // its contacts for the caller's unsupported-packet retention adapter;
    // fresh scope and Signoff still reject any ungranted/capacity excess.
    // Formal search modes retain the normal scope sanitizer.
    if(mode!=2)global_detail::sanitize_scope(s,plan,grants);
    auto policy=assess_finger_scope(design.source(),plan,design.finger_grants(),plan.at("report"),arc_hand_violations(design.source(),plan,plan.at("report")));plan["fingerPolicy"]=policy;
    if(!phrases)plan["search"]["segmentedCoarse"]={{"method","macro-native-state-dependencies"},{"segmentCount",graph.state_dependencies.size()}};
    auto gate=global_detail::coarse_drc_assessment(s,plan,plan.at("report"),plan.at("search").value("generationCompleted",false));
    gate["passed"]=gate.at("passed").get<bool>()&&plan.at("report").at("coverage")==1.&&plan.at("report").at("issues").empty();
    plan["search"]["coarseDrcSignoff"]=gate;
    if(draft)*draft={{"format","native-initial-draft/1"},{"stage","before-internal-repair"},{"coarseDrcSignoff",gate},{"search",plan.at("search")},
      {"seconds",std::chrono::duration<double>(std::chrono::steady_clock::now()-started).count()},
      {"missedJudgments",design.source().ticks.size()-plan.at("report").at("judgmentHits").size()},
      {"actualWrongHandEvents",actual_arc_hand_event_count(s,plan,plan.at("report"))},
      {"redLineClear",plan.at("report").at("issues").empty()&&plan.at("report").at("timelineAudit").at("ambiguities").empty()&&policy.value("accepted",false)},
      {"motion",review_route_motion(plan)}};
    if(draft){(*draft)["shapeWitnesses"]=json::array();for(const auto &c:plan.at("contacts"))
      if(c.contains("upstreamShapeWitness"))(*draft)["shapeWitnesses"].push_back(c);}
    if(draft&&settings.value("captureInitialLayout",false))(*draft)["physicalLayout"]={{"format",plan.at("format")},{"contacts",plan.at("contacts")}};
    return plan;
  }
  return global_detail::search(s,settings,mode,grants,draft,seconds);
}
}

namespace arcaea::schedule::eda {
namespace {
class MappedRegionPnR final:public GlobalPnRStrategy {
public:
  LayoutSeed place_and_route(const DesignSpec &design,const MacroGraph &graph,const DrcOracle &oracle,PnrBudget &budget) const override {
    if(&oracle.design().source()!=&design.source()||&graph.design->source()!=&design.source())
      throw std::invalid_argument("PnR design/Oracle/graph ownership mismatch");
    SolveToolScope tools(design.source(),explicit_tool_request(design.tools()));
    bool partition=false;
    for(const auto &proof:design.finger_grants().certificates)
      partition|=proof.at("minimumDistinctFingers").get<int>()>=3&&proof.value("basis","necessary")!="ergonomic";
    json settings={{"beamWidth",12},{"nativeDraftOnly",true},{"deferTrajectoryRefinement",true}};
    struct Scope {PnrBudget *previous=global_detail::mapped_budget;Scope(PnrBudget &b){global_detail::mapped_budget=&b;}~Scope(){global_detail::mapped_budget=previous;}} scope(budget);
    json plan;
    try{plan=global_detail::search(design.source(),settings,partition?1:0,design.finger_grants());}
    catch(const global_detail::ScheduleProbeLimit &){plan={{"format","execution-plan/2"},{"contacts",json::array()},{"search",{{"generationCompleted",false},{"reason","mapped-PnR-probe-budget"}}}};}
    auto assessment=oracle.assess(plan);

    return {std::move(plan),json::array(),assessment,assessment.at("issues"),json{{"sharedTimeline",true},{"nativeReplayRebuilt",true}}};
  }
};
}
const GlobalPnRStrategy &global_pnr_strategy(){static const MappedRegionPnR strategy;return strategy;}
}

namespace arcaea::schedule::eda {
void sanitize_layout_scope(const judgment::Source &s,json &p,const Necessity &n){global_detail::sanitize_scope(s,p,n);}
json first_unmet_layout_certificate(const Necessity &n,const json &r){return global_detail::first_unmet_certificate(n,r);}
std::size_t layout_constraint_errors(const json &r){return global_detail::constraint_errors(r);}
}

