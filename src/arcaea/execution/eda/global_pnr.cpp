#include "arcaea/execution/eda/global_pnr.hpp"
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
#include "arcaea/execution/joint_planner.hpp"
#include "arcaea/execution/eda/macro_routes.hpp"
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
#include <type_traits>

namespace arcaea::schedule::eda::global_detail {
using judgment::Source;using judgment::Object;using judgment::Tick;using judgment::Point;using judgment::Interval;
namespace {
using namespace eda::layout_detail;
constexpr double eps=1e-7,rx=1.9/8.5,ry=2.5/8.5;
constexpr double schedule_solve_reserve=2.;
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
  std::shared_ptr<const TimelineContact> frozen_route;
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
  bool prefix_tail_judged=false;
  std::size_t wrong_hand_touches=0,closed_wrong_hand_touches=0;
  std::size_t closed_endpoint_down_risks=0;
  double future_risk=0,acquisition_risk=0;
  std::size_t replay_identity_class=0;
  std::shared_ptr<const TimelineReplayState> replay_checkpoint,entry_checkpoint;
  json adopted_templates=json::array();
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
  std::shared_ptr<const TimelineReplayState> template_entry_checkpoint;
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
  json prefix={{"contacts",json::array()}};
  if(auto invocations=plan.find("techniqueInvocations");invocations!=plan.end())
    prefix["techniqueInvocations"]=*invocations;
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
struct MappedPlacement {
  Point point{};
  bool dwell=false;
  std::size_t macro=std::numeric_limits<std::size_t>::max();
  std::optional<double> release;
  MappedPlacement()=default;
  MappedPlacement(Point p):point(p){}
  operator Point() const{return point;}
};
struct ArcPresenceChange {double time;std::size_t object;int delta;};
struct PnrPreparation {
  std::shared_ptr<const DesignSpec> design;
  std::shared_ptr<const PhraseActionGraph> graph;
  TimelineContext timeline;
  const bool mirror;
  std::vector<std::vector<MappedPlacement>> dwell;
  std::vector<std::size_t> primary_actions,mapped_order;
  std::vector<nlohmann::json> source_keys;
  std::map<std::string,std::size_t> source_lookup;
  std::vector<int> source_locks;
  std::vector<std::vector<std::size_t>> input_arcs;
  std::vector<double> controller_entry_distance;
  std::vector<ArcPresenceChange> arc_presence;
  std::vector<std::vector<std::size_t>> intersecting_arcs;
  std::vector<std::vector<double>> group_endings;
  std::vector<const judgment::ColorGroup*> groups_by_end;
  std::map<double,std::vector<double>> arc_starts_by_color;
  PnrPreparation(std::shared_ptr<const DesignSpec>,std::shared_ptr<const PhraseActionGraph>);
};
struct NoteDomain {
  const PnrPreparation *preparation;
  const PhraseMacro *phrase;
  std::vector<std::shared_ptr<const NotesContinuation>> entries;
  std::vector<PhraseAlternative> rows;
  std::vector<State> prepared;
  bool skip_notes=false,templated=false;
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
  if(c.frozen_route&&t<=c.frozen_through){
    const auto &path=c.frozen_route->path;
    if(path.empty())return {0,0};
    const auto after=std::lower_bound(std::next(path.begin()),path.end(),t,
      [](const auto &knot,double clock){return knot.time<clock;});
    const auto before=std::prev(after);
    if(after==path.end())return before->point;
    const double ratio=after->time==before->time?0.:
      std::clamp((t-before->time)/(after->time-before->time),0.,1.);
    return {before->point[0]+ratio*(after->point[0]-before->point[0]),
      before->point[1]+ratio*(after->point[1]-before->point[1])};
  }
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
    if(c.start!=c.frozen_route->start||c.end<c.frozen_through)return false;
    const double old_end=c.frozen_route->end;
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
  // The caller already checked this contact. Probe again only if a newly
  // reserved successor can change its path or its obligations.
  return pending.size()==contact.objects.size()||valid(s,lookahead);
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
bool stable_after_valid(const Source &s,const Contact &c) {
  return nominal_acceptance_only||stable(s,c);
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
  if(retained&&c.frozen_route&&c.frozen_route->end<=c.frozen_at&&
     time==c.frozen_route->end)return true;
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
                         bool,double,double,Point,std::shared_ptr<const TimelineContact>,double>;
struct WorkCache {
  struct FrozenGeometry {std::shared_ptr<const TimelineContact> canonical;std::size_t id;};
  struct ShapeLess {
    bool operator()(const std::pair<std::shared_ptr<const TimelineContact>,double> &a,
                    const std::pair<std::shared_ptr<const TimelineContact>,double> &b) const {
      const auto first=std::tie(a.first->start,a.first->end,a.second),second=std::tie(b.first->start,b.first->end,b.second);
      if(first!=second)return first<second;
      const auto &x=a.first->path,&y=b.first->path;
      return std::lexicographical_compare(x.begin(),x.end(),y.begin(),y.end(),
        [](const auto &u,const auto &v){return std::tie(u.time,u.point)<std::tie(v.time,v.point);});
    }
  };
  using FrozenShape=std::pair<std::shared_ptr<const TimelineContact>,double>;
  std::map<FrozenShape,FrozenGeometry> frozen_geometry;
  std::map<FrozenShape,FrozenGeometry,ShapeLess> frozen_shapes;
  std::size_t next_frozen_shape=1;
  std::map<std::tuple<WorkKey,double,std::size_t>,std::vector<Contact>> continuations;
  std::map<WorkKey,WorkMetric> entries;
  std::map<WorkKey,std::size_t> hand_touches;
  std::map<WorkKey,std::size_t> endpoint_down_risks;
  std::map<std::pair<std::size_t,WorkKey>,std::size_t> causal_states;
  std::map<std::pair<std::size_t,EpisodeTopology>,std::size_t> topologies;
  std::vector<double> topology_events;
  std::size_t next_causal_id=1,next_topology_id=1;
  bool state_aware=false,joint=false,diverse_beam=false;
  std::vector<std::vector<std::size_t>> coupled_peers;
  bool mirror;
  const PnrPreparation &preparation;
  std::vector<int> fingers;
  explicit WorkCache(const PnrPreparation &p):mirror(p.mirror),preparation(p),fingers(generation_order()){
    if(mirror)for(auto &f:fingers)f^=1;
  }
  const FrozenGeometry &geometry(const Contact &c){
    auto key=std::make_pair(c.frozen_route,c.frozen_through);
    auto found=frozen_geometry.find(key);if(found!=frozen_geometry.end())return found->second;
    if(frozen_geometry.size()>=512){frozen_geometry.clear();frozen_shapes.clear();}
    auto [interned,inserted]=frozen_shapes.emplace(key,FrozenGeometry{c.frozen_route,next_frozen_shape});
    if(inserted)++next_frozen_shape;
    return frozen_geometry.emplace(std::move(key),interned->second).first->second;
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
  static const int limit=judgment::definition("execution").at("search").value("workCacheEntries",0);
  if(limit<=0)return episode_work(s,c,before);
  WorkKey key{c.owner,c.start,c.end,c.stationary,c.point,c.offset,c.objects,c.ticks,c.press,c.entry_return,
              bool(before),before?before->start:0,before?before->end:0,before?before->point:Point{},c.frozen_route,c.frozen_through};
  auto found=cache.entries.find(key);if(found!=cache.entries.end())return found->second;
  auto value=episode_work(s,c,before);if(cache.entries.size()>=std::size_t(limit))cache.entries.clear();cache.entries.emplace(std::move(key),value);return value;
}
std::size_t cached_hand_touches(const Source &s,WorkCache &cache,const Contact &c){
  WorkKey key{c.owner,c.start,c.end,c.stationary,c.point,c.offset,c.objects,c.ticks,c.press,c.entry_return,false,0,0,Point{},c.frozen_route,c.frozen_through};
  auto it=cache.hand_touches.find(key);if(it!=cache.hand_touches.end())return it->second;
  auto count=incidental_wrong_hand_touches(s,c);if(cache.hand_touches.size()>=16384)cache.hand_touches.clear();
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
void rank(const Source &s,WorkCache &cache,State &state) {
  static const double side_weight=proposal_parameter("initialSideWeight");
  static const double carry_weight=proposal_parameter("mixedColorCarryWeight");
  static const double finger_weight=proposal_parameter("fingerTieWeight");
  state.wrong_hand_touches=state.closed_wrong_hand_touches;
  state.physical_work=state.closed_work;state.speed_excess=state.closed_speed_excess;double prior=0;
  for(int f:cache.fingers)if(state.active[f]){
    const auto &c=*state.active[f];state.wrong_hand_touches+=cached_hand_touches(s,cache,c)>0;auto work=cached_work(s,cache,c,state.finalized[f]);state.physical_work+=work.work;state.speed_excess+=work.speed_excess;
    if(!state.finalized[f])prior+=side_weight*std::abs(at(s,c,c.start)[0]-(f%2));
    // Mirror-invariant proposal prior: long mixed-color carries are more
    // likely to retain a stale global owner. Only full replay admits a plan.
    std::set<int> colors;
    for(auto oi:c.objects)if(s.objects[oi].kind=="arc")colors.insert(int(s.objects[oi].arc.color));
    if(colors.size()>1)prior+=carry_weight*(colors.size()-1)*(1+std::min(20.,(c.end-c.start)/1000.));
    prior+=finger_weight*preference_rank(cache.mirror?(f^1):f);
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

TimelineContact native_contact(const Source &s,const Contact &c,std::size_t index){
  TimelineContact result;
  result.id="contact-"+std::to_string(index);
  result.finger=owners[c.owner];
  result.start=c.start;result.end=c.end;
  for(auto oi:c.objects)result.sources.push_back(s.objects[oi].id);
  if(c.press)result.press=s.objects[*c.press].id;
  if(c.frozen_route)for(const auto &k:c.frozen_route->path){
    if(k.time>c.frozen_through)break;
    result.path.push_back(k);
  }
  for(double t:route_times(s,c))
    if(!c.frozen_route||t>c.frozen_through)result.path.push_back({t,at(s,c,t)});
  return result;
}

json encoded(const Source &s,const Contact &c,const TimelineContact &native){
  auto result=timeline_contact_to_json(native);
  result["method"]=c.entry_return>c.start?"press-excursion":c.stationary?"stationary":"obligation-window-following";
  result["judgmentHits"]=json::array();
  if(c.macro!=std::numeric_limits<std::size_t>::max())result["regionMacro"]={{"id",c.macro},{"route",c.stationary?"dwell":"corridor"}};
  if(c.offset!=Point{}){
    json clocks=json::array();for(const auto &clock:control_clocks(s,c))clocks.push_back({{"source",s.objects[clock.object].id},{"arrivalMs",clock.arrive},{"departureMs",clock.depart},{"sourceBeginMs",clock.source_begin},{"sourceEndMs",clock.source_end}});
    result["upstreamShapeWitness"]={{"method","whole-authored-curve-rigid-translation"},{"offset",c.offset},{"clocks",clocks},{"flattened",false},{"amplitudeReduced",false}};
  }
  return result;
}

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

PnrPreparation::PnrPreparation(std::shared_ptr<const DesignSpec> input,
    std::shared_ptr<const PhraseActionGraph> actions)
    :design(std::move(input)),graph(std::move(actions)),timeline(design->source()),mirror(source_search_mirror(timeline.source)),
     dwell(timeline.source.objects.size()),primary_actions(timeline.source.objects.size(),std::numeric_limits<std::size_t>::max()),
     source_locks(timeline.source.objects.size(),-1),input_arcs(timeline.source.objects.size()),
     controller_entry_distance(timeline.source.objects.size(),std::numeric_limits<double>::infinity()),
     intersecting_arcs(timeline.source.objects.size()),group_endings(timeline.source.objects.size()){
  const auto &s=timeline.source;
  const auto &macro_graph=*graph->whole_note_actions;
  std::set<std::size_t> seen_sources;
  std::vector<const RegionMacro*> mapping_order;
  for(const auto &macro:macro_graph.macros)mapping_order.push_back(&macro);
  std::map<double,std::vector<const Object*>> carrier_anchors;
  for(const auto &o:s.objects)if(o.auxiliary)carrier_anchors[o.arc.color].push_back(&o);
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
  for(const auto *current:mapping_order){
    const auto &macro=*current;
    if(macro.kind==MacroKind::Down||macro.kind==MacroKind::Corridor){
      for(auto oi:macro.sources)if(!s.objects[oi].ticks.empty()&&seen_sources.insert(oi).second)
        mapped_order.push_back(oi);
      if(macro.sources.size()==1)primary_actions[macro.sources.front()]=macro.id;
    }
    if(macro.kind!=MacroKind::Dwell||!macro.dwell_point||macro.sources.empty())continue;
    const auto oi=macro.sources.front();
    double supported_release=macro.exit.time.earliest;
    bool hazard=false;
    if(mapping_rank[&macro].second)for(auto ai:s.arc_objects){
      const auto &peer=s.objects[ai];
      if(peer.arc.color!=s.objects[oi].arc.color&&std::abs(peer.time-macro.exit.time.preferred)<=timeline.quantum&&
         s.accepts(peer,*macro.dwell_point,macro.exit.time.preferred+timeline.quantum))hazard=true;
    }
    if(hazard&&!macro.selected_clocks.empty()){
      supported_release=-INFINITY;
      for(const auto &[tick,clock]:macro.selected_clocks){(void)tick;supported_release=std::max(supported_release,clock);}
      supported_release=std::min(macro.exit.time.preferred,supported_release+timeline.quantum);
    }
    const std::array<double,2> releases=hazard?std::array<double,2>{supported_release,macro.exit.time.preferred}:
      std::array<double,2>{macro.exit.time.preferred,macro.exit.time.earliest};
    for(double release:releases){
      if(!dwell[oi].empty()&&dwell[oi].back().macro==macro.id&&dwell[oi].back().release==release)continue;
      MappedPlacement choice(*macro.dwell_point);
      choice.dwell=true;choice.macro=macro.id;choice.release=release;
      dwell[oi].push_back(choice);
    }
  }
  if(!s.objects.empty()){
    std::vector<std::size_t> chronological_arcs;
    double begin=INFINITY,end=-INFINITY;
    for(const auto &o:s.objects){begin=std::min(begin,o.time-margin_ms());end=std::max(end,o.end+margin_ms());}
    for(auto ai:s.arc_objects)if(!s.objects[ai].auxiliary){
      chronological_arcs.push_back(ai);
      arc_starts_by_color[s.objects[ai].arc.color].push_back(s.objects[ai].time);
      for(auto w:s.compute_windows(judgment::Tick{"",ai,begin,end,0,{}})){
        arc_presence.push_back({w[0],ai,1});
        arc_presence.push_back({w[1]+2*eps,ai,-1});
      }
    }
    std::stable_sort(arc_presence.begin(),arc_presence.end(),[](const auto &a,const auto &b){
      return std::tie(a.time,a.delta,a.object)<std::tie(b.time,b.delta,b.object);
    });
    std::stable_sort(chronological_arcs.begin(),chronological_arcs.end(),[&](auto a,auto b){
      return s.objects[a].time<s.objects[b].time;
    });
    std::vector<std::size_t> active;
    for(auto oi:chronological_arcs){
      const auto &o=s.objects[oi];
      active.erase(std::remove_if(active.begin(),active.end(),[&](auto i){return s.objects[i].end<o.time;}),active.end());
      for(auto i:active)if(s.objects[i].arc.color!=o.arc.color){
        intersecting_arcs[oi].push_back(i);
        intersecting_arcs[i].push_back(oi);
      }
      active.push_back(oi);
    }
    for(auto &peers:intersecting_arcs)std::sort(peers.begin(),peers.end());
    for(auto &[color,starts]:arc_starts_by_color){(void)color;std::sort(starts.begin(),starts.end());}
    for(const auto &group:s.color_groups){
      groups_by_end.push_back(&group);
      for(auto member:group.members)group_endings[member].push_back(group.end);
    }
    std::sort(groups_by_end.begin(),groups_by_end.end(),[](auto a,auto b){return a->end<b->end;});
  }
  const auto &necessity=design->finger_grants();
  source_keys.reserve(s.objects.size());
  for(std::size_t oi=0;oi<s.objects.size();++oi){
    const auto &o=s.objects[oi];
    source_keys.push_back(source_search_key(o,mirror));
    source_lookup.emplace(o.id,oi);
    if(!discrete(o)&&o.kind!="hold")continue;
    for(auto ai:s.arc_objects){
      const auto &arc=s.objects[ai];
      if(arc.auxiliary)continue;
      const bool present=s.present(arc,o.time);
      const bool near_head=discrete(o)&&arc.time>=o.time-margin_ms()&&arc.time<=o.time+margin_ms();
      if(near_head||present||(discrete(o)&&s.present(arc,o.time+8)))input_arcs[oi].push_back(ai);
      if(discrete(o)&&present&&!solve_tool_finger(arc).empty())
        controller_entry_distance[oi]=std::min(controller_entry_distance[oi],distance(o.point,s.target(arc,o.time)));
    }
  }
  for(std::size_t i=0;i<necessity.control_locks.size();++i)
    if(necessity.control_locks[i].value("generationBinding",true))
      for(const auto &id:necessity.control_locks[i].at("sources"))source_locks[source_lookup.at(id)]=int(i);
}

static void search_with_proposals(const Source &s,const json &settings,int mode,const Necessity &necessity){
  const auto &preparation=*note_domain->preparation;
  const auto &design=*preparation.design;
  const bool base_window=settings.value("_pnrBaseWindow",false);
  const auto &macro_graph=*preparation.graph->whole_note_actions;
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
  const auto search_started=std::chrono::steady_clock::now();
  DiagnosticTimings timings(settings,"search",mode);
  WorkCache work_cache(preparation);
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
  std::vector<std::size_t> order;
  if(!note_domain->skip_notes)for(auto oi:preparation.mapped_order)
    if(owned.count(oi))order.push_back(oi);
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
  for(auto &state:beam)state.entry_checkpoint=state.replay_checkpoint;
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
    auto field=[&](const auto &value){
      using Field=std::decay_t<decltype(value)>;
      static_assert(std::is_arithmetic<Field>::value);
      key.append(reinterpret_cast<const char *>(&value),sizeof(value));
    };
    auto sequence=[&](const auto &values){
      field(values.size());
      for(const auto &value:values)field(value);
    };
    auto point=[&](const Point &value){for(double axis:value)field(axis);};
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
      if(state_aware&&include_state){
        field(contact.start);field(contact.end);field(contact.entry_return);
        sequence(contact.ticks);
      }
    }
    if(state_aware&&include_state){
      field(state.trace?state.trace->causal_id:std::size_t(0));
      sequence(state.last_press);sequence(state.nominal_press);sequence(state.covered_press);
      field(state.started_hold_times.size());
      for(const auto &[object,clock]:state.started_hold_times){field(object);field(clock);}
      sequence(state.missing);
      field(state.replay_identity_class);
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
  std::optional<double> coupled_hold_onset;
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
      // Spending every slot on individually cheaper Arc carries can rule
      // out a real activating down for a simultaneous Hold before that duty
      // is visited. Preserve a few distinct common-down allocations while
      // the coupled packet is being expanded. No prefix defects are waived.
      if(coupled_hold_onset&&limit>=4){
        using Binding=std::tuple<std::size_t,int,std::size_t>;
        struct Allocation {
          std::size_t row,holds=0,colored=0;
          std::vector<Binding> bindings;
        };
        std::vector<Allocation> allocations;
        for(std::size_t i=0;i<next.size();++i){
          const auto &candidate=next[i];
          if(used[i]||candidate.fixed_prefix_errors!=best_fixed||candidate.unresolved!=minimum_unresolved||
             candidate.prefix_errors>best_errors||candidate.prefix_hand_events>best_prefix)continue;
          Allocation allocation{i,0,0,{}};
          std::set<std::size_t> activated;
          for(const auto &slot:candidate.active){
            if(!slot||slot->macro>=macro_graph.macros.size())continue;
            const auto &c=*slot;
            const auto &macro=macro_graph.macros[c.macro];
            if(macro.kind!=MacroKind::Dwell||macro.presses.empty()||macro.sources.size()<2)continue;
            const auto arc=macro.sources.front();
            if(s.objects[arc].kind!="arc")continue;
            for(auto hold:macro.presses){
              const auto &source=s.objects[hold];
              if(source.kind!="hold"||source.time!=*coupled_hold_onset||
                 !s.accepts(source,at(s,c,c.start),c.start))continue;
              activated.insert(hold);
              allocation.bindings.emplace_back(hold,c.owner,arc);
              allocation.colored+=arc_hand_allowed(s.objects[arc],owners[c.owner]);
            }
          }
          if(!activated.empty()){
            allocation.holds=activated.size();
            std::sort(allocation.bindings.begin(),allocation.bindings.end());
            allocations.push_back(std::move(allocation));
          }
        }
        std::stable_sort(allocations.begin(),allocations.end(),[](const auto &a,const auto &b){
          return std::tie(a.holds,a.colored)>std::tie(b.holds,b.colored);
        });
        const auto reserved=std::min<std::size_t>(3,limit/4);
        const auto already=diverse.size();
        std::set<std::vector<Binding>> distinct;
        for(const auto &allocation:allocations){
          if(diverse.size()>=already+reserved)break;
          const auto &candidate=next[allocation.row];
          if(!distinct.insert(allocation.bindings).second||!states.insert(signature(candidate)).second)continue;
          routes.insert(in_multi_region?allocation_signature(candidate):signature(candidate,false));
          take(allocation.row);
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
  std::size_t visited_objects=0;
  std::size_t hold_gap_proposals=0,native_hold_gaps_admitted=0;
  std::size_t duplicate_arc_continuations=0;
  std::size_t maximum_packet_width=base_width;
  bool generation_deadline=placement_deadline;
  for(std::size_t step=0;step<order.size();++step) {
    prefix_ranking=false;
    if(solve_expired(schedule_solve_reserve)||(mapped_budget&&mapped_budget->states>=mapped_budget->maximum_states)){generation_deadline=true;break;}
    auto oi=order[step];
    const auto &o=s.objects[oi];std::vector<State> next;
    coupled_hold_onset=mixed_packet[step]?std::optional<double>(o.time):std::nullopt;
    if(causal_risk&&feedback_sources.size()==2){
      const auto &first=s.objects[*feedback_sources.begin()],&second=s.objects[*feedback_sources.rbegin()];
      retain_feedback_pair=first.kind=="arc"&&second.kind=="arc"&&first.arc.color!=second.arc.color&&
        o.time>=std::max(first.time,second.time)&&o.time<=std::max(first.end,second.end);
    }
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
    for(const auto &state:beam){
      std::shared_ptr<const State> hold_gap_baseline;
      std::map<std::tuple<WorkKey,double,std::size_t,bool>,bool> continuation_admissions;
      if(discrete(o)&&state.covered_press.count(oi)){next.push_back(state);continue;}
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
        if(base_window&&f>=2)continue;
        const auto inherited=(f>=2&&state.active[f])?source_quota(*state.active[f],oi):std::nullopt;
        const bool carrier_only=mode==1&&f>=2&&!necessity.eligible_extra_sources.count(oi)&&bool(inherited);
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
          const bool tail_acquisition=a==late_acquisition_start;
          if(tail_acquisition&&(placement.dwell||!arc_hand_allowed(o,owners[f])))continue;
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
          if(tail_acquisition){
            c.end=std::max(c.end,closed_tail_clock+packet_quantum);
            c.point=s.target(o,closed_tail_clock);
            c.stationary=true;
          }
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
              if((omit||(coarse_valid(prefix)&&stable_after_valid(s,prefix)))&&stable(s,resumed)){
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
            if(carrier_only)continue;
            if(!discrete(o)&&old.press&&old.end<=a&&discrete_carry_clear(s,old,c)){
              auto joined=old;joined.end=std::max(old.end,c.end);for(auto source:c.objects)if(std::find(joined.objects.begin(),joined.objects.end(),source)==joined.objects.end())joined.objects.push_back(source);
              joined.ticks.insert(joined.ticks.end(),c.ticks.begin(),c.ticks.end());joined.stationary=old.stationary&&c.stationary&&old.point==c.point;
              if(coarse_valid(joined)&&stable_after_valid(s,joined)&&scoped_contact(candidate,joined)&&(capacity(s,candidate,joined,f)&&(mode!=1||same_hand_span_ok(s,candidate,joined,f)))){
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
              if(coarse_valid(joined)&&reserves_connected_control(s,joined)&&stable_after_valid(s,joined)&&coarse_down_safe(candidate,joined)&&(capacity(s,candidate,joined,f)&&(mode!=1||same_hand_span_ok(s,candidate,joined,f)))) {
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
              if(coarse_valid(joined)&&reserves_connected_control(s,joined)&&stable_after_valid(s,joined)&&coarse_down_safe(candidate,joined)&&(capacity(s,candidate,joined,f)&&(mode!=1||same_hand_span_ok(s,candidate,joined,f)))) {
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
                if(coarse_valid(joined)&&reserves_connected_control(s,joined)&&stable_after_valid(s,joined)&&coarse_down_safe(candidate,joined)&&(capacity(s,candidate,joined,f)&&(mode!=1||same_hand_span_ok(s,candidate,joined,f)))) {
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
        auto &excursion=proposal.state;
        std::vector<TimelineContact> actual;
        for(const auto &contact:contacts(excursion,work_cache.mirror))
          actual.push_back(native_contact(s,contact,actual.size()));
        ++work_usage.replayChecks;
        auto replay=replay_timeline_incremental(preparation.timeline,actual,proposal.horizon,excursion.replay_checkpoint,excursion.entry_checkpoint);
        bool consumed=false;
        if(o.kind=="hold")consumed=replay_hold_started(replay.checkpoint,oi);
        else for(const auto &input:replay.report.at("physicalInputConsumptions"))consumed|=input.at("source")==o.id;
        std::set<std::string> earned;
        for(const auto &hit:replay.report.at("judgmentHits"))earned.insert(hit.at("judgment"));
        bool retained=consumed;
        for(auto ti:proposal.retained_ticks)retained&=earned.count(s.ticks[ti].id)>0;
        if(!retained)continue;
        if(o.kind=="hold"){
          auto physical=[&](const State &value){json plan={{"format","execution-plan/2"},{"contacts",json::array()}};
            for(const auto &contact:contacts(value,work_cache.mirror))plan["contacts"].push_back(encoded(s,contact,native_contact(s,contact,plan["contacts"].size())));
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
      const double remaining=std::max(0.,64.-schedule_solve_reserve);
      const double slice=mode==1?std::min(remaining,std::max(.75,remaining/std::max(1,prefix_limit-int(checkpoints)))):remaining;
      std::map<std::string,std::size_t> dye_histories,replay_histories;
      std::map<int,std::string> required_hands;
      try{RepairBudget budget(slice);
      replay_prefix_cohort(next,horizon,[&](State &state,double horizon){
        repair_checkpoint();
        std::vector<TimelineContact> actual;
        for(const auto &c:contacts(state,work_cache.mirror))actual.push_back(native_contact(s,c,actual.size()));
        const bool had_checkpoint=bool(state.replay_checkpoint);
        const bool native_scope=solve_tool_invocations().empty()&&
          std::all_of(actual.begin(),actual.end(),[&](const auto &c){
            return c.start>=horizon||c.finger=="L.index"||c.finger=="R.index";
          });
        ++prefix_calls;++work_usage.replayChecks;
        auto result=native_scope?
          replay_timeline_checkpoint(preparation.timeline,actual,horizon,state.replay_checkpoint,state.entry_checkpoint):
          replay_timeline_incremental(preparation.timeline,actual,horizon,state.replay_checkpoint,state.entry_checkpoint);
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
        if(native_scope){
          const auto facts=replay_prefix_facts(preparation.timeline,result,before,horizon);
          state.prefix_errors=facts.errors;
          state.fixed_prefix_errors=facts.fixed_errors;
          state.prefix_hand_events=0;
          if(!closed_tail_judgment.empty())
            state.prefix_tail_judged=replay_judgment_before(state.replay_checkpoint,closed_tail_judgment,horizon);
          std::set<std::pair<int,int>> seen;
          auto observe=[&](const auto &event){
            if(event.color_released)return;
            const auto color=int(s.objects[event.object].arc.color);
            auto hand=required_hands.find(color);
            if(hand==required_hands.end())hand=required_hands.emplace(color,required_arc_hand(color)).first;
            if(hand->second.empty()||event.finger.substr(0,1)==hand->second)return;
            ++state.prefix_hand_events;
            if(!seen.emplace(event.contact,color).second)return;
            ++state.prefix_errors;
            if(event.time<before-eps)++state.fixed_prefix_errors;
          };
          for(const auto &event:facts.arc_acquisitions)observe(event);
          for(const auto &event:facts.arc_judgments)observe(event);
          return;
        }
        auto &replay=result.report;
        state.prefix_errors=replay.at("ambiguities").size();
        state.fixed_prefix_errors=schedule::fixed_prefix_errors(replay,before);
        for(const auto &issue:replay.at("issues"))if(issue.at("rule")!="J007")++state.prefix_errors;
        json records=json::array();
        for(const auto &c:actual)records.push_back(timeline_contact_to_json(c));
        json prefix_plan={{"contacts",std::move(records)}},prefix_report={{"status",replay.at("issues").empty()&&replay.at("ambiguities").empty()?"valid":"invalid"},{"judgmentHits",std::move(replay["judgmentHits"])},{"timelineAudit",{{"dye",std::move(replay["dye"])},{"physicalInputConsumptions",std::move(replay["physicalInputConsumptions"])}}}};
        if(!solve_tool_invocations().empty())prefix_plan["techniqueInvocations"]=solve_tool_invocations();
        auto &prefix_hits=prefix_report["judgmentHits"];prefix_hits.erase(std::remove_if(prefix_hits.begin(),prefix_hits.end(),[&](const json &h){return h.at("timeMs").get<double>()>=horizon;}),prefix_hits.end());
        if(!closed_tail_judgment.empty())
          state.prefix_tail_judged=std::any_of(prefix_hits.begin(),prefix_hits.end(),[&](const auto &hit){
            return hit.at("judgment")==closed_tail_judgment;
          });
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
      if(complete){
        prefix_ranking=true;
        tail_checkpoint_completed|=horizon>closed_tail_clock;
        if(tail_checkpoint_completed)
          tail_replayed_hits+=std::count_if(next.begin(),next.end(),[](const State &candidate){return candidate.prefix_tail_judged;});
      }else ++aborted_checkpoints;
      ++checkpoints;last_checkpoint=step+1;
    }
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
    visited_objects=step+1;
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
    using Quality=std::tuple<std::size_t,std::size_t,bool,bool,double>;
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
      const auto actual=contacts(state,work_cache.mirror);
      std::vector<TimelineContact> replay_contacts;
      replay_contacts.reserve(actual.size());
      json cs=json::array();
      for(const auto &c:actual){
        replay_contacts.push_back(native_contact(s,c,replay_contacts.size()));
        cs.push_back(encoded(s,c,replay_contacts.back()));
      }
      json plan={{"format","execution-plan/2"},{"contacts",cs}};
      if(!solve_tool_invocations().empty())plan["techniqueInvocations"]=solve_tool_invocations();
      ++work_usage.replayChecks;auto boundary=replay_timeline_checkpoint(preparation.timeline,replay_contacts,seam,state.replay_checkpoint,state.entry_checkpoint);
      ++work_usage.replayChecks;auto replay=replay_timeline_incremental(preparation.timeline,replay_contacts,phrase.end+margin_ms(),boundary.checkpoint);
      boundary_steps+=boundary.steps+replay.steps;
      boundary_reused_steps+=boundary.reusedSteps+replay.reusedSteps;
      boundary_fallbacks+=boundary.reusedFallback;
      std::set<std::string> hits,inputs;for(const auto &hit:replay.report.at("judgmentHits"))hits.insert(hit.at("judgment"));
      for(const auto &input:replay.report.at("physicalInputConsumptions"))inputs.insert(input.at("source"));
      std::size_t missed=0,errors=0,closed_missing=0;json missing=json::array(),defects=json::array();std::set<std::string> missed_duties;
      const double checked_until=phrase.end+margin_ms();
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
      for(std::size_t ti=0;ti<s.ticks.size();++ti)if(s.ticks[ti].time<phrase.end&&(!domain.entries.empty()||s.ticks[ti].time>=phrase.begin)&&!hits.count(s.ticks[ti].id)){
        ++missed;missed_duties.insert("tick:"+s.ticks[ti].id);if(missing.size()<12)missing.push_back({{"tick",s.ticks[ti].id},{"source",s.objects[s.ticks[ti].object].id},{"nominal",s.ticks[ti].time}});
        const auto windows=s.windows(s.ticks[ti]);
        closed_duty(std::none_of(windows.begin(),windows.end(),[&](auto w){return w[1]>=checked_until;}),s.ticks[ti].time,s.ticks[ti].object);
      }
      for(const auto &o:s.objects)if(o.time<phrase.end&&(!domain.entries.empty()||o.time>=phrase.begin)){
        if(discrete(o)&&!inputs.count(o.id)){++missed;missed_duties.insert("down:"+o.id);closed_duty(o.time+judgment_parameter("lateWindowMs")<checked_until,o.time,&o-s.objects.data());}
        else if(o.kind=="hold"&&!replay_hold_started(replay.checkpoint,&o-s.objects.data())){++missed;missed_duties.insert("hold:"+o.id);closed_duty(o.end<checked_until,o.time,&o-s.objects.data());}
      }
      std::set<std::string> local_sources;for(auto oi:phrase.notes)local_sources.insert(s.objects[oi].id);
      for(auto oi:phrase.incoming_carry)local_sources.insert(s.objects[oi].id);
      for(const auto &e:replay.report.at("issues"))if(e.at("rule")!="J007"&&e.at("endMs").get<double>()<phrase.end){
        bool relevant=!domain.entries.empty();for(const auto &id:e.at("sources"))relevant|=local_sources.count(id.get<std::string>())>0;
        errors+=relevant;if(relevant)defects.push_back(e);
      }
      json report={{"status",replay.report.at("issues").empty()&&replay.report.at("ambiguities").empty()?"valid":"invalid"},{"judgmentHits",replay.report.at("judgmentHits")},{"timelineAudit",replay.report}};
      const auto hand_events=arc_hand_violations(s,plan,report);
      errors+=hand_events.size()+replay.report.at("ambiguities").size();
      for(const auto &event:hand_events)defects.push_back(event);
      for(const auto &event:replay.report.at("ambiguities"))defects.push_back(event);
      for(const auto &event:defects)
        earliest_blocker=std::min(earliest_blocker,event.value("timeMs",event.value("startMs",earliest_blocker)));
      // Both scope predicates are true when the observed prefix has no
      // auxiliary episode. Its hand events are checked separately above.
      bool scoped=true;
      if(std::any_of(replay_contacts.begin(),replay_contacts.end(),[&](const auto &c){
        return c.start<checked_until&&c.finger!="L.index"&&c.finger!="R.index";
      })){
        const auto actual_scope=assess_finger_scope(s,scope_prefix_plan(plan,checked_until),necessity,report,hand_events);
        const bool supported=actual_scope.at("fingerScopeSupported"),geometry=actual_scope.at("sameHandGeometryCompliant");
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
        for(std::size_t i=0;i<actual.size();++i)if(actual[i].owner==c.owner&&actual[i].start==c.start&&actual[i].end==c.end){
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
      if(settings.value("diagnosticTimings",false))
        plan["search"]["duplicateArcContinuationsSkipped"]=duplicate_arc_continuations;
      if(closed_tail_source<s.objects.size()&&settings.value("diagnosticTimings",false))
        plan["search"]["nativeTailReplay"]={{"deferredUps",deferred_ups},{"checkpointReached",tail_checkpoint_completed},
          {"replayedHits",tail_replayed_hits},{"deferredAtBoundary",deferred_at_boundary}};
      plan["search"]["upstreamPlanning"]={{"stateAwareRetention",state_aware},{"futureReservation",reserve_future},
        {"reservationEvaluations",reservation_evaluations},{"causalStatesInterned",work_cache.next_causal_id-1},
        {"jointAddedStates",joint_added},{"jointSeconds",joint_seconds},{"nativeReleaseGapCandidates",release_gap_added},
        {"holdGapProposals",hold_gap_proposals},{"nativeHoldGapsAdmitted",native_hold_gaps_admitted},
        {"windowBudgetScope","shared-coupled-acquisition-component"},{"windows",planning_windows_audit}};
      plan["search"]["probeBudgetExhausted"]=probe_budget_exhausted;
      plan["search"]["nativePrefixReplay"]={{"scope","owning-musical-macro"},{"checkpoints",checkpoints},{"calls",prefix_calls},{"beamWidth",width},{"maximumPacketWidth",maximum_packet_width},{"objectStride",prefix_stride},{"acquisitionCheckpoints",acquisition_checkpoints.size()},{"acquisitionSteps",acquisition_checkpoints},{"transferSteps",transfer_checkpoints},{"maximumAdditionalAcquisitionCheckpoints",2}};
      if(settings.value("diagnosticTimings",false))plan["search"]["nativePrefixReplay"]["work"]={
        {"seconds",prefix_seconds},{"freshSteps",prefix_steps},{"reusedSteps",prefix_reused_steps},
        {"callsWithCheckpointButNoReusedSteps",prefix_without_reuse},{"abortedCheckpoints",aborted_checkpoints},
        {"entryCheckpointFallbacks",prefix_fallbacks}};
      if(risk_directed)plan["search"]["nativePrefixReplay"]["riskCheckpointPlan"]=risk_checkpoint_plan;
      LayoutSeed seed{std::move(plan),json::array(),report,json::array(),view};
      bool complete=visited_objects==order.size()&&missed==0&&errors==0;
      const bool yellow=!motion.at("yellowLineClear").get<bool>();
      checked.push_back({{missed,errors,yellow,prefer_base&&uses_auxiliary(state),speed},
        {std::move(seed),continuation,view,missed,errors,complete}});
    }
    if(settings.value("diagnosticTimings",false))for(auto &candidate:checked)
      candidate.second.layout.physical_layout["search"]["nativeBoundaryReplayWork"]={
        {"freshSteps",boundary_steps},{"reusedSteps",boundary_reused_steps},{"entryCheckpointFallbacks",boundary_fallbacks}};
    std::stable_sort(checked.begin(),checked.end(),[](const auto &a,const auto &b){return a.first<b.first;});
    const auto limit=std::clamp(settings.value("phraseExitAlternatives",4),1,16);
    for(auto &candidate:checked){domain.rows.push_back(std::move(candidate.second));if(domain.rows.size()>=std::size_t(limit))break;}
    timings.mark("native-boundary-validation");
    return;
  }
}

}

namespace arcaea::schedule::eda {
struct PhraseSearchContext {
  global_detail::PnrPreparation preparation;
  PhraseSearchContext(std::shared_ptr<const DesignSpec> design,std::shared_ptr<const PhraseActionGraph> graph)
      :preparation(std::move(design),std::move(graph)){}
};

std::shared_ptr<const PhraseSearchContext> prepare_phrase_search(
    std::shared_ptr<const DesignSpec> design,std::shared_ptr<const PhraseActionGraph> graph){
  if(!graph||!graph->whole_note_actions||&graph->whole_note_actions->design->source()!=&design->source())
    throw std::invalid_argument("Note-kernel action graph belongs to another Source");
  return std::make_shared<const PhraseSearchContext>(std::move(design),std::move(graph));
}

namespace {
using namespace global_detail;
struct DomainScope {
  NoteDomain *previous_domain=note_domain;
  PnrBudget *previous_budget=mapped_budget;
  DomainScope(NoteDomain &domain,PnrBudget &budget){note_domain=&domain;mapped_budget=&budget;}
  ~DomainScope(){note_domain=previous_domain;mapped_budget=previous_budget;}
};

int generation_mode(const DesignSpec &design,const json &settings){
  const bool partitioned=!design.tools().empty()||!design.finger_grants().eligible_extra_sources.empty()||
    std::any_of(design.finger_grants().certificates.begin(),design.finger_grants().certificates.end(),required_multifinger);
  return settings.value("_phraseGenerationMode",partitioned?1:0);
}

std::vector<std::shared_ptr<const NotesContinuation>> native_entries(const PnrPreparation &preparation,
    const PhraseMacro &phrase,const PhraseFrontier &frontier){
  std::vector<std::shared_ptr<const NotesContinuation>> entries;
  entries.reserve(frontier.size());
  for(const auto &row:frontier){
    auto entry=std::dynamic_pointer_cast<const NotesContinuation>(row.continuation);
    if(!entry||entry->graph!=preparation.graph||entry->phrase+1!=phrase.id||
       &entry->owner->source()!=&preparation.timeline.source)
      throw std::invalid_argument("Note-kernel entry belongs to another Source or musical boundary");
    entries.push_back(std::move(entry));
  }
  return entries;
}

void run_domain(NoteDomain &domain,PnrBudget &budget,const json &settings,int mode){
  DomainScope scope(domain,budget);
  const auto &design=*domain.preparation->design;
  try{search_with_proposals(design.source(),settings,mode,design.finger_grants());}
  catch(const ScheduleProbeLimit &){}
}

Contact fixed_contact(const PnrPreparation &preparation,const json &record){
  const auto &s=preparation.timeline.source;
  Contact c;
  c.owner=finger(record.at("finger"));
  c.start=record.at("startMs");c.end=record.at("endMs");
  c.point=record.at("path").front().at("point");c.stationary=true;
  c.frozen_route=std::make_shared<const TimelineContact>(timeline_contact_from_json(record));c.frozen_through=c.end;
  for(const auto &k:record.at("path"))c.stationary&=distance(k.at("point"),c.point)<=eps;
  for(const auto &id:record.value("sources",json::array())){
    const auto found=preparation.source_lookup.find(id);
    if(found==preparation.source_lookup.end())continue;
    const auto oi=found->second;
    c.objects.push_back(oi);
    for(auto ti:s.objects[oi].ticks)for(auto window:s.windows(s.ticks[ti]))
      if(window[1]>=c.start&&window[0]<=c.end){c.ticks.push_back(ti);break;}
  }
  std::sort(c.ticks.begin(),c.ticks.end());
  c.ticks.erase(std::unique(c.ticks.begin(),c.ticks.end()),c.ticks.end());
  const auto press=record.value("pressSource",json(nullptr));
  if(!press.is_null()){
    const auto found=preparation.source_lookup.find(press);
    if(found!=preparation.source_lookup.end())c.press=found->second;
  }
  return c;
}

void add_fixed(const Source &s,WorkCache &cache,State &state,Contact contact){
  const auto f=contact.owner;
  if(state.active[f])append(s,cache,state,*state.active[f]);
  if(contact.press){
    state.covered_press.insert(*contact.press);
    state.last_press[f]=contact.start;
    state.nominal_press[f]=s.objects[*contact.press].time;
  }
  state.used_dwell|=contact.stationary&&std::any_of(contact.objects.begin(),contact.objects.end(),
    [&](auto oi){return s.objects[oi].kind=="arc";});
  state.active[f]=std::move(contact);
}

bool template_admitted(const PhraseAlternative &row,const NotesContinuation &entry){
  const auto continuation=std::dynamic_pointer_cast<const NotesContinuation>(row.continuation);
  if(!continuation||
     !std::includes(entry.missed_duties.begin(),entry.missed_duties.end(),
       continuation->missed_duties.begin(),continuation->missed_duties.end())||
     !std::includes(entry.defects.begin(),entry.defects.end(),
       continuation->defects.begin(),continuation->defects.end()))return false;
  const auto &motion=row.boundary.at("motion");
  if(motion.at("invalidRouteConditions")!=0||motion.at("route").at("untimedDisplacements")!=0)return false;
  if(motion.at("yellowLineClear").get<bool>())return true;
  const auto cut=replay_clock(entry.state.replay_checkpoint);
  if(!cut)return false;
  auto witness=[](json event){event.erase("contacts");return event;};
  const auto prior=entry.motion.value("yellowEvents",json::array());
  for(const auto &event:motion.at("yellowEvents")){
    if(event.at("endMs").get<double>()>*cut||
       std::none_of(prior.begin(),prior.end(),[&](const auto &old){return witness(event)==witness(old);}))return false;
  }
  return true;
}
}

PhraseFrontier replay_phrase_template(const PhraseSearchContext &context,const PhrasePartition &partition,
    const PhraseMacro &phrase,const PhraseTemplate &cached,const PhraseFrontier &frontier,
    PnrBudget &budget,const json &settings){
  const auto &preparation=context.preparation;
  const auto &s=preparation.timeline.source;
  if(frontier.empty()||!phrase.reuse||cached.source!=phrase.reuse->source)return {};
  const auto transformed=transform_phrase_candidate(partition,phrase,{{"contacts",cached.contacts}});
  if(!transformed)return {};
  auto records=transformed->at("contacts");
  std::stable_sort(records.begin(),records.end(),[](const auto &a,const auto &b){return a.at("startMs")<b.at("startMs");});
  std::vector<Contact> local_contacts;
  std::array<double,finger_count> earliest;
  earliest.fill(INFINITY);
  for(const auto &record:records){
    auto c=fixed_contact(preparation,record);
    earliest[c.owner]=std::min(earliest[c.owner],c.start);
    local_contacts.push_back(std::move(c));
  }
  NoteDomain domain{&preparation,&phrase,native_entries(preparation,phrase,frontier)};
  domain.skip_notes=true;domain.templated=true;
  WorkCache assembly(preparation);
  for(const auto &entry:domain.entries){
    const auto &past=entry->state;
    bool separated=true;
    for(std::size_t f=0;f<finger_count;++f){
      if(past.active[f]&&past.active[f]->end>earliest[f])separated=false;
      if(past.finalized[f]&&past.finalized[f]->end>earliest[f])separated=false;
    }
    if(!separated)continue;
    auto state=past;
    state.replay_identity_class=0;
    for(const auto &c:local_contacts)add_fixed(s,assembly,state,c);
    rank(s,assembly,state);
    domain.prepared.push_back(std::move(state));
  }
  if(domain.prepared.empty())return {};
  auto local=settings;local["prefixCheckpoints"]=0;
  run_domain(domain,budget,local,generation_mode(*preparation.design,settings));
  PhraseFrontier admitted;
  for(auto &row:domain.rows){
    const auto origin=std::dynamic_pointer_cast<const NotesContinuation>(row.continuation);
    if(!origin)continue;
    const auto it=std::find_if(domain.entries.begin(),domain.entries.end(),[&](const auto &entry){
      return entry->state.replay_checkpoint==origin->template_entry_checkpoint;
    });
    if(it==domain.entries.end()||!template_admitted(row,**it))continue;
    auto &audit=row.layout.physical_layout["search"];
    audit["templateRevalidatedOnActualEntry"]=true;
    audit["ownedNotesVisited"]=phrase.notes.size();
    admitted.push_back(std::move(row));
  }
  return admitted;
}

namespace {
PhraseFrontier search_notes_pipeline(NoteDomain &domain,PnrBudget &budget,const json &settings,bool recovery){
  const auto &design=*domain.preparation->design;
  const auto &phrase=*domain.phrase;
  auto local=settings;
  local["prefixCheckpoints"]=settings.value("phrasePrefixCheckpoints",1);
  const auto mode=generation_mode(design,settings);
  auto run=[&](int profile){
    local["_nativeHoldProfile"]=profile;domain.rows.clear();
    run_domain(domain,budget,local,mode);
    auto rows=std::move(domain.rows);
    for(auto &row:rows)row.layout.physical_layout["search"]["holdPlacementProfile"]=profile?"native-box-window":"center-calendar";
    return rows;
  };
  auto baseline=run(!recovery&&mode==1?1:0);
  if(!recovery)return baseline;
  const auto entry=domain.entries.empty()?std::shared_ptr<const NotesContinuation>{}:domain.entries.front();
  const auto native_ready=[](const auto &row){return row.errors==0&&row.boundary.value("closedMissingObligations",0)==0;};
  if(!baseline.empty()&&std::none_of(baseline.begin(),baseline.end(),native_ready)&&
     !optional_work_exhausted()){
    const auto &source=design.source();const auto &plan=baseline.front().layout.physical_layout;
    const auto &report=baseline.front().layout.drc_assessment;
    auto events=arc_hand_violations(source,plan,report);
    for(const auto &event:report.at("timelineAudit").at("ambiguities"))events.push_back(event);
    std::stable_sort(events.begin(),events.end(),[](const auto &a,const auto &b){return a.at("timeMs").template get<double>()<b.at("timeMs").template get<double>();});
    const std::set<std::size_t> owned(phrase.notes.begin(),phrase.notes.end());
    std::set<std::size_t> causes;std::set<double> clocks;
    const auto native_entry=entry?replay_state_view(entry->state.replay_checkpoint):json::object();
    const double frozen_through=native_entry.value("timeMs",phrase.begin);
    std::optional<double> risk_clock;
    std::optional<std::size_t> acquisition_continuation;
    const auto closed=baseline.front().boundary.find("earliestClosedSource");
    const double closed_clock=baseline.front().boundary.value("earliestClosedSourceMs",std::numeric_limits<double>::infinity());
    auto record_closed=[&]{
      if(closed!=baseline.front().boundary.end()){
        const auto oi=closed->get<std::size_t>();
        if(owned.count(oi)&&clocks.insert(closed_clock).second)causes.insert(oi);
      }
    };
    for(const auto &event:events){
      const double clock=event.at("timeMs");
      // The musical split can follow the exact native cut. The receiver's
      // new down or extension can cause an acquisition in that mutable strip.
      if((clock<phrase.begin&&clock<=frozen_through)||clock>=phrase.end||clocks.size()>=2)continue;
      if(clocks.empty()&&closed_clock<clock)record_closed();
      if(clocks.empty()&&event.value("kind",std::string())=="simultaneous-color-priority"){
        for(const auto &id:event.value("sources",json::array())){
          auto found=std::find_if(phrase.notes.begin(),phrase.notes.end(),[&](auto oi){return source.objects[oi].id==id;});
          if(found!=phrase.notes.end())causes.insert(*found);
        }
        if(!causes.empty()){risk_clock=clock;clocks.insert(clock);break;}
      }
      if(!event.contains("contact"))continue;
      auto contact=std::find_if(plan.at("contacts").begin(),plan.at("contacts").end(),[&](const auto &c){return c.at("id")==event.at("contact");});
      if(clocks.empty()&&event.value("evidence",std::string())=="actual-dye-acquisition"){
        std::set<std::size_t> witnessed;
        auto add_owned=[&](const json &id){
          auto found=std::find_if(phrase.notes.begin(),phrase.notes.end(),[&](auto oi){return source.objects[oi].id==id;});
          if(found!=phrase.notes.end())witnessed.insert(*found);
        };
        add_owned(event.at("source"));
        // The same physical down may also have consumed a discrete input.
        // Redirect that duty alongside the acquired Arc, using the replay
        // ledger rather than the generator's claimed press assignment.
        if(!witnessed.empty()){
          for(const auto &down:report.at("timelineAudit").at("physicalInputConsumptions"))
            if(down.at("contact")==event.at("contact")&&down.at("timeMs").get<double>()<=clock)
              add_owned(down.at("source"));
          causes=std::move(witnessed);
          clocks.insert(clock);
          risk_clock=clock;
          // A later Arc continuation can change the geometry of an already
          // down contact before this acquisition. Replay again after the
          // earliest such continuation is offered, within the same slots.
          if(contact!=plan.at("contacts").end())for(auto oi:phrase.notes){
            const auto &arc=source.objects[oi];
            if(arc.kind!="arc"||arc.time<=clock||
               std::find(contact->at("sources").begin(),contact->at("sources").end(),arc.id)==contact->at("sources").end())continue;
            if(!acquisition_continuation||arc.time<source.objects[*acquisition_continuation].time)
              acquisition_continuation=oi;
          }
          break;
        }
      }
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
    if(causes.empty())record_closed();
    if(!causes.empty()){
      // Re-search only this owning Macro at the exact same native entry.
      // Actual acquisition feedback relocates the same two checkpoint slots;
      // both attempts spend the caller's existing shared work allowance.
      local["_nativeAcquisitionSources"]=causes;
      if(risk_clock)local["_nativeRiskFeedbackMs"]=*risk_clock;
      if(acquisition_continuation)local["_nativeAcquisitionContinuation"]=*acquisition_continuation;
      if(closed!=baseline.front().boundary.end()){
        const auto oi=closed->get<std::size_t>();
        const auto &arc=source.objects[oi];
        const auto &audit=report.at("timelineAudit");
        const auto &issues=audit.at("issues");
        const auto dye_miss=std::find_if(issues.begin(),issues.end(),[&](const auto &issue){
            return issue.at("rule")=="E006"&&issue.at("sources").front()==arc.id;
          });
        if(arc.kind=="arc"&&owned.count(oi)&&dye_miss!=issues.end()){
          const int color=arc.arc.color;
          const auto &judgment=dye_miss->at("sources")[1];
          const auto tick=std::find_if(arc.ticks.begin(),arc.ticks.end(),[&](auto ti){return source.ticks[ti].id==judgment;});
          const double maximum_cooldown=judgment::definition("judgment").at("dye").at("maximumCooldownMs");
          double cool_until=-INFINITY;
          const auto cooldowns=native_entry.value("cooldowns",json::array());
          for(const auto &cooldown:cooldowns)if(cooldown.at("color")==color)cool_until=cooldown.at("expiresAtMs");
          for(const auto &event:audit.at("dye"))if(tick!=arc.ticks.end()&&event.at("color")==color){
            const double clock=event.at("timeMs");
            if(clock<=frozen_through)continue;
            if(event.at("kind")=="cooldown-start")cool_until=clock+maximum_cooldown;
            if(event.at("kind")!="group-cooldown-clear")continue;
            if(cool_until>clock&&inside(source.windows(source.ticks[*tick]),clock)){
              local["_nativeClosedArcTail"]={{"source",oi},{"clock",clock},{"judgment",judgment}};
              break;
            }
            cool_until=-INFINITY;
          }
        }
      }
      const auto tail_recovery=local.value("_nativeClosedArcTail",json());
      auto retry=run(0);
      local.erase("_nativeAcquisitionSources");
      local.erase("_nativeRiskFeedbackMs");
      local.erase("_nativeAcquisitionContinuation");
      local.erase("_nativeClosedArcTail");
      const auto missed=baseline.front().missed,errors=baseline.front().errors;
      const auto incumbent=std::dynamic_pointer_cast<const NotesContinuation>(baseline.front().continuation);
      auto improves=[&](const auto &row){
        const auto observed=std::dynamic_pointer_cast<const NotesContinuation>(row.continuation);
        return observed&&incumbent&&row.errors<=errors&&row.missed<=missed&&(row.errors<errors||row.missed<missed)&&
          std::includes(incumbent->missed_duties.begin(),incumbent->missed_duties.end(),
            observed->missed_duties.begin(),observed->missed_duties.end());
      };
      std::size_t improved=0;
      for(auto &row:retry)if(improves(row)){baseline.push_back(std::move(row));++improved;}
      for(auto &row:baseline)row.layout.physical_layout["search"]["nativeAcquisitionFeedback"]={{"attempts",2},
        {"causalSources",causes},{"defectClocksMs",clocks},{"nativeEntryCutMs",frozen_through},{"beforeMissing",missed},
        {"beforeErrors",errors},{"improvedExits",improved},{"riskCheckpointSchedule",bool(risk_clock)},
        {"sameNativeEntry",true},{"sharedWorkBudget",true},{"wholeChartRetry",false}};
      if(!tail_recovery.is_null())for(auto &row:baseline)
        row.layout.physical_layout["search"]["nativeAcquisitionFeedback"]["closedArcTail"]=tail_recovery;
      if(acquisition_continuation)for(auto &row:baseline)
        row.layout.physical_layout["search"]["nativeAcquisitionFeedback"]["continuationSource"]=*acquisition_continuation;
    }
  }
  if(baseline.empty()||mode!=1||optional_work_exhausted()||
     !std::any_of(phrase.notes.begin(),phrase.notes.end(),[&](auto oi){return design.source().objects[oi].kind=="hold";}))return baseline;
  auto observed=std::dynamic_pointer_cast<const NotesContinuation>(baseline.front().continuation);
  bool novel=false;
  if(observed){
    for(const auto &key:observed->missed_duties)novel|=!entry||!entry->missed_duties.count(key);
    for(const auto &key:observed->defects)novel|=!entry||!entry->defects.count(key);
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
}
PhraseFrontier advance_phrase_frontier(const PhraseSearchContext &context,const PhraseMacro &phrase,
    const PhraseFrontier &frontier,PnrBudget &budget,const json &settings){
  const auto &preparation=context.preparation;
  NoteDomain domain{&preparation,&phrase,native_entries(preparation,phrase,frontier)};
  return search_notes_pipeline(domain,budget,settings,false);
}

const DesignSpec &window_search_design(const PhraseSearchContext &context){
  return *context.preparation.design;
}

std::shared_ptr<const PhraseSearchContext> prepare_pnr_window_search(std::shared_ptr<const DesignSpec> design){
  SolveToolScope tools(design->source(),explicit_tool_request(design->tools()));
  auto graph=std::make_shared<PhraseActionGraph>();
  graph->whole_note_actions=std::make_shared<const MacroGraph>(synthesize_macros(*design));
  return prepare_phrase_search(std::move(design),std::move(graph));
}

std::vector<json> replan_pnr_window(const PhraseSearchContext &context,const json &plan,double begin,double end,const json &settings){
  using namespace global_detail;
  if(!(begin<end)||!std::isfinite(begin)||!std::isfinite(end)||optional_work_exhausted())return {};
  const auto &preparation=context.preparation;
  const auto &design=preparation.design;
  const auto &s=design->source();
  SolveToolScope tools(s,explicit_tool_request(design->tools()));
  MotionFrame frame(s);
  NominalAcceptanceScope acceptance;
  auto editable=[&](const json &c){
    return finger(c.at("finger"))<2&&c.at("startMs").get<double>()>=begin&&c.at("endMs").get<double>()<=end;
  };
  json frozen=json::array();
  std::vector<const json *> prefix;
  std::set<std::string> occupied_ids;
  for(const auto &contact:plan.at("contacts")){
    occupied_ids.insert(contact.at("id"));
    if(editable(contact))continue;
    frozen.push_back(contact);
    if(contact.at("startMs").get<double>()<begin||finger(contact.at("finger"))>=2)
      prefix.push_back(&contact);
  }
  std::stable_sort(prefix.begin(),prefix.end(),[](const auto *a,const auto *b){return a->at("startMs")<b->at("startMs");});
  PnrBudget budget;
  budget.maximum_states=std::min(settings.value("maximumPnrWindowStates",std::size_t(2097152)),
    work_usage.probeChecks<work_limits.probeChecks?work_limits.probeChecks-work_usage.probeChecks:0);
  if(!budget.maximum_states)return {};
  PhraseMacro window;
  window.id=1;window.begin=begin;window.end=end;
  for(std::size_t oi=0;oi<s.objects.size();++oi){
    const auto &o=s.objects[oi];
    if(o.auxiliary||o.ticks.empty())continue;
    if(o.time>=begin&&o.end<=end)window.notes.push_back(oi);
    else if(o.time<begin&&o.end>=begin)window.incoming_carry.push_back(oi);
  }
  if(window.notes.empty())return {};
  auto entry=std::make_shared<NotesContinuation>();
  entry->owner=design;entry->graph=preparation.graph;entry->phrase=0;
  WorkCache assembly(preparation);
  for(const auto *record:prefix){
    auto c=fixed_contact(preparation,*record);
    c.frozen_at=c.end;
    add_fixed(s,assembly,entry->state,std::move(c));
  }
  rank(s,assembly,entry->state);
  std::vector<TimelineContact> actual;
  for(const auto *record:prefix)actual.push_back(timeline_contact_from_json(*record));
  ++work_usage.replayChecks;
  auto prefix_replay=replay_timeline_incremental(preparation.timeline,actual,
    begin-std::max(judgment_parameter("bigPureMs"),judgment_parameter("earlyLostMs"))-margin_ms());
  entry->state.replay_checkpoint=std::move(prefix_replay.checkpoint);
  // Reconstructed press labels are proposal state only. Carry each real
  // consumed down and each Hold activation from chronological replay.
  for(const auto &down:prefix_replay.report.at("physicalInputConsumptions"))
    entry->state.covered_press.insert(preparation.source_lookup.at(down.at("source")));
  NoteDomain domain{&preparation,&window,{entry}};
  WholePlanningBudget planning;
  auto local=settings;
  local["_pnrBaseWindow"]=true;
  auto rows=search_notes_pipeline(domain,budget,local,true);
  std::vector<std::pair<std::size_t,json>> candidates;
  DrcOracle oracle(s);
  const auto before=plan.contains("report")?plan.at("report"):oracle.assess(plan);
  const auto before_policy=assess_finger_scope(s,plan,design->finger_grants(),before,arc_hand_violations(s,plan,before));
  const auto before_motion=review_route_motion(plan);
  const auto &before_audit=before.at("timelineAudit");
  auto identities=[](const json &rows,const char *field){
    std::set<std::string> ids;
    for(const auto &row:rows)ids.insert(row.at(field));
    return ids;
  };
  const auto old_hits=identities(before.at("judgmentHits"),"judgment");
  const auto old_inputs=identities(before_audit.at("physicalInputConsumptions"),"source");
  const auto old_holds=before_audit.value("holdStartedSources",std::set<std::string>{});
  const auto old_issues=stable_rule_events(before);
  const auto old_ambiguities=stable_event_rows(before_audit.at("ambiguities"));
  auto includes_all=[](const auto &superset,const auto &subset){
    return std::includes(superset.begin(),superset.end(),subset.begin(),subset.end());
  };
  for(const auto &row:rows){
    auto candidate=plan;
    auto &contacts=candidate["contacts"];
    contacts=frozen;
    std::size_t id=0,new_contacts=0;
    for(auto c:row.layout.physical_layout.at("contacts")){
      if(!editable(c))continue;
      do{c["id"]="eco-pnr-"+std::to_string(id++);}while(occupied_ids.count(c.at("id")));
      contacts.push_back(std::move(c));
      ++new_contacts;
    }
    if(!new_contacts)continue;
    std::stable_sort(contacts.begin(),contacts.end(),[](const auto &a,const auto &b){return a.at("startMs")<b.at("startMs");});
    ++work_usage.replayChecks;
    const auto report=oracle.assess(candidate);
    const auto &audit=report.at("timelineAudit");
    if(!includes_all(identities(report.at("judgmentHits"),"judgment"),old_hits)||
       !includes_all(identities(audit.at("physicalInputConsumptions"),"source"),old_inputs)||
       !includes_all(audit.value("holdStartedSources",std::set<std::string>{}),old_holds)||
       !includes_all(old_issues,stable_rule_events(report))||
       !includes_all(old_ambiguities,stable_event_rows(audit.at("ambiguities"))))continue;
    const auto policy=assess_finger_scope(s,candidate,design->finger_grants(),report,arc_hand_violations(s,candidate,report));
    if((before_policy.value("fingerScopeSupported",false)&&!policy.value("fingerScopeSupported",false))||
       (before_policy.value("sameHandGeometryCompliant",false)&&!policy.value("sameHandGeometryCompliant",false)))continue;
    const auto motion=review_route_motion(candidate);
    if(motion.at("invalidRouteConditions")>before_motion.at("invalidRouteConditions")||
       motion.at("yellowRegionCount")>before_motion.at("yellowRegionCount")||
       motion.at("route").at("untimedDisplacements")>before_motion.at("route").at("untimedDisplacements"))continue;
    const auto defects=constraint_errors(report)+s.ticks.size()-report.at("judgmentHits").size();
    candidate["report"]=report;
    candidate["windowPnR"]={{"beginMs",begin},{"endMs",end},{"probes",budget.states},
      {"untouchedContacts",frozen.size()},{"newContacts",new_contacts},
      {"suffixReplayed",true}};
    candidates.emplace_back(defects,std::move(candidate));
  }
  std::stable_sort(candidates.begin(),candidates.end(),[](const auto &left,const auto &right){return left.first<right.first;});
  std::vector<json> proposals;
  proposals.reserve(candidates.size());
  for(auto &candidate:candidates)proposals.push_back(std::move(candidate.second));
  return proposals;
}

std::vector<std::string> default_generation_fingers(){
  std::vector<std::string> out;
  for(int f:global_detail::generation_order())out.push_back(layout_detail::owners[f]);
  return out;
}
namespace {
json solve_pnr(const DesignSpec &design,const json &settings,int mode,const Necessity &grants,json *draft,
    std::chrono::steady_clock::time_point started,std::chrono::steady_clock::time_point *draft_ready,
    std::shared_ptr<const PhraseSearchContext> *shared_search){
  const auto &s=design.source();
  SolveToolScope tools(s,explicit_tool_request(design.tools()));
  auto graph=synthesize_macros(design);
  PhrasePartitionOptions options;
  options.target_bars=settings.value("phraseTargetBars",4);
  options.maximum_bars=settings.value("phraseMaximumBars",16);
  auto partition=partition_phrases(design,options);
  auto config=settings;config["_phraseGenerationMode"]=mode;
  PnrBudget budget;
  budget.maximum_states=work_usage.probeChecks<work_limits.probeChecks?work_limits.probeChecks-work_usage.probeChecks:0;
  auto seed=search_phrase_layout(design,partition,project_phrase_actions(partition,graph),budget,config,draft_ready,shared_search);
  auto plan=std::move(seed.physical_layout);
  auto policy=assess_finger_scope(s,plan,grants,plan.at("report"),arc_hand_violations(s,plan,plan.at("report")));
  plan["fingerPolicy"]=policy;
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
}

json run_global_pnr(const DesignSpec &design,const json &settings,int mode,json *draft,
    std::chrono::steady_clock::time_point *draft_ready,std::shared_ptr<const PhraseSearchContext> *shared_search){
  return solve_pnr(design,settings,mode,design.finger_grants(),draft,std::chrono::steady_clock::now(),draft_ready,shared_search);
}

json run_global_pnr(const judgment::Source &s,const json &settings,int mode,const Necessity &grants,json *draft,double *seconds,
    std::chrono::steady_clock::time_point *draft_ready){
  const auto started=std::chrono::steady_clock::now();
  const auto design=elaborate(s,explicit_tool_request(solve_tool_invocations()));
  if(seconds)*seconds=0.;
  return solve_pnr(design,settings,mode,grants,draft,started,draft_ready,nullptr);
}


namespace {
class ContinuousGlobalPnR final:public GlobalPnRStrategy {
public:
  LayoutSeed place_and_route(const DesignSpec &design,const MacroGraph &graph,const DrcOracle &oracle,PnrBudget &budget) const override {
    if(&oracle.design().source()!=&design.source()||&graph.design->source()!=&design.source())
      throw std::invalid_argument("PnR design/Oracle/graph ownership mismatch");
    SolveToolScope tools(design.source(),explicit_tool_request(design.tools()));
    const auto partition=partition_phrases(design);
    return search_phrase_layout(design,partition,project_phrase_actions(partition,graph),budget);
  }
};
}
const GlobalPnRStrategy &global_pnr_strategy(){static const ContinuousGlobalPnR strategy;return strategy;}
}

namespace arcaea::schedule::eda {
json first_unmet_layout_certificate(const Necessity &n,const json &r){return global_detail::first_unmet_certificate(n,r);}
std::size_t layout_constraint_errors(const json &r){return global_detail::constraint_errors(r);}
}

