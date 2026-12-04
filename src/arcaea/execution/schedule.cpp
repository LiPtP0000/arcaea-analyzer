#include "arcaea/execution/motion_frame.hpp"
#include "arcaea/execution/robustness.hpp"
#include "arcaea/execution/repair_budget.hpp"
#include "arcaea/execution/planning_budget.hpp"

#include "arcaea/execution/schedule.hpp"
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
#include "arcaea/execution/source_windows.hpp"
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
#include <limits>
#include <iostream>
#include <memory>
#include <numeric>
#include <optional>
#include <set>
#include <tuple>

namespace arcaea::schedule {
using judgment::Source;using judgment::Object;using judgment::Tick;using judgment::Point;using judgment::Interval;
static json measure_demands(const Source &,const json &,bool);
bool same_hand_pair_geometry_compliant(const std::string &,const Point &,const std::string &,const Point &,bool);
namespace {
constexpr double eps=1e-7,rx=1.9/8.5,ry=2.5/8.5;
constexpr double wrong_hand_proposal_penalty=10000.,idle_repeat_proposal_penalty=100.;
thread_local bool work_progress=false;
thread_local double schedule_solve_reserve=2.;
struct ScheduleSolveReserve {
  double previous=schedule_solve_reserve;
  explicit ScheduleSolveReserve(double seconds){schedule_solve_reserve=seconds;}
  ~ScheduleSolveReserve(){schedule_solve_reserve=previous;}
};
struct ScheduleProbeLimit {bool deadline;};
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
double margin_ms(){static double v=judgment::definition("techniques").at("margin").at("phaseMs");return v;}
double margin_fraction(){static double v=judgment::definition("techniques").at("margin").at("spatialRadiusFraction");return v;}
double cost_parameter(const std::string &key){return judgment::definition("execution").at("cost").at(key);}
double proposal_parameter(const std::string &key){return judgment::definition("execution").at("search").at("proposal").at(key);}
double judgment_parameter(const std::string &key){return judgment::definition("judgment").at("parameters").at(key);}
int contact_limit(){return judgment::definition("execution").at("profile").at("maximumSimultaneousContacts");}
constexpr std::size_t finger_count=8;
// Retain existing middle/ring identities and L/R parity. Preference comes
// from the profile, not the numeric storage slot or an output relabeling.
const std::array<std::string,finger_count> owners={"L.index","R.index","L.middle","R.middle","L.ring","R.ring","L.thumb","R.thumb"};
int finger(const std::string &name) {auto i=std::find(owners.begin(),owners.end(),name);return i==owners.end()?-1:int(i-owners.begin());}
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
std::array<double,finger_count> initial_clocks(){std::array<double,finger_count> result;result.fill(-1e9);return result;}
double distance(Point a,Point b){return compat::hypot(a[0]-b[0],a[1]-b[1]);}
double entry_reach(int owner,Point point){
  double beyond=(owner%2==0?1.:-1.)*(point[0]-cost_parameter("handMidlineX"));
  return cost_parameter("entryReachWeight")*std::pow(std::max(0.,beyond),2.);
}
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
    std::vector<SourceControlClock> clocks;
    bool ordered_departures=false;
  };
  int owner=-1;
  double start=0,end=0;
  double entry_return=0;
  bool stationary=false;
  Point point{},offset{};
  std::vector<std::size_t> objects,ticks;
  std::optional<std::size_t> press;
  // Copies may share a calendar, but every input is checked before reuse:
  // beam proposals freely mutate their copied contact's span and duties.
  mutable std::shared_ptr<const ControlCache> control_cache;
  mutable std::optional<EntryCache> entry_cache;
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
  BeamPool pool=BeamPool::Shared;
  std::set<std::size_t> covered_press;
  std::map<std::size_t,double> started_hold_times;
};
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
using ControlClock=SourceControlClock;
const std::vector<ControlClock> &control_clocks(const Source &s,const Contact &c){
  const double entry=entry_time(s,c);
  const auto &cached=c.control_cache;
  if(!cached||cached->start!=c.start||cached->end!=c.end||cached->entry!=entry||
     cached->pressed!=bool(c.press)||cached->objects!=c.objects||cached->ticks!=c.ticks){
    auto value=std::make_shared<Contact::ControlCache>(Contact::ControlCache{
      c.start,c.end,entry,bool(c.press),c.objects,c.ticks,
      source_control_clocks(s,c.objects,c.ticks,c.start,c.end,c.start+(c.press?8.:0.),entry)});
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
    if(!c.control_cache->ordered_departures)return source_control_point(s,clocks,t);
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
Point at(const Source &s,const Contact &c,double t,bool entry=true){auto p=unshifted_at(s,c,t,entry);return {p[0]+c.offset[0],p[1]+c.offset[1]};}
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
  auto joined=old;joined.end=std::max(old.end,next.end);joined.stationary=false;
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
bool safe_color_lift(const Source &s,const Contact &c,double time) {
  std::set<std::size_t> component;std::vector<std::size_t> pending;
  for(auto oi:c.objects)if(s.objects[oi].kind=="arc")pending.push_back(oi);
  for(std::size_t i=0;i<pending.size();++i){
    schedule_checkpoint();
    auto oi=pending[i];if(!component.insert(oi).second)continue;
    const auto &o=s.objects[oi];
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
                         bool,double,double,Point>;
struct WorkCache {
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
              bool(before),before?before->start:0,before?before->end:0,before?before->point:Point{}};
  auto found=cache.entries.find(key);if(found!=cache.entries.end())return found->second;
  auto value=episode_work(s,c,before);if(cache.entries.size()>=std::size_t(limit))cache.entries.clear();cache.entries.emplace(std::move(key),value);return value;
}
std::size_t cached_hand_touches(const Source &s,WorkCache &cache,const Contact &c){
  WorkKey key{c.owner,c.start,c.end,c.stationary,c.point,c.offset,c.objects,c.ticks,c.press,c.entry_return,false,0,0,Point{}};
  auto it=cache.hand_touches.find(key);if(it!=cache.hand_touches.end())return it->second;
  auto count=cache.hand_safety_fallback?alternative_wrong_hand_touches(s,c):incidental_wrong_hand_touches(s,c);if(cache.hand_touches.size()>=16384)cache.hand_touches.clear();
  cache.hand_touches.emplace(std::move(key),count);return count;
}
std::size_t cached_endpoint_down_risk(const Source &s,WorkCache &cache,const Contact &c){
  if(!c.press||!c.stationary||c.objects.size()!=1||!discrete(s.objects[*c.press])||c.end>c.start+8+eps)return 0;
  WorkKey key{c.owner,c.start,c.end,c.stationary,c.point,c.offset,c.objects,c.ticks,c.press,c.entry_return,false,0,0,Point{}};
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
    WorkKey key{c.owner,c.start,c.end,c.stationary,c.point,c.offset,c.objects,c.ticks,c.press,c.entry_return,false,0,0,Point{}};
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
std::vector<Point> press_points(const Object &o){
  std::vector<Point> points{o.point};
  const auto &rule=judgment::definition("execution").at("search").at("discretePlacement");
  if(!discrete(o)||!rule.at("enabled").get<bool>())return points;
  const double ground_top=(1+4.5*.4)/8.5;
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
  if(claimed_hits)for(auto ti:c.ticks)if(auto t=hit(s,c,ti))ticks.push_back({{"judgment",s.ticks[ti].id},{"timeMs",*t}});
  json result={{"id","contact-"+std::to_string(index)},{"finger",owners[c.owner]},{"startMs",c.start},{"endMs",c.end},
    {"method",c.entry_return>c.start?"press-excursion":c.stationary?"stationary":"obligation-window-following"},{"sources",objects},{"path",path},{"judgmentHits",ticks},
    {"pressSource",c.press?json(s.objects[*c.press].id):json(nullptr)}};
  if(c.offset!=Point{}){
    json clocks=json::array();for(const auto &clock:control_clocks(s,c))clocks.push_back({{"source",s.objects[clock.object].id},{"arrivalMs",clock.arrive},{"departureMs",clock.depart},{"sourceBeginMs",clock.source_begin},{"sourceEndMs",clock.source_end}});
    result["upstreamShapeWitness"]={{"method","whole-authored-curve-rigid-translation"},{"offset",c.offset},{"clocks",clocks},{"flattened",false},{"amplitudeReduced",false}};
  }
  return result;
}
Point path_at(const json &c,double t,bool indexed=false) {
  const auto &path=c.at("path");if(path.empty())return {0,0};
  if(indexed&&path.size()>1){
    auto it=std::lower_bound(std::next(path.begin()),path.end(),t,[](const json &k,double time){return k.at("timeMs").get<double>()<time;});
    if(it==path.end())return path.back().at("point").get<Point>();
    auto last=std::prev(it);
    double start=last->at("timeMs"),end=it->at("timeMs"),r=end==start?0:std::clamp((t-start)/(end-start),0.,1.);
    auto a=last->at("point").get<Point>(),b=it->at("point").get<Point>();return {a[0]+r*(b[0]-a[0]),a[1]+r*(b[1]-a[1])};
  }
  auto last=path.begin();for(auto it=std::next(path.begin());it!=path.end();++it) {
    if(t<=it->at("timeMs").get<double>()) {
      double start=last->at("timeMs"),end=it->at("timeMs"),r=end==start?0:std::clamp((t-start)/(end-start),0.,1.);
      auto a=last->at("point").get<Point>(),b=it->at("point").get<Point>();return {a[0]+r*(b[0]-a[0]),a[1]+r*(b[1]-a[1])};
    }last=it;
  }return last->at("point").get<Point>();
}
}
std::vector<std::string> generation_fingers(){std::vector<std::string> result;for(int f:generation_order())result.push_back(owners[f]);return result;}
int physical_finger_id(const std::string &name){return finger(name);}
json check(const Source &s,const json &plan) {
  MotionFrame motion_frame(s);
  repair_checkpoint();++work_usage.replayChecks;
  if(work_progress&&work_usage.replayChecks%128==0)std::cerr<<json{{"stage","work-progress"},{"replayChecks",work_usage.replayChecks},{"probeChecks",work_usage.probeChecks}}.dump()<<'\n';
  json issues=json::array(),hits=json::array(),warnings=json::array();
  const auto indexing=judgment::definition("execution").at("search").value("replayIndexes",json::object());
  const bool index_contacts=indexing.value("contacts",false),index_paths=indexing.value("paths",false);
  auto emit=[&](std::string rule,std::string reason,double start,double end,json sources=json::array()) {
    issues.push_back({{"rule",rule},{"reason",reason},{"startMs",std::min(start,end)},{"endMs",std::max(start,end)},{"sources",sources}});
  };
  if(plan.value("format","")!="execution-plan/2")throw std::invalid_argument("Unsupported execution plan format");
  const auto &cs=plan.at("contacts");std::vector<const json*> ordered;
  std::map<std::string,const json*> contact_by_id;
  std::set<std::string> contact_ids;
  for(const auto &c:cs) {
    if(!contact_ids.insert(c.at("id").get<std::string>()).second){emit("E002","Duplicate contact identity",0,0,{c.at("id")});continue;}
    if(finger(c.value("finger",""))<0){emit("E002","Unknown physical finger",0,0);continue;}
    double a=c.at("startMs"),b=c.at("endMs");const auto &path=c.at("path");
    bool bad=path.empty()||b<=a;
    if(!path.empty())bad=bad||std::abs(path.front().at("timeMs").get<double>()-a)>eps||std::abs(path.back().at("timeMs").get<double>()-b)>eps;
    for(std::size_t i=1;i<path.size();++i)bad=bad||path[i-1].at("timeMs").get<double>()>path[i].at("timeMs").get<double>()||
      (path[i].at("timeMs").get<double>()==path[i-1].at("timeMs").get<double>()&&distance(path[i-1].at("point").get<Point>(),path[i].at("point").get<Point>())>eps);
    // Compare a complete equal-time group with its first point, so splitting
    // one instantaneous jump into individually tiny steps cannot hide it.
    std::size_t same_time=0;for(std::size_t i=1;i<path.size();++i){if(path[i].at("timeMs")!=path[same_time].at("timeMs"))same_time=i;else if(distance(path[same_time].at("point").get<Point>(),path[i].at("point").get<Point>())>eps)bad=true;}
    if(bad){emit("E003","Invalid or displaced zero-time path",a,b,{c.at("id")});continue;}
    ordered.push_back(&c);
    if(index_contacts)contact_by_id.emplace(c.at("id").get<std::string>(),&c);
  }
  std::sort(ordered.begin(),ordered.end(),[](auto a,auto b){return a->at("startMs").template get<double>()<b->at("startMs").template get<double>();});
  auto timeline=replay_timeline(s,ordered);
  hits=timeline.at("judgmentHits");
  for(const auto &issue:timeline.at("issues"))issues.push_back(issue);
  for(const auto &v:arc_hand_violations(s,plan,{{"judgmentHits",hits},{"timelineAudit",timeline}})){
    auto sources=json::array();if(!v.at("source").is_null())sources.push_back(v.at("source"));sources.push_back(v.at("contact"));
    emit("E007","Arc color requires hand "+v.at("requiredHand").get<std::string>()+" but actual finger is "+v.at("finger").get<std::string>(),v.at("timeMs"),v.at("timeMs"),sources);
    issues.back()["subtype"]=v.at("evidence")=="actual-dye-acquisition"?"wrong-hand-acquisition":"wrong-hand-judgment";issues.back()["color"]=v.at("color");issues.back()["actualFinger"]=v.at("finger");issues.back()["requiredHand"]=v.at("requiredHand");
  }
  timeline.erase("judgmentHits");timeline.erase("issues");
  std::map<std::size_t,std::pair<int,double>> discrete_owners;
  std::map<std::string,std::size_t> source_index;
  for(std::size_t i=0;i<s.objects.size();++i)source_index[s.objects[i].id]=i;
  for(const auto &h:hits) {
    auto oi=source_index.at(h.at("source"));if(!discrete(s.objects[oi]))continue;
    if(index_contacts){const auto c=contact_by_id.at(h.at("contact"));discrete_owners[oi]={finger(c->at("finger")),h.at("timeMs")};}
    else for(auto c:ordered)if(c->at("id")==h.at("contact"))discrete_owners[oi]={finger(c->at("finger")),h.at("timeMs")};
  }
  std::vector<std::pair<double,int>> edges;
  for(auto c:ordered){edges.push_back({c->at("startMs"),1});edges.push_back({std::max(c->at("startMs").get<double>()+.001,c->at("endMs").get<double>()),-1});}
  std::sort(edges.begin(),edges.end());int peak=0,active=0;
  for(auto e:edges){active+=e.second;peak=std::max(peak,active);}
  if(peak>contact_limit())emit("E004","Physical contact profile capacity is exceeded after reduction",0,0);
  std::array<const json*,finger_count> previous_contact{};
  for(auto c:ordered) {
    int f=finger(c->at("finger"));auto a=previous_contact[f];
    if(a) {
      double end=a->at("endMs"),start=c->at("startMs");
      if(start<end)emit("E005","Concurrent episodes reuse a physical finger",start,end,{a->at("id"),c->at("id")});
      else if(start==end&&distance(path_at(*a,end,index_paths),path_at(*c,start,index_paths))>eps)emit("E003","Displaced transfer has no time",end,start,{a->at("id"),c->at("id")});
    }
    if(!a||c->at("endMs").get<double>()>a->at("endMs").get<double>())previous_contact[f]=c;
  }
  // A Pure-window overlap is not permission to roll a simultaneous chord.
  std::array<std::optional<std::size_t>,finger_count> previous_down;
  std::vector<std::size_t> downs;for(auto &v:discrete_owners)downs.push_back(v.first);
  std::sort(downs.begin(),downs.end(),[&](auto a,auto b){return s.objects[a].time<s.objects[b].time;});
  for(auto oi:downs) {
    int f=discrete_owners.at(oi).first;
    if(previous_down[f]&&std::abs(s.objects[*previous_down[f]].time-s.objects[oi].time)<=2)
      emit("T001","Unregistered rolled simultaneous inputs",s.objects[*previous_down[f]].time,s.objects[oi].time,{s.objects[*previous_down[f]].id,s.objects[oi].id});
    previous_down[f]=oi;
  }
  // Margin risk is distinct from legality. Check presence as well as position.
  int fragile=0;
  std::map<std::string,std::set<std::string>> actual_sources;
  for(const auto &h:hits)actual_sources[h.at("contact")].insert(h.at("source"));
  std::map<std::string,const Tick*> tick_by_id;for(const auto &t:s.ticks)tick_by_id[t.id]=&t;
  // Parse once; preserve path_at's lower-bound behavior at duplicate knots.
  struct ParsedPath {
    std::vector<double> times;std::vector<Point> points;
    Point at(double t) const {
      if(times.size()==1)return points.front();
      auto it=std::lower_bound(std::next(times.begin()),times.end(),t);
      if(it==times.end())return points.back();
      auto i=std::size_t(it-times.begin()),j=i-1;
      double r=times[i]==times[j]?0:std::clamp((t-times[j])/(times[i]-times[j]),0.,1.);
      return {points[j][0]+r*(points[i][0]-points[j][0]),points[j][1]+r*(points[i][1]-points[j][1])};
    }
  };
  std::map<const json*,ParsedPath> parsed_paths;
  for(auto c:ordered){auto &p=parsed_paths[c];for(const auto &k:c->at("path")){p.times.push_back(k.at("timeMs"));p.points.push_back(k.at("point").get<Point>());}}
  if(!outer_nominal_replay)for(auto &h:hits) {
    auto ti=tick_by_id.at(h.at("judgment").get<std::string>());
    const auto &o=s.objects[ti->object];const json *c=nullptr;
    if(index_contacts)c=contact_by_id.at(h.at("contact"));else for(auto p:ordered)if(p->at("id")==h.at("contact"))c=p;
    double t=h.at("timeMs");bool robust=true;
    for(auto delta:std::array<std::array<double,3>,6>{{{rx*margin_fraction(),0,0},{-rx*margin_fraction(),0,0},{0,ry*margin_fraction(),0},{0,-ry*margin_fraction(),0},{0,0,margin_ms()},{0,0,-margin_ms()}}}) {
      if(discrete(o)) {
        double shifted=t+delta[2];auto p=parsed_paths.at(c).at(t);p[0]+=delta[0];p[1]+=delta[1];
        robust=robust&&inside(s.windows(*ti),shifted)&&s.accepts(o,p,shifted);
      } else {
        bool witnessed=false;
        for(auto w:s.windows(*ti)) {
          double a=std::max(w[0],c->at("startMs").get<double>()+delta[2]),b=std::min(w[1],c->at("endMs").get<double>()+delta[2]-1e-6);
          auto accepts=[&](double time){auto p=parsed_paths.at(c).at(time-delta[2]);p[0]+=delta[0];p[1]+=delta[1];return s.accepts(o,p,time);};
          if(a<=b+eps) {
            witnessed=accepts(a)||accepts(b);
            for(double time=a+1;!witnessed&&time<b;time+=1)witnessed=accepts(time);
          }
          if(witnessed)break;
        }
        robust=robust&&witnessed;
      }
    }
    if(!robust){
      ++fragile;warnings.push_back({{"rule","T002"},{"source",o.id},{"judgment",ti->id},{"timeMs",t},{"reason","Low absolute judgment margin"}});
      double travel=0;const auto &path=c->at("path");for(std::size_t i=1;i<path.size();++i)travel+=distance(path[i-1].at("point").get<Point>(),path[i].at("point").get<Point>());
      if(o.kind=="arc"&&travel<eps&&distance(geometry::position(o.arc,o.time),geometry::position(o.arc,o.end))>eps)
        emit("T003","Stationary shortcut depends on insufficient margin",t,t,{o.id,c->at("id")});
      else if(o.kind=="arc"||o.kind=="hold"){
        bool concurrent=false;
        for(const auto &id:actual_sources[c->at("id")])if(id!=o.id){
          const auto &other=s.objects[source_index.at(id)];
          // A shared prefix does not make a later single-source suffix a
          // shortcut. Require simultaneous actual control at this hit, rather
          // than any overlap anywhere in the two source lifetimes.
          if(discrete(other))concurrent=concurrent||std::abs(t-c->at("startMs").get<double>())<=eps;
          else concurrent=concurrent||s.accepts(other,parsed_paths.at(c).at(t),t);
        }
        double widest=0;for(auto w:s.windows(*ti))widest=std::max(widest,w[1]-w[0]);
        bool follows=c->at("startMs").get<double>()<=o.time+eps&&c->at("endMs").get<double>()>=o.end-eps;
        for(int sample=0;follows&&sample<=4;++sample){
          double probe=o.time+(o.end-o.time)*sample/4.;if(sample==4)probe=std::max(o.time,o.end-1e-6);
          follows=probe>=c->at("startMs").get<double>()&&probe<c->at("endMs").get<double>()&&s.accepts(o,path_at(*c,probe,index_paths),probe);
        }
        if(concurrent&&widest>=2*margin_ms()-eps&&!follows)
          emit("T003","Partial shared control depends on insufficient margin",t,t,{o.id,c->at("id")});
      }
    }
  }
  std::size_t count=hits.size();bool unsupported=!s.issues.empty();
  json report={{"format","rule-report/2"},{"status",unsupported?"unsupported":issues.empty()?"valid":"unresolved"},
    {"issues",issues},{"warnings",warnings},{"sourceIssues",s.issues},{"judgmentHits",hits},
    {"coverage",s.ticks.empty()?1.:double(count)/s.ticks.size()},{"physicalContactPeak",peak},
    {"counts",{{"error",issues.size()},{"risk",fragile}}},{"judgmentSemantics",judgment::version},{"executionSemantics",version},{"timelineAudit",timeline}};
  report["arcHandActualEvents"]=actual_arc_hand_events(s,plan,report);
  if(plan.contains("techniqueInvocations")||plan.contains("supplement"))report["arcHandExemptions"]=arc_hand_exemption_audit(s,plan,report);
  return report;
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
  json removed=json::array(),reassigned=json::array();
  if(plan.contains("search")&&plan.at("search").contains("scopeSanitizer")){
    removed=plan.at("search").at("scopeSanitizer").at("removedContacts");
    reassigned=plan.at("search").at("scopeSanitizer").at("reassignedContacts");
  }
  std::set<std::string> moved;
  for(;;){
    auto policy=finger_policy(s,plan,necessity);
    if(policy.at("fingerScopeSupported").get<bool>()&&policy.at("sameHandGeometryCompliant").get<bool>()){
      plan["fingerPolicy"]=std::move(policy);break;
    }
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
      if(!supported||constraint_errors(trial.at("report"))>constraint_errors(plan.at("report")))continue;
      plan=std::move(trial);reassigned.push_back({{"contact",id},{"finger",owners[f]}});moved.insert(id);changed=true;break;
    }
    if(!changed){auto &remaining=plan["contacts"];remaining.erase(std::remove_if(remaining.begin(),remaining.end(),[&](const json &c){return c.at("id")==id;}),remaining.end());removed.push_back(id);plan["report"]=check(s,plan);}
  }
  if(!removed.empty()||!reassigned.empty())plan["measurements"]=demands(s,plan);
  plan["search"]["scopeSanitizer"]={{"removedContacts",removed},{"reassignedContacts",reassigned},{"method","individual-certificate-and-policy-geometry-repair"}};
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

static json search_with_proposals(const Source &s,const json &settings,int mode,const Necessity &necessity,json *native_draft,double *repair_seconds,bool hand_safety_fallback,bool prefer_fixed_arc_hands=false) {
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
  const bool joint=planning.value("jointConflictWindows",false);work_cache.joint=joint;
  work_cache.coupled_peers.resize(s.objects.size());
  std::vector<std::vector<Point>> conflict_offsets(s.objects.size());
  std::vector<std::size_t> window_roots(s.objects.size()),window_members(s.objects.size(),1);std::iota(window_roots.begin(),window_roots.end(),0);
  auto &window_budgets=planning_windows;
  double &joint_seconds=planning_chart_seconds;std::size_t joint_proposals=0,joint_added=0,joint_timeouts=0;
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
      budget.limit=planning.value("maximumWindowStates",64u)*settings.value("workScale",1u);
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
  std::vector<std::size_t> order;
  for(std::size_t i=0;i<s.objects.size();++i)if(!s.objects[i].auxiliary&&!s.objects[i].ticks.empty())order.push_back(i);
  std::stable_sort(order.begin(),order.end(),[&](auto a,auto b){
    const auto &x=s.objects[a],&y=s.objects[b];
    if(x.time!=y.time)return x.time<y.time;
    if(discrete(x)!=discrete(y))return !discrete(x);
    if(discrete(x)&&x.kind!=y.kind)return x.kind=="sky";
    if(!discrete(x)&&x.kind!=y.kind)return x.kind=="hold";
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
  std::vector<std::array<std::vector<Point>,finger_count>> placements(s.objects.size());
  std::size_t placement_limit_stops=0,maximum_placement_probes=0;
  bool placement_deadline=false;
  for(auto oi:order){if(solve_expired(hand_safety_fallback?1.:2.)){placement_deadline=true;break;}
    ScheduleProbeBudget probes;
    try {
    const auto &o=s.objects[oi];
    for(std::size_t f=0;f<finger_count;++f){auto &points=placements[oi][f];points=press_points(o);
      if(discrete(o)&&(f<2||(mode==1&&necessity.eligible_extra_sources.count(oi)))){
      for(auto ai:s.arc_objects){schedule_checkpoint();const auto &arc=s.objects[ai];if(arc.auxiliary||arc.time>o.time+margin_ms()||!schedule_hand_allowed(s,arc,owners[f],std::max(o.time,arc.time)))continue;
        bool ongoing=arc.time<o.time-margin_ms();if(ongoing&&!s.present(arc,o.time))continue;
        for(auto q:input_entry_points(o,o.point,s.target(arc,ongoing?o.time:arc.time)))if(std::none_of(points.begin(),points.end(),[&](Point p){return distance(p,q)<=eps;}))points.push_back(q);
      }
      }
      if(discrete(o)||o.kind=="hold"){
        std::map<Point,std::size_t> touch_cache;
        auto touches=[&](Point q){auto found=touch_cache.find(q);if(found!=touch_cache.end())return found->second;
          std::size_t n=0;for(auto ai:s.arc_objects){schedule_checkpoint();const auto &arc=s.objects[ai];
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
  const int prefix_limit=std::clamp(settings.value("prefixCheckpoints",mode==1?
    std::min(int(mf_segments.size()),maximum_prefix):prefix_rules.at("checkpoints").get<int>()),0,maximum_prefix);
  const std::size_t prefix_stride=std::max(prefix_rules.at("minimumObjects").get<std::size_t>(),
    (order.size()+std::max(1,prefix_limit)-1)/std::max(1,prefix_limit));
  double prefix_seconds=0;
  std::vector<State> beam(1);std::size_t searched=0,prefix_calls=0,checkpoints=0,last_checkpoint=0;json preference_beam=json::array();
  bool prefix_ranking=false;
  json prefix_audit=json::array();std::size_t prefix_steps=0,prefix_reused_steps=0,aborted_checkpoints=0;
  auto finger_stats=[&](const std::vector<State> &states){json rows=json::array();for(int f:work_cache.fingers){
    std::size_t count=0;double minimum_cost=std::numeric_limits<double>::infinity();
    for(const auto &state:states)if(state.active[f]){++count;minimum_cost=std::min(minimum_cost,state.cost);}
    rows.push_back({{"finger",owners[f]},{"activeStates",count},{"minimumCost",std::isfinite(minimum_cost)?json(minimum_cost):json(nullptr)}});
  }return rows;};
  bool in_multi_region=false,retain_pools=false;
  std::size_t conservative_kept=0,exchange_kept=0,shared_kept=0,clock_variants_skipped=0,next_dye_history=1;
  auto prefer=[&](const State &a,const State &b){
    // Only history before every still-mutable contact and future down window
    // is settled. Tentative coverage must not eliminate a viable continuation.
    if(a.fixed_prefix_errors!=b.fixed_prefix_errors)return a.fixed_prefix_errors<b.fixed_prefix_errors;
    if(a.unresolved!=b.unresolved)return a.unresolved<b.unresolved;
    // The parent cohort's hand events remain a proposal-risk heuristic, not
    // a fresh legality claim about this child's mutable contacts.
    if(a.prefix_hand_events!=b.prefix_hand_events)return a.prefix_hand_events<b.prefix_hand_events;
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
  auto scoped_contact=[&](const State &state,const Contact &c){
    if(mode!=1)return true;
    if(c.owner<2){
      bool auxiliary=state.trace&&std::any_of(state.trace->extra_counts.begin(),state.trace->extra_counts.end(),[](auto n){return n!=0;});
      for(std::size_t f=2;f<finger_count&&!auxiliary;++f)auxiliary=state.active[f].has_value();
      if(!auxiliary)return true;
    }
    std::optional<std::size_t> quota;
    if(c.owner>=2){quota=finger_count;for(auto oi:c.objects){
      if(!necessity.eligible_extra_sources.count(oi))return false;
      if(c.owner!=6&&c.owner!=7&&necessity.thumb_only_extra_sources.count(oi)&&!necessity.necessary_extra_sources.count(oi))return false;
      auto it=necessity.extra_limit.find(oi);if(it==necessity.extra_limit.end())return false;
      quota=std::min(*quota,it->second);
    }}
    std::vector<ContactQuotaSpan> spans{{c.start,c.end,c.owner,quota}};
    std::vector<const Contact*> span_contacts{&c};
    auto add=[&](const Contact &other){
      if(other.owner==c.owner)return;
      double lo=std::max(c.start,other.start),hi=std::min(c.end,other.end);
      if(hi<=lo+eps)return;
      std::optional<std::size_t> limit;
      if(other.owner>=2){limit=finger_count;for(auto oi:other.objects){auto it=necessity.extra_limit.find(oi);
        limit=std::min(*limit,it==necessity.extra_limit.end()?std::size_t(0):it->second);}}
      spans.push_back({lo,hi,other.owner,limit});
      span_contacts.push_back(&other);
    };
    for(const auto &active:state.active)if(active)add(*active);
    for(auto trace=state.trace;trace&&trace->max_end>c.start;trace=trace->previous)add(trace->contact);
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
      if(in_multi_region){
        std::set<std::string> layers;
        for(std::size_t i=0;i<next.size()&&diverse.size()<std::max<std::size_t>(1,limit/2);++i){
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
  bool generation_deadline=placement_deadline;
  for(std::size_t step=0;step<order.size();++step) {
    prefix_ranking=false;
    if(solve_expired(hand_safety_fallback?1.:2.)){generation_deadline=true;break;}
    auto oi=order[step];
    const auto &o=s.objects[oi];std::vector<State> next;
    const int mf_segment=mode==1?segment_at(o.time):-1;
    in_multi_region=mf_segment>=0;
    retain_pools|=in_multi_region&&work_cache.diverse_beam;
    if(mode==1)width=in_multi_region?std::min<std::size_t>(base_width,10):base_width;
    {
    ScheduleProbeBudget probes;
    try {
    future_duties.clear();
    if(reserve_future){double group=-1e99;int groups=0;
      for(std::size_t j=step+1;j<order.size()&&future_duties.size()<planning.value("maximumFutureSources",8u);++j){
        const auto &future=s.objects[order[j]];
        if(future.time!=group){group=future.time;if(++groups>planning.value("futureGroups",2))break;}
        future_duties.push_back(order[j]);
      }
    }
    if(joint&&o.kind=="arc"&&!conflict_offsets[oi].empty()){
      auto windows=s.windows(s.ticks[o.ticks.front()]);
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
            if(state.active[f]&&state.active[f]->end>start)continue;
            Contact c;c.owner=f;c.start=start;c.end=o.end;c.objects={oi};c.ticks=o.ticks;c.point=o.point;c.offset=offset;
            if(c.end<=c.start||!valid(s,c)||!stable(s,c)||!reserves_connected_control(s,c))continue;
            if(state.active[f]&&start-state.active[f]->end<eps&&distance(at(s,*state.active[f],state.active[f]->end),at(s,c,start))>eps)continue;
            auto candidate=state;
            // Jointly move only an otherwise independent peer controller in
            // the same acquisition window. Its entire authored shape stays
            // rigid; discrete inputs and unrelated normal duties stay fixed.
            if(peer_shift){auto [g,shift]=*peer_shift;
              if(g==f||!candidate.active[g])continue;
              auto &peer=*candidate.active[g];peer.offset=shift;
              if(!valid(s,peer)||!stable(s,peer)||!reserves_connected_control(s,peer)||!(capacity(s,candidate,peer,g)&&(mode!=1||same_hand_span_ok(s,candidate,peer,g)))||(!down_safe(s,candidate,peer)||!holds_activated(s,candidate,peer)||!scoped_contact(candidate,peer)))continue;
            }
            if(candidate.active[f]){
              if(!safe_color_lift(s,*candidate.active[f],candidate.active[f]->end))continue;
              append(s,work_cache,candidate,*candidate.active[f]);
              candidate.active[f].reset();
            }
            if((!down_safe(s,candidate,c)||!holds_activated(s,candidate,c)||!scoped_contact(candidate,c))||c.press||!(capacity(s,candidate,c,f)&&(mode!=1||same_hand_span_ok(s,candidate,c,f))))continue;
            candidate.active[f]=c;candidate.last_press[f]=start;rank(s,work_cache,candidate);
            planning_checkpoint();next.push_back(std::move(candidate));++joint_added;++searched;
          }
        }catch(const PlanningBudgetExpired &){++joint_timeouts;}
      };
      for(const auto &state:beam)for(auto offset:conflict_offsets[oi])for(double start:arrivals){
        if(state.pool==BeamPool::Conservative)continue;
        auto &budget=window_budgets[window_roots[oi]];
        if(solve_expired(hand_safety_fallback?1.:2.)||budget.states>=budget.limit||budget.source_states[oi]>=std::max<std::size_t>(1,budget.limit/std::max<std::size_t>(1,window_members[window_roots[oi]])))break;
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
      }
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
      if(discrete(o)&&state.covered_press.count(oi)){next.push_back(state);continue;}
      std::vector<double> starts{o.time};double required=o.time,last_end=o.end;
      if(!discrete(o)) {
        auto first=s.windows(s.ticks[o.ticks.front()]);auto last=s.windows(s.ticks[o.ticks.back()]);
        if(first.empty()||last.empty())continue;
        starts.push_back(o.time-margin_ms());
        if(o.kind=="arc")starts.push_back(o.time-judgment_parameter("earlyLostMs")-margin_ms());
        starts.push_back(std::min(first.front()[0]+margin_ms(),first.front()[1]));
        starts.push_back((first.front()[0]+first.front()[1])/2);
        required=last.front()[0];last_end=last.back()[1];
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
        if(prefer_fixed_arc_hands&&!arc_hand_allowed(o,owners[f]))continue;
        // An Arc may become colorless at its actual visit. valid() checks
        // every constructed hit clock after its contact has been built.
        if(o.kind!="arc"&&!schedule_hand_allowed(s,o,owners[f],o.time))continue;
        if(mode==1&&f>=2&&f!=6&&f!=7&&necessity.thumb_only_extra_sources.count(oi)&&!necessity.necessary_extra_sources.count(oi))continue;
        if(f>=2&&(mode==0||(mode==1&&(mf_segment<0||!necessity.eligible_extra_sources.count(oi)))))continue;
        if(f>=2&&base_available&&packet<=2&&!(mode==1&&necessity.eligible_extra_sources.count(oi)))continue;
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
            if(solve_tool_finger(o).empty()&&contacts_beyond_base(active.size())>necessity.extra_limit.at(oi))continue;
          }
          Contact c;c.owner=f;c.start=a;c.end=discrete(o)?a+8:std::max(a,std::min(last_end,required+margin_ms()+1));
          if(o.kind=="arc")c.end=std::max(c.end,o.end);
          c.objects={oi};c.ticks=discrete(o)?std::vector<std::size_t>{}:o.ticks;c.point=placement;c.stationary=o.kind!="arc";
          if(discrete(o))c.press=oi;
          State candidate=state;
          if(candidate.active[f]) {
            auto old=*candidate.active[f];bool applied=false;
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
              bool lift=omit||safe_color_lift(s,old,prefix.end);
              if(lift&&!omit)for(auto previous:old.objects)if(s.objects[previous].kind=="arc"&&s.objects[previous].end>prefix.end){
                for(double delta:{-margin_ms(),0.,margin_ms()})if(!s.color_released(s.objects[previous],prefix.end+delta))lift=false;
              }
              if(resumed.ticks.empty())resumed=c;
              bool prefix_valid=omit||(prefix.end>prefix.start+(prefix.press?8.:0.)&&coarse_valid(prefix)&&stable(s,prefix));
              if(lift&&prefix_valid&&stable(s,resumed)){
                auto excursion=state;excursion.active[f].reset();
                if(!omit)append(s,work_cache,excursion,prefix);
                if(coarse_valid(resumed,&excursion)&&coarse_down_safe(excursion,resumed)&&(capacity(s,excursion,resumed,f)&&(mode!=1||same_hand_span_ok(s,excursion,resumed,f)))){
                  excursion.active[f]=resumed;excursion.covered_press.insert(oi);excursion.last_press[f]=a;excursion.nominal_press[f]=o.time;
                  rank(s,work_cache,excursion);next.push_back(std::move(excursion));possible=true;if(f<2)base_available=true;++searched;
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
                auto joined=old;joined.end=std::max(old.end,c.end);joined.objects.push_back(oi);
                joined.ticks.insert(joined.ticks.end(),c.ticks.begin(),c.ticks.end());joined.stationary=false;
                if(coarse_valid(joined)&&scoped_contact(candidate,joined)&&(capacity(s,candidate,joined,f)&&(mode!=1||same_hand_span_ok(s,candidate,joined,f)))) {
                  candidate.active[f]=joined;rank(s,work_cache,candidate);next.push_back(std::move(candidate));possible=true;
                  if(f<2)base_available=true;++searched;continue;
                }
              }
            }
            // A sky/tap down may remain on screen and become a later Arc/Hold
            // control. Do not invent a fresh down in an approaching sky's Far
            // window. The original press and every continuous tick remain.
            if(!discrete(o)&&old.press&&old.end<=a&&discrete_carry_clear(s,old,c)){
              auto joined=old;joined.end=std::max(old.end,c.end);joined.objects.push_back(oi);
              joined.ticks.insert(joined.ticks.end(),c.ticks.begin(),c.ticks.end());joined.stationary=false;
              if(coarse_valid(joined)&&stable(s,joined)&&scoped_contact(candidate,joined)&&(capacity(s,candidate,joined,f)&&(mode!=1||same_hand_span_ok(s,candidate,joined,f)))){
                auto carried=candidate;carried.active[f]=joined;rank(s,work_cache,carried);next.push_back(std::move(carried));
                possible=true;if(f<2)base_available=true;++searched;
              }
            }
            // Merge a new down into the entry of a continuous control. One down
            // consumes one discrete object while supporting continuous ticks.
            if(discrete(o)&&!old.press) {
              auto joined=old;joined.start=a;joined.press=oi;joined.objects.push_back(oi);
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
              joined.objects.push_back(oi);joined.ticks.insert(joined.ticks.end(),c.ticks.begin(),c.ticks.end());
              // Preserve the ordinary moving prefix and share only the later
              // compatible control. Whole-episode stationarity is not required.
              joined.stationary=false;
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
            if(!fallback&&!safe_color_lift(s,*candidate.active[f],candidate.active[f]->end))continue;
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
    if(!s.arc_objects.empty()&&prefix_limit>0&&!solve_expired(schedule_solve_reserve)&&group_end&&(mode==1?mf_checkpoint:step+1-last_checkpoint>=prefix_stride)&&checkpoints<std::size_t(prefix_limit)){
      next=prune(std::move(next),width*prefix_rules.at("candidateMultiplier").get<std::size_t>());
      if(mode==1)std::stable_sort(next.begin(),next.end(),prefer);
      const double horizon=mode==1?mf_segments[mf_segment][1]:o.time-judgment_parameter("earlyLostMs")-margin_ms();
      const auto safe_before=std::min(horizon,o.time-judgment_parameter("earlyLostMs")-margin_ms());
      double fixed_before=safe_before,stable_fixed_before=safe_before;
      for(const auto &v:next){
        auto &before=v.pool==BeamPool::Conservative?stable_fixed_before:fixed_before;
        for(const auto &active:v.active)if(active)before=std::min(before,active->start);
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
        json prefix_plan={{"contacts",std::move(records)}},prefix_report={{"judgmentHits",std::move(replay["judgmentHits"])},{"timelineAudit",{{"dye",std::move(replay["dye"])}}}};
        if(!solve_tool_invocations().empty())prefix_plan["techniqueInvocations"]=solve_tool_invocations();
        auto &prefix_hits=prefix_report["judgmentHits"];prefix_hits.erase(std::remove_if(prefix_hits.begin(),prefix_hits.end(),[&](const json &h){return h.at("timeMs").get<double>()>=horizon;}),prefix_hits.end());
        auto &prefix_dye=prefix_report["timelineAudit"]["dye"];prefix_dye.erase(std::remove_if(prefix_dye.begin(),prefix_dye.end(),[&](const json &e){return e.at("timeMs").get<double>()>=horizon;}),prefix_dye.end());
        const auto hand_violations=arc_hand_violations(s,prefix_plan,prefix_report);
        state.prefix_errors+=hand_violations.size();
        for(const auto &v:hand_violations)if(v.at("timeMs").get<double>()<before-eps)++state.fixed_prefix_errors;
        state.prefix_hand_events=actual_arc_hand_event_count(s,prefix_plan,prefix_report);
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
    beam=prune(std::move(next),width);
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
    auto &raw=finalists[repair_order.front()].plan;const auto &r=raw.at("report");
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
    bool assigned=raw.at("search").value("generationCompleted",false)&&raw.at("search").value("unresolvedObjects",1u)==0;
    bool overlap=false;for(const auto &e:r.at("issues"))if(e.at("rule")=="E005")overlap=true;
    raw["search"]["coarseDrcSignoff"]={{"pendingActualE007",e007},{"pendingActualWrongHandEvents",events},
      {"beamRawE007",e007},{"beamRawWrongHandEvents",events},{"afterCoarseGateE007",e007},{"afterCoarseGateWrongHandEvents",events},
      {"e007Clear",e007==0&&events==0},{"coarseGateApplied",false},{"declaredHandCompliant",declared},
      {"allObjectsAssigned",assigned},{"noSameFingerOverlap",!overlap},{"passed",declared&&assigned&&!overlap&&e007==0&&events==0}};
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
    (*native_draft)["sourceDiagnostics"]={{"missingSources",missing_sources},{"actualWrongHandEvents",actual_arc_hand_events(s,raw,report)},{"ambiguities",report.at("timelineAudit").at("ambiguities")}};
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

static bool has_incidental_gray_ta_failure(const Source &s,const json &plan){
  const auto failed=failing_touch_area_witnesses(s,plan,plan.at("report"));
  for(const auto &w:failed){
    if(!w.value("nativeColorReleased",false))continue;
    const auto o=std::find_if(s.objects.begin(),s.objects.end(),[&](const auto &object){return object.id==w.at("source");});
    const auto &contacts=plan.at("contacts");
    const auto c=std::find_if(contacts.begin(),contacts.end(),[&](const auto &contact){return contact.at("id")==w.at("contact");});
    if(o!=s.objects.end()&&c!=contacts.end()&&!arc_hand_allowed(*o,c->at("finger")))return true;
  }
  return false;
}
static json solve_impl(const Source &s,const json &settings) {
  WholePlanningBudget planning_budget;
  SolveBudget whole_budget(64.);
  DiagnosticTimings timings(settings,"solve");
  auto necessity=finger_necessity(s);timings.mark("source-necessity");
  const auto aff_identification=identify_aff_constraints(s,necessity.certificates);timings.mark("aff-constraint-identification");
  // Explicit tools open candidate capacity; they do not prove extra fingers
  // necessary. Admission still rederives certificates from physical replay.
  for(std::size_t i=0;i<s.objects.size();++i){const auto bound=solve_tool_finger(s.objects[i]);
    if(bound.empty()||bound.find(".thumb")==std::string::npos)continue;
    necessity.eligible_extra_sources.insert(i);necessity.thumb_only_extra_sources.insert(i);
    necessity.extra_limit[i]=std::max(std::size_t(1),necessity.extra_limit[i]);
  }
  // Certified and diagnostic searches share the remaining wall-clock repair
  // allowance; their beam construction still produces complete diagnostics.
  auto bounded_settings=settings;bounded_settings["_repairDeadlineSeconds"]=std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count()+std::max(0.,64.-5.);
  json native_draft;double internal_repair_seconds=0;
  auto complete_certified=[&](json plan,double slice_seconds=6.){
    struct FreshCompletion {
      std::chrono::steady_clock::time_point saved=repair_deadline;
      std::chrono::steady_clock::time_point saved_solve=solve_deadline;
      explicit FreshCompletion(double limit,bool independent){
        auto now=std::chrono::steady_clock::now();
        // The packet helper also caps against solve_deadline - 2s. Give
        // this completion its own bounded window through both nested caps.
        if(independent)solve_deadline=std::max(solve_deadline,now+std::chrono::duration_cast<std::chrono::steady_clock::duration>(std::chrono::duration<double>(2.+std::min(2.,limit))));
        auto hard=solve_deadline-std::chrono::milliseconds(1500);
        auto cap=now+std::chrono::duration_cast<std::chrono::steady_clock::duration>(std::chrono::duration<double>(limit));
        repair_deadline=std::min(hard,cap);
      }
      ~FreshCompletion(){repair_deadline=saved;solve_deadline=saved_solve;}
    } fresh_completion(slice_seconds,!necessity.eligible_extra_sources.empty()&&plan.at("report").at("coverage").get<double>()<1.);
    plan.erase("multiFingerRepairBypass");
    if(plan.at("report").at("coverage").get<double>()<1.){
      try {
        plan=complete_necessary_packets(s,plan,necessity);
        plan=certified_arc_carriers(s,plan,necessity);
      } catch(const RepairDeadlineReached &) {
        // A completed replay remains valid when the optional next proposal expires.
      }
    }
    if(plan.value("search",json::object()).contains("scopeSanitizer"))sanitize_scope(s,plan,necessity);
    plan["fingerPolicy"]=finger_policy(s,plan,necessity);
    const bool has_hard_mf_cert=std::any_of(necessity.certificates.begin(),necessity.certificates.end(),[](const json &p){
      return p.at("minimumDistinctFingers").get<int>()>=3&&(p.value("basis","necessary")!="ergonomic"||p.value("kind","")=="ergonomic-sustained-overlap");
    });
    std::size_t total=0,certified=0;
    for(const auto &e:plan.at("report").at("issues"))if(e.at("rule")=="E001"){
      ++total;
      for(const auto &proof:necessity.certificates)if(proof.at("minimumDistinctFingers").get<int>()>=3&&(proof.value("basis","necessary")!="ergonomic"||proof.value("kind","")=="ergonomic-sustained-overlap")&&
          e.at("startMs").get<double>()<=proof.at("endMs").get<double>()&&e.at("endMs").get<double>()>=proof.at("startMs").get<double>()){
        ++certified;break;
      }
    }
    bool pending_certificate=false;
    const auto &applied=plan.at("fingerPolicy").at("appliedCertificates");
    for(const auto &proof:necessity.certificates)if(proof.at("minimumDistinctFingers").get<int>()>=3)
      if(std::find(applied.begin(),applied.end(),proof.at("id"))==applied.end())pending_certificate=true;
    const bool exhausted=plan.value("packetCompletion",json::object()).value("budgetExhausted",false);
    if(has_hard_mf_cert&&!pending_certificate&&!exhausted&&certified>=4&&2*certified>=total)plan["multiFingerRepairBypass"]={{"bypassed",true},{"certifiedMultiFingerE001",certified}};
    return plan;
  };
  auto retain_completed_inputs=[&](json plan,const json &donor){
    if(plan.value("search",json::object()).contains("scopeSanitizer"))sanitize_scope(s,plan,necessity);
    if(donor.is_null()||solve_expired(2))return plan;
    if(!plan.contains("fingerPolicy"))plan["fingerPolicy"]=finger_policy(s,plan,necessity);
    if(!plan.at("fingerPolicy").at("fingerScopeSupported").get<bool>()||
       !plan.at("fingerPolicy").at("sameHandGeometryCompliant").get<bool>())return plan;
    std::set<std::string> required,consumed,ids;
    for(const auto &entry:donor.value("packetCompletion",json::object()).value("audit",json::array()))
      if(entry.value("status","")=="completed")for(const auto &id:entry.value("missingSources",json::array()))required.insert(id);
    for(const auto &row:plan.at("report").at("timelineAudit").at("physicalInputConsumptions"))consumed.insert(row.at("source"));
    for(const auto &c:plan.at("contacts"))ids.insert(c.at("id"));
    auto candidate=plan;json retained=json::array();
    int transfer_probes=0;
    for(const auto &c:donor.at("contacts")){
      if(c.at("pressSource").is_null()||!required.count(c.at("pressSource"))||consumed.count(c.at("pressSource")))continue;
      if(c.value("method","")!="necessary-packet-batch"&&c.value("method","")!="necessary-packet-completion")continue;
      bool busy=false;
      for(const auto &other:candidate.at("contacts"))if(other.at("finger")==c.at("finger")&&
          other.at("startMs").get<double>()<c.at("endMs").get<double>()&&other.at("endMs").get<double>()>c.at("startMs").get<double>())busy=true;
      if(busy)continue;
      auto added=c;auto id=c.at("id").get<std::string>();while(ids.count(id))id+="/retained";
      if(repair_work_exhausted()||transfer_probes++>=8)break;
      auto next=candidate;added["id"]=id;next["contacts"].push_back(std::move(added));
      next["report"]=check(s,next);
      if(!nominal_repair_progress(candidate.at("report"),next.at("report"))||
         !continuous_red_repair_admitted(s,candidate,next))continue;
      if(next.value("search",json::object()).contains("scopeSanitizer")){
        sanitize_scope(s,next,necessity);
        bool retained=false;for(const auto &row:next.at("report").at("timelineAudit").at("physicalInputConsumptions"))if(row.at("source")==c.at("pressSource"))retained=true;
        if(!retained||!nominal_repair_progress(candidate.at("report"),next.at("report"))||!continuous_red_repair_admitted(s,candidate,next))continue;
      }
      auto policy=finger_policy(s,next,necessity);
      if(!policy.at("fingerScopeSupported").get<bool>()||!policy.at("sameHandGeometryCompliant").get<bool>())continue;
      ids.insert(id);consumed.insert(c.at("pressSource"));retained.push_back(c.at("pressSource"));candidate=std::move(next);
    }
    auto policy=finger_policy(s,candidate,necessity);
    if(!policy.at("fingerScopeSupported").get<bool>()||!policy.at("sameHandGeometryCompliant").get<bool>())return plan;
    candidate["fingerPolicy"]=std::move(policy);candidate["measurements"]=demands(s,candidate);
    consumed.clear();for(const auto &row:candidate.at("report").at("timelineAudit").at("physicalInputConsumptions"))consumed.insert(row.at("source"));
    auto completion=candidate.value("packetCompletion",json::object());
    auto audit=completion.value("audit",json::array());int transferred=0;
    auto completion_key=[](const json &entry){auto sources=entry.value("missingSources",json::array());std::sort(sources.begin(),sources.end());return json::array({entry.value("certificate",json(nullptr)),sources}).dump();};
    std::set<std::string> recorded;
    for(const auto &entry:audit)if(entry.value("status","")=="completed")recorded.insert(completion_key(entry));
    for(auto entry:donor.value("packetCompletion",json::object()).value("audit",json::array())){
      if(entry.value("status","")!="completed"||entry.value("missingSources",json::array()).empty())continue;
      bool actual=true;
      for(const auto &id:entry.at("missingSources"))actual&=consumed.count(id)>0;
      // The extra-source search can earn these inputs directly. Revalidate
      // that completion on its actual ledger even when no down was copied.
      if(actual&&recorded.insert(completion_key(entry)).second){entry["method"]="revalidated-completion-on-selected-contacts";audit.push_back(std::move(entry));++transferred;}
    }
    if(retained.empty()&&transferred==0)return plan;
    completion["audit"]=std::move(audit);completion["packetsCompleted"]=completion.value("packetsCompleted",0)+transferred;
    completion["packetsAttempted"]=completion.value("packetsAttempted",0)+transferred;
    completion["status"]="improved";
    candidate["packetCompletion"]=std::move(completion);
    candidate["packetCompletionRetention"]={{"actualInputs",retained},{"completedCertificates",transferred},{"fullReplayPassed",true}};
    return candidate;
  };
  auto finish=[&](json plan){
    plan["affIdentification"]=aff_identification;
    if(!native_draft.is_null()){plan["nativeInitialDraft"]=native_draft;plan["search"]["coarseDrcSignoff"]=native_draft.at("coarseDrcSignoff");}
    if(!solve_expired(2)){
      WorkSlice activation_work(.06);RepairBudget activation_budget(2.);
      plan=recover_hold_activations(s,plan,necessity);
    }
    if(!solve_expired(2)&&constraint_errors(plan.at("report"))){
      // Legacy winner repair can consume its complete caller slice. Give the
      // selected physical plan the reserved bounded Stage-2 pass, rather than
      // invoking that pass only after its parent's deadline has expired.
      auto started=std::chrono::steady_clock::now();
      RepairBudget final_budget(std::max(0.,64.-2.));
      RedRepairPhase red(plan.at("report"));json history=json::array(),audit=json::array();
      if(necessity.certificates.empty()){
        // A chart can have dozens of independent missing downs. The generic
        // portfolio's two rounds service too few of them; give its existing
        // certified closure a fixed batch allowance on the selected ledger.
        try{RepairBudget batch_budget(6.);
          for(int batch=0;batch<16;++batch){
            const auto before=plan.at("contacts");
            stage2_util::ProposalBudget proposals(128);
            stage2_util::run_unified_historical_e006_e001_closure(s,necessity,plan,history,audit);
            if(plan.at("contacts")==before||constraint_errors(plan.at("report"))==0)break;
          }
        }catch(const RepairDeadlineReached &){}catch(const stage2_util::ProposalLimitReached &){}
      }
      // Give independent residual events a fixed minimum number of passes.
      // A successful first transaction must not strand the next event merely
      // because the legacy finalist portfolio has already been evaluated.
      for(int round=0;round<2;++round){
        const auto before=plan.at("contacts");
        stage2_transactions_pass(s,plan,history,audit,repair_deadline);
        stage2_residual_transactions_pass(s,plan,history,audit,repair_deadline);
        if(plan.at("contacts")==before||constraint_errors(plan.at("report"))==0||solve_expired(2))break;
      }
      plan["selectedStage2Transactions"]={{"history",history},{"audit",audit}};
      plan["measurements"]=demands(s,plan);plan["fingerPolicy"]=finger_policy(s,plan,necessity);
      internal_repair_seconds+=std::chrono::duration<double>(std::chrono::steady_clock::now()-started).count();
    }
    plan["nativeStageSeconds"]={{"repair",internal_repair_seconds},{"jointPlanning",planning_chart_seconds}};
    if(!necessity.necessary_extra_sources.empty()&&!solve_expired(2.5)&&
       !arc_hand_violations(s,plan,plan.at("report")).empty()){
      // Compare complete mode winners before spending the remaining hand-DRC
      // slice; an early narrow-beam repair must not decide the final E007 count.
      RepairBudget hand_budget(std::max(0.,64.-2.));
      auto candidate=repair_arc_hand_controls(s,plan);
      auto policy=finger_policy(s,candidate,necessity);
      if(policy.at("fingerScopeSupported").get<bool>()&&policy.at("sameHandGeometryCompliant").get<bool>())plan=std::move(candidate);
    }
    if(!solve_expired(2))plan=apply_ergonomic_candidates(s,plan,necessity);
    plan=complete_certified(std::move(plan));
    auto is_ready=[&]{return plan.contains("report")&&plan.at("report").at("status")=="valid"&&plan.at("report").at("timelineAudit").at("ambiguities").empty()&&plan.at("fingerPolicy").value("accepted",false)&&plan.at("fingerPolicy").value("fingerScopeSupported",false);};
    auto ready=is_ready();
    // Fit after the selected plan's remaining discrete repairs. The release
    // transaction can succeed while an independent input is still missing.
    if(ready&&!solve_expired(2)){
      const auto repaired_pair=[](const json &entries){
        return std::any_of(entries.begin(),entries.end(),[](const json &entry){
          return entry.value("method","")=="GrayTerminalPairReleaseOrder"&&entry.value("status","")=="replay-admissible";
        });
      };
      if(repaired_pair(plan.value("continuityRepairAudit",json::array()))||
         repaired_pair(plan.value("selectedStage2Transactions",json::object()).value("audit",json::array()))){
        json motion_audit;
        try{
          RepairBudget motion_budget(1.);
          plan=fit_terminal_release_motion(s,plan,necessity,motion_audit);
        }catch(const RepairDeadlineReached &){
          motion_audit={{"admitted",false},{"reason","motion-work-budget"}};
        }
        plan["terminalReleaseMotionFit"]=std::move(motion_audit);
      }
    }
    const auto &margin_issues=plan.at("report").at("issues");
    const bool margin_only=!margin_issues.empty()&&std::all_of(margin_issues.begin(),margin_issues.end(),[](const json &e){return e.at("rule")=="T003";});
    bool ta_clear=false;
    if(ready||margin_only){auto motion=review_route_motion(plan);
      // Route screening does not include the independently measured TA meter.
      auto ta=measure_touch_area_stability(s,plan,plan.at("report"));
      ta_clear=ta.contains("minimumStability")&&ta.at("minimumStability").is_number()&&ta.at("minimumStability").get<double>()>=.995;
      if((!ta_clear||margin_only)&&!solve_expired(2)){
        // A legal gray touch can consume a tick before its stable declared
        // controller arrives. Restore physical placement under the same
        // remaining solve budget before fitting that incidental trajectory.
        {WorkSlice margin_work(.10);plan=repair_incidental_gray_margins(s,plan);}
        ready=is_ready();
        motion=review_route_motion(plan);ta=measure_touch_area_stability(s,plan,plan.at("report"));
        ta_clear=ta.contains("minimumStability")&&ta.at("minimumStability").is_number()&&ta.at("minimumStability").get<double>()>=.995;
        timings.mark("incidental-gray-margin-placement");
      }
      if(ready&&motion.at("yellowLineClear").get<bool>()&&ta_clear){
        plan["trajectoryRefinement"]={{"status","early-accept"},{"completed",true},{"reason","independently-replayable-clean-input-with-clear-motion-screen"},{"replayChecks",0}};return plan;
      }
    }
    if(settings.value("deferTrajectoryRefinement",false)&&(!ready||ta_clear)){
      plan["trajectoryRefinement"]={{"status",ready?"deferred-motion-review":"requires-unambiguous-legal-input"},{"completed",false},{"replayChecks",0}};return plan;
    }
    if(solve_expired(2))return refine_trajectory(s,plan,{{"maximumReplayChecks",0}});
    bool phases=judgment::definition("execution").at("search").value("phaseOptimization",json::object()).value("applyDuringSolve",false);
    if(phases){plan=optimize_execution_phases(s,plan);plan["fingerPolicy"]=finger_policy(s,plan,necessity);timings.mark("coupled-phase-portfolio");}
    else if(judgment::definition("execution").at("search").value("entryOptimization",json::object()).value("applyDuringSolve",false)){
      plan=optimize_deferred_entry(s,plan);plan["fingerPolicy"]=finger_policy(s,plan,necessity);timings.mark("deferred-entry-role-phase");
    }
    if(!phases&&plan.value("entryOptimization",json::object()).value("appliedSplits",0)==0&&judgment::definition("execution").at("search").value("handoffOptimization",json::object()).value("applyDuringSolve",false)){
      plan=optimize_role_handoff(s,plan);plan["fingerPolicy"]=finger_policy(s,plan,necessity);timings.mark("verified-handoff-selection");
    }
    plan=refine_trajectory(s,plan,{{"workScale",settings.value("workScale",1)}});timings.mark("legal-trajectory-relaxation");
    // Refinement may finish its TA construction without finding a legal move.
    // Its motion-only early exit must not become a TA signoff at this boundary.
    if(plan.at("trajectoryRefinement").value("status","")=="early-accept"&&
       measure_touch_area_stability(s,plan,plan.at("report")).at("minimumStability").get<double>()<.995){
      plan["trajectoryRefinement"]["status"]="requires-touch-area-polish";
      plan["trajectoryRefinement"]["completed"]=false;
    }
    return plan;
  };
  const bool required=std::any_of(necessity.certificates.begin(),necessity.certificates.end(),required_multifinger);
  const int first_mode=required||!solve_tool_invocations().empty()?1:0;
  const char *strategy=required?"aff-required-segmented":first_mode==1?"tool-scoped":"two-index";
  auto primary_started=std::chrono::steady_clock::now();
  const bool reserve_for_mode1=!required&&!necessity.eligible_extra_sources.empty()&&!settings.value("nativeDraftOnly",false);
  auto base=[&]{
    std::optional<WorkSlice> work_slice;
    if(reserve_for_mode1)work_slice.emplace(.35);
    std::optional<SolveBudget> slice;
    const double remaining=64.;
    if(reserve_for_mode1&&remaining>18.)
      slice.emplace(std::max(6.,remaining-std::min(11.,0.40*remaining)));
    return search(s,bounded_settings,first_mode,necessity,&native_draft,&internal_repair_seconds);
  }();
  base["search"]["firstStrategy"]=strategy;
  native_draft["search"]["firstStrategy"]=strategy;
  if(settings.value("nativeDraftOnly",false)){base["nativeInitialDraft"]=native_draft;base["affIdentification"]=aff_identification;return base;}
  if(!native_draft.is_null())native_draft["nativePostDraftSeconds"]=std::max(0.,std::chrono::duration<double>(std::chrono::steady_clock::now()-primary_started).count()-native_draft.at("seconds").get<double>());
  if(required){
    base["selection"]="certified-extra-source-search";
    auto result=finish(base);
    result["fingerPolicy"]=finger_policy(s,result,necessity);
    if(constraint_errors(result.at("report"))||!result.at("fingerPolicy").value("accepted",false)){
      base["fingerPolicy"]=finger_policy(s,base,necessity);
      auto quality=[](const json &candidate){
        const auto &policy=candidate.at("fingerPolicy");
        const bool scoped=policy.value("fingerScopeSupported",false)&&policy.value("sameHandGeometryCompliant",false);
        return std::tuple{!scoped,constraint_errors(candidate.at("report")),-candidate.at("report").at("coverage").get<double>()};
      };
      if(quality(base)<quality(result)){
        base["segmentedFinalizationErrors"]=constraint_errors(result.at("report"));
        result=std::move(base);
      }
    }
    if(result.at("fingerPolicy").at("registeredRequirementScope").at("outsideSupportedProfile")&&!solve_expired()){
      result=preserve_unsupported_six_packet_inputs(s,result,necessity);
      if(result.contains("sourceDemandRetention")&&!result.at("sourceDemandRetention").value("allPhysicalInputsRetained",false)&&!solve_expired()){
        auto diagnostic=search(s,bounded_settings,2,necessity,nullptr,&internal_repair_seconds);
        diagnostic=preserve_unsupported_six_packet_inputs(s,diagnostic,necessity);
        if(diagnostic.at("sourceDemandRetention").value("allPhysicalInputsRetained",false)){
          diagnostic["certifiedSourceCandidate"]=std::move(result);
          result=std::move(diagnostic);
        }else result["unsupportedDemandCandidate"]=std::move(diagnostic);
      }
      if(result.contains("sourceDemandRetention")&&result.at("sourceDemandRetention").at("allPhysicalInputsRetained"))
        result["selection"]="unsupported-source-demand-preserved";
    }
    result["nativeInitialDraft"]=native_draft;
    result["search"]["firstStrategy"]=strategy;
    result["search"]["segmentedCoarse"]=native_draft.at("search").at("segmentedCoarse");
    result["affIdentification"]=aff_identification;
    result["selection"]=result.value("selection","certified-extra-source-search");
    if(constraint_errors(result.at("report"))||!result.at("fingerPolicy").value("accepted",false)){
      const auto &report=result.at("report");
      result["unresolvedSelection"]={{"method","aff-required-segmented-search"},{"firstUnmetCertificate",first_unmet_certificate(necessity,report)},
        {"constraintErrors",constraint_errors(report)},{"bAccepted",false}};
    }
    if(settings.value("compareTwoIndex",false)){
      if(!solve_tool_invocations().empty()||solve_expired()){
        result["twoIndexComparisonSkipped"]=solve_tool_invocations().empty()?"work-budget-exhausted":"explicit-tool-bindings";
        return result;
      }
      auto comparison_settings=bounded_settings;comparison_settings["nativeDraftOnly"]=true;
      json draft;
      auto comparison=search(s,comparison_settings,0,necessity,&draft);
      result["twoIndexSearch"]={{"stage",draft.at("stage")},{"constraintErrors",constraint_errors(comparison.at("report"))},
        {"acceptedWitness",draft.at("redLineClear")},{"failureIsNecessityProof",false}};
      if(draft.at("redLineClear").get<bool>())
        result["twoIndexSearch"]["reviewLocalCertificates"]=aff_identification.at("necessaryMultiFingerEvidence");
      result["twoIndexCandidate"]=std::move(comparison);
    }
    return result;
  }
  const char *attempt_field=first_mode==0?"twoIndexSearch":"toolScopedSearch";
  const char *base_field=first_mode==0?"twoIndexCandidate":"toolScopedCandidate";
  auto finish_optional=[&](json plan){
    auto result=finish(std::move(plan));
    result["search"]["firstStrategy"]=strategy;
    if(first_mode==0&&!settings.value("fixedArcHandProposals",false)&&
       result.at("fingerPolicy").value("accepted",false)&&
       result.at("fingerPolicy").at("extraEpisodes").empty()&&
       !solve_expired(4.)&&has_incidental_gray_ta_failure(s,result)){
      MotionFrame frame(s);
      auto alternate=[&]{
        WorkSlice work_slice(.50);
        return search_with_proposals(s,bounded_settings,0,necessity,nullptr,nullptr,false,true);
      }();
      auto evaluate=[&]{
        const auto &report=alternate.at("report");
        auto policy=finger_policy(s,alternate,necessity);
        const auto ta=measure_touch_area_stability(s,alternate,report);
        const auto motion=review_route_motion(alternate);
        const bool clean=alternate.at("search").value("generationCompleted",false)&&
          policy.value("accepted",false)&&policy.at("extraEpisodes").empty()&&
          report.at("coverage")==1.&&constraint_errors(report)==0;
        alternate["fingerPolicy"]=std::move(policy);
        return json{{"redLineClear",clean},{"coverage",report.at("coverage")},
          {"constraintErrors",constraint_errors(report)},{"belowThresholdCount",ta.at("belowThresholdCount")},
          {"minimumStability",ta.at("minimumStability")},{"yellowRegions",motion.at("yellowRegionCount")},
          {"yellowLineClear",motion.at("yellowLineClear")}};
      };
      auto passes=[](const json &m){
        return m.at("redLineClear").get<bool>()&&m.at("yellowLineClear").get<bool>()&&m.at("belowThresholdCount")==0;
      };
      const auto before=evaluate();
      auto after=before;
      if(before.at("redLineClear").get<bool>()&&!passes(before)&&!solve_expired(2.)){
        WorkSlice work_slice(.30);
        alternate=refine_trajectory(s,alternate,{{"strength","deep"},{"workScale",settings.value("workScale",1)}});
        alternate["report"]=check(s,alternate);
        after=evaluate();
      }
      const bool admitted=passes(after);
      json audit={{"admitted",admitted},{"beforeRefinement",before},{"afterRefinement",after}};
      if(alternate.contains("trajectoryRefinement"))audit["refinementStatus"]=alternate.at("trajectoryRefinement").at("status");
      if(admitted){
        alternate[attempt_field]=result.at(attempt_field);
        alternate["selection"]="fixed-arc-hand-touch-area-recovery";
        result=finish(std::move(alternate));
        result["search"]["firstStrategy"]=strategy;
      }
      result["fixedArcHandRecovery"]=audit;
    }
    return result;
  };
  base["fingerPolicy"]=finger_policy(s,base,necessity);
  json attempt={{"beamWidth",base.at("search").at("beamWidth")},{"candidates",base.at("search").at("candidates")},
    {"legalityStatus",base.at("report").at("status")},{"coverage",base.at("report").at("coverage")},
    {"dyeAcquisitionAmbiguities",base.at("report").at("timelineAudit").at("ambiguities").size()},
    {"status",base.at("fingerPolicy").at("status")},{"failureIsNecessityProof",false}};
  if(!solve_expired(2)){
    const double remaining=64.;
    if(reserve_for_mode1&&remaining>14.&&base.at("report").at("status")!="valid"){
      const double seconds=std::max(0.,remaining-std::min(11.,0.40*remaining));
      SolveBudget slice(seconds);RepairBudget repair_slice(seconds);
      if(seconds>.05)try{base=apply_ergonomic_candidates(s,base,necessity);}catch(const RepairDeadlineReached &){}
    }else base=apply_ergonomic_candidates(s,base,necessity);
    base["fingerPolicy"]=finger_policy(s,base,necessity);
  }
  timings.mark("two-index-search-and-policy");
  base["selection"]=base.at("fingerPolicy").at("extraEpisodes").empty()?"two-index-search":"source-certified-packet-completion";
  if(base.at("fingerPolicy").at("accepted")==true){base[attempt_field]=attempt;return finish_optional(std::move(base));}
  json completed;
  auto completion=[&]{std::optional<WorkSlice> slice;if(reserve_for_mode1)slice.emplace(.10);return complete_certified(base,necessity.eligible_extra_sources.empty()?6.:2.);}();
  // Completion evidence belongs to the contacts that were actually replayed.
  if(completion.at("contacts")==base.at("contacts")&&completion.contains("packetCompletion"))
    base["packetCompletion"]=completion.at("packetCompletion");
  if(completion.contains("multiFingerRepairBypass")&&completion.at("contacts")==base.at("contacts"))
    base["multiFingerRepairBypass"]=completion.at("multiFingerRepairBypass");
  if(completion.at("report").at("judgmentHits").size()>base.at("report").at("judgmentHits").size()){
    completed=std::move(completion);completed["selection"]="source-certified-packet-completion";completed[attempt_field]=attempt;
    if(completed.at("fingerPolicy").at("accepted")==true){completed[base_field]=base;return finish_optional(std::move(completed));}
  }
  timings.mark("source-certified-packet-completion");
  json permitted;
  if(!necessity.eligible_extra_sources.empty()&&!solve_expired(4)){
    auto mode1_settings=bounded_settings;
    double reserve=5.;
    mode1_settings["_repairDeadlineSeconds"]=std::chrono::duration<double>(solve_deadline.time_since_epoch()).count()-reserve;
    auto searched=[&]{WorkSlice work_slice(.40);SolveBudget slice(std::max(0.,64.-reserve));return search(s,mode1_settings,1,necessity,nullptr,&internal_repair_seconds);}();
    // Transfer only real non-overlapping downs, then replay the entire winner.
    // A completion on the discarded two-index seed is never a certificate for
    // a different multi-finger contact set.
    searched=retain_completed_inputs(std::move(searched),completed);
    permitted=complete_certified(std::move(searched),6.);
    timings.mark("certified-extra-search-and-policy");
    permitted["selection"]="certified-extra-source-search";permitted[attempt_field]=attempt;
    if(permitted.at("fingerPolicy").at("accepted")==true)return finish_optional(std::move(permitted));
  }
  // Keep a complete unadmitted proposal for diagnosis. Its geometry is replayed
  // independently; unproven fingers do not become a difficulty-training input.
  // Without a certified extra-finger scope, the all-finger diagnostic cannot
  // admit its additional inputs. Keep the wider two-index search checkpoint
  // even when coverage is incomplete, instead of repeating a narrower search.
  bool redundant=necessity.eligible_extra_sources.empty();
  auto diagnostic=(redundant||solve_expired(4))?base:search(s,bounded_settings,2,necessity,nullptr,&internal_repair_seconds);
  if(redundant)diagnostic["search"]["diagnosticReuse"]="two-index-inputs-without-certified-extras";
  diagnostic["fingerPolicy"]=finger_policy(s,diagnostic,necessity);
  timings.mark("unadmitted-diagnostic-search-and-policy");
  diagnostic["selection"]="unadmitted-diagnostic";diagnostic[attempt_field]=attempt;
  if(diagnostic.at("fingerPolicy").at("accepted")==true){
    diagnostic["selection"]="verified-witness-recovered-in-diagnostic-search";
    return finish_optional(std::move(diagnostic));
  }
  diagnostic["fingerPolicy"]["accepted"]=false;
  diagnostic["fingerPolicy"]["status"]="two-index-search-unresolved";
  // A failed search never authorizes optional fingers. Keep the complete
  // diagnostic, but select a partial fallback with supported finger scope.
  std::set<std::string> completed_inputs;
  if(!completed.is_null())for(const auto &entry:completed.value("packetCompletion",json::object()).value("audit",json::array()))
    if(entry.value("status","")=="completed")for(const auto &id:entry.value("missingSources",json::array()))completed_inputs.insert(id);
  if(!completed.is_null()){
    std::set<std::string> actual;
    for(const auto &input:completed.at("report").at("timelineAudit").at("physicalInputConsumptions"))actual.insert(input.at("source"));
    for(auto it=completed_inputs.begin();it!=completed_inputs.end();)if(!actual.count(*it))it=completed_inputs.erase(it);else ++it;
  }
  auto lost_completed_inputs=[&](const json &candidate){
    auto missing=completed_inputs;
    for(const auto &input:candidate.at("report").at("timelineAudit").at("physicalInputConsumptions"))missing.erase(input.at("source"));
    return missing.size();
  };
  const json *chosen=&base;bool chosen_scoped=false;json attempts=json::array();
  for(const json *candidate:{&base,&completed,&permitted,&diagnostic}){
    if(candidate->is_null())continue;
    bool scoped=candidate->at("fingerPolicy").at("fingerScopeSupported");
    attempts.push_back({{"selection",candidate->at("selection")},{"coverage",candidate->at("report").at("coverage")},
      {"constraintErrors",constraint_errors(candidate->at("report"))},{"fingerScopeSupported",scoped},
      {"fingerPolicy",candidate->at("fingerPolicy").at("status")},{"completedInputsLost",lost_completed_inputs(*candidate)}});
    if(!scoped||!candidate->at("fingerPolicy").at("sameHandGeometryCompliant").get<bool>())continue;
    auto errors=constraint_errors(candidate->at("report")),best_errors=constraint_errors(chosen->at("report"));
    auto lost=lost_completed_inputs(*candidate),best_lost=lost_completed_inputs(*chosen);
    if(!chosen_scoped||std::tuple{errors,lost,candidate->at("measurements").at("cost").at("total").get<double>()}<std::tuple{best_errors,best_lost,chosen->at("measurements").at("cost").at("total").get<double>()}){
      chosen=candidate;chosen_scoped=true;
    }
  }
  json result=retain_completed_inputs(*chosen,completed);result[attempt_field]=attempt;
  result["unresolvedSelection"]={{"method","supported-finger-scope-and-replay-errors-before-completed-inputs-and-work"},{"completedInputs",completed_inputs.size()},{"completedInputsLost",lost_completed_inputs(result)},{"attempts",attempts},{"bAccepted",false}};
  if(chosen!=&base)result[base_field]=base;
  if(!completed.is_null()&&chosen!=&completed)result["packetCompletionCandidate"]=completed;
  if(!permitted.is_null()&&chosen!=&permitted)result["certifiedSourceCandidate"]=permitted;
  if(chosen!=&diagnostic)result["diagnosticAlternative"]=diagnostic;
  return finish_optional(std::move(result));
}
static json measure_demands(const Source &s,const json &plan,bool detailed) {
  MotionFrame motion_frame(s);
  std::vector<const json*> cs;for(auto &c:plan.at("contacts"))cs.push_back(&c);
  std::sort(cs.begin(),cs.end(),[](auto a,auto b){return a->at("startMs").template get<double>()<b->at("startMs").template get<double>();});
  auto previous=initial_clocks();std::array<const json*,finger_count> last{};
  struct Work {double time,amount;int hand;};std::vector<Work> work_events;
  double repeat=0,moving_repeat=0,movement=0,extra=0,travel=0,reach=0,peak=0;json events=json::array();
  for(auto c:cs) {
    int f=finger(c->at("finger"));if(f<0)continue;double t=c->at("startMs");
    double r=std::pow(cost_parameter("repeatReferenceSeconds")/std::max(cost_parameter("minimumTransferSeconds"),(t-previous[f])/1000),2.),mr=0,m=0;
    if(last[f]){double end=last[f]->at("endMs");double dist=distance(path_at(*last[f],end),path_at(*c,t));
      mr=profile_moving_repeat(cost_parameter("movingRepeatWeight")*std::max(0.,r-1.)*std::max(0.,dist-cost_parameter("movingRepeatDeadzone")));
      m=dist/std::sqrt(std::max(cost_parameter("minimumTransferSeconds"),(t-end)/1000)+cost_parameter("movementTimeOffsetSeconds"));}
    r=profile_repeat(r,(t-previous[f])/1000);
    double d=0;const auto &path=c->at("path");for(std::size_t i=1;i<path.size();++i) {
      double part=distance(path[i-1].at("point").get<Point>(),path[i].at("point").get<Point>());d+=part;
      if(part>0)work_events.push_back({path[i].at("timeMs"),part,f%2});
    }
    double e=f>=2?cost_parameter("extraPressCost"):0,p=entry_reach(f,path_at(*c,t)),work=1+r+mr+m+e+p;
    repeat+=r;moving_repeat+=mr;movement+=m;extra+=e;travel+=d;reach+=p;work_events.push_back({t,work,f%2});
    if(detailed)events.push_back({{"timeMs",t},{"hand",f%2==0?"L":"R"},{"finger",owners[f]},{"press",!c->at("pressSource").is_null()},
      {"repeat",r},{"movingRepeat",mr},{"movement",m},{"extra",e},{"continuousTravel",d},{"entryReach",p},{"work",work+d}});
    previous[f]=t;last[f]=c;
  }
  std::sort(work_events.begin(),work_events.end(),[](auto &a,auto &b){return a.time<b.time;});
  std::array<std::deque<std::pair<double,double>>,2> queues;std::array<double,2> loads{};std::vector<double> pressures;
  std::size_t index=0;
  if(!work_events.empty())for(double t=work_events.front().time;t<=work_events.back().time+100;t+=100) {
    while(index<work_events.size()&&work_events[index].time<=t) {
      auto &w=work_events[index++];queues[w.hand].push_back({w.time,w.amount});loads[w.hand]+=w.amount;
    }
    for(int hand=0;hand<2;++hand)while(!queues[hand].empty()&&queues[hand].front().first<=t-2000) {loads[hand]-=queues[hand].front().second;queues[hand].pop_front();}
    double pressure=std::max(loads[0],loads[1])/2;peak=std::max(peak,pressure);if(pressure>eps)pressures.push_back(pressure);
  }
  std::sort(pressures.rbegin(),pressures.rend());std::size_t tail_count=std::max<std::size_t>(1,std::ceil(pressures.size()*.1));
  double tail=pressures.empty()?0:std::accumulate(pressures.begin(),pressures.begin()+tail_count,0.)/tail_count;
  if(!detailed)return {{"cost",{{"total",cs.size()+repeat+moving_repeat+movement+extra+travel+reach}}},{"tail2s",tail}};
  return {{"format","execution-measurements/2"},{"ergonomics",execution_ergonomics(plan)},{"cost",{{"activation",cs.size()},{"repeat",repeat},{"movingRepeat",moving_repeat},{"movement",movement},{"extra",extra},{"continuousTravel",travel},{"entryReach",reach},{"total",cs.size()+repeat+moving_repeat+movement+extra+travel+reach}}},
    {"peak2s",peak},{"tail2s",tail},{"events",events},{"sourceJudgments",s.ticks.size()},{"scoreCount",std::accumulate(s.ticks.begin(),s.ticks.end(),0.,[&](double total,const Tick &t){return total+s.objects[t.object].score;})}};
}
json demands(const Source &s,const json &plan) {return measure_demands(s,plan,true);}
json refinement_gate_measurements(const Source &s,const json &plan){
  auto out=measure_demands(s,plan,false);
  out["ergonomics"]={{"baseIndexSideExposureCoordinateSquaredSeconds",base_index_side_exposure(plan)}};
  return out;
}
json solve(const Source &s,const json &settings) {
  MotionFrame motion_frame(s);
  SolveToolScope tools(s,settings);
  auto config=judgment::definition("execution").at("search").at("workBudget");
  if(settings.contains("workBudget"))config.update(settings.at("workBudget"));
  WorkLimits limits;
  const auto scale=settings.value("workScale",1u);
  if(scale<1||scale>16)throw std::invalid_argument("workScale must be in [1,16]");
  limits.replayChecks=config.at("maximumReplayChecks").get<std::size_t>()*scale;
  limits.stageReplayChecks=config.at("maximumStageReplayChecks").get<std::size_t>()*scale;
  limits.probeChecks=config.at("maximumProbeChecks").get<std::size_t>()*scale;
  limits.checkpoints=config.at("maximumCheckpoints").get<std::size_t>()*scale;
  if(!limits.replayChecks||!limits.stageReplayChecks||!limits.probeChecks||!limits.checkpoints)throw std::invalid_argument("Work quotas must be positive");
  WorkOperation operation(limits);
  struct Progress{bool previous=work_progress;~Progress(){work_progress=previous;}} progress;
  work_progress=settings.value("diagnosticTimings",false);
  auto result=solve_impl(s,settings);
  if(settings.contains("supplement"))result["supplement"]=settings.at("supplement");
  // Some structural finalists intentionally rebuild a minimal plan. Retain
  // the independent pre-search facts even when that strips presentation data.
  if(!result.contains("affIdentification"))result["affIdentification"]=identify_aff_constraints(s,finger_necessity(s).certificates);
  result["workBudget"]={{"mode","operation-count"},{"workScale",scale},{"wallClockStops",false},
    {"replayChecks",work_usage.replayChecks},{"maximumReplayChecks",limits.replayChecks},
    {"probeChecks",work_usage.probeChecks},{"maximumProbeChecks",limits.probeChecks},
    {"checkpoints",work_usage.checkpoints},{"maximumCheckpoints",limits.checkpoints},
    {"optionalWorkExhausted",optional_work_exhausted()}};
  return result;
}

}
