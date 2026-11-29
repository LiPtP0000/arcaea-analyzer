#include "arcaea/execution/repair_budget.hpp"

#include "arcaea/execution/schedule.hpp"
#include "arcaea/execution/solver_profile.hpp"
#include "arcaea/execution/timeline.hpp"
#include "arcaea/execution/policy.hpp"
#include "arcaea/execution/repair.hpp"
#include "arcaea/execution/roles.hpp"
#include "arcaea/execution/placement.hpp"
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
namespace {
constexpr double eps=1e-7,rx=1.9/8.5,ry=2.5/8.5;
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
std::size_t constraint_errors(const json &report){
  return report.at("issues").size()+report.at("sourceIssues").size()+
         report.at("timelineAudit").at("ambiguities").size();
}
struct Contact {
  int owner=-1;
  double start=0,end=0;
  double entry_return=0;
  bool stationary=false;
  Point point{};
  std::vector<std::size_t> objects,ticks;
  std::optional<std::size_t> press;
};
struct Trace {Contact contact;std::shared_ptr<Trace> previous;double max_end=0;};
struct Finalized {double start,end;Point point;};
struct State {
  std::array<std::optional<Contact>,finger_count> active;
  std::shared_ptr<Trace> trace;
  std::array<double,finger_count> last_press=initial_clocks();
  std::array<double,finger_count> nominal_press=initial_clocks();
  std::array<std::optional<Finalized>,finger_count> finalized;
  double closed_work=0,physical_work=0;
  double cost=0;int unsafe_lifts=0;int unresolved=0;std::vector<std::size_t> missing;
  std::size_t prefix_errors=0;
  std::set<std::size_t> covered_press;
  std::map<std::size_t,double> started_hold_times;
};
Point at(const Source &s,const Contact &c,double t,bool entry=true) {
  if(entry&&c.press&&c.entry_return>c.start&&t<c.entry_return){
    if(t<=c.start+8)return c.point;
    auto target=at(s,c,c.entry_return,false);
    double r=std::clamp((t-c.start-8)/std::max(eps,c.entry_return-c.start-8),0.,1.);
    return {c.point[0]+r*(target[0]-c.point[0]),c.point[1]+r*(target[1]-c.point[1])};
  }
  if(c.stationary)return c.point;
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
bool inside(const std::vector<Interval> &windows,double t) {for(auto w:windows)if(t>=w[0]-eps&&t<=w[1]+eps)return true;return false;}
std::optional<double> hit(const Source &s,const Contact &c,std::size_t ti,double dx=0,double dy=0,double phase=0) {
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
bool valid(const Source &s,const Contact &c) {
  if(c.start>c.end||c.owner<0||c.owner>=int(finger_count))return false;
  if(c.press) {
    auto &o=s.objects[*c.press];if(std::abs(c.start-o.time)>judgment_parameter("bigPureMs")+eps||!s.accepts(o,at(s,c,c.start),c.start))return false;
  }
  std::optional<int> only_color;bool mixed=false;
  for(auto oi:c.objects)if(s.objects[oi].kind=="arc") {
    int color=int(s.objects[oi].arc.color);if(only_color&&*only_color!=color)mixed=true;only_color=color;
  }
  if(!mixed){for(auto ti:c.ticks)if(!hit(s,c,ti))return false;return true;}
  std::vector<std::pair<double,std::size_t>> ticks;
  for(auto ti:c.ticks){auto time=hit(s,c,ti);if(!time)return false;ticks.push_back({*time,ti});}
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
  for(auto ti:c.ticks)for(auto d:std::array<std::array<double,3>,6>{{{rx*margin_fraction(),0,0},{-rx*margin_fraction(),0,0},{0,ry*margin_fraction(),0},{0,-ry*margin_fraction(),0},{0,0,margin_ms()},{0,0,-margin_ms()}}})
    if(!hit(s,c,ti,d[0],d[1],d[2]))return false;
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
double episode_work(const Source &s,const Contact &c,const std::optional<Finalized> &before) {
  double dt=before?(c.start-before->start)/1000:1e6;
  double r=std::pow(cost_parameter("repeatReferenceSeconds")/std::max(cost_parameter("minimumTransferSeconds"),dt),2.);
  double value=1+profile_repeat(r,dt)+entry_reach(c.owner,at(s,c,c.start));
  if(c.owner>=2)value+=cost_parameter("extraPressCost");
  if(before){
    double dist=distance(before->point,at(s,c,c.start));
    value+=profile_moving_repeat(cost_parameter("movingRepeatWeight")*std::max(0.,r-1.)*std::max(0.,dist-cost_parameter("movingRepeatDeadzone")));
    value+=dist/std::sqrt(std::max(cost_parameter("minimumTransferSeconds"),(c.start-before->end)/1000)+cost_parameter("movementTimeOffsetSeconds"));
  }
  if(!c.stationary){
    std::vector<double> times{c.start,c.end};
    if(c.press&&c.start+8<c.end)times.push_back(c.start+8);
    if(c.entry_return>c.start&&c.entry_return<c.end)times.push_back(c.entry_return);
    for(double t=c.start+20;t<c.end;t+=20)times.push_back(t);
    for(auto oi:c.objects)for(double t:{s.objects[oi].time,s.objects[oi].end})if(t>c.start&&t<c.end)times.push_back(t);
    std::sort(times.begin(),times.end());times.erase(std::unique(times.begin(),times.end()),times.end());
    for(std::size_t i=1;i<times.size();++i)value+=distance(at(s,c,times[i-1]),at(s,c,times[i]));
  }
  return value;
}
using WorkKey=std::tuple<int,double,double,bool,Point,std::vector<std::size_t>,std::optional<std::size_t>,double,
                         bool,double,double,Point>;
using WorkCache=std::map<WorkKey,double>;
double cached_work(const Source &s,WorkCache &cache,const Contact &c,const std::optional<Finalized> &before){
  int limit=judgment::definition("execution").at("search").value("workCacheEntries",0);
  if(limit<=0)return episode_work(s,c,before);
  WorkKey key{c.owner,c.start,c.end,c.stationary,c.point,c.objects,c.press,c.entry_return,
              bool(before),before?before->start:0,before?before->end:0,before?before->point:Point{}};
  auto found=cache.find(key);if(found!=cache.end())return found->second;
  double value=episode_work(s,c,before);if(cache.size()>=std::size_t(limit))cache.clear();cache.emplace(std::move(key),value);return value;
}
void rank(const Source &s,WorkCache &cache,State &state) {
  state.physical_work=state.closed_work;double prior=0;
  for(int f=0;f<int(finger_count);++f)if(state.active[f]){
    const auto &c=*state.active[f];state.physical_work+=cached_work(s,cache,c,state.finalized[f]);
    if(!state.finalized[f])prior+=proposal_parameter("initialSideWeight")*std::abs(at(s,c,c.start)[0]-(f%2));
    for(auto oi:c.objects)if(s.objects[oi].kind=="arc"&&s.objects[oi].arc.color<2){
      if(int(s.objects[oi].arc.color)!=(f%2))prior+=proposal_parameter("oppositeColorWeight");
      break;
    }
    // Mirror-invariant proposal prior: long mixed-color carries are more
    // likely to retain a stale global owner. Only full replay admits a plan.
    std::set<int> colors;
    for(auto oi:c.objects)if(s.objects[oi].kind=="arc")colors.insert(int(s.objects[oi].arc.color));
    if(colors.size()>1)prior+=proposal_parameter("mixedColorCarryWeight")*(colors.size()-1)*(1+std::min(20.,(c.end-c.start)/1000.));
    prior+=proposal_parameter("fingerTieWeight")*preference_rank(f);
  }
  state.cost=state.physical_work+prior+20.*state.unsafe_lifts;
}
void append(const Source &s,WorkCache &cache,State &state,Contact c) {
  state.closed_work+=cached_work(s,cache,c,state.finalized[c.owner]);
  state.finalized[c.owner]=Finalized{c.start,c.end,at(s,c,c.end)};
  // A Hold's started flag persists after up; an expired contact must still
  // count, including with special scroll. Cache the earliest matching down.
  auto point=at(s,c,c.start);
  for(auto oi:s.hold_objects)if(s.accepts(s.objects[oi],point,c.start)){
    auto [it,inserted]=state.started_hold_times.emplace(oi,c.start);
    if(!inserted)it->second=std::min(it->second,c.start);
  }
  auto node=std::make_shared<Trace>();node->contact=std::move(c);node->previous=state.trace;
  node->max_end=node->previous?std::max(node->contact.end,node->previous->max_end):node->contact.end;state.trace=std::move(node);
}
std::vector<Contact> contacts(const State &state) {
  std::vector<Contact> out;for(auto p=state.trace;p;p=p->previous)out.push_back(p->contact);
  for(auto &c:state.active)if(c)out.push_back(*c);
  std::stable_sort(out.begin(),out.end(),[](auto &a,auto &b){return a.start!=b.start?a.start<b.start:a.owner<b.owner;});return out;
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
    if(s.objects[*selected].kind=="sky") {
      for(auto oi:s.hold_objects) {
        const auto &o=s.objects[oi];if(o.kind!="hold"||o.time>s.objects[*selected].time||!s.accepts(o,down_point,c.start))continue;
        bool started=false;
        for(auto &a:state.active)if(a&&a->start<=c.start&&s.accepts(o,at(s,*a,a->start),a->start))started=true;
        auto historical=state.started_hold_times.find(oi);
        if(historical!=state.started_hold_times.end()&&historical->second<=c.start)started=true;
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
json encoded(const Source &s,const Contact &c,std::size_t index,bool claimed_hits=true) {
  json path=json::array(),objects=json::array(),ticks=json::array();
  for(auto oi:c.objects)objects.push_back(s.objects[oi].id);
  std::vector<double> times{c.start,c.end};
  if(!c.stationary) {
    if(c.press&&c.start+8<c.end)times.push_back(c.start+8);
    if(c.entry_return>c.start&&c.entry_return<c.end)times.push_back(c.entry_return);
    for(double t=c.start+20;t<c.end;t+=20)times.push_back(t);
    for(auto oi:c.objects){auto &o=s.objects[oi];for(double t:{o.time,o.end})if(t>c.start&&t<c.end)times.push_back(t);}
  }
  std::sort(times.begin(),times.end());times.erase(std::unique(times.begin(),times.end()),times.end());
  for(auto t:times)path.push_back({{"timeMs",t},{"point",at(s,c,t)}});
  if(claimed_hits)for(auto ti:c.ticks)if(auto t=hit(s,c,ti))ticks.push_back({{"judgment",s.ticks[ti].id},{"timeMs",*t}});
  return {{"id","contact-"+std::to_string(index)},{"finger",owners[c.owner]},{"startMs",c.start},{"endMs",c.end},
    {"method",c.entry_return>c.start?"press-excursion":c.stationary?"stationary":"source-centre"},{"sources",objects},{"path",path},{"judgmentHits",ticks},
    {"pressSource",c.press?json(s.objects[*c.press].id):json(nullptr)}};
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
  repair_checkpoint();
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
      (path[i-1].at("timeMs")==path[i].at("timeMs")&&distance(path[i-1].at("point").get<Point>(),path[i].at("point").get<Point>())>eps);
    if(bad){emit("E003","Invalid or displaced zero-time path",a,b,{c.at("id")});continue;}
    ordered.push_back(&c);
    if(index_contacts)contact_by_id.emplace(c.at("id").get<std::string>(),&c);
  }
  std::sort(ordered.begin(),ordered.end(),[](auto a,auto b){return a->at("startMs").template get<double>()<b->at("startMs").template get<double>();});
  auto timeline=replay_timeline(s,ordered);
  hits=timeline.at("judgmentHits");
  for(const auto &issue:timeline.at("issues"))issues.push_back(issue);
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
      if(start<end-eps)emit("E005","Concurrent episodes reuse a physical finger",start,end,{a->at("id"),c->at("id")});
      else if(start-end<eps&&distance(path_at(*a,end,index_paths),path_at(*c,start,index_paths))>eps)emit("E003","Displaced transfer has no time",end,start,{a->at("id"),c->at("id")});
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
  for(auto &h:hits) {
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
  return {{"format","rule-report/2"},{"status",unsupported?"unsupported":issues.empty()?"valid":"unresolved"},
    {"issues",issues},{"warnings",warnings},{"sourceIssues",s.issues},{"judgmentHits",hits},
    {"coverage",s.ticks.empty()?1.:double(count)/s.ticks.size()},{"physicalContactPeak",peak},
    {"counts",{{"error",issues.size()},{"risk",fragile}}},{"judgmentSemantics",judgment::version},{"executionSemantics",version},{"timelineAudit",timeline}};
}
json search(const Source &s,const json &settings,int mode,const Necessity &necessity) {
  DiagnosticTimings timings(settings,"search",mode);
  WorkCache work_cache;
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
    return a<b; // canonical content order, independent of ID digit boundaries
  });
  std::size_t width=std::clamp(settings.value("beamWidth",judgment::definition("execution").at("search").at("beamWidth").get<int>()),1,judgment::definition("execution").at("search").at("maximumBeamWidth").get<int>());
  if(mode==1)width=std::min<std::size_t>(width,8);
  if(mode==2)width=std::min<std::size_t>(width,4);
  const auto prefix_rules=judgment::definition("execution").at("search").at("prefixReplay");
  const int prefix_limit=std::clamp(settings.value("prefixCheckpoints",prefix_rules.at("checkpoints").get<int>()),0,prefix_rules.at("maximumCheckpoints").get<int>());
  const std::size_t prefix_stride=std::max(prefix_rules.at("minimumObjects").get<std::size_t>(),
    (order.size()+std::max(1,prefix_limit)-1)/std::max(1,prefix_limit));
  std::vector<State> beam(1);std::size_t searched=0,prefix_calls=0,checkpoints=0,last_checkpoint=0;json preference_beam=json::array();
  auto finger_stats=[&](const std::vector<State> &states){json rows=json::array();for(int f:generation_order()){
    std::size_t count=0;double minimum_cost=std::numeric_limits<double>::infinity();
    for(const auto &state:states)if(state.active[f]){++count;minimum_cost=std::min(minimum_cost,state.cost);}
    rows.push_back({{"finger",owners[f]},{"activeStates",count},{"minimumCost",std::isfinite(minimum_cost)?json(minimum_cost):json(nullptr)}});
  }return rows;};
  auto prefer=[](const State &a,const State &b){
    if(a.prefix_errors!=b.prefix_errors)return a.prefix_errors<b.prefix_errors;
    return a.unresolved!=b.unresolved?a.unresolved<b.unresolved:a.cost<b.cost;
  };
  auto signature=[](const State &state){
    std::string key;
    for(int f=0;f<int(finger_count);++f){key+=std::to_string(f)+":";
      if(state.active[f]){const auto &c=*state.active[f];key+=c.stationary?"s":"m";
        for(auto oi:c.objects)key+=std::to_string(oi)+",";
        if(c.stationary||c.press)key+=json(c.point).dump();
        if(c.press)key+="p"+std::to_string(*c.press);
      }key+=";";
    }return key;
  };
  auto prune=[&](std::vector<State> next,std::size_t limit){
    std::stable_sort(next.begin(),next.end(),prefer);
    std::set<std::string> kept;std::vector<State> diverse;std::vector<bool> used(next.size());
    auto best_prefix=next.front().prefix_errors;int minimum_unresolved=next.front().unresolved;
    for(std::size_t i=0;i<next.size()&&diverse.size()<limit&&next[i].prefix_errors==best_prefix&&next[i].unresolved==minimum_unresolved;++i)
      if(kept.insert(signature(next[i])).second){used[i]=true;diverse.push_back(std::move(next[i]));}
    for(std::size_t i=0;i<next.size()&&diverse.size()<limit;++i)if(!used[i])diverse.push_back(std::move(next[i]));
    return diverse;
  };
  for(std::size_t step=0;step<order.size();++step) {
    if(solve_expired(2))break;
    auto oi=order[step];
    const auto &o=s.objects[oi];std::vector<State> next;
    for(const auto &state:beam) {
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
      bool possible=false,base_available=false;
      std::size_t packet=0;for(auto index:s.discrete_order)if(std::abs(s.objects[index].time-o.time)<=2)++packet;
      for(int fallback=0;fallback<2&&!possible;++fallback)for(int f:generation_order()) {
        if(f>=2&&(mode==0||(mode==1&&!necessity.eligible_extra_sources.count(oi))))continue;
        if(f>=2&&base_available&&packet<=2&&!(mode==1&&necessity.eligible_extra_sources.count(oi)))continue;
        if(discrete(o)&&std::abs(state.nominal_press[f]-o.time)<=2)continue;
        if(source_lock[oi]>=0){
          bool other_owner=false;
          for(int existing=0;existing<int(finger_count);++existing)if(existing!=f&&state.active[existing])
            for(auto previous:state.active[existing]->objects)
              if(source_lock[previous]==source_lock[oi])other_owner=true;
          if(other_owner)continue;
        }
        for(auto a:starts)for(auto placement:press_points(o)) {
          if(mode==1&&f>=2){
            std::set<int> extras{f};
            for(int owner=2;owner<int(finger_count);++owner)if(state.active[owner]&&state.active[owner]->start<=a&&state.active[owner]->end>a)extras.insert(owner);
            for(auto trace=state.trace;trace&&trace->max_end>a;trace=trace->previous)if(trace->contact.owner>=2&&trace->contact.start<=a&&trace->contact.end>a)extras.insert(trace->contact.owner);
            if(extras.size()>necessity.extra_limit.at(oi))continue;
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
              bool omit=!old.press&&valid(s,resumed)&&stable(s,resumed);
              if(!omit){
                resumed.ticks.clear();
                for(auto ti:old.ticks)if(hit(s,prefix,ti))prefix.ticks.push_back(ti);else resumed.ticks.push_back(ti);
              }
              bool lift=omit||safe_color_lift(s,old,prefix.end);
              if(lift&&!omit)for(auto previous:old.objects)if(s.objects[previous].kind=="arc"&&s.objects[previous].end>prefix.end){
                for(double delta:{-margin_ms(),0.,margin_ms()})if(!s.color_released(s.objects[previous],prefix.end+delta))lift=false;
              }
              if(resumed.ticks.empty())resumed=c;
              bool prefix_valid=omit||(prefix.end>prefix.start+(prefix.press?8.:0.)&&valid(s,prefix)&&stable(s,prefix));
              if(lift&&prefix_valid&&valid(s,resumed)&&stable(s,resumed)){
                auto excursion=state;excursion.active[f].reset();
                if(!omit)append(s,work_cache,excursion,prefix);
                if(down_safe(s,excursion,resumed)&&capacity(s,excursion,resumed,f)){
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
              if((omit||(valid(s,prefix)&&stable(s,prefix)))&&valid(s,resumed)&&stable(s,resumed)){
                auto excursion=state;excursion.active[f].reset();if(!omit)append(s,work_cache,excursion,prefix);
                if(down_safe(s,excursion,resumed)&&capacity(s,excursion,resumed,f)){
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
                if(valid(s,joined)&&capacity(s,candidate,joined,f)) {
                  candidate.active[f]=joined;rank(s,work_cache,candidate);next.push_back(std::move(candidate));possible=true;
                  if(f<2)base_available=true;++searched;continue;
                }
              }
            }
            // A sky/tap down may remain on screen and become a later Arc/Hold
            // control. Do not invent a fresh down in an approaching sky's Far
            // window. The original press and every continuous tick remain.
            if(!discrete(o)&&old.press&&old.end<=a){
              auto joined=old;joined.end=std::max(old.end,c.end);joined.objects.push_back(oi);
              joined.ticks.insert(joined.ticks.end(),c.ticks.begin(),c.ticks.end());joined.stationary=false;
              if(valid(s,joined)&&stable(s,joined)&&capacity(s,candidate,joined,f)){
                auto carried=candidate;carried.active[f]=joined;rank(s,work_cache,carried);next.push_back(std::move(carried));
                possible=true;if(f<2)base_available=true;++searched;
              }
            }
            // Merge a new down into the entry of a continuous control. One down
            // consumes one discrete object while supporting continuous ticks.
            if(discrete(o)&&!old.press) {
              auto joined=old;joined.start=a;joined.press=oi;joined.objects.push_back(oi);
              joined.stationary=true;joined.point=placement;
              if(valid(s,joined)&&reserves_connected_control(s,joined)&&stable(s,joined)&&down_safe(s,candidate,joined)&&capacity(s,candidate,joined,f)) {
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
              if(valid(s,joined)&&reserves_connected_control(s,joined)&&stable(s,joined)&&down_safe(s,candidate,joined)&&capacity(s,candidate,joined,f)) {
                auto merged=candidate;merged.active[f]=joined;rank(s,work_cache,merged);next.push_back(std::move(merged));possible=true;
                if(f<2)base_available=true;++searched;applied=true;
              }
              auto choices=seeds(s,oi);choices.push_back(at(s,old,a));
              for(auto p:choices) {
                joined.stationary=true;joined.point=p;
                if(valid(s,joined)&&reserves_connected_control(s,joined)&&stable(s,joined)&&down_safe(s,candidate,joined)&&capacity(s,candidate,joined,f)) {
                  auto merged=candidate;merged.active[f]=joined;rank(s,work_cache,merged);next.push_back(std::move(merged));possible=true;if(f<2)base_available=true;++searched;applied=true;break;
                }
              }
            }
            if(applied)continue;
            if(old.end>a) {
              double release=earliest_release(s,old);
              double gap=distance(at(s,old,release),at(s,c,a))>eps?1.:0.;
              if(release+gap<=a&&(fallback||safe_color_lift(s,old,std::min(old.end,a-gap))))old.end=std::min(old.end,a-gap);
              else if(discrete(o)&&!old.press) {
                // Jointly postpone a control entry after a press; recheck every
                // earlier tick instead of combining independent time bounds.
                auto delayed=old;delayed.start=c.end+1;
                if(valid(s,delayed)&&stable(s,delayed)&&down_safe(s,candidate,delayed)&&capacity(s,candidate,c,f)) {
                  auto inserted=candidate;append(s,work_cache,inserted,c);inserted.active[f]=delayed;
                  inserted.covered_press.insert(oi);inserted.last_press[f]=a;inserted.nominal_press[f]=o.time;
                  rank(s,work_cache,inserted);next.push_back(std::move(inserted));possible=true;if(f<2)base_available=true;++searched;
                }
                continue;
              } else continue;
            }
            if(!valid(s,old))continue;
            candidate.active[f]=old;
            if(c.start-old.end<eps&&distance(at(s,old,old.end),at(s,c,c.start))>eps)continue;
          }
          if(!valid(s,c)||!down_safe(s,candidate,c)||!capacity(s,candidate,c,f))continue;
          if(candidate.active[f]){
            // A nominal unit tail does not finish its connected color family.
            // Previously only cuts strictly inside an episode checked this,
            // allowing a later down to silently close a still-needed owner.
            if(!fallback&&!safe_color_lift(s,*candidate.active[f],candidate.active[f]->end))continue;
            append(s,work_cache,candidate,*candidate.active[f]);
          }
          candidate.active[f]=c;candidate.last_press[f]=c.start;
          if(c.press){candidate.covered_press.insert(*c.press);candidate.nominal_press[f]=s.objects[*c.press].time;}
          if(fallback)++candidate.unsafe_lifts;rank(s,work_cache,candidate);next.push_back(std::move(candidate));possible=true;if(f<2)base_available=true;++searched;
        }
      }
      if(!possible) {auto missing=state;++missing.unresolved;missing.missing.push_back(oi);missing.cost+=proposal_parameter("unresolvedPenalty");next.push_back(std::move(missing));}
    }
    if(next.empty()){for(auto &v:beam){++v.unresolved;v.missing.push_back(oi);}continue;}
    // Preserve different ownership/route choices before spending beam slots
    // on phase variants of the same choice. No source/hand recipe is stored.
    bool group_end=step+1==order.size()||s.objects[order[step+1]].time!=o.time;
    if(prefix_limit&&group_end&&step+1-last_checkpoint>=prefix_stride&&checkpoints<std::size_t(prefix_limit)){
      next=prune(std::move(next),width*prefix_rules.at("candidateMultiplier").get<std::size_t>());
      const double horizon=o.time-judgment_parameter("earlyLostMs")-margin_ms();
      for(auto &state:next){
        json records=json::array();for(const auto &c:contacts(state))records.push_back(encoded(s,c,records.size(),false));
        std::vector<const json*> actual;for(const auto &c:records)actual.push_back(&c);
        auto replay=replay_timeline(s,actual,horizon);state.prefix_errors=replay.at("ambiguities").size();
        for(const auto &issue:replay.at("issues"))if(issue.at("rule")!="J007")++state.prefix_errors;
        ++prefix_calls;
      }
      ++checkpoints;last_checkpoint=step+1;
    }
    json preference_step;
    if(settings.value("diagnosticFingerPreference",false))preference_step={{"source",s.objects[oi].id},{"before",finger_stats(next)}};
    beam=prune(std::move(next),width);
    if(settings.value("diagnosticFingerPreference",false)){preference_step["after"]=finger_stats(beam);preference_beam.push_back(std::move(preference_step));}
  }
  timings.mark("beam-generation");
  struct Candidate {json plan;std::size_t errors;double burden,tail;bool expensive=false;};
  std::vector<Candidate> finalists;
  for(auto &state:beam) {
    if(!finalists.empty()&&solve_expired(2))break;
    json cs=json::array();auto list=contacts(state);for(auto &c:list)cs.push_back(encoded(s,c,cs.size()));
    json plan={{"format","execution-plan/2"},{"semantics",version},{"judgmentSemantics",judgment::version},
      {"contacts",cs},{"search",{{"beamWidth",width},{"candidates",searched},{"proposalCost",state.cost},{"physicalWorkBeforeReduction",state.physical_work},{"unresolvedObjects",state.missing.size()},
        {"prefixReplay",{{"checkpoints",checkpoints},{"calls",prefix_calls},{"lastErrors",state.prefix_errors},{"method","bounded-chronological-ranking"},{"proofOfIrreversibility",false}}}}}};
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
    // Registered stationary shortcuts retain every source tick and the full
    // spatial/phase margin. No edge-only or first/last-tick shortcut is admitted.
    if(report.at("status")=="valid") {
      auto reduced=plan;int attempts=0;
      for(std::size_t i=0;i<list.size()&&attempts<8;++i) {
        auto c=list[i];if(c.stationary||c.press||!plan.at("contacts").at(i).at("pressSource").is_null()||c.objects.size()!=1)continue;
        auto &o=s.objects[c.objects.front()];if(o.kind!="arc")continue;++attempts;
        for(auto point:seeds(s,c.objects.front())) {
          auto shortcut=c;shortcut.stationary=true;shortcut.point=point;
          if(valid(s,shortcut)&&stable(s,shortcut)) {reduced["contacts"][i]=encoded(s,shortcut,i);break;}
        }
      }
      auto reduced_report=check(s,reduced);
      if(reduced_report.at("status")=="valid"){plan=std::move(reduced);report=std::move(reduced_report);}
    }
    auto measures=measure_demands(s,plan,false);double burden=measures.at("cost").at("total"),tail=measures.at("tail2s");
    plan["report"]=report;plan["measurements"]=std::move(measures);
    finalists.push_back({std::move(plan),constraint_errors(report),burden,tail});
  }
  timings.mark("finalist-replay-and-reduction");
  std::vector<std::size_t> repair_order(finalists.size());std::iota(repair_order.begin(),repair_order.end(),0);
  std::stable_sort(repair_order.begin(),repair_order.end(),[&](auto a,auto b){return finalists[a].errors!=finalists[b].errors?finalists[a].errors<finalists[b].errors:finalists[a].burden<finalists[b].burden;});
  int repair_limit=judgment::definition("execution").at("search").at("replayRepair").at("maximumFinalists");
  // Share one repair deadline across finalists and winner polishing. The
  // first finalist retains the full repair allowance; later work uses leftovers.
  auto clock_seconds=[](){return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();};
  const double repair_max_seconds=judgment::definition("execution").at("search").at("replayRepair").value("maximumSeconds",18.);
  double repair_until=std::min(clock_seconds()+(mode==2?2.:repair_max_seconds),settings.value("_repairDeadlineSeconds",std::numeric_limits<double>::infinity()));
  int repair_attempts=0;
  if(mode==2)repair_limit=1;
  for(std::size_t i=0;i<repair_order.size()&&int(i)<repair_limit;++i){
    const auto &original=finalists[repair_order[i]];if(original.errors==0||solve_expired(2)||repair_until-clock_seconds()<=.25)break;
    RepairBudget finalist_budget(std::max(0.,std::min(mode==2?2.:i==0?repair_max_seconds:4.,repair_until-clock_seconds())));
    ++repair_attempts;
    auto fixed=repair_dye_tracks(s,original.plan,i==0);
    finalists[repair_order[i]].expensive=i==0;
    if(fixed.at("replayRepairs").empty()){
      auto &diagnostic=finalists[repair_order[i]].plan;
      diagnostic["replayRepairAudit"]=fixed.at("replayRepairAudit");
      diagnostic["reacquisitionSpreadAudit"]=fixed.at("reacquisitionSpreadAudit");
      diagnostic["protectedExcursionAudit"]=fixed.at("protectedExcursionAudit");
      diagnostic["postScoreReleaseAudit"]=fixed.at("postScoreReleaseAudit");
      diagnostic["orderedReentryAudit"]=fixed.at("orderedReentryAudit");
      diagnostic["protectedRefreshAudit"]=fixed.at("protectedRefreshAudit");
      diagnostic["idleWindowRecoveryAudit"]=fixed.at("idleWindowRecoveryAudit");
      diagnostic["idleGapFollowingAudit"]=fixed.at("idleGapFollowingAudit");
      diagnostic["exclusiveAcquisitionAudit"]=fixed.at("exclusiveAcquisitionAudit");
      for(const char *key:{"localWindowReplanAudit","continuityRepairAudit","repairBudgetExhausted"})if(fixed.contains(key))diagnostic[key]=fixed.at(key);
      continue;
    }
    double burden=fixed.at("measurements").at("cost").at("total"),tail=fixed.at("measurements").at("tail2s");
    auto errors=constraint_errors(fixed.at("report"));finalists.push_back({std::move(fixed),errors,burden,tail,i==0});
    if(errors==0)break;
  }
  timings.mark("replay-directed-repair");
  json preference_diagnostics=json::array();
  if(settings.value("diagnosticFingerPreference",false))for(const auto &c:finalists){
    json names=json::array();for(const auto &contact:c.plan.at("contacts"))names.push_back(contact.at("finger"));
    preference_diagnostics.push_back({{"fingers",names},{"errors",c.errors},{"W",c.burden},{"tail2s",c.tail},{"proposalCost",c.plan.at("search").at("proposalCost")}});
  }
  json best;std::size_t errors=std::numeric_limits<std::size_t>::max();double min_burden=std::numeric_limits<double>::infinity();
  for(auto &c:finalists)errors=std::min(errors,c.errors);
  for(auto &c:finalists)if(c.errors==errors)min_burden=std::min(min_burden,c.burden);
  double best_tail=std::numeric_limits<double>::infinity(),best_burden=std::numeric_limits<double>::infinity();
  auto auxiliary_preference=[](const json &plan){std::array<int,3> result{};std::set<std::string> used;
    for(const auto &c:plan.at("contacts"))used.insert(c.at("finger"));
    for(const auto &name:used){if(name.find("ring")!=std::string::npos)++result[0];else if(name.find("middle")!=std::string::npos)++result[1];else if(name.find("thumb")!=std::string::npos)++result[2];}return result;};
  std::array<int,3> best_preference{999,999,999};bool best_expensive=false;
  for(auto &c:finalists)if(c.errors==errors&&c.burden<=min_burden*cost_parameter("burdenBudget")+eps) {
    double tolerance=cost_parameter("nearTieFraction")*std::max(1.,best_tail);
    auto preference=auxiliary_preference(c.plan);
    bool near_work=std::abs(c.burden-best_burden)<=eps;
    bool better_work=near_work&&preference!=best_preference?preference<best_preference:c.burden<best_burden;
    if(best.is_null()||preference<best_preference||(preference==best_preference&&(c.tail<best_tail-tolerance||(std::abs(c.tail-best_tail)<=tolerance&&better_work)))) {
      best_tail=c.tail;best_burden=c.burden;best_preference=preference;best_expensive=c.expensive;best=std::move(c.plan);
    }
  }
  if(!best.is_null()&&constraint_errors(best.at("report"))>0&&!best_expensive&&!solve_expired(2)&&repair_until-clock_seconds()>.25){
    RepairBudget winner_budget(std::max(0.,std::min(mode==2?1.:4.,repair_until-clock_seconds())));auto fixed=repair_dye_tracks(s,best,true);auto n=constraint_errors(fixed.at("report"));
    if(n<errors||(n==errors&&fixed.at("measurements").at("cost").at("total").get<double>()<best_burden)){
      best=std::move(fixed);errors=n;
    }else for(const char *key:{"localWindowReplanAudit","continuityRepairAudit","repairBudgetExhausted"})if(fixed.contains(key))best[key]=fixed.at(key);
    best["search"]["winnerExpensiveRepair"]=true;
  }
  if(!best.is_null())best["search"]["objective"]={{"method","tail-pressure-with-burden-budget"},{"minimumCandidateBurden",min_burden},{"burdenBudget",cost_parameter("burdenBudget")},{"tailWindowMs",2000},{"tailFraction",.1},{"constraintErrors",errors},{"globalOptimalityClaim",false}};
  if(!best.is_null())best["search"]["repairFinalistsAttempted"]=repair_attempts;
  if(!preference_diagnostics.empty())best["search"]["fingerPreferenceDiagnostics"]=std::move(preference_diagnostics);
  if(!preference_beam.empty())best["search"]["fingerPreferenceBeam"]=std::move(preference_beam);
  if(best.is_null())best={{"format","execution-plan/2"},{"semantics",version},{"contacts",json::array()}};
  best["dataPolicy"]={{"humanAnnotations",false},{"officialConstants",false},{"difficultyHeads",false}};
  best["learnedParameters"]=0;best["jointEntryExitScheduleSolved"]=best.contains("report")&&best.at("report").at("status")=="valid";
  best["measurements"]=demands(s,best);if(!solve_expired(2))best=optimize_input_positions(s,best);timings.mark("selection-placement-and-roles");return best;
}
json solve(const Source &s,const json &settings) {
  SolveBudget whole_budget(std::clamp(settings.value("maximumSeconds",28.),.1,28.));
  DiagnosticTimings timings(settings,"solve");
  auto necessity=finger_necessity(s);timings.mark("source-necessity");
  // Certified and diagnostic searches share the remaining wall-clock repair
  // allowance; their beam construction still produces complete diagnostics.
  auto bounded_settings=settings;bounded_settings["_repairDeadlineSeconds"]=std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count()+std::max(0.,std::chrono::duration<double>(solve_deadline-std::chrono::steady_clock::now()).count()-2.);
  auto finish=[&](json plan){
    plan=apply_ergonomic_candidates(s,plan,necessity);
    if(solve_expired(2))return plan;
    bool phases=judgment::definition("execution").at("search").value("phaseOptimization",json::object()).value("applyDuringSolve",false);
    if(phases){plan=optimize_execution_phases(s,plan);plan["fingerPolicy"]=finger_policy(s,plan,necessity);timings.mark("coupled-phase-portfolio");}
    else if(judgment::definition("execution").at("search").value("entryOptimization",json::object()).value("applyDuringSolve",false)){
      plan=optimize_deferred_entry(s,plan);plan["fingerPolicy"]=finger_policy(s,plan,necessity);timings.mark("deferred-entry-role-phase");
    }
    if(!phases&&plan.value("entryOptimization",json::object()).value("appliedSplits",0)==0&&judgment::definition("execution").at("search").value("handoffOptimization",json::object()).value("applyDuringSolve",false)){
      plan=optimize_role_handoff(s,plan);plan["fingerPolicy"]=finger_policy(s,plan,necessity);timings.mark("verified-handoff-selection");
    }
    return plan;
  };
  bool has_necessary_extra=false;
  for(const auto &proof:necessity.certificates)if(proof.value("basis","necessary")!="ergonomic"){has_necessary_extra=true;break;}
  auto mode0_settings=bounded_settings;
  if(has_necessary_extra||!necessity.eligible_extra_sources.empty()){
    double now=std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
    double cap=has_necessary_extra?4.:12.;
    mode0_settings["_repairDeadlineSeconds"]=std::min(bounded_settings.at("_repairDeadlineSeconds").get<double>(),now+cap);
  }
  auto base=search(s,mode0_settings,0,necessity);base=apply_ergonomic_candidates(s,base,necessity);base["fingerPolicy"]=finger_policy(s,base,necessity);
  timings.mark("two-index-search-and-policy");
  base["selection"]=base.at("fingerPolicy").at("extraEpisodes").empty()?"two-index-search":"source-certified-packet-completion";
  json attempt={{"beamWidth",base.at("search").at("beamWidth")},{"candidates",base.at("search").at("candidates")},
    {"legalityStatus",base.at("report").at("status")},{"coverage",base.at("report").at("coverage")},
    {"dyeAcquisitionAmbiguities",base.at("report").at("timelineAudit").at("ambiguities").size()},
    {"status",base.at("fingerPolicy").at("status")},{"failureIsNecessityProof",false}};
  if(base.at("fingerPolicy").at("accepted")==true){base["twoIndexSearch"]=attempt;return finish(std::move(base));}
  json completed;
  auto completion=complete_necessary_packets(s,base,necessity);
  if(completion.contains("packetCompletion"))base["packetCompletion"]=completion.at("packetCompletion");
  if(completion.at("report").at("judgmentHits").size()>base.at("report").at("judgmentHits").size()){
    completed=std::move(completion);completed["selection"]="source-certified-packet-completion";completed["twoIndexSearch"]=attempt;
    if(completed.at("fingerPolicy").at("accepted")==true){completed["twoIndexCandidate"]=base;return finish(std::move(completed));}
  }
  timings.mark("source-certified-packet-completion");
  json permitted;
  if(!necessity.eligible_extra_sources.empty()&&!solve_expired(4)){
    permitted=search(s,bounded_settings,1,necessity);permitted["fingerPolicy"]=finger_policy(s,permitted,necessity);
    timings.mark("certified-extra-search-and-policy");
    permitted["selection"]="certified-extra-source-search";permitted["twoIndexSearch"]=attempt;
    if(permitted.at("fingerPolicy").at("accepted")==true)return finish(std::move(permitted));
  }
  // Keep a complete unadmitted proposal for diagnosis. Its geometry is replayed
  // independently; unproven fingers do not become a difficulty-training input.
  bool redundant=base.at("report").at("coverage").get<double>()==1.&&necessity.eligible_extra_sources.empty();
  auto diagnostic=(redundant||solve_expired(4))?base:search(s,bounded_settings,2,necessity);
  if(redundant)diagnostic["search"]["diagnosticReuse"]="complete-two-index-inputs-without-certified-extras";
  diagnostic["fingerPolicy"]=finger_policy(s,diagnostic,necessity);
  timings.mark("unadmitted-diagnostic-search-and-policy");
  diagnostic["selection"]="unadmitted-diagnostic";diagnostic["twoIndexSearch"]=attempt;
  if(diagnostic.at("fingerPolicy").at("accepted")==true){
    diagnostic["selection"]="verified-witness-recovered-in-diagnostic-search";
    return finish(std::move(diagnostic));
  }
  diagnostic["fingerPolicy"]["accepted"]=false;
  diagnostic["fingerPolicy"]["status"]="two-index-search-unresolved";
  // A Source-proved six-down family is outside the five-contact profile.
  // Preserve all its physical inputs as an explicitly unsupported diagnostic,
  // with E004 and unaccepted policy intact, rather than returning only two.
  json unsupported;
  for(const json *candidate:{&permitted,&diagnostic})if(!candidate->is_null()){
    if(solve_expired(2))break;
    auto retained=preserve_unsupported_six_packet_inputs(s,*candidate,necessity);
    if(!retained.contains("sourceDemandRetention"))continue;
    if(unsupported.is_null()||retained.at("sourceDemandRetention").at("actualDiscreteInputs").get<std::size_t>()>
       unsupported.at("sourceDemandRetention").at("actualDiscreteInputs").get<std::size_t>())unsupported=std::move(retained);
  }
  if(!unsupported.is_null()&&unsupported.at("sourceDemandRetention").at("allPhysicalInputsRetained").get<bool>()){
    unsupported["selection"]="unsupported-source-demand-preserved";unsupported["twoIndexSearch"]=attempt;
    unsupported["twoIndexCandidate"]=base;unsupported["diagnosticAlternative"]=diagnostic;
    if(!completed.is_null())unsupported["packetCompletionCandidate"]=completed;
    if(!permitted.is_null())unsupported["certifiedSourceCandidate"]=permitted;
    unsupported["unresolvedSelection"]={{"method","complete physical inputs for a Source-proved unsupported family; not an accepted execution"},
      {"accepted",false},{"scopeExpanded",false},{"bAccepted",false}};
    return finish(std::move(unsupported));
  }
  // A failed search never authorizes optional fingers. Keep the complete
  // diagnostic, but select a partial fallback with supported finger scope.
  const json *chosen=&base;json attempts=json::array();
  for(const json *candidate:{&base,&completed,&permitted,&diagnostic}){
    if(candidate->is_null())continue;
    bool scoped=candidate->at("fingerPolicy").at("fingerScopeSupported");
    attempts.push_back({{"selection",candidate->at("selection")},{"coverage",candidate->at("report").at("coverage")},
      {"constraintErrors",constraint_errors(candidate->at("report"))},{"fingerScopeSupported",scoped},
      {"fingerPolicy",candidate->at("fingerPolicy").at("status")}});
    if(!scoped)continue;
    auto errors=constraint_errors(candidate->at("report")),best_errors=constraint_errors(chosen->at("report"));
    if(errors<best_errors||(errors==best_errors&&candidate->at("measurements").at("cost").at("total").get<double>()<chosen->at("measurements").at("cost").at("total").get<double>()))chosen=candidate;
  }
  json result=*chosen;result["twoIndexSearch"]=attempt;
  result["unresolvedSelection"]={{"method","supported-finger-scope-before-replay-error-and-work"},{"attempts",attempts},{"bAccepted",false}};
  if(chosen!=&base)result["twoIndexCandidate"]=base;
  if(!completed.is_null()&&chosen!=&completed)result["packetCompletionCandidate"]=completed;
  if(!permitted.is_null()&&chosen!=&permitted)result["certifiedSourceCandidate"]=permitted;
  if(chosen!=&diagnostic)result["diagnosticAlternative"]=diagnostic;
  if(!unsupported.is_null())result["unsupportedDemandCandidate"]=std::move(unsupported);
  return finish(std::move(result));
}
static json measure_demands(const Source &s,const json &plan,bool detailed) {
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
}
