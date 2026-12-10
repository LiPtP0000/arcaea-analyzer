#include "arcaea/execution/eda/pnr_proposals.hpp"
#include "arcaea/execution/eda/pnr_beam.hpp"
#include "arcaea/execution/eda/pnr_cost.hpp"
#include "arcaea/execution/eda/hand_geometry.hpp"
#include "arcaea/execution/control_roles.hpp"
#include "arcaea/execution/invocations.hpp"
#include "arcaea/execution/motion.hpp"
#include "arcaea/execution/planning_budget.hpp"
#include "arcaea/execution/robustness.hpp"
#include <algorithm>
#include <cmath>

namespace arcaea::schedule::eda::global_detail {
double auxiliary_posture(int finger,Point p){
  if(finger<2)return 0;
  const double outside=finger%2?.25-p[0]:p[0]-.75;
  const double digit_cost=finger>=6?.5:finger>=4?8.:3.;
  return digit_cost+8*std::max(0.,outside)+(finger>=6&&p[1]>=.50?3+4*(p[1]-.50):0);
}
using namespace eda::layout_detail;
double judgment_parameter(const std::string &key){return judgment::definition("judgment").at("parameters").at(key);}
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
bool moving_arc(const Source &s,const Contact &c){
  for(auto oi:c.objects){const auto &o=s.objects[oi];if(o.kind=="arc"&&(o.arc.x0!=o.arc.x1||o.arc.y0!=o.arc.y1))return true;}return false;
}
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
Point at(const Source &s,const Contact &c,double t,bool entry){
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
std::size_t incidental_wrong_hand_touches(const PnrContext &context,const Contact &c){
  const auto &s=context.timeline.source;
  bool has_arc=false,conditional_role=false;for(auto oi:c.objects)if(s.objects[oi].kind=="arc"){
    has_arc=true;conditional_role|=!arc_hand_allowed(s.objects[oi],owners[c.owner]);
  }
  if(has_arc&&!c.press&&!conditional_role)return 0;
  std::size_t count=0;
  // A colorless visit that waits in place until a later same-hand Arc may sit
  // on an intermediate opposite-hand Arc. Only check that waiting span when
  // the contact is stationary and starts from a real press.
  double check_limit=c.start+8;
  if(has_arc&&!conditional_role&&c.stationary&&c.press){
    double earliest_arc=c.end;
    for(auto oi:c.objects)if(s.objects[oi].kind=="arc")earliest_arc=std::min(earliest_arc,s.objects[oi].time);
    check_limit=std::max(check_limit,earliest_arc);
  }
  const double end_check=has_arc&&!conditional_role?std::min(c.end,check_limit):c.end;
  const auto &ordered=context.authored_arc_spans;
  const auto first=std::lower_bound(ordered.begin(),ordered.end(),c.start,
    [](const AuthoredArcSpan &span,double start){return span.latest_end<start;});
  for(auto it=first;it!=ordered.end()&&it->start<=end_check;++it){
    const auto &arc=s.objects[it->object];
    if(arc.end<c.start)continue;
    const double lo=std::max(c.start,arc.time),hi=std::min(end_check,arc.end);
    auto touches=[&](double t){return t>=lo&&t<=hi&&!schedule_hand_allowed(s,arc,owners[c.owner],t)&&s.present(arc,t)&&s.accepts(arc,at(s,c,t),t);};
    bool touched=false;
    for(double t:{lo,hi,c.start,std::min(hi,c.start+8),arc.time,arc.end})if(touches(t)){touched=true;break;}
    if(!touched&&!has_arc)for(double t=lo+15;t<hi;t+=15)if(touches(t)){touched=true;break;}
    if(touched)++count;
  }return count;
}
ClockSamples route_times(const Source &s,const Contact &c){
  ClockSamples times;
  times.push_back(c.start);
  times.push_back(c.end);
  auto add=[&](double t){if(t>c.start&&t<c.end)times.push_back(t);};
  if(c.frozen_route)add(c.frozen_through);
  if(!c.stationary){
    if(c.press)add(c.start+8);add(entry_time(s,c));
    for(double t=c.start+20;t<c.end;t+=20){schedule_checkpoint();times.push_back(t);}
    for(auto oi:c.objects){const auto &o=s.objects[oi];add(o.time);add(o.end);
      if(o.kind=="hold"&&!o.ticks.empty())add(s.ticks[o.ticks.back()].time+margin_ms());
      if(o.kind=="arc"&&!o.ticks.empty())add(s.ticks[o.ticks.front()].time+margin_ms());
    }
    for(const auto &clock:control_clocks(s,c)){add(clock.arrive);add(clock.depart);}

  }
  times.sort_unique([](double a,double b){return std::abs(a-b)<=eps;});
  return times;
}
bool inside(const std::vector<Interval> &windows,double t) {for(auto w:windows)if(t>=w[0]-eps&&t<=w[1]+eps)return true;return false;}
std::optional<double> hit(const Source &s,const Contact &c,std::size_t ti,double dx,double dy,double phase) {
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
  if(c.start>c.end||c.owner<0||c.owner>=int(finger_count))return false;
  if(c.frozen_route){
    if(c.start!=c.frozen_route->start||c.end<c.frozen_through)return false;
    const double old_end=c.frozen_route->end;
    if(old_end<=c.frozen_at&&c.end!=old_end)return false;
  }
  if(c.owner>=2&&auxiliary_far_cross(owners[c.owner][0],at(s,c,c.start))){
    // Bound tools and continuous Arc carriers can cross outer lanes; full
    // reach is still verified against same-hand geometry during replay.
    if(std::none_of(c.objects.begin(),c.objects.end(),[&](auto oi){
      const auto &o=s.objects[oi];
      return solve_tool_finger(o)==owners[c.owner]||thumb_carrier_arc(o);
    }))return false;
  }
  if(c.owner/2==3){
    const double limit=thumb_contact_height_limit();
    if(at(s,c,c.start)[1]>=limit)return false;
    const bool carrier=std::any_of(c.objects.begin(),c.objects.end(),[&](auto oi){
      const auto &o=s.objects[oi];
      return thumb_carrier_arc(o)&&std::max(c.start,o.time)<std::min(c.end,o.end);
    });
    if(!carrier){
      if(at(s,c,c.end)[1]>=limit)return false;
      if(c.frozen_route)for(const auto &k:c.frozen_route->path){
        if(k.time>c.frozen_through)break;
        if(k.point[1]>=limit)return false;
      }
      if(!c.stationary)for(double t:route_times(s,c))
        if(at(s,c,t)[1]>=limit)return false;
    }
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
bool safe_color_lift(const Source &s,const Contact &c,double time,const State *retained) {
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
std::vector<Point> seeds(const Source &s,std::size_t oi) {
  auto &o=s.objects[oi];std::vector<Point> out{o.point};
  if(o.kind=="arc")for(double ratio:{.25,.5,.75})out.push_back(s.target(o,o.time+(o.end-o.time)*ratio));
  return out;
}
std::vector<Point> press_points(const Object &o,bool native_hold_edges){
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
bool hold_activated_before(const Source &s,const State &state,std::size_t oi,double deadline,const Contact &replacement,bool include_down){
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
    auto i=*it;const auto &o=s.objects[i];if(state.covered(i))continue;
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
    if(!ok)return;
    int g=other.owner;double lo=std::max(c.start,other.start),hi=std::min(c.end,other.end);if(lo>=hi)return;
    ClockSamples times;
    times.push_back(lo);
    times.push_back(hi);
    for(const auto *v:{&c,&other})for(double t:route_times(s,*v))if(t>lo&&t<hi)times.push_back(t);
    const auto *thumb=f/2==3?&c:g/2==3?&other:nullptr;
    ClockSamples thumb_arc_bounds;
    if(thumb&&!thumb->stationary)for(auto oi:thumb->objects){
      const auto &a=s.objects[oi];
      if(!thumb_carrier_arc(a)||std::max(lo,a.time)>=std::min(hi,a.end))continue;
      const Interval span{std::max(lo,a.time),std::min(hi,a.end)};
      for(double t:span){
        thumb_arc_bounds.push_back(t);
        if(t>lo&&t<hi)times.push_back(t);
      }
    }
    const bool thumb_middle=(f/2==3&&g/2==1)||(f/2==1&&g/2==3);
    if(thumb_middle)peers([&](const Contact &v){
      if(v.owner<2)for(double t:{v.start,v.end})if(t>lo&&t<hi)times.push_back(t);
    });
    times.sort_unique(std::equal_to<double>{});
    for(std::size_t i=1;i<times.size();++i){
      const double mid=(times[i-1]+times[i])/2;
      const bool index_active=thumb_middle&&present(f%2,mid);
      bool thumb_arc=false;
      for(std::size_t a=0;a<thumb_arc_bounds.size();a+=2)
        if(thumb_arc_bounds[a]<=mid&&mid<thumb_arc_bounds[a+1]){thumb_arc=true;break;}
      for(double t:{times[i-1],times[i]})if(!same_hand_pair_geometry_compliant(owners[f],at(s,c,t),owners[g],at(s,other,t),index_active,thumb_arc)){
        ok=false;
        return;
      }
    }
  });
  if(!ok)return false;
  // Evaluate real ground downs against simultaneous same-hand controllers.
  auto ground=[&](const Contact &down){
    if(!down.press||s.objects[*down.press].kind!="tap")return;
    double t=down.start;std::optional<std::size_t> first_arc;
    bool two_arcs=false,thumb_arc=false,index_ground=false,middle_ground=false;
    auto inspect=[&](const Contact &v){if(v.start>t+eps||v.end<=t+eps)return;
      for(auto oi:v.objects)if(s.objects[oi].kind=="arc"&&s.present(s.objects[oi],t)){
        if(first_arc)two_arcs|=*first_arc!=oi;
        else first_arc=oi;
        if(v.owner/2==3)thumb_arc=true;
      }
      if(v.press&&s.objects[*v.press].kind=="tap"&&std::abs(v.start-t)<=2){index_ground|=v.owner<2;middle_ground|=v.owner/2==1;}
    };
    inspect(c);peers(inspect);
    if((down.owner/2==1&&two_arcs)||(thumb_arc&&index_ground&&middle_ground))ok=false;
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
