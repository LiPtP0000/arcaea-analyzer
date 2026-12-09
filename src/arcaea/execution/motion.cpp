#include "arcaea/execution/motion.hpp"
#include "arcaea/execution/motion_frame.hpp"
#include "arcaea/execution/robustness.hpp"
#include <algorithm>
#include <cmath>
#include <map>
#include <limits>

namespace arcaea::schedule {
namespace {
thread_local const rates::View *motion_view=nullptr;
thread_local const judgment::Source *motion_source=nullptr;
thread_local bool projected_motion=false;
struct ProjectedMotion {bool previous=projected_motion;ProjectedMotion(){projected_motion=true;}~ProjectedMotion(){projected_motion=previous;}};
bool needs_projection(){return !projected_motion&&motion_view&&!motion_view->keys.empty();}
json projected_plan(const json &raw){json out={{"contacts",raw.at("contacts")}};for(auto &c:out["contacts"])c["path"]=screen_motion_path(c.at("path"));return out;}
struct RouteMeasurements {
  double energy=0.,peak=0.;
  std::size_t untimed=0;
  void add(const judgment::Point &a,const judgment::Point &b,double ms){
    const double d=compat::hypot(b[0]-a[0],b[1]-a[1]);
    if(ms<=0){if(d>1e-7)++untimed;return;}
    energy+=d*d*1000/ms;
    peak=std::max(peak,d*1000/ms);
  }
  json serialize() const {
    return {{"motionDemand",untimed?json(nullptr):json(energy)},{"peakSpeed",untimed?json(nullptr):json(peak)},
      {"untimedDisplacements",untimed},{"freeTransfersAreLowerBounds",true},{"motionProjection",motion_projection_description()}};
  }
};
}
MotionFrame::MotionFrame(const judgment::Source &s):previous_(motion_view),previous_source_(motion_source),previous_projected_(projected_motion){
  if(motion_source!=&s){view_=rates::view(s.input());motion_view=&view_;motion_source=&s;}
  projected_motion=false;
}
MotionFrame::~MotionFrame(){motion_view=previous_;motion_source=previous_source_;projected_motion=previous_projected_;}
judgment::Point screen_motion_point(judgment::Point p,double t){return motion_view&&!projected_motion?rates::project(*motion_view,p,t):p;}
json screen_motion_path(const json &path){
  if(!needs_projection()||path.empty())return path;
  for(std::size_t i=1;i<path.size();++i)if(path[i].at("timeMs").get<double>()<=path[i-1].at("timeMs").get<double>()){
    auto out=path;for(auto &k:out)k["point"]=screen_motion_point(k.at("point"),k.at("timeMs"));return out;
  }
  std::vector<geometry::Knot> raw;for(const auto &k:path)raw.push_back({k.at("timeMs"),k.at("point")});
  auto projected=rates::project_path(*motion_view,raw);json out=json::array();for(const auto &k:projected)out.push_back({{"timeMs",k.time},{"point",k.point}});return out;
}
json motion_projection_description(){return {{"frame","fixed-screen-enwidencamera/1"},{"keys",motion_view?json(motion_view->keys):json::array()},{"source","normalized-aff-scenecontrol"},{"method","shared rates::project_path; endpoints at their own clocks; camera transition knots and 20ms samples"}};}
double screen_speed_excess(judgment::Point a,double t0,judgment::Point b,double t1,double trigger,bool free_transfer){
  if(!needs_projection()||t1<=t0)return speed_excess_energy(compat::hypot(b[0]-a[0],b[1]-a[1]),t1-t0,trigger);
  if(free_transfer){auto p=screen_motion_point(a,t0),q=screen_motion_point(b,t1);return speed_excess_energy(compat::hypot(q[0]-p[0],q[1]-p[1]),t1-t0,trigger);}
  auto path=rates::project_path(*motion_view,std::vector<geometry::Knot>{{t0,a},{t1,b}});double result=0;
  for(std::size_t i=1;i<path.size();++i){const auto &p=path[i-1],&q=path[i];result+=speed_excess_energy(compat::hypot(q.point[0]-p.point[0],q.point[1]-p.point[1]),q.time-p.time,trigger);}return result;
}
namespace {
struct Motion {
  double length=0,moving=0,stationary=0,energy=0,peak=0;
  std::size_t segments=0,untimed=0,invalid=0;
  void add(const Motion &m){length+=m.length;moving+=m.moving;stationary+=m.stationary;energy+=m.energy;peak=std::max(peak,m.peak);segments+=m.segments;untimed+=m.untimed;invalid+=m.invalid;}
  json serialize() const {
    bool measured=untimed==0&&invalid==0&&std::isfinite(length)&&std::isfinite(moving)&&std::isfinite(stationary)&&std::isfinite(moving+stationary)&&std::isfinite(energy)&&std::isfinite(peak);
    return {{"lengthCoordinates",std::isfinite(length)?json(length):json(nullptr)},
      {"movingSeconds",moving},{"stationarySeconds",stationary},{"contactSeconds",moving+stationary},
      {"energyCoordinateSquaredPerSecond",measured?json(energy):json(nullptr)},
      {"peakSpeedCoordinatesPerSecond",measured?json(peak):json(nullptr)},
      {"rmsMovingSpeedCoordinatesPerSecond",measured?json(moving>0?std::sqrt(energy/moving):0.):json(nullptr)},
      {"segments",segments},{"untimedNonzeroSegments",untimed},{"invalidPathConditions",invalid},{"measurementComplete",measured}};
  }
};
}
json measure_contact_motion(const json &plan){
  if(needs_projection()){auto screen=projected_plan(plan);ProjectedMotion guard;return measure_contact_motion(screen);}
  Motion all,indices,extras;std::map<std::string,Motion> fingers;
  for(const auto &c:plan.at("contacts")){
    Motion m;const auto &path=c.at("path");double start=c.at("startMs"),end=c.at("endMs");
    if(path.empty()||end<=start||(!path.empty()&&(std::abs(path.front().at("timeMs").get<double>()-start)>1e-7||std::abs(path.back().at("timeMs").get<double>()-end)>1e-7)))++m.invalid;
    for(std::size_t i=1;i<path.size();++i){
      ++m.segments;auto a=path[i-1].at("point").get<judgment::Point>(),b=path[i].at("point").get<judgment::Point>();
      double d=compat::hypot(b[0]-a[0],b[1]-a[1]),dt=(path[i].at("timeMs").get<double>()-path[i-1].at("timeMs").get<double>())/1000.;m.length+=d;
      if(dt<0){++m.invalid;continue;}
      if(dt==0){if(d>0)++m.untimed;continue;}
      if(d>0){m.moving+=dt;m.energy+=d*d/dt;m.peak=std::max(m.peak,d/dt);}
      else m.stationary+=dt;
    }
    std::string finger=c.at("finger");fingers[finger].add(m);all.add(m);
    if(finger=="L.index"||finger=="R.index")indices.add(m);else extras.add(m);
  }
  json by_finger=json::array();for(const auto &[name,m]:fingers){auto row=m.serialize();row["finger"]=name;by_finger.push_back(std::move(row));}
  return {{"format","execution-contact-motion/1"},{"allContacts",all.serialize()},{"baseIndices",indices.serialize()},{"extraFingers",extras.serialize()},
    {"byFinger",by_finger},{"distanceUnit","fixed-screen coordinate"},{"timeUnit","second"},
    {"formula","Length=sum d; speed=d/dt; energy=sum d*d/dt over positive actual segment times; no nominal-tail or free-transfer substitution"},
    {"rawPathMeasurementOnly",false},{"motionProjection",motion_projection_description()},{"addedToWorkObjective",false},{"physicalAbilityOrLegalityThreshold",nullptr}};
}
json measure_route_motion(const json &plan){
  if(needs_projection()){auto screen=projected_plan(plan);ProjectedMotion guard;return measure_route_motion(screen);}
  RouteMeasurements measured;
  std::map<std::string,std::vector<const json*>> fingers;
  for(const auto &c:plan.at("contacts")){
    const auto &p=c.at("path");if(p.empty()){++measured.untimed;continue;}fingers[c.at("finger")].push_back(&c);
    for(std::size_t i=1;i<p.size();++i)measured.add(p[i-1].at("point"),p[i].at("point"),p[i].at("timeMs").get<double>()-p[i-1].at("timeMs").get<double>());
  }
  for(auto &finger_entry:fingers){auto &cs=finger_entry.second;std::sort(cs.begin(),cs.end(),[](auto a,auto b){return a->at("startMs").template get<double>()<b->at("startMs").template get<double>();});
    for(std::size_t i=1;i<cs.size();++i)measured.add(cs[i-1]->at("path").back().at("point"),cs[i]->at("path").front().at("point"),cs[i]->at("startMs").template get<double>()-cs[i-1]->at("endMs").template get<double>());
  }
  return measured.serialize();
}
namespace {
using Point=judgment::Point;
constexpr double motion_eps=1e-9;
struct RouteKnot {double time;Point point;};
struct RouteSample {Point point;double travel;};
struct ContactSpan {
  const json *contact;
  double start,end,latest_end;
};
struct MotionEvent {
  std::string_view kind,finger;
  double start,end,witness_start,witness_end,window,value,threshold,ratio;
  bool free_transfer;
  std::vector<const json*> contacts;

  json serialize() const {
    json ids=json::array();
    for(const auto *id:contacts)ids.push_back(*id);
    return {{"kind",kind},{"finger",finger},{"contacts",std::move(ids)},
      {"startMs",start},{"endMs",end},{"witnessStartMs",witness_start},{"witnessEndMs",witness_end},
      {"windowMs",window},{"value",value},{"threshold",threshold},{"ratio",ratio},
      {"freeTransferLowerBound",free_transfer}};
  }
};

template<class Visit>
void intersecting_contacts(const std::vector<ContactSpan> &ordered,double begin,double end,Visit visit){
  auto first=std::lower_bound(ordered.begin(),ordered.end(),begin,
    [](const ContactSpan &span,double clock){return span.latest_end<clock;});
  for(auto it=first;it!=ordered.end()&&it->start<=end;++it){
    const double lo=std::max(begin,it->start),hi=std::min(end,it->end);
    if(hi>=lo)visit(*it->contact,hi-lo);
  }
}
double length(Point a,Point b){return compat::hypot(b[0]-a[0],b[1]-a[1]);}
void append_route(std::vector<RouteKnot> &out,double t,Point p){
  if(!out.empty()&&t==out.back().time&&length(out.back().point,p)<1e-12)return;
  out.push_back({t,p});
  while(out.size()>=3){auto c=out.back(),b=out[out.size()-2],a=out[out.size()-3];
    if(c.time<=a.time||b.time<=a.time||c.time<=b.time)break;
    double r=(b.time-a.time)/(c.time-a.time);Point q{a.point[0]+r*(c.point[0]-a.point[0]),a.point[1]+r*(c.point[1]-a.point[1])};
    if(length(q,b.point)>1e-10)break;out.erase(out.end()-2);
  }
}
}
double route_peak_speed_trigger(){
  static const double trigger=[] {
    const double radius=judgment::definition("execution").at("motionReview").at("distanceRadius");
    const double phase=judgment::definition("techniques").at("margin").at("phaseMs");
    return radius*1000/phase;
  }();
  return trigger;
}
double speed_excess_energy(double displacement,double duration_ms,double trigger){
  if(!std::isfinite(displacement)||!std::isfinite(duration_ms)||!std::isfinite(trigger)||displacement<0||duration_ms<0||trigger<=0)return std::numeric_limits<double>::infinity();
  if(duration_ms==0)return displacement==0?0:std::numeric_limits<double>::infinity();
  double speed=displacement*1000/duration_ms;if(!std::isfinite(speed))return std::numeric_limits<double>::infinity();
  double excess=std::max(0.,speed-trigger);return (excess*duration_ms/1000)*excess;
}
double measure_route_speed_excess(const json &plan){
  if(needs_projection()){auto screen=projected_plan(plan);ProjectedMotion guard;return measure_route_speed_excess(screen);}
  double total=0,trigger=route_peak_speed_trigger();std::map<std::string,std::vector<const json*>> fingers;
  auto add=[&](const judgment::Point &a,const judgment::Point &b,double ms){total+=speed_excess_energy(compat::hypot(b[0]-a[0],b[1]-a[1]),ms,trigger);};
  for(const auto &c:plan.at("contacts")){
    const auto &p=c.at("path");if(p.empty())return std::numeric_limits<double>::infinity();fingers[c.at("finger")].push_back(&c);
    for(std::size_t i=1;i<p.size();++i)add(p[i-1].at("point"),p[i].at("point"),p[i].at("timeMs").get<double>()-p[i-1].at("timeMs").get<double>());
  }
  for(auto &finger_entry:fingers){auto &cs=finger_entry.second;std::sort(cs.begin(),cs.end(),[](auto a,auto b){return a->at("startMs").template get<double>()<b->at("startMs").template get<double>();});
    for(std::size_t i=1;i<cs.size();++i)add(cs[i-1]->at("path").back().at("point"),cs[i]->at("path").front().at("point"),cs[i]->at("startMs").template get<double>()-cs[i-1]->at("endMs").template get<double>());
  }return total;
}

namespace {
struct TransitionSegment {std::string finger;double lo,hi,speed;bool authored;};
struct TransitionMotion {std::vector<TransitionSegment> segments;std::size_t invalid=0;};
TransitionMotion transition_segments(const judgment::Source &s,const json &plan){
  TransitionMotion out;std::map<std::string,std::vector<const json*>> fingers;
  auto add=[&](std::string finger,double t0,Point p0,double t1,Point p1,bool intra){
    double dt=t1-t0,d=length(p0,p1);
    if(!std::isfinite(dt)||!std::isfinite(d)||dt<0||(dt==0&&d>0)){++out.invalid;return;}
    bool authored=false;
    if(intra&&dt>0)for(auto oi:s.arc_objects){const auto &o=s.objects[oi];
      if(o.auxiliary||o.end<=o.time||t0<o.time-1e-6||t1>o.end+1e-6)continue;
      if(!s.accepts(o,p0,t0)||!s.accepts(o,p1,t1))continue;
      auto a=s.target(o,t0),b=s.target(o,t1);Point da{b[0]-a[0],b[1]-a[1]},dp{p1[0]-p0[0],p1[1]-p0[1]};
      double n=length({},da);Point mid{(p0[0]+p1[0])/2,(p0[1]+p1[1])/2};
      if(n>1e-9&&length(dp,da)<=1e-4+.05*n&&s.accepts(o,mid,(t0+t1)/2)){authored=true;break;}
    }
    auto path=screen_motion_path(json::array({json{{"timeMs",t0},{"point",p0}},json{{"timeMs",t1},{"point",p1}}}));
    for(std::size_t i=1;i<path.size();++i){double a=path[i-1].at("timeMs"),b=path[i].at("timeMs");auto p=path[i-1].at("point").get<Point>(),q=path[i].at("point").get<Point>();out.segments.push_back({finger,a,b,b>a?length(p,q)*1000/(b-a):0,authored});}
  };
  for(const auto &c:plan.at("contacts")){const auto &p=c.at("path");if(p.empty()){++out.invalid;continue;}
    double start=c.at("startMs"),end=c.at("endMs");
    if(!std::isfinite(start)||!std::isfinite(end)||end<=start||std::abs(p.front().at("timeMs").get<double>()-start)>1e-7||std::abs(p.back().at("timeMs").get<double>()-end)>1e-7)++out.invalid;
    fingers[c.at("finger")].push_back(&c);
    for(std::size_t i=1;i<p.size();++i)add(c.at("finger"),p[i-1].at("timeMs"),p[i-1].at("point"),p[i].at("timeMs"),p[i].at("point"),true);
  }
  for(auto &finger_entry:fingers){const auto &finger=finger_entry.first;auto &cs=finger_entry.second;std::stable_sort(cs.begin(),cs.end(),[](auto a,auto b){return a->at("startMs")<b->at("startMs");});
    for(std::size_t i=1;i<cs.size();++i)add(finger,cs[i-1]->at("endMs"),cs[i-1]->at("path").back().at("point"),cs[i]->at("startMs"),cs[i]->at("path").front().at("point"),false);
  }return out;
}
}
json measure_transition_motion(const judgment::Source &s,const json &plan){
  MotionFrame frame(s);
  auto m=transition_segments(s,plan);double peak=0,authored=0,excess=0;std::size_t count=0;
  for(const auto &v:m.segments)if(v.authored){++count;authored=std::max(authored,v.speed);}else{
    peak=std::max(peak,v.speed);double e=std::max(0.,v.speed-route_peak_speed_trigger());excess+=e*e*(v.hi-v.lo)/1000;
  }
  return {{"transitionPeakSpeed",m.invalid?json(nullptr):json(peak)},{"transitionSpeedExcess",m.invalid?json(nullptr):json(excess)},
    {"authoredFastFollowingPeakSpeed",authored},{"authoredFastFollowingSegments",count},{"transitionSegments",m.segments.size()-count},{"untimedDisplacements",m.invalid}};
}
json review_repair_admission(const judgment::Source &s,const json &before,const json &candidate){
  if(before.at("contacts")==candidate.at("contacts"))return {{"contactsChanged",false},{"admitted",false},{"reason","no-actual-contact-change"}};
  auto a=measure_transition_motion(s,before),b=measure_transition_motion(s,candidate);
  double limit=std::max(route_peak_speed_trigger(),a.at("transitionPeakSpeed").is_number()?a.at("transitionPeakSpeed").get<double>():0.);
  bool admitted=b.at("untimedDisplacements")==0&&b.at("transitionPeakSpeed").is_number()&&b.at("transitionPeakSpeed").get<double>()<=limit+1e-7;
  return {{"contactsChanged",true},{"admitted",admitted},{"reason",admitted?"actual-contact-change":"transition-peak-regression"},
    {"transitionPeakBefore",a.at("transitionPeakSpeed")},{"transitionPeakCandidate",b.at("transitionPeakSpeed")},{"transitionPeakLimit",limit},
    {"authoredFastFollowingExemptCount",b.at("authoredFastFollowingSegments")},{"peakBefore",a.at("transitionPeakSpeed")},{"peakCandidate",b.at("transitionPeakSpeed")},{"peakLimit",limit}};
}
json review_repair_admission(const json &before,const json &candidate){
  if(before.at("contacts")==candidate.at("contacts"))return {{"contactsChanged",false},{"admitted",false},{"reason","no-actual-contact-change"}};
  auto a=measure_route_motion(before),b=measure_route_motion(candidate);const auto &old_peak=a.at("peakSpeed"),&new_peak=b.at("peakSpeed");
  double limit=old_peak.is_null()?route_peak_speed_trigger():std::max(route_peak_speed_trigger(),old_peak.get<double>());
  bool admitted=!new_peak.is_null()&&new_peak.get<double>()<=limit+1e-7;
  return {{"contactsChanged",true},{"admitted",admitted},{"reason",admitted?"actual-contact-change":"physical-peak-regression"},{"peakBefore",old_peak},{"peakCandidate",new_peak},{"peakLimit",limit}};
}
json review_route_motion(const json &plan){
  if(needs_projection()){auto screen=projected_plan(plan);ProjectedMotion guard;return review_route_motion(screen);}
  const auto &settings=judgment::definition("execution").at("motionReview");
  const double phase=judgment::definition("techniques").at("margin").at("phaseMs");
  const double radius=settings.at("distanceRadius"),speed_limit=route_peak_speed_trigger();
  struct RouteContact {
    const json *record;
    double start,end;
    std::vector<RouteKnot> path;
  };
  RouteMeasurements raw_route;
  std::vector<RouteContact> parsed;
  parsed.reserve(plan.at("contacts").size());
  std::map<std::string,std::vector<const RouteContact*>> fingers;
  for(const auto &c:plan.at("contacts")){
    parsed.push_back({&c,c.at("startMs"),c.at("endMs"),{}});
    auto &contact=parsed.back();
    const auto &path=c.at("path");
    contact.path.reserve(path.size());
    for(const auto &k:path){
      RouteKnot knot{k.at("timeMs"),k.at("point").get<Point>()};
      if(!contact.path.empty()){
        const auto &prior=contact.path.back();
        raw_route.add(prior.point,knot.point,knot.time-prior.time);
      }
      contact.path.push_back(knot);
    }
    if(contact.path.empty())++raw_route.untimed;
    fingers[c.at("finger")].push_back(&contact);
  }
  std::map<std::string,std::vector<ContactSpan>> contact_spans;
  std::vector<MotionEvent> events;
  json windows=json::array(),regions=json::array();
  double peak=0,max_displacement_ratio=0,max_reversal_ratio=0;std::size_t invalid=0;
  std::size_t legacy_short=0,legacy_micro=0;
  const double packet=judgment::definition("techniques").at("taxonomy").at("packetMs");
  auto legacy=[&](Point a,Point b,double dt){if(length(a,b)>radius&&dt<phase){++legacy_short;if(dt<=packet)++legacy_micro;}};
  for(auto &finger_entry:fingers){const auto &finger=finger_entry.first;auto &cs=finger_entry.second;
    auto endpoints=cs;
    endpoints.erase(std::remove_if(endpoints.begin(),endpoints.end(),[](const auto *c){return c->path.empty();}),endpoints.end());
    const auto by_start=[](auto a,auto b){return a->start<b->start;};
    std::sort(endpoints.begin(),endpoints.end(),by_start);
    for(std::size_t i=1;i<endpoints.size();++i){
      const auto &a=*endpoints[i-1],&b=*endpoints[i];
      raw_route.add(a.path.back().point,b.path.front().point,b.start-a.end);
    }
    std::stable_sort(cs.begin(),cs.end(),by_start);
    auto &spans=contact_spans[finger];
    spans.reserve(cs.size());
    double latest_end=-std::numeric_limits<double>::infinity();
    for(auto contact:cs){
      const double start=contact->start,end=contact->end;
      latest_end=std::max(latest_end,end);
      spans.push_back({contact->record,start,end,latest_end});
    }
    std::size_t invalid_before=invalid;std::vector<RouteKnot> route;
    for(std::size_t ci=0;ci<cs.size();++ci){const auto &c=*cs[ci];const auto &path=c.path;if(path.empty()){++invalid;continue;}
      if(ci&&!cs[ci-1]->path.empty()){const auto &previous=*cs[ci-1];if(c.start<previous.end)++invalid;
        legacy(previous.path.back().point,path.front().point,c.start-previous.end);}
      for(std::size_t i=0;i<path.size();++i){double t=path[i].time;auto q=path[i].point;
        if(!route.empty()&&(t<route.back().time||(t==route.back().time&&length(q,route.back().point)>1e-7)))++invalid;
        if(i)legacy(path[i-1].point,q,t-path[i-1].time);
        append_route(route,t,q);
      }
    }
    if(route.size()<2||invalid>invalid_before)continue;
    auto event=[&](const char *kind,double a,double b,double value,double limit,double window=0.){
      MotionEvent row{kind,finger,a,b,a,b,window,value,limit,value/limit,false,{}};
      double covered=0;
      intersecting_contacts(spans,a,b,[&](const json &contact,double overlap){
        row.contacts.push_back(&contact.at("id"));
        covered+=overlap;
      });
      row.free_transfer=covered<b-a-motion_eps;
      events.push_back(std::move(row));
    };
    std::vector<double> cumulative(route.size());
    for(std::size_t i=1;i<route.size();++i){double dt=route[i].time-route[i-1].time,d=length(route[i-1].point,route[i].point);cumulative[i]=cumulative[i-1]+d;
      if(dt<=0){++invalid;continue;}double v=d*1000/dt;peak=std::max(peak,v);
      if(v>speed_limit+motion_eps)event("peak-speed",route[i-1].time,route[i].time,v,speed_limit);
    }
    auto sample=[&](double t,std::size_t &next){
      while(next<route.size()&&route[next].time<=t)++next;
      if(next==0)return RouteSample{route.front().point,0.};
      if(next==route.size())return RouteSample{route.back().point,cumulative.back()};
      const auto &a=route[next-1],&b=route[next];
      const double r=(t-a.time)/(b.time-a.time);
      const Point point{a.point[0]+r*(b.point[0]-a.point[0]),a.point[1]+r*(b.point[1]-a.point[1])};
      return RouteSample{point,cumulative[next-1]+length(a.point,point)};
    };
    const auto displacement_windows=settings.at("windowMs").get<std::vector<double>>();
    const auto reversal_windows=settings.at("reversalWindowMs").get<std::vector<double>>();
    auto configured_windows=displacement_windows;
    configured_windows.insert(configured_windows.end(),reversal_windows.begin(),reversal_windows.end());
    std::sort(configured_windows.begin(),configured_windows.end());
    configured_windows.erase(std::unique(configured_windows.begin(),configured_windows.end()),configured_windows.end());
    for(double configured:configured_windows){
      const bool measure_displacement=std::find(displacement_windows.begin(),displacement_windows.end(),configured)!=displacement_windows.end();
      const bool measure_reversal=std::find(reversal_windows.begin(),reversal_windows.end(),configured)!=reversal_windows.end();
      double w=std::min(configured,route.back().time-route.front().time);if(w<=0)continue;
      const double first=route.front().time,last=route.back().time-w;
      std::vector<double> cuts{first};
      cuts.reserve(route.size()*2);
      // Both lists of window breakpoints are already sorted. Merge them
      // while retaining the first of each numerically coincident pair.
      std::size_t left=0,right=0;
      while(left<route.size()||right<route.size()){
        const double a=left<route.size()?route[left].time:std::numeric_limits<double>::infinity();
        const double b=right<route.size()?route[right].time-w:std::numeric_limits<double>::infinity();
        const double t=std::min(a,b);
        if(t>=last)break;
        if(a<=b)++left;else ++right;
        if(t>first&&t-cuts.back()>=1e-9)cuts.push_back(t);
      }
      if(last-cuts.back()>=1e-9)cuts.push_back(last);
      double best_d=-1,best_r=-1,td=cuts.front(),tr=cuts.front();
      using WindowSamples=std::array<RouteSample,2>;
      std::size_t start_knot=0,end_knot=0;
      auto endpoints=[&](double t){return WindowSamples{sample(t,start_knot),sample(t+w,end_knot)};};
      auto reversal=[](const WindowSamples &ends,double d){return std::max(0.,(ends[1].travel-ends[0].travel-d)/2);};
      double dlimit=speed_limit*w/1000,rlimit=settings.at("reversalSpeedRatio").get<double>()*speed_limit*(w/1000.)/2;
      std::vector<WindowSamples> samples;
      if(measure_reversal)samples.reserve(cuts.size());
      for(double t:cuts){
        const auto ends=endpoints(t);
        if(measure_reversal)samples.push_back(ends);
        const double d=length(ends[0].point,ends[1].point),r=reversal(ends,d);
        if(d>best_d){best_d=d;td=t;}if(r>best_r){best_r=r;tr=t;}
        if(measure_displacement&&d>dlimit+motion_eps)event("window-displacement",t,t+w,d,dlimit,w);
        if(measure_reversal&&r>rlimit+motion_eps)event("acute-reversal",t,t+w,r,rlimit,w);
      }
      // On a cell excess travel is affine minus the norm of an affine
      // vector. Solve its only interior stationary point analytically.
      start_knot=end_knot=0;
      if(measure_reversal)for(std::size_t i=1;i<cuts.size();++i){double lo=cuts[i-1],hi=cuts[i],h=hi-lo;if(h<=0)continue;
        const auto &before=samples[i-1],&after=samples[i];
        const auto &a0=before[0].point,&b0=before[1].point,&a1=after[0].point,&b1=after[1].point;
        Point d{b0[0]-a0[0],b0[1]-a0[1]},v{(b1[0]-a1[0]-d[0])/h,(b1[1]-a1[1]-d[1])/h};
        double speed=compat::hypot(v[0],v[1]);if(speed<=1e-14)continue;
        double z=(d[0]*v[0]+d[1]*v[1])/speed,perp=std::max(0.,d[0]*d[0]+d[1]*d[1]-z*z);
        double k=(after[1].travel-after[0].travel-before[1].travel+before[0].travel)/h;
        double u=-z/speed;
        if(perp>1e-20){if(std::abs(k)>=speed)continue;u=(k*std::sqrt(perp/(speed*speed-k*k))-z)/speed;}
        if(u>0&&u<h){
          const double t=lo+u;
          const auto ends=endpoints(t);
          const double r=reversal(ends,length(ends[0].point,ends[1].point));
          if(r>best_r){best_r=r;tr=t;}
          if(r>rlimit+motion_eps)event("acute-reversal",t,t+w,r,rlimit,w);
        }
      }
      json measurement={{"finger",finger},{"windowMs",w},{"configuredWindowMs",configured}};
      if(measure_displacement){
        max_displacement_ratio=std::max(max_displacement_ratio,best_d/dlimit);
        measurement.update({{"maximumDisplacement",best_d},{"displacementThreshold",dlimit},{"displacementStartMs",td}});
      }
      if(measure_reversal){
        max_reversal_ratio=std::max(max_reversal_ratio,best_r/rlimit);
        measurement.update({{"maximumReversalDistance",best_r},{"reversalThreshold",rlimit},{"reversalStartMs",tr}});
      }
      windows.push_back(std::move(measurement));

    }
  }
  // Coalesce continuous supports by physical trigger/window, not by node
  // count. Interior reversal extrema and every partition endpoint contribute
  // witnesses, rather than exposing only one global maximum per finger.
  std::sort(events.begin(),events.end(),[](const auto &a,const auto &b){
    return std::tie(a.finger,a.kind,a.window,a.start)<std::tie(b.finger,b.kind,b.window,b.start);
  });
  std::vector<MotionEvent> joined;
  for(auto &event:events){
    if(!joined.empty()){
      auto &last=joined.back();
      if(last.finger==event.finger&&last.kind==event.kind&&last.window==event.window&&event.start<=last.end+motion_eps){
        last.end=std::max(last.end,event.end);
        last.free_transfer|=event.free_transfer;
        for(const auto *id:event.contacts)if(std::none_of(last.contacts.begin(),last.contacts.end(),[&](const auto *known){return *known==*id;}))last.contacts.push_back(id);
        if(event.ratio>last.ratio){
          last.value=event.value;
          last.threshold=event.threshold;
          last.ratio=event.ratio;
          last.witness_start=event.witness_start;
          last.witness_end=event.witness_end;
        }
        continue;
      }
    }
    joined.push_back(std::move(event));
  }
  // Merge trigger support before adding the one-phase editing context. The
  // regions, rather than adjacent-node counts, authorize local shape relief.
  for(const auto &[finger,contacts]:contact_spans){std::vector<std::pair<double,double>> spans;
    for(const auto &e:joined)if(e.finger==finger)spans.push_back({e.start-phase,e.end+phase});
    std::sort(spans.begin(),spans.end());std::vector<std::pair<double,double>> merged;
    for(auto span:spans){if(!merged.empty()&&span.first<=merged.back().second+motion_eps)merged.back().second=std::max(merged.back().second,span.second);else merged.push_back(span);}
    for(auto [a,b]:merged){
      json ids=json::array();
      intersecting_contacts(contacts,a,b,[&](const json &contact,double){ids.push_back(contact.at("id"));});
      regions.push_back({{"finger",finger},{"startMs",a},{"endMs",b},{"contacts",ids}});
    }
  }
  const bool clear=joined.empty()&&invalid==0;
  json event_rows=json::array();
  for(const auto &event:joined)event_rows.push_back(event.serialize());
  json examples=event_rows;
  std::sort(examples.begin(),examples.end(),[](const auto &a,const auto &b){if(std::abs(a.at("ratio").template get<double>()-b.at("ratio").template get<double>())>1e-9)return a.at("ratio")>b.at("ratio");return std::tie(a.at("finger"),a.at("startMs"))<std::tie(b.at("finger"),b.at("startMs"));});
  if(examples.size()>16)examples.erase(examples.begin()+16,examples.end());
  return {{"format","execution-motion-review/2"},{"status",clear?"yellow-clear":"yellow-triggered"},{"yellowLineClear",clear},{"yellowRegions",regions},{"yellowEvents",std::move(event_rows)},{"yellowRegionCount",regions.size()},{"windowMeasurements",windows},{"peakSpeedThreshold",speed_limit},{"peakSpeedRatio",peak/speed_limit},{"maximumDisplacementRatio",max_displacement_ratio},{"maximumReversalRatio",max_reversal_ratio},{"invalidRouteConditions",invalid},{"segmentationInvariant",!motion_view||motion_view->keys.empty()},{"motionProjection",motion_projection_description()},{"shortWideTransitions",legacy_short},{"microWideTransitions",legacy_micro},{"legacyAdjacentCountsDiagnosticOnly",true},{"phaseMs",phase},{"distanceRadius",radius},{"examples",examples},{"route",raw_route.serialize()},{"humanFeasibilityCertified",false},{"gameLegalityRule",false},{"thresholdBasis","Fixed-screen reference Source radius / phase; camera-projected paths; not calibrated human capability limits"}};
}
}
