#include "arcaea/execution/motion_frame.hpp"
#include "arcaea/execution/robustness.hpp"
#include <cmath>
#include <map>
#include <limits>
#include <stdexcept>
namespace arcaea::schedule {
namespace {
using Point=judgment::Point;
Point interpolate(const json &c,double t){
  const auto &p=c.at("path");auto b=std::upper_bound(p.begin(),p.end(),t,[](double u,const json &k){return u<k.at("timeMs").get<double>();});
  if(b==p.begin())return b->at("point").get<Point>();if(b==p.end())return p.back().at("point").get<Point>();
  auto a=std::prev(b);double f=(t-a->at("timeMs").get<double>())/(b->at("timeMs").get<double>()-a->at("timeMs").get<double>());
  auto x=a->at("point").get<Point>(),y=b->at("point").get<Point>();return {x[0]+f*(y[0]-x[0]),x[1]+f*(y[1]-x[1])};
}
bool differs(Point a,Point b){return std::abs(a[0]-b[0])>1e-12||std::abs(a[1]-b[1])>1e-12;}
// Area in [0,x] x [0,y] of the unit disk, extended with odd symmetry.
long double disk_quadrant(long double x,long double y){
  const bool negative=(x<0)!=(y<0);x=std::min(1.L,std::abs(x));y=std::min(1.L,std::abs(y));
  long double area;
  if(x*x+y*y<=1)area=x*y;
  else {
    // Rectangle below the circle crossing plus the exact triangle/sector
    // primitive above it. Long double limits cancellation at tangent edges.
    auto primitive=[](long double z){return (z*std::sqrt(std::max(0.L,1-z*z))+std::asin(z))/2;};
    long double crossing=std::sqrt(std::max(0.L,1-y*y));
    area=y*crossing+primitive(x)-primitive(crossing);
  }
  return negative?-area:area;
}
const json &ta_settings(){return judgment::definition("execution").at("motionReview").at("touchAreaStability");}
// A continuous hit records first entry into the outer hitbox, rather than
// the best control available during its judgment window. Keep that ledger
// clock intact and select a separate TA witness from the permitted interval.
std::pair<double,double> best_hit_touch_area_stability(const judgment::Source &s,const judgment::Object &o,const judgment::Tick &tick,const json &contact,double hit_time,double radius,double sufficient=1.){
  const double phase=judgment::definition("techniques").at("margin").at("phaseMs");
  const bool moving=o.kind=="arc"&&(o.arc.x0!=o.arc.x1||o.arc.y0!=o.arc.y1);
  const double contact_start=contact.at("startMs"),contact_end=contact.at("endMs");
  const bool sustained=moving&&std::min(o.end,contact_end)-std::max(o.time,contact_start)>=phase;
  auto stability=[&](double t){double value=touch_area_stability(s,o,interpolate(contact,t),t,radius);
    if(sustained)
      for(double sample:{t-phase,t+phase})if(s.present(o,sample)&&sample>=contact_start&&sample<=contact_end)value=std::min(value,touch_area_stability(s,o,interpolate(contact,sample),sample,radius));
    return value;
  };
  std::pair<double,double> best{stability(hit_time),hit_time};
  if(o.kind=="tap"||o.kind=="sky"||best.first>=sufficient)return best;
  auto evaluate=[&](double t){
    double value=stability(t);
    if(value>best.first)best={value,t};
  };
  const auto &path=contact.at("path");
  for(auto window:s.windows(tick)){
    double lo=std::max(window[0],contact_start),hi=std::min(window[1],contact_end);
    if(lo>hi)continue;
    evaluate(lo);if(best.first>=sufficient)return best;
    evaluate(hi);if(best.first>=sufficient)return best;
    auto knot=std::lower_bound(path.begin(),path.end(),lo,[](const json &k,double t){return k.at("timeMs").get<double>()<t;});
    for(;knot!=path.end()&&knot->at("timeMs").get<double>()<=hi;++knot){evaluate(knot->at("timeMs"));if(best.first>=sufficient)return best;}
    for(double t=lo+4;t<hi;t+=4){evaluate(t);if(best.first>=sufficient)return best;}
  }
  return best;
}
}
bool failed_probe_non_regression(const json &candidate,const json &baseline,json *reason){
  auto fail=[&](const char *why){if(reason)*reason=why;return false;};
  if(refinement_nominal_clean(baseline))return fail("baseline-probe-valid");
  if(candidate.at("sourceIssues")!=baseline.at("sourceIssues"))return fail("changed-source-issues");
  if(candidate.at("physicalContactPeak").get<int>()>baseline.at("physicalContactPeak").get<int>())return fail("increased-contact-peak");
  std::set<std::string> old_hits,new_hits;
  for(const auto &h:baseline.at("judgmentHits"))old_hits.insert(h.at("judgment"));
  for(const auto &h:candidate.at("judgmentHits"))new_hits.insert(h.at("judgment"));
  if(!std::includes(new_hits.begin(),new_hits.end(),old_hits.begin(),old_hits.end()))return fail("lost-probe-judgments");
  if(candidate.at("issues").size()>baseline.at("issues").size())return fail("more-probe-issues");
  if(candidate.at("timelineAudit").at("ambiguities").size()>baseline.at("timelineAudit").at("ambiguities").size())return fail("more-probe-ambiguities");
  if(reason)*reason=nullptr;
  return true;
}
bool outside_physics_contract(const json &raw_old,const json &raw_next,const std::string &finger,const json &scope,json &evidence){
  auto old=raw_old,next=raw_next;
  if(!old.is_null()&&old.contains("path"))old["path"]=screen_motion_path(old.at("path"));
  if(!next.is_null()&&next.contains("path"))next["path"]=screen_motion_path(next.at("path"));
  constexpr double eps=1e-7;
  auto distance=[](Point a,Point b){return compat::hypot(a[0]-b[0],a[1]-b[1]);};
  if(old.is_null()||next.is_null()||old.at("path").empty()||next.at("path").empty())return false;
  struct Segment{double a,b,speed;};
  std::vector<double> cuts;std::array<std::vector<Segment>,2> routes;
  int view=0;for(const auto *route:{&old,&next}){
    bool first=true;double previous_time=0;Point previous{};
    for(const auto &k:route->at("path")){double t=k.at("timeMs");auto point=k.at("point").get<Point>();cuts.push_back(t);
      if(!first&&t>previous_time)routes[view].push_back({previous_time,t,distance(previous,point)*1000/(t-previous_time)});
      previous_time=t;previous=point;first=false;
    }++view;
  }
  std::vector<std::pair<double,double>> intervals;for(const auto &r:scope)if(r.at("finger")==finger){intervals.push_back({r.at("startMs"),r.at("endMs")});cuts.push_back(r.at("startMs"));cuts.push_back(r.at("endMs"));}
  std::sort(intervals.begin(),intervals.end());std::vector<std::pair<double,double>> merged;
  for(auto span:intervals){if(!merged.empty()&&span.first<=merged.back().second)merged.back().second=std::max(merged.back().second,span.second);else merged.push_back(span);}
  std::sort(cuts.begin(),cuts.end());cuts.erase(std::unique(cuts.begin(),cuts.end()),cuts.end());double before=0,after=0,worst=0;json worst_span=nullptr;
  std::array<std::size_t,2> cursor{};std::size_t region=0;
  for(std::size_t i=1;i<cuts.size();++i){double a=cuts[i-1],b=cuts[i],mid=(a+b)/2;if(b-a<=eps)continue;
    while(region<merged.size()&&merged[region].second<mid)++region;
    if(region<merged.size()&&merged[region].first<=mid)continue;
    std::array<double,2> speed{};
    for(int v=0;v<2;++v){auto &j=cursor[v];const auto &segments=routes[v];while(j<segments.size()&&segments[j].b<=a)++j;if(j<segments.size()&&segments[j].a<=a)speed[v]=segments[j].speed;}
    if(speed[1]-speed[0]>worst){worst=speed[1]-speed[0];worst_span={{"startMs",a},{"endMs",b},{"oldSpeed",speed[0]},{"newSpeed",speed[1]},{"oldStart",interpolate(old,a)},{"oldEnd",interpolate(old,b)},{"newStart",interpolate(next,a)},{"newEnd",interpolate(next,b)}};}before+=speed[0]*speed[0]*(b-a)/1000;after+=speed[1]*speed[1]*(b-a)/1000;
  }
  evidence={{"finger",finger},{"maximumOutsideSpeedIncrease",worst},{"outsideMotionBefore",before},{"outsideMotionAfter",after},{"speedWitness",worst_span}};return worst<=eps&&after<=before+eps;
}

double disk_box_area_ratio(Point center,double radius,Point low,Point high){
  if(!(radius>0)||!std::isfinite(radius)||!std::isfinite(center[0])||!std::isfinite(center[1]))throw std::invalid_argument("Invalid touch-area disk");
  std::array<long double,2> a{},b{};
  for(int axis=0;axis<2;++axis){
    if(std::isnan(low[axis])||std::isnan(high[axis])||low[axis]>high[axis])throw std::invalid_argument("Invalid touch-area box");
    a[axis]=std::clamp((static_cast<long double>(low[axis])-center[axis])/radius,-1.L,1.L);
    b[axis]=std::clamp((static_cast<long double>(high[axis])-center[axis])/radius,-1.L,1.L);
    if(a[axis]>=b[axis])return 0;
  }
  if(a[0]==-1&&a[1]==-1&&b[0]==1&&b[1]==1)return 1;
  long double area=disk_quadrant(b[0],b[1])-disk_quadrant(a[0],b[1])-disk_quadrant(b[0],a[1])+disk_quadrant(a[0],a[1]);
  return static_cast<double>(std::clamp(area/std::acos(-1.L),0.L,1.L));
}
double touch_area_stability(const judgment::Source &s,const judgment::Object &o,Point p,double time,double radius){
  constexpr double rx=1.9/8.5,ry=2.5/8.5,sky=5.5/8.5,ground_top=(1+4.5*.4)/8.5;
  const double infinity=std::numeric_limits<double>::infinity();
  auto target=s.target(o,time);Point normalized,low{-1,-1},high{1,1};
  if(o.kind=="tap"||o.kind=="hold"){
    normalized={(p[0]-target[0])/.25,1-(ground_top-p[1])/ry};low[1]=-infinity;
  }else if(o.kind=="arc"||o.kind=="sky"){
    double hx=rx*(o.kind=="sky"?o.width:1.);
    if(!(hx>0))throw std::invalid_argument("Invalid touch-area hitbox width");
    normalized={(p[0]-target[0])/hx,(p[1]-target[1])/ry};
    if(target[1]<=sky&&target[1]+ry>=sky)high[1]=infinity;
  }else throw std::invalid_argument("Unsupported touch-area judgment kind");
  // Canonical horizontal orientation also fixes the order of area arithmetic.
  normalized[0]=std::abs(normalized[0]);
  return disk_box_area_ratio(normalized,radius,low,high);
}
json measure_touch_area_stability(const judgment::Source &s,const json &plan,const json &report){
  const auto &cfg=ta_settings();double radius=cfg.at("radiusFraction"),threshold=cfg.at("minimumStability");
  std::map<std::string,const judgment::Object*> objects;for(const auto &o:s.objects)objects[o.id]=&o;
  std::map<std::string,const judgment::Tick*> ticks;for(const auto &t:s.ticks)ticks[t.id]=&t;
  std::map<std::string,const json*> contacts;for(const auto &c:plan.at("contacts"))contacts[c.at("id")]=&c;
  double minimum=1;std::size_t below=0;json worst=nullptr;
  for(const auto &h:report.at("judgmentHits")){
    const auto &o=*objects.at(h.at("source"));const auto &c=*contacts.at(h.at("contact"));
    auto [stability,time]=best_hit_touch_area_stability(s,o,*ticks.at(h.at("judgment")),c,h.at("timeMs"),radius);if(stability<threshold)++below;
    if(worst.is_null()||stability<minimum){minimum=stability;worst=h;worst["witnessTimeMs"]=time;worst["point"]=interpolate(c,time);worst["target"]=s.target(o,time);worst["stability"]=stability;}
  }
  return {{"radiusFraction",radius},{"threshold",threshold},{"minimumStability",minimum},{"belowThresholdCount",below},{"worstWitness",worst}};
}
std::vector<json> failing_touch_area_witnesses(const judgment::Source &s,const json &plan,const json &report){
  const auto &cfg=ta_settings();double radius=cfg.at("radiusFraction"),threshold=cfg.at("minimumStability");
  std::map<std::string,const judgment::Object*> objects;for(const auto &o:s.objects)objects[o.id]=&o;
  std::map<std::string,const judgment::Tick*> ticks;for(const auto &t:s.ticks)ticks[t.id]=&t;
  std::map<std::string,const json*> contacts;for(const auto &c:plan.at("contacts"))contacts[c.at("id")]=&c;
  std::vector<json> out;
  for(const auto &h:report.at("judgmentHits")){
    auto ci=contacts.find(h.at("contact"));if(ci==contacts.end())continue;
    const auto &o=*objects.at(h.at("source"));const auto &c=*ci->second;
    auto [stability,time]=best_hit_touch_area_stability(s,o,*ticks.at(h.at("judgment")),c,h.at("timeMs"),radius,threshold);
    if(stability<threshold){auto w=h;w["witnessTimeMs"]=time;w["point"]=interpolate(c,time);w["target"]=s.target(o,time);w["stability"]=stability;out.push_back(std::move(w));}
  }
  return out;
}
bool refinement_touch_area_admitted(const judgment::Source &s,const json &before,const json &old_report,const json &candidate,const json &report,json *witness){
  return refinement_touch_area_admitted(s,before,old_report,candidate,report,witness,nullptr);
}
bool refinement_touch_area_admitted(const judgment::Source &s,const json &before,const json &old_report,const json &candidate,const json &report,json *witness,const json *added_contact){
  const auto &cfg=ta_settings();double radius=cfg.at("radiusFraction"),threshold=cfg.at("minimumStability");
  double phase=judgment::definition("techniques").at("margin").at("phaseMs");
  std::map<std::string,const judgment::Object*> objects;for(const auto &o:s.objects)objects[o.id]=&o;
  std::map<std::string,const judgment::Tick*> ticks;for(const auto &t:s.ticks)ticks[t.id]=&t;
  std::map<std::string,const json*> old_contacts,contacts;for(const auto &c:before.at("contacts"))old_contacts[c.at("id")]=&c;
  for(const auto &c:candidate.at("contacts"))contacts[c.at("id")]=&c;
  // A newly lowered index changes its entire physical episode. Compare
  // retained paths with their real predecessors and test the new path over
  // its whole down/up interval under the same hit and moving-phase checks.
  json windows;
  if(added_contact){
    if(old_contacts.count(added_contact->at("id")))return false;
    json retained={{"contacts",json::array()}};
    for(const auto &c:candidate.at("contacts"))
      if(c.at("id")!=added_contact->at("id"))retained["contacts"].push_back(c);
    windows=changed_motion_windows(before,retained);
    windows.push_back({{"contact",added_contact->at("id")},{"finger",added_contact->at("finger")},
      {"startMs",added_contact->at("startMs")},{"endMs",added_contact->at("endMs")}});
  }else windows=changed_motion_windows(before,candidate);
  std::map<std::string,std::vector<std::pair<double,double>>> by_contact;
  for(const auto &w:windows)by_contact[w.at("contact")].push_back({w.at("startMs"),w.at("endMs")});
  auto overlaps_changed=[&](const std::string &id,double a,double b){
    auto it=by_contact.find(id);if(it==by_contact.end())return false;
    for(auto [lo,hi]:it->second)if(a<=hi&&b>=lo)return true;return false;
  };
  std::map<std::string,const json*> old_hits;
  for(const auto &h:old_report.at("judgmentHits"))old_hits[h.at("judgment")]=&h;
  std::set<std::string> affected;
  for(const auto &h:report.at("judgmentHits")){
    std::string id=h.at("contact"),judgment=h.at("judgment");auto old=old_hits.find(judgment);
    if(old==old_hits.end()||old->second->at("contact")!=id){affected.insert(judgment);continue;}
    const auto &a=*old_contacts.at(id),&b=*contacts.at(id);
    if(a.at("finger")!=b.at("finger")||a.at("startMs")!=b.at("startMs")||a.at("endMs")!=b.at("endMs")){affected.insert(judgment);continue;}
    for(auto w:s.windows(*ticks.at(judgment)))if(overlaps_changed(id,w[0]-phase,w[1]+phase)){affected.insert(judgment);break;}
  }
  std::map<std::string,double> old_stability,old_witness_time;
  for(const auto &h:old_report.at("judgmentHits"))if(affected.count(h.at("judgment"))){
    auto old=best_hit_touch_area_stability(s,*objects.at(h.at("source")),*ticks.at(h.at("judgment")),*old_contacts.at(h.at("contact")),h.at("timeMs"),radius);old_stability[h.at("judgment")]=old.first;old_witness_time[h.at("judgment")]=old.second;
  }
  auto fail=[&](const json &h,double t,double value,double floor,const char *reason){if(witness){*witness=h;(*witness)["sampleTimeMs"]=t;(*witness)["stability"]=value;(*witness)["requiredStability"]=floor;(*witness)["reason"]=reason;}return false;};
  std::set<std::string> retained;
  for(const auto &h:report.at("judgmentHits")){
    std::string id=h.at("contact"),judgment=h.at("judgment");retained.insert(judgment);
    if(!affected.count(judgment))continue;
    const auto &c=*contacts.at(id);const auto &o=*objects.at(h.at("source"));
    auto [value,time]=best_hit_touch_area_stability(s,o,*ticks.at(judgment),c,h.at("timeMs"),radius);
    // A later interior witness must not hide an edited unstable physical
    // endpoint on the same moving source, including the closed up boundary.
    if(o.kind=="arc"&&(o.arc.x0!=o.arc.x1||o.arc.y0!=o.arc.y1))for(double t:{c.at("startMs").get<double>(),c.at("endMs").get<double>()})if(t>=o.time&&t<=o.end&&old_witness_time.count(judgment)&&std::abs(t-old_witness_time.at(judgment))<=phase+1e-7&&s.present(o,t)&&overlaps_changed(id,t,t)){
      double sample=touch_area_stability(s,o,interpolate(c,t),t,radius);
      if(sample<threshold)return fail(h,t,sample,threshold,"edited-arc-phase-below-TA-threshold");
    }
    if(o.kind=="arc"&&(o.arc.x0!=o.arc.x1||o.arc.y0!=o.arc.y1)&&overlaps_changed(id,time-phase,time+phase)){
      for(double t:{time-phase,time+phase})if(s.present(o,t)&&t>=c.at("startMs").get<double>()&&t<=c.at("endMs").get<double>()){
        double sample=touch_area_stability(s,o,interpolate(c,t),t,radius);
        if(overlaps_changed(id,t,t)){
          if(sample<threshold)return fail(h,t,sample,threshold,"edited-arc-phase-below-TA-threshold");
        }else{
          double previous=touch_area_stability(s,o,interpolate(*old_contacts.at(id),t),t,radius);
          if(sample+1e-14<previous)return fail(h,t,sample,previous,"unedited-arc-phase-TA-regression");
        }
      }
    }
    if(overlaps_changed(id,time,time)){
      if(value<threshold)return fail(h,time,value,threshold,"edited-hit-below-TA-threshold");
    }else if(auto old=old_stability.find(judgment);old!=old_stability.end()&&value+1e-14<old->second)return fail(h,time,value,old->second,"unedited-hit-TA-regression");

  }
  for(const auto &[id,h]:old_hits)if(!retained.count(id)){
    auto value=best_hit_touch_area_stability(s,*objects.at(h->at("source")),*ticks.at(id),*old_contacts.at(h->at("contact")),h->at("timeMs"),radius).first;
    return fail(json{{"judgment",id}},0,0,value,"lost-existing-TA-hit");
  }
  return true;
}
json changed_motion_windows(const json &baseline,const json &candidate){
  std::map<std::string,const json*> old;for(const auto &c:baseline.at("contacts"))old[c.at("id")]=&c;
  json windows=json::array();
  for(const auto &c:candidate.at("contacts")){
    auto found=old.find(c.at("id"));if(found==old.end())throw std::invalid_argument("Local robustness requires fixed topology");const auto &a=*found->second;if(a==c)continue;
    if(a.at("finger")!=c.at("finger")||a.at("startMs")!=c.at("startMs")||a.at("endMs")!=c.at("endMs")){
      // An ECO changed this physical episode. Stress the entire surviving
      // episode coherently; never create knots beyond its actual clocks.
      windows.push_back({{"contact",c.at("id")},{"finger",c.at("finger")},{"startMs",c.at("startMs")},{"endMs",c.at("endMs")}});continue;
    }
    std::vector<double> cuts;for(const auto *v:{&a,&c})for(const auto &k:v->at("path"))cuts.push_back(k.at("timeMs"));
    std::sort(cuts.begin(),cuts.end());cuts.erase(std::unique(cuts.begin(),cuts.end()),cuts.end());
    for(std::size_t i=1;i<cuts.size();++i){double lo=cuts[i-1],hi=cuts[i];if(!differs(interpolate(a,lo),interpolate(c,lo))&&!differs(interpolate(a,hi),interpolate(c,hi)))continue;
      if(!windows.empty()&&windows.back().at("contact")==c.at("id")&&windows.back().at("endMs")==lo)windows.back()["endMs"]=hi;
      else windows.push_back({{"contact",c.at("id")},{"finger",c.at("finger")},{"startMs",lo},{"endMs",hi}});
    }
  }return windows;
}
json coherent_local_perturb(json p,const json &windows,PhysicalOffset offset){
  const auto &cfg=robustness_settings();double slope=cfg.at("maximumLocalClockSlopeChange"),minimum_ramp=cfg.at("minimumLocalRampMs");
  if(!(slope>0&&slope<1&&minimum_ramp>0))throw std::invalid_argument("Invalid coherent local perturbation configuration");
  std::map<std::string,std::vector<const json*>> by_contact;for(const auto &w:windows)by_contact[w.at("contact")].push_back(&w);
  for(auto &c:p["contacts"]){
    auto found=by_contact.find(c.at("id"));if(found==by_contact.end())continue;
    struct Window{double a,b,dt,ramp;};std::vector<Window> local;
    const auto &original=c;double start=c.at("startMs"),end=c.at("endMs");std::vector<double> cuts;
    for(const auto &k:c.at("path"))cuts.push_back(k.at("timeMs"));
    for(auto w:found->second){double a=w->at("startMs"),b=w->at("endMs"),span=b-a;
      double dt=std::copysign(((a==start&&b==end)?std::abs(offset[2]):std::min(std::abs(offset[2]),span*slope/2)),offset[2]);
      double ramp=std::min(span/2,std::max(minimum_ramp,std::abs(dt)/slope));local.push_back({a,b,dt,ramp});cuts.insert(cuts.end(),{a,b,a+ramp,b-ramp});
    }
    std::sort(cuts.begin(),cuts.end());cuts.erase(std::unique(cuts.begin(),cuts.end()),cuts.end());json path=json::array();
    const auto &raw=original.at("path");std::size_t cursor=0;
    for(double t:cuts){
      while(cursor+1<raw.size()&&raw[cursor+1].at("timeMs").get<double>()<=t)++cursor;
      auto point=raw[cursor].at("point").get<Point>();
      if(t>raw[cursor].at("timeMs").get<double>()&&cursor+1<raw.size()){
        double f=(t-raw[cursor].at("timeMs").get<double>())/(raw[cursor+1].at("timeMs").get<double>()-raw[cursor].at("timeMs").get<double>());auto q=raw[cursor+1].at("point").get<Point>();point={point[0]+f*(q[0]-point[0]),point[1]+f*(q[1]-point[1])};
      }
      double shifted=t;
      for(auto w:local){if(t<w.a||t>w.b)continue;double weight=1;if(w.a>start)weight=std::min(weight,(t-w.a)/w.ramp);if(w.b<end)weight=std::min(weight,(w.b-t)/w.ramp);weight=std::clamp(weight,0.,1.);
        shifted+=w.dt*weight;point[0]+=offset[0]*weight;point[1]+=offset[1]*weight;break;
      }
      path.push_back({{"timeMs",shifted},{"point",point}});
    }
    c["path"]=std::move(path);c["startMs"]=c.at("path").front().at("timeMs");c["endMs"]=c.at("path").back().at("timeMs");
  }return p;
}
}
