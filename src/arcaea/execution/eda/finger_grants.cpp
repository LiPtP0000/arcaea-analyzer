#include "arcaea/execution/timeline.hpp"
#include "arcaea/execution/eda/techfile.hpp"
#include "arcaea/execution/eda/finger_grants.hpp"
#include "arcaea/execution/eda/hand_geometry.hpp"
#include "arcaea/execution/eda/layout_codec.hpp"
#include "arcaea/execution/solver_profile.hpp"
#include "arcaea/execution/invocations.hpp"
#include "arcaea/execution/control_roles.hpp"
#include "arcaea/execution/motion.hpp"
#include "arcaea/execution/motion_frame.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
#include <numeric>
#include <functional>
#include <optional>
namespace arcaea::schedule::eda {
namespace grant_detail {

bool discrete(const judgment::Object &o){return o.kind=="tap"||o.kind=="sky";}
static bool separate_hold_down(const judgment::Source &s,const judgment::Object &hold,const judgment::Object &other){
  const auto a=s.region(hold,hold.time),b=s.region(other,other.time);
  const double dx=std::abs(a.center[0]-b.center[0]);
  if(b.strict_ground)return dx>=a.radius_x+b.radius_x;
  return dx>a.radius_x+b.radius_x+eps||b.center[1]-b.radius_y-eps>(1+4.5*.4)/8.5;
}
// Whole-control proposals retain their hand restriction at every required tick.
// Local visits below check their own actual candidate clock instead.
bool arc_candidate_span(const judgment::Source &s,const judgment::Object &o,const std::string &finger,double begin,double end){
  for(auto ti:o.ticks){double t=s.ticks[ti].time;if(t>=begin&&t<=end&&!arc_hand_candidate_allowed(s,o,finger,t))return false;}
  return true;
}

std::array<double,4> box(const judgment::Source &s,const judgment::Object &o,double a,double b){
  // Supported easing functions are monotone on each AFF coordinate. Outside
  // nominal time (special scroll), use the entire source box conservatively.
  auto p=s.target(o,a>=o.time&&b<=o.end?a:o.time),q=s.target(o,a>=o.time&&b<=o.end?b:o.end);
  return {std::min(p[0],q[0]),std::max(p[0],q[0]),std::min(p[1],q[1]),std::max(p[1],q[1])};
}
std::optional<json> no_release_bound(const judgment::Source &s,int color,double a,double b){
  struct Row {std::size_t oi;std::vector<judgment::Interval> windows;};std::vector<Row> arcs;
  for(std::size_t oi=0;oi<s.objects.size();++oi){const auto &o=s.objects[oi];if(o.kind!="arc"&&!o.auxiliary)continue;
    auto windows=s.compute_windows(judgment::Tick{"",oi,a,b,0,{}});if(!windows.empty())arcs.push_back({oi,std::move(windows)});
  }
  const auto &g=judgment::definition("judgment").at("geometry");double scale=g.at("analyzerUnitScale"),radius=g.at("colorReleaseDistanceUnits");
  json pairs=json::array();double minimum=std::numeric_limits<double>::infinity();
  for(const auto &left:arcs){const auto &x=s.objects[left.oi];if(int(x.arc.color)!=color)continue;
    for(const auto &right:arcs){const auto &y=s.objects[right.oi];if(y.arc.color==x.arc.color)continue;
      for(auto u:left.windows)for(auto v:right.windows){double lo=std::max(u[0],v[0]),hi=std::min(u[1],v[1]);if(lo>hi)continue;
        json leaves=json::array();
        std::function<bool(double,double,int)> prove=[&](double lo,double hi,int depth){
          auto p=box(s,x,lo,hi),q=box(s,y,lo,hi);
          double dx=std::max({0.,p[0]-q[1],q[0]-p[1]}),dy=std::max({0.,p[2]-q[3],q[2]-p[3]});
          double lower=compat::hypot(dx,dy)*scale;
          if(lower>=radius+eps){
            leaves.push_back({{"sources",{x.id,y.id}},{"intervalMs",{lo,hi}},{"sourceBoxes",{p,q}},{"minimumDistanceLowerBoundUnits",lower}});
            return true;
          }
          if(depth>=5||hi-lo<=20)return false;
          double mid=lo+(hi-lo)/2;
          return mid>lo&&mid<hi&&prove(lo,mid,depth+1)&&prove(mid,hi,depth+1);
        };
        if(!prove(lo,hi,0))return {};
        for(auto &leaf:leaves){minimum=std::min(minimum,leaf.at("minimumDistanceLowerBoundUnits").get<double>());pairs.push_back(std::move(leaf));}
      }
    }
  }
  return json{{"method","monotone-coordinate-rectangle-lower-bound"},{"intervalMs",{a,b}},
    {"minimumDistanceLowerBoundUnits",std::isfinite(minimum)?json(minimum):json(nullptr)},{"pairs",pairs}};
}
// A lift at u blocks the color until u+C. A complete mandatory window
// strictly inside that cooldown makes the lift impossible. Cover ALL possible
// lift clocks, rather than sampling nominal ticks or assuming a speed limit.
std::optional<json> cooldown_cover(const judgment::Source &s,
    const std::vector<std::size_t> &members,double begin,double end){
  if(begin>=end)return {};
  const double cooldown=judgment::definition("judgment").at("dye").at("maximumCooldownMs");
  std::vector<std::pair<judgment::Interval,std::size_t>> forbidden;
  for(auto oi:members)for(auto ti:s.objects[oi].ticks){const auto &ws=s.windows(s.ticks[ti]);
    if(ws.empty())continue;
    forbidden.push_back({{ws.back()[1]-cooldown,ws.front()[0]},ti});
  }
  std::sort(forbidden.begin(),forbidden.end());double covered=begin;json witness=json::array();
  for(const auto &[interval,ti]:forbidden){
    if(interval[0]>=covered-eps)break;
    if(interval[1]<=covered)continue;
    covered=interval[1];witness.push_back({{"judgment",s.ticks[ti].id},
      {"windows",s.windows(s.ticks[ti])},{"forbiddenUpIntervalMs",interval}});
    if(covered>=end)return json{{"intervalMs",{begin,end}},{"cooldownMs",cooldown},{"windows",witness}};
  }
  return {};
}
bool protection_budget(const json &proof){
  return proof.at("kind")=="protection-budget-excursion-bound"||proof.at("kind")=="stored-protection-swap";
}
bool continuous_certificate(const json &proof){
  return proof.at("kind")=="ergonomic-sustained-overlap"||
    proof.at("kind")=="general-continuous-routing"||proof.at("kind")=="hold-only-locks"||
    proof.at("kind")=="contiguous-color-control-and-downs"||protection_budget(proof);
}
// Holds have no dye lock: overlapping nonzero tick windows can be visited in
// succession. Only singleton Source windows force simultaneous physical boxes.
// This deliberately does not promote ergonomic hold occupancy to necessity.
void forced_touch_certificates(const judgment::Source &s,Necessity &result){
  std::map<double,std::vector<std::pair<std::size_t,std::size_t>>> forced;
  for(std::size_t oi=0;oi<s.objects.size();++oi){const auto &o=s.objects[oi];
    if(o.auxiliary||(o.kind!="hold"&&o.kind!="arc"))continue;
    for(auto ti:o.ticks){const auto &ws=s.windows(s.ticks[ti]);
      if(ws.size()==1&&ws.front()[0]==ws.front()[1])forced[ws.front()[0]].push_back({oi,ti});
    }
  }
  auto acceptance=[&](std::size_t oi,double t){const auto &o=s.objects[oi];auto p=s.target(o,t);
    if(o.kind=="hold")return std::array<double,4>{p[0]-.25,p[0]+.25,-std::numeric_limits<double>::infinity(),(1+4.5*.4)/8.5};
    constexpr double rx=1.9/8.5,ry=2.5/8.5,sky=5.5/8.5;
    // Enclose Source::accepts' roundoff allowance too, including its
    // unbounded low-sky extension. A smaller box would give a false proof.
    return std::array<double,4>{p[0]-rx-eps,p[0]+rx+eps,p[1]-ry-eps,
      p[1]<=sky+eps&&p[1]+ry+eps>=sky?std::numeric_limits<double>::infinity():p[1]+ry+eps};
  };
  for(const auto &entry:forced){
    const auto &t=entry.first;const auto &rows=entry.second;
    std::vector<std::pair<std::size_t,std::size_t>> clique,best;
    // The clique cardinality is a lower bound even with completely colorless
    // dye. Export the entire incompatibility graph, not an arbitrarily chosen
    // maximum clique: symmetric ties must not select different source scopes.
    json edges=json::array();
    auto separate=[&](std::size_t i,std::size_t j){auto x=acceptance(rows[i].first,t),y=acceptance(rows[j].first,t);
      bool open_hold_edge=s.objects[rows[i].first].kind=="hold"&&s.objects[rows[j].first].kind=="hold"&&
        std::abs(s.objects[rows[i].first].point[0]-s.objects[rows[j].first].point[0])>=.5;
      return open_hold_edge||x[0]>y[1]+eps||y[0]>x[1]+eps||x[2]>y[3]+eps||y[2]>x[3]+eps;
    };
    for(std::size_t i=0;i<rows.size();++i)for(std::size_t j=0;j<i;++j)if(separate(i,j))
      edges.push_back({s.ticks[rows[j].second].id,s.ticks[rows[i].second].id});
    std::function<void(std::size_t)> search=[&](std::size_t k){
      if(clique.size()>best.size())best=clique;
      if(best.size()==5||clique.size()+rows.size()-k<=best.size())return;
      for(std::size_t i=k;i<rows.size();++i){bool disjoint=true;
        for(auto row:clique){auto j=std::size_t(std::find(rows.begin(),rows.end(),row)-rows.begin());
          if(!separate(i,j)){disjoint=false;break;}}
        if(disjoint){clique.push_back(rows[i]);search(i+1);clique.pop_back();}
        if(best.size()==5)return;
      }
    };
    if(rows.size()<3)continue;
    search(0);if(best.size()<3)continue;
    json ids=json::array(),ticks=json::array(),boxes=json::array();bool holds=true;
    for(auto [oi,ti]:rows){ids.push_back(s.objects[oi].id);ticks.push_back(s.ticks[ti].id);boxes.push_back(acceptance(oi,t));holds&=s.objects[oi].kind=="hold";
      result.eligible_extra_sources.insert(oi);result.extra_limit[oi]=std::max(result.extra_limit[oi],best.size()-2);}
    result.certificates.push_back({{"id","necessity-"+std::to_string(result.certificates.size())},
      {"kind",holds?"hold-only-locks":"general-continuous-routing"},{"basis","necessary"},
      {"scope","singleton-source-windows-touch-box-clique-bound"},{"startMs",t},{"endMs",t},
      {"minimumDistinctFingers",best.size()},{"extraBeyondTwo",best.size()-2},
      {"sources",ids},{"continuousSources",ids},{"downSources",json::array()},{"controls",json::array()},
      {"mandatoryJudgments",ticks},{"physicalTouchBoxes",boxes},{"nonShareableJudgmentPairs",edges},
      {"cliqueLowerBound",best.size()},{"protectionIndependent",true}});
  }
}
// Conservative whole-interval separation: never infer a necessity lower bound
// from this preference. Hold hitboxes are open at the lane boundary.
bool ergonomic_separate(const judgment::Source &s,const judgment::Object &a,const judgment::Object &b,double lo,double hi,int depth){
  if(a.kind=="arc"&&b.kind=="arc"&&a.arc.color!=b.arc.color)return true;
  auto x=box(s,a,lo,hi),y=box(s,b,lo,hi);
  double ax=a.kind=="hold"?.25:1.9/8.5,bx=b.kind=="hold"?.25:1.9/8.5;
  double dx=std::max(x[0]-y[1],y[0]-x[1]);
  if(dx>ax+bx+eps||(a.kind=="hold"&&b.kind=="hold"&&dx>=.5-eps))return true;
  auto vertical=[](const judgment::Object &o,const std::array<double,4> &r){
    if(o.kind=="hold")return std::array<double,2>{-1e9,(1+4.5*.4)/8.5};
    return std::array<double,2>{r[2]-2.5/8.5,r[3]<=5.5/8.5+eps&&r[3]+2.5/8.5>=5.5/8.5-eps?1e9:r[3]+2.5/8.5};
  };
  auto u=vertical(a,x),v=vertical(b,y);if(u[0]>v[1]+eps||v[0]>u[1]+eps)return true;
  if(depth==8||hi-lo<1)return false;double mid=(lo+hi)/2;
  return ergonomic_separate(s,a,b,lo,mid,depth+1)&&ergonomic_separate(s,a,b,mid,hi,depth+1);
}
// Shared controls require an inset Source witness at every deterministic sample.
bool shiki_compatible(const judgment::Source &s,const judgment::Object &a,const judgment::Object &b,double lo,double hi){
  if(!((a.kind=="hold"&&b.kind=="arc")||(b.kind=="hold"&&a.kind=="arc")||
       (a.kind=="arc"&&b.kind=="arc"&&a.arc.color==b.arc.color)))return false;
  if(lo>hi||a.time>lo+eps||b.time>lo+eps||a.end<hi-eps||b.end<hi-eps)return false;
  const double inset=1.-judgment::definition("techniques").at("margin").at("spatialRadiusFraction").get<double>();
  constexpr double rx=1.9/8.5,ry=2.5/8.5,sky=5.5/8.5,ground=(1+4.5*.4)/8.5;
  std::vector<double> times{lo,hi};for(double t=lo+10;t<hi;t+=10)times.push_back(t);
  for(const auto *o:{&a,&b})for(double t:o->target_times)if(t>lo&&t<hi)times.push_back(t);
  auto acceptance=[&](const judgment::Object &o,double t){auto p=s.target(o,t);
    if(o.kind=="hold")return std::array<double,4>{p[0]-inset*.25,p[0]+inset*.25,-std::numeric_limits<double>::infinity(),ground};
    bool low=p[1]<=sky&&p[1]+inset*ry>=sky;
    return std::array<double,4>{p[0]-inset*rx,p[0]+inset*rx,p[1]-inset*ry,low?std::numeric_limits<double>::infinity():p[1]+inset*ry};
  };
  for(double t:times){auto x=acceptance(a,t),y=acceptance(b,t);
    double xl=std::max(x[0],y[0]),xh=std::min(x[1],y[1]),yl=std::max(x[2],y[2]),yh=std::min(x[3],y[3]);
    if(xl>xh||yl>yh)return false;
    double cy=std::isfinite(yh)?(yl+yh)/2:yl;
    judgment::Point q{(xl+xh)/2,cy};if(!s.accepts(a,q,t)||!s.accepts(b,q,t))return false;
  }
  return true;
}
std::vector<std::vector<std::size_t>> shiki_cells(const judgment::Source &s,const std::vector<std::size_t> &active,double lo,double hi,Necessity &result){
  std::vector<std::vector<std::size_t>> cells;
  for(auto oi:active){bool merged=false;for(auto &cell:cells){
    if(std::all_of(cell.begin(),cell.end(),[&](auto other){return shiki_compatible(s,s.objects[oi],s.objects[other],lo,hi);})){cell.push_back(oi);merged=true;break;}
  }if(!merged)cells.push_back({oi});}
  for(const auto &cell:cells)if(cell.size()>1){json ids=json::array();for(auto oi:cell)ids.push_back(s.objects[oi].id);
    result.shiki_macro_cells.push_back({{"sources",ids},{"spanMs",{lo,hi}},{"inset",1.-judgment::definition("techniques").at("margin").at("spatialRadiusFraction").get<double>()}});}
  return cells;
}
bool ring_grant(const json &proof,char hand) {
  if(proof.value("basis","")!="necessary")return false;
  const int minimum=proof.at("minimumDistinctFingers");
  if(minimum>=5)return true;
  if(minimum!=4)return false;
  const auto sides=proof.find("fourDownRingHand");
  return sides!=proof.end()&&*sides==std::string(1,hand);
}

// Every path is piecewise affine. Axis bounds and outward order therefore
// need only the union of motion knots and the relevant index calendar edges.
bool pair_geometry(const std::string &f,const judgment::Point &a,
    const std::string &g,const judgment::Point &b,bool index_active,bool thumb_arc,bool check_thumb_order=true){
  if(f[0]!=g[0])return true;
  if(f==g)return false;
  constexpr double lane=.5;
  static const double sky=[](){const auto &geometry=judgment::definition("judgment").at("geometry");
    return (geometry.at("affYOffset").get<double>()+geometry.at("affYScale").get<double>())/geometry.at("analyzerUnitScale").get<double>();}();
  static const double vertical_allowance=sky*judgment::definition("execution").at("profile")
    .value("maximumVerticalInversionFloorSkyFraction",0.);
  static const double arc_allowance=sky*judgment::definition("execution").at("profile")
    .value("maximumThumbArcVerticalInversionFloorSkyFraction",vertical_allowance/sky);
  const auto u=f.substr(2),v=g.substr(2);
  const auto vertical_rank=[](const std::string &digit){
    if(digit=="thumb")return 0;
    if(digit=="index")return 1;
    if(digit=="middle")return 2;
    return 3;
  };
  const bool a_lower=vertical_rank(u)<vertical_rank(v);
  const bool thumb_index=(u=="thumb"&&v=="index")||(v=="thumb"&&u=="index");
  const double allowance=thumb_arc&&thumb_index?arc_allowance:vertical_allowance;
  if((!thumb_index||check_thumb_order)&&(a_lower?a[1]-b[1]:b[1]-a[1])>allowance+eps)return false;
  const double dx=std::abs(a[0]-b[0]),dy=std::abs(a[1]-b[1]);
  auto outside=[&](double outer,double inner){return f[0]=='L'?outer<=inner+eps:outer>=inner-eps;};
  if(u=="ring"||v=="ring"){
    if(dx>.8+eps||dy>2*sky+eps)return false;
    if(u=="middle")return outside(b[0],a[0]);
    if(v=="middle")return outside(a[0],b[0]);
    return true;
  }
  if(u=="index"||v=="index"){
    const auto other=u=="index"?v:u;
    if(other=="thumb")return dx<=2*lane+eps&&dy<=2*sky+eps;
    if(other=="middle")return dx<=lane+eps&&dy<=sky+eps&&
      (u=="middle"?outside(a[0],b[0]):outside(b[0],a[0]));
    return false;
  }
  return ((u=="thumb"&&v=="middle")||(u=="middle"&&v=="thumb"))&&
    (index_active||(dx<=3*lane+eps&&dy<=2*sky+eps));
}
bool pair_geometry(const std::string &f,const judgment::Point &a,
    const std::string &g,const judgment::Point &b,bool index_active){
  return pair_geometry(f,a,g,b,index_active,false);
}
bool index_transfer_unreachable(const judgment::Source &s,const judgment::Object &down,
    judgment::Point endpoint,double endpoint_ms,double down_ms,double idle_ms) {
  const auto region=s.region(down,down_ms);
  const auto p=screen_motion_point(endpoint,endpoint_ms);
  const auto center=screen_motion_point(region.center,down_ms);
  const auto upper=screen_motion_point({region.center[0]+region.radius_x,region.center[1]+region.radius_y},down_ms);
  const double dx=std::max(0.,std::abs(p[0]-center[0])-(upper[0]-center[0]));
  const double dy=region.strict_ground?std::max(0.,p[1]-screen_motion_point({0.,(1+4.5*.4)/8.5},down_ms)[1]):
    std::max({0.,center[1]-(upper[1]-center[1])-p[1],
      region.clamp_low_sky&&region.center[1]+region.radius_y>=5.5/8.5?-INFINITY:p[1]-upper[1]});
  return compat::hypot(dx,dy)>route_peak_speed_trigger()*std::max(0.,idle_ms)/1000.+eps;
}

bool auxiliary_span_within_reach(const TimelineContact &contact,std::vector<judgment::Interval> exceptions){
  const char hand=contact.finger[0];
  if(std::none_of(contact.path.begin(),contact.path.end(),[&](const auto &knot){
    return auxiliary_far_cross(hand,knot.point);
  }))return true;
  for(const auto &knot:contact.path)
    if(auxiliary_far_cross(hand,knot.point)&&std::none_of(exceptions.begin(),exceptions.end(),[&](const auto &span){
      return span[0]<=knot.time&&knot.time<=span[1];
    }))return false;
  std::sort(exceptions.begin(),exceptions.end());
  double covered=contact.start;
  for(auto span:exceptions){
    if(span[0]>contact.end)break;
    if(span[0]>covered&&(auxiliary_far_cross(hand,timeline_contact_point(contact,covered))||
       auxiliary_far_cross(hand,timeline_contact_point(contact,span[0]))))return false;
    covered=std::max(covered,span[1]);
  }
  return covered>=contact.end||!auxiliary_far_cross(hand,timeline_contact_point(contact,covered));
}

bool same_hand_geometry(const std::vector<TimelineContact> &contacts,const judgment::Source *source,const json &invoked,
    GeometryDefects *defects,bool check_thumb_order){
  bool compliant=true;
  const auto report_defect=[&](const TimelineContact &a,const TimelineContact *b=nullptr){
    compliant=false;
    if(defects){
      if(b)defects->emplace(std::min(a.id,b->id),std::max(a.id,b->id));
      else defects->emplace(a.id,a.id);
    }
    return defects==nullptr;
  };
  std::vector<const TimelineContact*> ordered;std::map<char,std::vector<const TimelineContact*>> indices;
  std::map<std::string_view,const judgment::Object*> arcs;
  std::map<const TimelineContact*,std::vector<const judgment::Object*>> arc_duties;
  std::map<const TimelineContact*,std::vector<judgment::Interval>> reach_exceptions;
  if(source)for(const auto &o:source->objects)if(thumb_carrier_arc(o))arcs.emplace(o.id,&o);
  for(const auto &c:contacts){
    auto f=c.finger;
    if(c.path.empty()||f.size()<3){if(report_defect(c))return false;continue;}
    auto &duties=arc_duties[&c];
    for(const auto &id:c.sources)if(auto it=arcs.find(id);it!=arcs.end()){
      const auto *o=it->second;
      if(std::max(c.start,o->time)<std::min(c.end,o->end))duties.push_back(o);
    }
    if(f.substr(2)!="index"){
      for(const auto *o:duties)if(solve_tool_finger(*o)==f&&solve_tool_contact_allowed(*o,f,c.start,c.end))
        reach_exceptions[&c].push_back({c.start,c.end});
      for(const auto &proof:invoked)for(const auto &binding:proof.at("bindings")){
        if(binding.at("finger")!=f)continue;
        const auto ids=invocation_sources(binding);
        if(std::any_of(duties.begin(),duties.end(),[&](const auto *o){
          return std::find(ids.begin(),ids.end(),json(o->id))!=ids.end();
        }))reach_exceptions[&c].push_back({proof.at("startMs"),proof.at("endMs")});
      }
    }
    if(f=="L.thumb"||f=="R.thumb"){
      const double limit=thumb_contact_height_limit();
      if((c.path.front().point[1]>=limit||
          (duties.empty()&&std::any_of(c.path.begin(),c.path.end(),[&](const auto &k){return k.point[1]>=limit;})))&&
         report_defect(c))return false;
    }
    ordered.push_back(&c);if(f.substr(2)=="index")indices[f[0]].push_back(&c);
  }
  std::stable_sort(ordered.begin(),ordered.end(),[](auto a,auto b){return a->start<b->start;});
  for(std::size_t i=0;i<ordered.size();++i)for(std::size_t j=i+1;j<ordered.size();++j){
    const auto &left=*ordered[i],&right=*ordered[j];
    double lo=right.start,hi=std::min(left.end,right.end);
    if(lo>=left.end)break;
    if(lo>=hi)continue;
    auto f=left.finger,g=right.finger;if(f[0]!=g[0])continue;
    if(f==g){if(report_defect(left,&right))return false;continue;}
    std::vector<double> times{lo,hi};for(const auto *c:{&left,&right})for(const auto &k:c->path){double t=k.time;if(t>lo&&t<hi)times.push_back(t);}
    const bool independent=(f.substr(2)=="thumb"&&g.substr(2)=="middle")||(f.substr(2)=="middle"&&g.substr(2)=="thumb");
    if(independent)for(const auto *c:indices[f[0]])for(double t:{c->start,c->end}){if(t>lo&&t<hi)times.push_back(t);}
    std::vector<judgment::Interval> weaves;
    if(source&&(f.substr(2)=="thumb"||g.substr(2)=="thumb")){
      const auto &thumb=f.substr(2)=="thumb"?left:right;
      const bool moving=thumb.path.size()>=2&&std::any_of(thumb.path.begin()+1,thumb.path.end(),
        [&](const auto &k){return std::abs(k.point[0]-thumb.path.front().point[0])>eps||
          std::abs(k.point[1]-thumb.path.front().point[1])>eps;});
      if(moving)for(const auto *a:arc_duties.at(&thumb)){
        if(std::max(a->time,lo)>=std::min(a->end,hi))continue;
        const judgment::Interval span{std::max(a->time,lo),std::min(a->end,hi)};
        reach_exceptions[&thumb].push_back(span);
        weaves.push_back(span);
        for(double t:span)if(t>lo&&t<hi)times.push_back(t);
      }
    }
    std::sort(times.begin(),times.end());times.erase(std::unique(times.begin(),times.end()),times.end());
    for(std::size_t k=1;k<times.size();++k){double mid=times[k-1]+(times[k]-times[k-1])/2;
      bool index_active=false;if(independent)for(const auto *c:indices[f[0]])if(c->start<=mid&&c->end>mid){index_active=true;break;}
      const bool thumb_arc=std::any_of(weaves.begin(),weaves.end(),
        [&](const auto &span){return span[0]<=mid&&mid<span[1];});
      const auto illegal=[&](double t){
        return !pair_geometry(f,timeline_contact_point(left,t),g,timeline_contact_point(right,t),index_active,thumb_arc,check_thumb_order);
      };
      if(illegal(times[k-1])||illegal(times[k])){if(report_defect(left,&right))return false;break;}
    }
  }
  if(source)for(const auto *c:ordered)if(c->finger.substr(2)!="index"&&
     !auxiliary_span_within_reach(*c,std::move(reach_exceptions[c]))&&report_defect(*c))return false;
  return compliant;
}
bool same_hand_geometry(const std::vector<TimelineContact> &contacts,const judgment::Source *source){
  return same_hand_geometry(contacts,source,json::array());
}
static std::vector<TimelineContact> geometry_contacts(const json &plan,bool bind_duties){
  std::vector<TimelineContact> result;
  result.reserve(plan.at("contacts").size());
  for(const auto &row:plan.at("contacts")){
    TimelineContact contact;
    contact.finger=row.at("finger");
    contact.start=row.at("startMs");
    contact.end=row.at("endMs");
    for(const auto &knot:row.at("path"))contact.path.push_back({knot.at("timeMs"),knot.at("point")});
    if(bind_duties){
      contact.sources=row.value("sources",std::vector<std::string>{});
      const auto press=row.find("pressSource");
      if(press!=row.end()&&!press->is_null())contact.press=press->get<std::string>();
    }
    result.push_back(std::move(contact));
  }
  return result;
}
bool same_hand_geometry(const std::vector<TimelineContact> &contacts){return same_hand_geometry(contacts,nullptr);}
bool same_hand_geometry(const json &plan){return same_hand_geometry(geometry_contacts(plan,false));}
bool same_hand_geometry(const json &plan,const judgment::Source *source){return same_hand_geometry(geometry_contacts(plan,true),source);}
void low_carrier_under_sky_certificates(const judgment::Source &s,Necessity &result){
  const double limit_y=thumb_contact_height_limit();
  std::map<std::string,std::size_t> by_id;
  for(std::size_t oi=0;oi<s.objects.size();++oi)by_id.emplace(s.objects[oi].id,oi);
  struct Span {double lo=0,hi=0;int min_f=3;int count=1;bool necessary=false;bool sky_above_thumb=false;};
  std::map<std::size_t,std::vector<Span>> per_object;
  for(const auto &proof:result.certificates){
    const auto basis=proof.value("basis","");
    const auto kind=proof.value("kind","");
    if(basis!="necessary"&&kind!="ergonomic-concurrent-occupancy")continue;
    double max_sky_y=-1.;
    for(const auto &id:proof.value("downSources",json::array())){
      auto it=by_id.find(id.get<std::string>());
      if(it!=by_id.end()&&s.objects[it->second].kind=="sky")
        max_sky_y=std::max(max_sky_y,s.objects[it->second].point[1]);
    }
    if(max_sky_y<0.)continue;
    const double lo=proof.at("startMs"),hi=proof.at("endMs");
    const int min_f=std::clamp(proof.at("minimumDistinctFingers").get<int>(),3,4);
    std::set<std::size_t> seen;
    auto consider=[&](const std::string &id){
      auto it=by_id.find(id);if(it==by_id.end())return;
      const auto oi=it->second;if(!seen.insert(oi).second)return;
      const auto &o=s.objects[oi];
      if(o.auxiliary||(o.kind!="hold"&&o.kind!="arc")||o.end<=o.time||o.ticks.empty())return;
      const double start_y=o.kind=="arc"?s.target(o,o.time)[1]:o.point[1];
      if(start_y>=limit_y||max_sky_y<=start_y+.05)return;
      per_object[oi].push_back({lo,hi,min_f,1,basis=="necessary",max_sky_y>=limit_y});
    };
    for(const auto &id:proof.value("continuousSources",json::array()))consider(id.get<std::string>());
    for(const auto &ctrl:proof.value("controls",json::array()))
      for(const auto &id:ctrl.value("sources",json::array()))consider(id.get<std::string>());
    if(basis=="necessary")
      for(const auto &id:proof.value("sources",json::array()))consider(id.get<std::string>());
  }
  std::size_t next_id=result.certificates.size();
  struct Emitted {std::size_t oi;double lo,hi;int min_f;std::optional<std::size_t> paired_root=std::nullopt;};
  std::vector<Emitted> emitted;
  std::set<std::size_t> emitted_objects;
  for(auto &[oi,spans]:per_object){
    std::sort(spans.begin(),spans.end(),[](const Span &a,const Span &b){return a.lo<b.lo;});
    std::vector<Span> merged;
    for(const auto &sp:spans){
      if(!merged.empty()&&sp.lo<=merged.back().hi+250.+eps){
        merged.back().hi=std::max(merged.back().hi,sp.hi);
        merged.back().min_f=std::max(merged.back().min_f,sp.min_f);
        merged.back().count+=sp.count;
        merged.back().necessary|=sp.necessary;
        merged.back().sky_above_thumb|=sp.sky_above_thumb;
      }else merged.push_back(sp);
    }
    const auto &o=s.objects[oi];
    for(auto sp:merged){
      const bool needs_prefix=sp.necessary&&o.time<sp.lo-eps&&sp.lo-o.time<=1000.+eps;
      const bool needs_suffix=sp.necessary&&o.end>sp.hi+eps&&o.end-sp.hi<=500.+eps;
      if(sp.count<2&&!needs_prefix&&!needs_suffix&&!sp.sky_above_thumb)continue;
      if(o.time<sp.lo&&sp.lo-o.time<=1000.+eps)sp.lo=o.time;
      if(o.end>sp.hi&&o.end-sp.hi<=500.+eps)sp.hi=o.end;
      sp.lo=std::max(sp.lo,o.time);
      sp.hi=std::min(sp.hi,o.end);
      if(sp.hi-sp.lo<400.-eps)continue;
      emitted.push_back({oi,sp.lo,sp.hi,sp.min_f});
      emitted_objects.insert(oi);
    }
  }
  // When both hands' low ground arcs are simultaneously certified under sky
  // notes (e.g. dual ground arcs + upper sky trill), allow L.thumb + R.thumb
  // + L.index + R.index (min_f = 4, still strictly thumb-only).
  for(std::size_t i=0;i<emitted.size();++i){
    const auto &a=s.objects[emitted[i].oi];
    if(a.kind!="arc")continue;
    for(std::size_t j=i+1;j<emitted.size();++j){
      const auto &b=s.objects[emitted[j].oi];
      if(b.kind!="arc"||b.arc.color==a.arc.color)continue;
      const double ov=std::min(emitted[i].hi,emitted[j].hi)-std::max(emitted[i].lo,emitted[j].lo);
      if(ov>=400.-eps){
        emitted[i].min_f=std::max(emitted[i].min_f,4);
        emitted[j].min_f=std::max(emitted[j].min_f,4);
      }
    }
  }
  // Propagate thumb low-carrier authorization along directly connected
  // same-color low arc continuations that also sit under sky notes, so a
  // thumb does not have to lift at an interior segment seam (<400ms tail).
  // Skip objects already authorized by necessary multi-finger certificates.
  for(std::size_t idx=0;idx<emitted.size();++idx){
    const auto cur=emitted[idx];
    const auto &o=s.objects[cur.oi];
    if(o.kind!="arc")continue;
    auto try_link=[&](std::size_t peer_oi){
      if(emitted_objects.count(peer_oi)||!per_object.count(peer_oi)||
         result.necessary_extra_sources.count(peer_oi))return;
      const auto &peer=s.objects[peer_oi];
      if(peer.auxiliary||peer.kind!="arc"||peer.arc.color!=o.arc.color||peer.end<=peer.time||peer.ticks.empty())return;
      if(s.target(peer,peer.time)[1]>=limit_y)return;
      emitted.push_back({peer_oi,peer.time,peer.end,cur.min_f});
      emitted_objects.insert(peer_oi);
    };
    for(auto succ:o.successors)try_link(succ);
    for(auto pred:o.predecessors)try_link(pred);
  }
  // Bridge short same-color low-arc chains connecting an earlier necessary
  // multi-finger source to an emitted low-carrier-under-sky arc (within 1.2s)
  // so a thumb holding the continuous ground arc does not become uncovered
  // between the two certified spans.
  std::set<std::size_t> paired_roots;
  for(const auto &[pair,quota]:result.ground_arc_carry_limits){
    (void)quota;
    paired_roots.insert(pair.second);
  }
  const std::size_t base_emitted=emitted.size();
  for(std::size_t idx=0;idx<base_emitted;++idx){
    const auto cur=emitted[idx];
    const auto &o=s.objects[cur.oi];
    if(o.kind!="arc")continue;
    std::vector<std::size_t> chain;
    std::set<std::size_t> visited{cur.oi};
    std::size_t walk=cur.oi;
    bool hits_necessary=false;
    std::optional<std::size_t> paired_root;
    while(true){
      std::size_t next_pred=s.objects.size();
      for(auto pred:s.objects[walk].predecessors){
        if(visited.count(pred))continue;
        const auto &p=s.objects[pred];
        if(p.auxiliary||p.kind!="arc"||p.arc.color!=o.arc.color||o.time-p.time>1200.+eps)continue;
        next_pred=pred;break;
      }
      if(next_pred>=s.objects.size()){
        const double wt=s.objects[walk].time;
        for(auto pred:s.arc_objects){
          if(visited.count(pred))continue;
          const auto &p=s.objects[pred];
          if(p.auxiliary||p.arc.color!=o.arc.color||p.end<=p.time||p.ticks.empty())continue;
          if(std::abs(p.end-wt)>2.+eps||o.time-p.time>1200.+eps)continue;
          const auto left=s.region(p,p.end),right=s.region(s.objects[walk],wt);
          if(std::abs(left.center[0]-right.center[0])<=left.radius_x+right.radius_x&&
             std::abs(left.center[1]-right.center[1])<=left.radius_y+right.radius_y){next_pred=pred;break;}
        }
      }
      if(next_pred>=s.objects.size())break;
      visited.insert(next_pred);
      if(result.necessary_extra_sources.count(next_pred)){hits_necessary=true;break;}
      const auto &np=s.objects[next_pred];
      if(np.end>np.time&&!np.ticks.empty())chain.push_back(next_pred);
      if(paired_roots.count(next_pred)&&s.target(np,np.time)[1]<limit_y){
        hits_necessary=true;
        paired_root=next_pred;
        break;
      }
      walk=next_pred;
    }
    if(hits_necessary){
      for(auto bridge_oi:chain)if(!emitted_objects.count(bridge_oi)){
        const auto &p=s.objects[bridge_oi];
        emitted.push_back({bridge_oi,p.time,p.end,cur.min_f,paired_root});
        emitted_objects.insert(bridge_oi);
      }
    }
  }
  for(const auto &e:emitted){
    const auto &o=s.objects[e.oi];
    json ids=json::array({o.id});
    json proof{{"id","ergonomic-low-carrier-"+std::to_string(next_id++)},
      {"kind","ergonomic-sustained-overlap"},{"basis","ergonomic"},
      {"supportMethod","low-carrier-under-sky"},
      {"minimumDistinctFingers",e.min_f},{"extraBeyondTwo",e.min_f-2},
      {"spanMs",{e.lo,e.hi}},{"startMs",e.lo},{"endMs",e.hi},
      {"sources",ids},{"continuousSources",ids},{"controls",json::array()},{"downSources",json::array()}};
    if(e.paired_root)proof["pairedGroundArc"]=s.objects[*e.paired_root].id;
    result.certificates.push_back(std::move(proof));
    result.eligible_extra_sources.insert(e.oi);
    result.low_carrier_under_sky_sources.insert(e.oi);
    result.extra_limit[e.oi]=std::max(result.extra_limit[e.oi],std::size_t(e.min_f-2));
    if(!result.necessary_extra_sources.count(e.oi))result.thumb_only_extra_sources.insert(e.oi);
  }
}

void dual_arc_certificates(const judgment::Source &s,Necessity &result){
  json special=json::array();
  for(const auto &proof:result.certificates){
    auto kind=proof.at("kind").get<std::string>();
    if(proof.value("basis","")=="ergonomic"&&kind!="ergonomic-sustained-overlap"&&kind!="ergonomic-concurrent-occupancy")continue;
    if(proof.at("minimumDistinctFingers").get<int>()<3||proof.at("endMs").get<double>()-proof.at("startMs").get<double>()<100)continue;
    for(auto ai:s.arc_objects){const auto &blue=s.objects[ai];if(blue.auxiliary||blue.kind!="arc"||blue.arc.color!=0||blue.time>proof.at("endMs").get<double>()-100||blue.end<proof.at("startMs").get<double>()+100)continue;
      for(auto bi:s.arc_objects){const auto &red=s.objects[bi];if(red.auxiliary||red.kind!="arc"||red.arc.color!=1)continue;
        double lo=std::max({blue.time,red.time,proof.at("startMs").get<double>()}),hi=std::min({blue.end,red.end,proof.at("endMs").get<double>()});if(hi-lo<100)continue;
        // Rectangle upper bounds prove the entire interval, including easing extrema.
        double maximum=0.;std::function<bool(double,double,int)> close=[&](double a,double b,int depth){auto x=box(s,blue,a,b),y=box(s,red,a,b);
          double dx=std::max(std::abs(x[0]-y[1]),std::abs(x[1]-y[0])),dy=std::max(std::abs(x[2]-y[3]),std::abs(x[3]-y[2]));double upper=compat::hypot(dx,dy);
          const auto &g=judgment::definition("judgment").at("geometry");
          const double sky=(g.at("affYOffset").get<double>()+g.at("affYScale").get<double>())/g.at("analyzerUnitScale").get<double>();
          if(dx<=1.+eps&&dy<=2*sky+eps){maximum=std::max(maximum,upper);return true;}
          if(depth>=16||b-a<.01)return false;double mid=(a+b)/2;return close(a,mid,depth+1)&&close(mid,b,depth+1);};
        if(!close(lo,hi,0))continue;
        std::vector<std::size_t> downs;for(auto oi:s.discrete_order){const auto &d=s.objects[oi];if(d.time<lo||d.time>hi)continue;auto x=s.target(blue,d.time),y=s.target(red,d.time);double mid=(x[0]+y[0])/2;
          if(std::abs(d.point[0]-mid)>=.35&&((d.point[0]-.5)*(mid-.5)<=0))downs.push_back(oi);}
        json ids=json::array();for(std::size_t k=1;k<downs.size();++k){const auto &a=s.objects[downs[k-1]],&b=s.objects[downs[k]];
          if(b.time-a.time<=200&&((a.point[0]-.5)*(b.point[0]-.5)>=0)){if(std::find(ids.begin(),ids.end(),json(a.id))==ids.end())ids.push_back(a.id);if(std::find(ids.begin(),ids.end(),json(b.id))==ids.end())ids.push_back(b.id);}}
        if(ids.size()<2)continue;
        special.push_back({{"id","single-hand-dual-arc-"+std::to_string(special.size())},{"kind","single-hand-dual-arc"},{"basis","ergonomic"},
          {"parentCertificate",proof.at("id")},{"spanMs",{lo,hi}},{"startMs",lo},{"endMs",hi},{"arcSources",{blue.id,red.id}},{"downSources",ids},
          {"continuousSources",json::array()},{"sources",{blue.id,red.id}},{"controls",json::array()},{"minimumDistinctFingers",3},{"extraBeyondTwo",1},
          {"maximumArcSpan",maximum},{"ownerLimitPerColor",1},{"requiresExplicitInvocation",true}});
      }
    }
  }
  for(auto &proof:special)result.certificates.push_back(std::move(proof));
}
json ergonomic_contact(const judgment::Source &s,std::size_t oi,const std::string &finger){
  const auto &o=s.objects[oi];
  const double slack=judgment::definition("techniques").at("margin").at("phaseMs").get<double>()+4;
  double begin=discrete(o)?o.time:o.time-slack,end=discrete(o)?o.time+8:o.end+slack;
  // A Hold is activated by a real down while present. Preparing its touch
  // before the head, as for an Arc, cannot activate any of its later ticks.
  if(o.kind=="hold")begin=o.time+std::min(slack-4,(o.end-o.time)/2);
  json path=json::array({json{{"timeMs",begin},{"point",s.target(o,begin)}}});
  if(!discrete(o)&&o.time>=begin)path.push_back({{"timeMs",o.time},{"point",s.target(o,o.time)}});
  if(!discrete(o))for(double t:o.target_times)if(t>begin&&t<end)path.push_back({{"timeMs",t},{"point",s.target(o,t)}});
  path.push_back({{"timeMs",end},{"point",s.target(o,end)}});
  if(!discrete(o)&&o.end>=begin)path.push_back({{"timeMs",o.end},{"point",s.target(o,o.end)}});
  std::stable_sort(path.begin(),path.end(),[](const json &a,const json &b){return a.at("timeMs").get<double>()<b.at("timeMs").get<double>();});
  path.erase(std::unique(path.begin(),path.end(),[](const json &a,const json &b){return a.at("timeMs")==b.at("timeMs");}),path.end());
  return {{"id","ergonomic-contact-"+o.id},{"finger",finger},{"startMs",begin},{"endMs",end},
    {"pressSource",discrete(o)?json(o.id):json(nullptr)},{"sources",{o.id}},{"method","source-ergonomic-candidate"},{"path",path}};
}
// Clip at the new endpoint clocks, retaining every interior motion knot.
// Merely changing the first/last knot can reverse path time on dense carriers.
bool ergonomic_endpoints(json &c,double delta){
  const auto path=c.at("path");double a=c.at("startMs").get<double>()+delta,b=c.at("endMs").get<double>()-delta;
  if(a>=b||path.empty())return false;
  auto point=[&](double t){auto it=std::upper_bound(path.begin(),path.end(),t,[](double x,const json &k){return x<k.at("timeMs").get<double>();});
    if(it==path.begin())return path.front().at("point").get<judgment::Point>();if(it==path.end())return path.back().at("point").get<judgment::Point>();
    auto p=std::prev(it);double u=(t-p->at("timeMs").get<double>())/(it->at("timeMs").get<double>()-p->at("timeMs").get<double>());
    auto x=p->at("point").get<judgment::Point>(),y=it->at("point").get<judgment::Point>();return judgment::Point{x[0]+u*(y[0]-x[0]),x[1]+u*(y[1]-x[1])};};
  c["path"]=json::array({json{{"timeMs",a},{"point",point(a)}}});
  for(const auto &k:path)if(k.at("timeMs").get<double>()>a&&k.at("timeMs").get<double>()<b)c["path"].push_back(k);
  c["path"].push_back({{"timeMs",b},{"point",point(b)}});c["startMs"]=a;c["endMs"]=b;return true;
}
void ergonomic_certificates(const judgment::Source &s,Necessity &result){
  std::size_t idx=0;
  auto emit=[&](json proof,const std::vector<std::size_t> &objects){
    proof["id"]="ergonomic-"+std::to_string(idx++);proof["basis"]="ergonomic";if(!proof.contains("controls"))proof["controls"]=json::array();
    proof["startMs"]=proof["spanMs"][0];proof["endMs"]=proof["spanMs"][1];
    proof["extraBeyondTwo"]=std::min(3,proof["minimumDistinctFingers"].get<int>()-2);
    for(auto oi:objects){
      if(proof.at("kind")=="ergonomic-concurrent-occupancy"&&!discrete(s.objects[oi])){
        const auto inputs=proof.value("holdActivationSources",json::array());
        if(std::find(inputs.begin(),inputs.end(),json(s.objects[oi].id))==inputs.end())continue;
      }
      result.eligible_extra_sources.insert(oi);result.thumb_only_extra_sources.insert(oi);
      result.extra_limit[oi]=std::max(result.extra_limit[oi],proof["extraBeyondTwo"].get<std::size_t>());
    }
    if(proof.contains("continuousSources")&&!proof.at("continuousSources").empty()){
      bool holds=true;for(const auto &id:proof.at("continuousSources"))for(const auto &o:s.objects)if(o.id==id&&o.kind!="hold")holds=false;
      if(holds)proof["family"]="hold-only-locks";
      if(proof.at("kind")=="ergonomic-sustained-overlap"&&proof.at("minimumDistinctFingers")==4){
        std::vector<std::size_t> hold_indices;
        for(const auto &id:proof.at("continuousSources"))for(std::size_t oi=0;oi<s.objects.size();++oi)
          if(s.objects[oi].id==id&&s.objects[oi].kind=="hold")hold_indices.push_back(oi);
        if(hold_indices.size()==4){
          const double lo=proof.at("startMs"),hi=proof.at("endMs");
          bool separate=true;
          for(std::size_t i=0;i<hold_indices.size()&&separate;++i)
            for(std::size_t j=0;j<i&&separate;++j)
              if(!ergonomic_separate(s,s.objects[hold_indices[i]],s.objects[hold_indices[j]],lo,hi))separate=false;
          const double min_span=judgment::definition("techniques").at("ergonomicSustainedOverlap").at("minimumSpanMs");
          int arc_tracks=0;
          if(separate){
            // Matches drc_oracle::shared_four_hold_middles: both index fingers
            // must also earn >= minimumSpanMs of arc ticks inside [lo, hi].
            for(auto ai:s.arc_objects){const auto &ao=s.objects[ai];if(ao.auxiliary)continue;
              double first=std::numeric_limits<double>::infinity(),last=-first;
              for(auto ti:ao.ticks){const double t=s.ticks[ti].time;if(t>=lo-eps&&t<=hi+eps){first=std::min(first,t);last=std::max(last,t);}}
              if(last-first>=min_span-eps)++arc_tracks;
            }
          }
          if(separate&&arc_tracks>=2)for(auto oi:hold_indices){
            result.shared_middle_hold_sources.insert(oi);
            result.shared_middle_hold_windows[oi].push_back({lo,hi});
          }
        }
      }
    }
    result.certificates.push_back(std::move(proof));
  };
  const auto sustained=judgment::definition("techniques").at("ergonomicSustainedOverlap");
  const double minimum_span=sustained.at("minimumSpanMs"),step=sustained.at("partitionStepMs");
  // Linear same-color judgment continuations are one control track. Branches
  // remain independent; source splitting must not erase sustained occupancy.
  std::vector<std::size_t> parent(s.objects.size());std::iota(parent.begin(),parent.end(),0);
  auto root=[&](std::size_t i){while(parent[i]!=i){parent[i]=parent[parent[i]];i=parent[i];}return i;};
  std::vector<std::vector<std::size_t>> next(s.objects.size());std::vector<int> incoming(s.objects.size());
  for(auto i:s.arc_objects){const auto &o=s.objects[i];if(o.auxiliary)continue;
    for(auto j:o.successors){const auto &p=s.objects[j];
      if(p.kind=="arc"&&!p.auxiliary&&p.arc.color==o.arc.color&&p.time>=o.end-eps){next[i].push_back(j);++incoming[j];}}
  }
  for(std::size_t i=0;i<next.size();++i)if(next[i].size()==1&&incoming[next[i][0]]==1)parent[root(next[i][0])]=root(i);
  std::map<std::size_t,std::vector<std::size_t>> tracks;
  for(std::size_t i=0;i<s.objects.size();++i){const auto &o=s.objects[i];
    if((o.kind=="hold"||o.kind=="arc")&&!o.auxiliary&&o.end>o.time)tracks[root(i)].push_back(i);}
  std::vector<std::vector<std::size_t>> members;std::vector<judgment::Interval> support;std::vector<double> cuts;
  for(auto &[id,track]:tracks){(void)id;
    if(std::none_of(track.begin(),track.end(),[&](auto i){return !s.objects[i].ticks.empty();}))continue;
    double a=std::numeric_limits<double>::infinity(),b=-a;
    for(auto i:track){a=std::min(a,s.objects[i].time);b=std::max(b,s.objects[i].end);}
    members.push_back(track);support.push_back({a,b});cuts.push_back(a);cuts.push_back(b);
  }
  std::sort(cuts.begin(),cuts.end());cuts.erase(std::unique(cuts.begin(),cuts.end()),cuts.end());
  for(std::size_t k=1;k<cuts.size();++k){double a=cuts[k-1],b=cuts[k];
    std::vector<std::size_t> active,whole;std::vector<double> atoms{a,b};
    for(std::size_t t=0;t<members.size();++t)if(support[t][0]<=a&&support[t][1]>=b){active.push_back(t);
      for(auto i:members[t]){const auto &o=s.objects[i];
        if(o.time<=a&&o.end>=b)whole.push_back(i);
        for(double x:{o.time,o.end})if(x>a&&x<b)atoms.push_back(x);}}
    // Keep the shared-control audit even in ordinary two-control intervals.
    shiki_cells(s,whole,a,b,result);
    if(active.size()<3||b-a<minimum_span-eps)continue;
    for(double t=a+step;t<b;t+=step)atoms.push_back(t);
    std::sort(atoms.begin(),atoms.end());atoms.erase(std::unique(atoms.begin(),atoms.end()),atoms.end());
    double begin=a,end=a;std::vector<std::vector<std::size_t>> signature;std::set<std::size_t> covered;
    auto flush=[&]{if(end-begin>=minimum_span-eps&&!signature.empty()){
      json ids=json::array(),downs=json::array(),all=json::array(),chains=json::array();
      std::vector<std::size_t> eligible(covered.begin(),covered.end());
      for(auto i:eligible){ids.push_back(s.objects[i].id);all.push_back(s.objects[i].id);}
      for(auto t:active){json chain=json::array();for(auto i:members[t])if(covered.count(i))chain.push_back(s.objects[i].id);if(!chain.empty())chains.push_back(chain);}
      double until=end;
      // Keep the assignment while this exact set of controls still spans
      // the overlap, including when their hitboxes converge near its tail.
      if(eligible.size()==active.size()&&std::all_of(eligible.begin(),eligible.end(),[&](auto i){
          const auto &o=s.objects[i];return o.time==a&&o.end==b;
        }))until=b;
      for(auto i:s.discrete_order)if(s.objects[i].time>=begin&&s.objects[i].time<=end){downs.push_back(s.objects[i].id);all.push_back(s.objects[i].id);eligible.push_back(i);}
      emit({{"kind","ergonomic-sustained-overlap"},{"minimumDistinctFingers",std::min(5,int(signature.size()))},{"spanMs",{begin,until}},
        {"separatedSpanMs",{begin,end}},{"sources",all},{"continuousSources",ids},{"controlChains",chains},{"downSources",downs}},eligible);
    }signature.clear();covered.clear();};
    for(std::size_t n=1;n<atoms.size();++n){double lo=atoms[n-1],hi=atoms[n];std::vector<std::size_t> objects;std::map<std::size_t,std::size_t> track_of;
      for(auto t:active)for(auto i:members[t])if(s.objects[i].time<=lo+eps&&s.objects[i].end>=hi-eps){objects.push_back(i);track_of[i]=t;break;}
      Necessity scratch;auto cells=shiki_cells(s,objects,lo,hi,scratch);bool separate=objects.size()==active.size()&&cells.size()>=3;
      for(std::size_t i=0;separate&&i<cells.size();++i)for(std::size_t j=0;j<i;++j)
        for(auto x:cells[i])for(auto y:cells[j])if(!ergonomic_separate(s,s.objects[x],s.objects[y],lo,hi))separate=false;
      std::vector<std::vector<std::size_t>> key;
      if(separate){for(const auto &cell:cells){std::vector<std::size_t> ids;for(auto i:cell)ids.push_back(track_of[i]);std::sort(ids.begin(),ids.end());key.push_back(ids);}std::sort(key.begin(),key.end());}
      if(key!=signature){flush();begin=lo;signature=key;}end=hi;
      if(separate)covered.insert(objects.begin(),objects.end());
    }flush();
  }
  // An additional shareable control must not erase a separated control
  // witness. Keep each geometric subset's support across unrelated calendar
  // cuts; only a missing/separation-failing member interrupts that support.
  // This remains the same ergonomic preference evidence, not an impossibility
  // claim derived from search failure or a count of overlapping objects.
  struct SubsetSupport {double begin=0,end=0,separated=0;std::set<std::size_t> covered;};
  using Subset=std::vector<std::size_t>;
  std::map<Subset,SubsetSupport> subset_support;
  auto flush_subset=[&](const Subset &tracks,const SubsetSupport &w){
    if(w.separated<minimum_span-eps)return;
    json ids=json::array(),downs=json::array(),all=json::array(),chains=json::array();
    std::vector<std::size_t> eligible(w.covered.begin(),w.covered.end());
    for(auto i:eligible){ids.push_back(s.objects[i].id);all.push_back(s.objects[i].id);}
    // An existing stronger witness already supplies this complete Source
    // scope and duration. Repeating its subsets would only crowd the bounded
    // physical proposal portfolio and mark equivalent evidence as pending.
    for(const auto &proof:result.certificates)if(proof.value("kind","")=="ergonomic-sustained-overlap"&&
        proof.at("minimumDistinctFingers").get<std::size_t>()>=tracks.size()&&
        proof.at("startMs").get<double>()<=w.begin+eps&&proof.at("endMs").get<double>()>=w.end-eps&&
        std::all_of(ids.begin(),ids.end(),[&](const json &id){return std::find(proof.at("continuousSources").begin(),proof.at("continuousSources").end(),id)!=proof.at("continuousSources").end();}))return;
    for(auto track:tracks){json chain=json::array();for(auto i:members[track])if(w.covered.count(i))chain.push_back(s.objects[i].id);chains.push_back(chain);}
    for(auto i:s.discrete_order)if(s.objects[i].time>=w.begin&&s.objects[i].time<=w.end){downs.push_back(s.objects[i].id);all.push_back(s.objects[i].id);eligible.push_back(i);}
    emit({{"kind","ergonomic-sustained-overlap"},{"minimumDistinctFingers",tracks.size()},{"spanMs",{w.begin,w.end}},
      {"sources",all},{"continuousSources",ids},{"controlChains",chains},{"downSources",downs},
      {"supportMethod","continuous-separated-source-subset"}},eligible);
  };
  const bool subset_mirror=source_search_mirror(s);
  for(std::size_t k=1;k<cuts.size();++k){double a=cuts[k-1],b=cuts[k];
    std::vector<std::size_t> active;std::vector<double> atoms{a,b};
    for(std::size_t t=0;t<members.size();++t)if(support[t][0]<=a&&support[t][1]>=b){active.push_back(t);
      for(auto i:members[t])for(double x:{s.objects[i].time,s.objects[i].end})if(x>a&&x<b)atoms.push_back(x);}
    for(double t=a+step;t<b;t+=step)atoms.push_back(t);
    std::sort(atoms.begin(),atoms.end());atoms.erase(std::unique(atoms.begin(),atoms.end()),atoms.end());
    for(std::size_t n=1;n<atoms.size();++n){double lo=atoms[n-1],hi=atoms[n];std::vector<std::pair<std::size_t,std::size_t>> units;
      for(auto track:active)for(auto i:members[track])if(s.objects[i].time<=lo+eps&&s.objects[i].end>=hi-eps){units.push_back({i,track});break;}
      std::stable_sort(units.begin(),units.end(),[&](const auto &x,const auto &y){return source_search_key(s.objects[x.first],subset_mirror)<source_search_key(s.objects[y.first],subset_mirror);});
      constexpr std::size_t maximum_subsets=4096,maximum_comparisons=16*maximum_subsets;
      std::size_t comparisons=0;
      std::map<std::pair<std::size_t,std::size_t>,bool> separated;
      auto apart=[&](std::size_t x,std::size_t y){auto key=std::minmax(x,y);auto found=separated.find(key);if(found!=separated.end())return found->second;
        if(comparisons++>=maximum_comparisons)return false;
        bool value=ergonomic_separate(s,s.objects[units[x].first],s.objects[units[y].first],lo,hi);separated.emplace(key,value);return value;};
      std::set<Subset> seen;
      // Bound optional subset bookkeeping on pathological high-overlap AFFs.
      // The Source frame makes the bounded proposal order mirror invariant.
      auto record=[&](std::initializer_list<std::size_t> indices){Subset key;for(auto index:indices)key.push_back(units[index].second);std::sort(key.begin(),key.end());
        if(!subset_support.count(key)&&subset_support.size()>=maximum_subsets)return;
        auto [it,inserted]=subset_support.emplace(key,SubsetSupport{lo,hi,0,{}});auto &w=it->second;
        // Connected AFF arcs can leave a one-ms charting seam. Keep the
        // same subset across the seam without counting it as separation.
        if(!inserted&&lo-w.end>1.+eps){flush_subset(key,w);w=SubsetSupport{lo,hi,0,{}};}
        w.end=hi;w.separated+=hi-lo;for(auto index:indices)w.covered.insert(units[index].first);seen.insert(key);
      };
      for(std::size_t i=0;i<units.size()&&seen.size()<maximum_subsets&&comparisons<maximum_comparisons;++i)
        for(std::size_t j=i+1;j<units.size()&&seen.size()<maximum_subsets&&comparisons<maximum_comparisons;++j)if(apart(i,j))
          for(std::size_t l=j+1;l<units.size()&&seen.size()<maximum_subsets&&comparisons<maximum_comparisons;++l)if(apart(i,l)&&apart(j,l)){
            record({i,j,l});
            for(std::size_t m=l+1;m<units.size()&&seen.size()<maximum_subsets&&comparisons<maximum_comparisons;++m)
              if(apart(i,m)&&apart(j,m)&&apart(l,m))record({i,j,l,m});
          }
      for(auto it=subset_support.begin();it!=subset_support.end();)if(!seen.count(it->first)&&hi-it->second.end>1.+eps){flush_subset(it->first,it->second);it=subset_support.erase(it);}else ++it;
    }
  }
  for(const auto &[key,w]:subset_support)flush_subset(key,w);
  // Track 1 occupancy is a preference bound, separate from strict necessity.
  const double pure=judgment::definition("judgment").at("parameters").at("bigPureMs");
  for(std::size_t k=0;k<s.discrete_order.size();){
    std::vector<std::size_t> downs{s.discrete_order[k++]};double t=s.objects[downs.front()].time;
    while(k<s.discrete_order.size()&&s.objects[s.discrete_order[k]].time-t<=pure)downs.push_back(s.discrete_order[k++]);
    double lo=t-pure,hi=s.objects[downs.back()].time+pure;
    struct Control {std::size_t representative;std::vector<std::size_t> members;};
    std::vector<Control> possible,independent;
    // Nominal support is an ergonomic occupancy candidate, not a widened
    // judgment window. The 2ms allowance covers integer-ms chain onsets.
    std::map<int,std::vector<std::size_t>> colors;
    for(std::size_t oi=0;oi<s.objects.size();++oi){const auto &o=s.objects[oi];
      if(o.auxiliary||o.ticks.empty()||o.time>t+2||o.end<t+pure)continue;
      if(o.kind=="hold")possible.push_back({oi,{oi}});
      else if(o.kind=="arc")colors[o.arc.color].push_back(oi);
    }
    for(const auto &[color,members]:colors)possible.push_back({members.back(),members});
    std::vector<std::size_t> representatives;for(const auto &control:possible)representatives.push_back(control.representative);
    auto macro_cells=shiki_cells(s,representatives,t,t+pure,result);
    std::vector<Control> merged_controls;
    for(const auto &cell:macro_cells){Control merged{cell.front(),{}};
      for(auto oi:cell)for(const auto &control:possible)if(control.representative==oi)merged.members.insert(merged.members.end(),control.members.begin(),control.members.end());
      merged_controls.push_back(std::move(merged));}
    for(const auto &control:merged_controls){
      bool separate=true;
      for(const auto &other:independent)
        if(!ergonomic_separate(s,s.objects[control.representative],s.objects[other.representative],t,t+pure)){separate=false;break;}
      if(separate)independent.push_back(control);
    }
    // A discrete Tap/Sky starting at the exact onset (<=2ms) whose center is
    // accepted inside the Arc/Hold onset box is hit by the same single finger
    // press (e.g. point-lock Tap/Sky on Arc head). A Sky at full sky height
    // above a floor Arc (|dy| > ry) is NOT merged and stays a genuine multi-finger chord.
    auto discrete_merges_with_onset=[&](const judgment::Object &d,const judgment::Object &c)->bool{
      if(std::abs(c.time-d.time)>2.+eps)return false;
      if(c.kind=="hold"&&d.kind=="tap")return std::abs(d.point[0]-c.point[0])<.25-eps;
      return s.accepts(c,d.point,d.time);
    };
    std::vector<bool> onset_used(independent.size(),false);
    std::vector<std::size_t> unmerged_downs;
    std::vector<std::pair<std::size_t,std::size_t>> ground_arc_pairs;
    for(auto di:downs){
      bool merged=false;
      for(std::size_t ci=0;ci<independent.size();++ci){
        if(onset_used[ci])continue;
        // Only a brand-new control starting at this packet can merge with a
        // fresh onset press; an already-held Arc/Hold (including a same-color
        // Arc chain continuing directly from an earlier segment) cannot re-down without lifting.
        bool already_active=false;
        for(auto oi:independent[ci].members){
          const auto &co=s.objects[oi];
          if(co.time<t-2.-eps){already_active=true;break;}
          if(co.kind=="arc"){
            for(auto prev_i:s.arc_objects){
              const auto &po=s.objects[prev_i];
              if(!po.auxiliary&&po.arc.color==co.arc.color&&po.time<t-2.-eps&&po.end>=t-2.-eps){already_active=true;break;}
            }
            if(already_active)break;
          }
        }
        if(already_active)continue;
        for(auto oi:independent[ci].members){
          if(discrete_merges_with_onset(s.objects[di],s.objects[oi])){
            onset_used[ci]=true;merged=true;
            if(s.objects[di].kind=="tap"&&s.objects[oi].kind=="arc"&&
               std::abs(s.objects[di].time-s.objects[oi].time)<=eps)ground_arc_pairs.emplace_back(di,oi);
            break;
          }
        }
        if(merged)break;
      }
      if(!merged)unmerged_downs.push_back(di);
    }
    const auto count=independent.size();
    if(!((count>=1&&unmerged_downs.size()>=2&&count+unmerged_downs.size()>2)||(count>=2&&!unmerged_downs.empty())))continue;
    json ids=json::array(),ds=json::array(),all=json::array(),hold_inputs=json::array();std::vector<std::size_t> eligible;
    for(const auto &control:independent)for(auto oi:control.members){ids.push_back(s.objects[oi].id);all.push_back(s.objects[oi].id);eligible.push_back(oi);}
    // Once a genuine >=3-finger chord is proven by unmerged counts, every down
    // in the packet (including onset-merged taps on Arc heads) is eligible to
    // be pressed by one of the certified fingers without double-counting.
    for(auto oi:downs){ds.push_back(s.objects[oi].id);all.push_back(s.objects[oi].id);eligible.push_back(oi);}
    for(const auto &control:independent)for(auto oi:control.members){
      const auto &hold=s.objects[oi];
      if(hold.kind=="hold"&&std::abs(hold.time-t)<=2.+eps)
        hold_inputs.push_back(hold.id);
    }
    json controls=json::array();
    for(const auto &control:independent){json sources=json::array();for(auto oi:control.members)sources.push_back(s.objects[oi].id);
      controls.push_back({{"sources",sources},{"nominalSupport",{t,t+pure}},{"extraEligible",false}});
    }
    auto proof=json{{"kind","ergonomic-concurrent-occupancy"},{"minimumDistinctFingers",std::min(5,int(independent.size()+unmerged_downs.size()))},
      {"spanMs",{lo,hi}},{"sources",all},{"continuousSources",ids},{"downSources",ds},{"holdActivationSources",hold_inputs},
      {"continuousCount",independent.size()},{"discreteCount",unmerged_downs.size()},{"controls",controls}};
    if(downs.size()==4&&count==2&&ground_arc_pairs.size()==2&&unmerged_downs.size()==2&&
       std::all_of(unmerged_downs.begin(),unmerged_downs.end(),[&](auto oi){return s.objects[oi].kind=="sky";})&&
       required_arc_hand(int(s.objects[ground_arc_pairs[0].second].arc.color))!=
       required_arc_hand(int(s.objects[ground_arc_pairs[1].second].arc.color))){
      json pairs=json::array();
      for(const auto &[down,arc]:ground_arc_pairs){
        pairs.push_back({{"down",s.objects[down].id},{"arc",s.objects[arc].id}});
        result.ground_arc_carry_limits[{down,arc}]=2;
      }
      proof["groundArcCarryPairs"]=std::move(pairs);
    }
    emit(std::move(proof),eligible);
  }
  // A one-judgment Hold still needs a fresh physical down. When two old,
  // separate color controls occupy its whole actual input window, record
  // that input duty just as for a Tap/Sky packet. This is local ergonomic
  // evidence; it does not shorten the sustained-overlap threshold or claim
  // a global impossibility. Only the Hold down receives extra eligibility.
  for(auto hi:s.hold_objects){const auto &hold=s.objects[hi];if(hold.ticks.size()!=1)continue;
    const auto &windows=s.windows(s.ticks[hold.ticks.front()]);if(windows.size()!=1)continue;
    // Activation can precede the first score window. If that window starts
    // after the head, it cannot delimit the whole real input opportunity.
    if(windows.front()[0]>hold.time+eps||windows.front()[1]<hold.end-eps)continue;
    double lo=hold.time,end=hold.end;
    const double dwell=judgment::definition("techniques").at("necessaryPress").at("maximumEpisodeMs");
    const double phase=judgment::definition("techniques").at("margin").at("phaseMs");
    if(end-lo<2*phase+dwell-eps)continue;
    bool already_supported=false;
    for(const auto &p:result.certificates)if(continuous_certificate(p)&&p.at("minimumDistinctFingers").get<int>()>=3&&
        p.at("startMs").get<double>()<=lo+eps&&p.at("endMs").get<double>()>=end-eps&&
        std::find(p.at("continuousSources").begin(),p.at("continuousSources").end(),json(hold.id))!=p.at("continuousSources").end())already_supported=true;
    if(already_supported)continue;
    std::map<int,std::vector<std::size_t>> colors;
    for(std::size_t track=0;track<members.size();++track){const auto &chain=members[track];const auto &first=s.objects[chain.front()];
      if(first.kind!="arc"||first.auxiliary||support[track][0]>=lo-2.-eps||support[track][1]<end-eps)continue;
      colors[first.arc.color].push_back(track);
    }
    if(colors.size()!=2||colors.begin()->second.size()!=1||std::next(colors.begin())->second.size()!=1)continue;
    const auto &left=members[colors.begin()->second.front()],&right=members[std::next(colors.begin())->second.front()];
    std::vector<double> atoms{lo,end};for(const auto *chain:{&left,&right})for(auto ai:*chain)
      for(double t:{s.objects[ai].time,s.objects[ai].end})if(t>lo&&t<end)atoms.push_back(t);
    std::sort(atoms.begin(),atoms.end());atoms.erase(std::unique(atoms.begin(),atoms.end()),atoms.end());bool separate=true;
    std::set<std::size_t> used_left,used_right;
    for(std::size_t k=1;k<atoms.size()&&separate;++k){double a=atoms[k-1],b=atoms[k];
      auto active=[&](const auto &chain){return std::find_if(chain.begin(),chain.end(),[&](auto ai){return s.objects[ai].time<=a+eps&&s.objects[ai].end>=b-eps;});};
      auto l=active(left),r=active(right);if(l==left.end()||r==right.end()){separate=false;break;}
      separate=ergonomic_separate(s,s.objects[*l],s.objects[*r],a,b)&&ergonomic_separate(s,hold,s.objects[*l],a,b)&&ergonomic_separate(s,hold,s.objects[*r],a,b);
      used_left.insert(*l);used_right.insert(*r);
    }
    if(!separate)continue;
    // Opposite labels alone are not two occupied controls during a gray
    // release. Keep the published Source distance bound over the full input
    // window, including auxiliary geometry and every same-color member.
    json ownership=json::array();bool unreleased=true;
    for(const auto &[color,tracks]:colors){(void)tracks;auto bound=no_release_bound(s,color,lo,end);
      if(!bound||bound->at("pairs").empty()){unreleased=false;break;}ownership.push_back(*bound);}
    if(!unreleased)continue;
    json controls=json::array(),continuous=json::array(),all=json::array();std::vector<std::size_t> eligible{hi};
    for(const auto *used:{&used_left,&used_right}){json ids=json::array();for(auto ai:*used){ids.push_back(s.objects[ai].id);continuous.push_back(s.objects[ai].id);all.push_back(s.objects[ai].id);eligible.push_back(ai);}
      controls.push_back({{"sources",ids},{"nominalSupport",{lo,end}},{"extraEligible",false}});}
    all.push_back(hold.id);
    emit({{"kind","ergonomic-concurrent-occupancy"},{"minimumDistinctFingers",3},{"spanMs",{lo,end}},
      {"sources",all},{"continuousSources",continuous},
      {"downSources",json::array()},{"holdActivationSources",{hold.id}},{"continuousCount",2},{"discreteCount",1},{"controls",controls},
      {"supportMethod","single-judgment-hold-input-window"},{"activationWindowMs",{lo,end}},{"colorOwnershipSupport",ownership}},eligible);
  }
  struct Packet {double t;std::vector<std::size_t> notes;};std::vector<Packet> packets;
  for(auto i:s.discrete_order){double t=s.objects[i].time;if(packets.empty()||t-packets.back().t>15)packets.push_back({t,{}});packets.back().notes.push_back(i);}
  auto centre=[&](const Packet &p){double x=0;for(auto i:p.notes)x+=s.objects[i].point[0];return x/p.notes.size();};
  auto ordered=[&](const Packet &p){auto v=p.notes;std::sort(v.begin(),v.end(),[&](auto i,auto j){auto a=s.objects[i].point,b=s.objects[j].point;return a[1]!=b[1]?a[1]<b[1]:a[0]<b[0];});return v;};
  auto compact=[&](const Packet &p,double dt){if(p.notes.size()!=2)return false;const auto &a=s.objects[p.notes[0]],&b=s.objects[p.notes[1]];
    double dx=std::abs(a.point[0]-b.point[0]);return dx<=.65+eps||(dt<=115&&dx<=1+eps&&a.kind!=b.kind);};
  auto linked=[&](const Packet &a,const Packet &b){double dt=b.t-a.t;if(dt<=0||dt>240||!compact(a,dt)||!compact(b,dt))return false;
    double x=centre(a),y=centre(b);if((x-.5)*(y-.5)<0&&std::abs(x-y)>=.65-eps)return true;
    auto u=ordered(a),v=ordered(b);double p=s.objects[u[0]].point[0],q=s.objects[v[0]].point[0];
    return dt<=115&&(p-.5)*(q-.5)<0&&std::abs(p-q)>=.75-eps;
  };
  const auto &cost=judgment::definition("execution").at("cost");
  auto edge=[&](const judgment::Object &a,const judgment::Object &b,int hand){double dt=(b.time-a.time)/1000;
    double reach=cost.at("entryReachWeight").get<double>()*std::pow(std::max(0.,(hand==0?1.:-1.)*(b.point[0]-.5)),2.);
    double r=std::pow(cost.at("repeatReferenceSeconds").get<double>()/std::max(cost.at("minimumTransferSeconds").get<double>(),dt),2.);
    double dist=compat::hypot(a.point[0]-b.point[0],a.point[1]-b.point[1]);
    double mr=cost.value("movingRepeatWeight",0.)*std::max(0.,r-1.)*std::max(0.,dist-cost.value("movingRepeatDeadzone",0.));
    return 1+reach+profile_repeat(r,dt)+profile_moving_repeat(mr)+
      dist/std::sqrt(std::max(cost.at("minimumTransferSeconds").get<double>(),dt-.008)+cost.at("movementTimeOffsetSeconds").get<double>());
  };
  for(std::size_t a=0;a<packets.size();){std::size_t b=a;while(b+1<packets.size()&&linked(packets[b],packets[b+1]))++b;
    bool leading=a>0&&packets[a-1].notes.size()>=3&&packets[a-1].notes.size()<=4&&packets[a].t-packets[a-1].t<=240;
    bool trailing=b+1<packets.size()&&packets[b+1].notes.size()>=3&&packets[b+1].notes.size()<=4&&packets[b+1].t-packets[b].t<=240;
    if(b-a+1<3&&!((leading||trailing)&&b-a+1>=2)){++a;continue;}
    json contacts=json::array(),ids=json::array();std::vector<std::size_t> eligible;double coordination=0;
    std::array<double,2> dp{};
    auto first=ordered(packets[a]);for(int r=0;r<2;++r){for(int h=0;h<2;++h){auto p=s.objects[first[h^r]].point;dp[r]+=1+cost.at("entryReachWeight").get<double>()*std::pow(std::max(0.,(h==0?1.:-1.)*(p[0]-.5)),2.);}}
    for(std::size_t k=a;k<=b;++k){auto v=ordered(packets[k]);double x=s.objects[v[0]].point[0];std::string hand=x<.5?"L":"R";
      for(int j=0;j<2;++j){contacts.push_back(ergonomic_contact(s,v[j],hand+(j?".index":".thumb")));ids.push_back(s.objects[v[j]].id);eligible.push_back(v[j]);}
      auto p=s.objects[v[0]].point,q=s.objects[v[1]].point;
      coordination+=cost.at("extraPressCost").get<double>()*std::pow(compat::hypot(p[0]-q[0],p[1]-q[1]),2.);
      if(k>a){auto u=ordered(packets[k-1]);std::array<double,2> next{1e99,1e99};for(int r=0;r<2;++r)for(int old=0;old<2;++old){double c=dp[old];for(int h=0;h<2;++h)c+=edge(s.objects[u[h^old]],s.objects[v[h^r]],h);next[r]=std::min(next[r],c);}dp=next;}
    }
    double two=std::min(dp[0],dp[1]);double ergo=demands(s,json{{"contacts",contacts}}).at("cost").at("total").get<double>()+coordination;
    double run_start=packets[a].t;
    if(leading){
      double common=0;auto v=ordered(packets[a-1]);
      for(std::size_t j=0;j<v.size();++j){common+=1+(j>=2?cost.at("extraPressCost").get<double>():0);ids.push_back(s.objects[v[j]].id);eligible.push_back(v[j]);}
      two+=common;ergo+=common;run_start=packets[a-1].t;
    }
    double run_end=packets[b].t+8;
    if(trailing){double common=0;for(auto oi:packets[b+1].notes){common+=1;ids.push_back(s.objects[oi].id);eligible.push_back(oi);}two+=common;ergo+=common;run_end=packets[b+1].t+8;}
    if(ergo<=.65*two)emit({{"kind","ergonomic-chord-alternation"},{"minimumDistinctFingers",4},{"spanMs",{run_start,run_end}},
      {"sources",ids},{"continuousSources",json::array()},{"downSources",ids},{"twoIndexCost",two},{"ergonomicCost",ergo},
      {"sameHandSpanCoordinationCost",coordination},{"costReductionRatio",1-ergo/two},{"candidateContacts",contacts}},eligible);
    a=b+1;
  }

  // Isolated taps between two same-side packets do not change which
  // fingers may play each chord. Compare the alternating chord anchors
  // separately and limit the auxiliary grant to their named ground downs.
  const auto outer_chord=[&](std::size_t i)->int{
    if(packets[i].notes.size()!=2)return -1;
    const auto v=ordered(packets[i]);
    const auto &tap=s.objects[v[0]],&sky=s.objects[v[1]];
    if(tap.kind!="tap"||sky.kind!="sky"||std::abs(tap.time-sky.time)>2.||
       std::abs(tap.point[0]-sky.point[0])>.5+eps)return -1;
    if(sky.point[0]<0.&&tap.point[0]<.5)return 0;
    if(sky.point[0]>1.&&tap.point[0]>.5)return 1;
    return -1;
  };
  for(std::size_t i=0;i<packets.size();){
    if(outer_chord(i)<0){++i;continue;}
    std::vector<std::size_t> run{i};
    bool intervening_taps=false;
    for(std::size_t j=i+1;j<packets.size();++j){
      const auto p=run.back();
      if(j-p>3||packets[j].t-packets[p].t>240.)break;
      if(packets[j].notes.size()==1&&s.objects[packets[j].notes.front()].kind=="tap")continue;
      if(outer_chord(j)<0||outer_chord(j)==outer_chord(p))break;
      intervening_taps|=j-p>1;
      run.push_back(j);
    }
    i=run.back()+1;
    if(!intervening_taps||run.size()<4)continue;
    std::array<double,2> two{};
    json contacts=json::array(),ids=json::array();
    std::vector<std::size_t> ground_downs;
    double coordination=0.;
    for(std::size_t k=0;k<run.size();++k){
      const auto v=ordered(packets[run[k]]);
      const std::string side=outer_chord(run[k])==0?"L":"R";
      contacts.push_back(ergonomic_contact(s,v[0],side+".thumb"));
      contacts.push_back(ergonomic_contact(s,v[1],side+".index"));
      ids.push_back(s.objects[v[0]].id);ground_downs.push_back(v[0]);
      const auto p=s.objects[v[0]].point,q=s.objects[v[1]].point;
      coordination+=cost.at("extraPressCost").get<double>()*(std::pow(p[0]-q[0],2)+std::pow(p[1]-q[1],2));
      if(!k){
        for(int role:{0,1})for(int hand:{0,1}){
          const double x=s.objects[v[hand^role]].point[0];
          two[role]+=1.+cost.at("entryReachWeight").get<double>()*std::pow(std::max(0.,(hand==0?1.:-1.)*(x-.5)),2);
        }
        continue;
      }
      const auto u=ordered(packets[run[k-1]]);
      std::array<double,2> next{1e99,1e99};
      for(int role:{0,1})for(int old:{0,1}){
        double score=two[old];
        for(int hand:{0,1})score+=edge(s.objects[u[hand^old]],s.objects[v[hand^role]],hand);
        next[role]=std::min(next[role],score);
      }
      two=next;
    }
    const double two_index=std::min(two[0],two[1]);
    const double paired=demands(s,json{{"contacts",contacts}}).at("cost").at("total").get<double>()+coordination;
    if(paired<=.65*two_index)
      emit({{"kind","ergonomic-chord-alternation"},{"minimumDistinctFingers",4},
        {"spanMs",{packets[run.front()].t,packets[run.back()].t+8.}},
        {"sources",ids},{"continuousSources",json::array()},{"downSources",ids},
        {"supportMethod","outer-chord-anchors-with-ground-bridges"},{"twoIndexCost",two_index},
        {"ergonomicCost",paired},{"sameHandSpanCoordinationCost",coordination},
        {"costReductionRatio",1.-paired/two_index},{"candidateContacts",contacts}},ground_downs);
  }

  // E3 compares the globally optimal two-index schedule on each maximal
  // single-note run. Ties prefer fewer redlines, so ordinary triangles cannot
  // acquire a certificate merely because one optimal labelling crosses.
  const auto &e3=judgment::definition("execution").at("fingerPolicySchemeA").at("ergonomic-fast-roll");
  for(std::size_t a=0;a<packets.size();){
    if(packets[a].notes.size()!=1){++a;continue;}std::size_t b=a;
    while(b+1<packets.size()&&packets[b+1].notes.size()==1&&packets[b+1].t-packets[b].t<=e3.at("maximumGapMs").get<double>())++b;
    if(b-a<2){a=b+1;continue;}
    std::vector<std::size_t> run;for(auto k=a;k<=b;++k)run.push_back(packets[k].notes[0]);
    struct State {double cost;int red;int minimumRed;};std::map<std::pair<int,int>,State> dp;dp[{-1,-1}]={0,0,0};
    for(int k=0;k<int(run.size());++k){std::map<std::pair<int,int>,State> next;
      for(const auto &[last,v]:dp)for(int h=0;h<2;++h){int prev=h?last.second:last.first,other=h?last.first:last.second;
        const auto &o=s.objects[run[k]];double c=1+cost.at("entryReachWeight").get<double>()*std::pow(std::max(0.,(h==0?1.:-1.)*(o.point[0]-.5)),2.);int red=v.red;
        if(prev>=0){const auto &q=s.objects[run[prev]];double dt=o.time-q.time,dx=std::abs(o.point[0]-q.point[0]);c=edge(q,o,h);
          bool jack=dt<=e3.at("maximumGapMs").get<double>()&&compat::hypot(o.point[0]-q.point[0],o.point[1]-q.point[1])>=e3.at("jackDistance").get<double>();
          bool cross=false;if(other>=0){double ox=s.objects[run[other]].point[0];cross=(h==0?o.point[0]>ox+e3.at("crossoverSeparation").get<double>():ox>o.point[0]+e3.at("crossoverSeparation").get<double>())&&dx>=e3.at("crossoverJump").get<double>()&&dt<=e3.at("crossoverWindowMs").get<double>();}
          red+=jack||cross;
        }
        auto key=h?std::make_pair(last.first,k):std::make_pair(k,last.second);State n{v.cost+c,red,v.minimumRed+red-v.red};auto it=next.find(key);
        int minimumRed=it==next.end()?n.minimumRed:std::min(n.minimumRed,it->second.minimumRed);
        if(it==next.end()||n.cost<it->second.cost-eps||(std::abs(n.cost-it->second.cost)<=eps&&n.red<it->second.red))next[key]=n;next[key].minimumRed=minimumRed;
      }
      dp=std::move(next);
    }
    int minimumRed=1000000;for(const auto &[k,v]:dp)minimumRed=std::min(minimumRed,v.minimumRed);
    State optimal{1e99,0,0};for(const auto &[k,v]:dp)if(v.cost<optimal.cost-eps||(std::abs(v.cost-optimal.cost)<=eps&&v.red<optimal.red))optimal=v;
    if(!optimal.red||minimumRed==0){a=b+1;continue;}
    struct Roll {double cost;std::vector<int> owners;};
    std::map<std::array<int,4>,Roll> rolls;rolls[{-1,-1,-1,-1}]={0,{}};
    for(int k=0;k<int(run.size());++k){std::map<std::array<int,4>,Roll> next;const auto &o=s.objects[run[k]];int h=o.point[0]<.5?0:1;
      for(const auto &[last,v]:rolls)for(int f:{h,h+2}){int prev=last[f],peer=last[f<2?f+2:f-2];
        if(peer>=0&&std::abs(o.point[0]-s.objects[run[peer]].point[0])>e3.at("maximumWithinHandSpan").get<double>())continue;
        double c=1+cost.at("entryReachWeight").get<double>()*std::pow(std::max(0.,(h==0?1.:-1.)*(o.point[0]-.5)),2.);
        if(prev>=0){const auto &q=s.objects[run[prev]];if(o.time-q.time<=e3.at("maximumGapMs").get<double>()&&compat::hypot(o.point[0]-q.point[0],o.point[1]-q.point[1])>=e3.at("jackDistance").get<double>())continue;c=edge(q,o,h);}
        if(f>=2)c+=cost.at("extraPressCost").get<double>();auto key=last;key[f]=k;auto it=next.find(key);
        if(it==next.end()||v.cost+c<it->second.cost){auto owners=v.owners;owners.push_back(f);next[key]={v.cost+c,std::move(owners)};}
      }
      rolls=std::move(next);
    }
    Roll chosen{1e99,{}};for(const auto &[k,v]:rolls)if(v.cost<chosen.cost)chosen=v;
    json contacts=json::array(),ids=json::array();bool safe=!chosen.owners.empty();double overhead=0;
    if(safe)for(std::size_t k=0;k<run.size();++k){int f=chosen.owners[k];contacts.push_back(ergonomic_contact(s,run[k],std::string(f%2?"R":"L")+(f<2?".index":".thumb")));ids.push_back(s.objects[run[k]].id);}
    double ergo=safe?demands(s,json{{"contacts",contacts}}).at("cost").at("total").get<double>():1e99;
    if(safe&&ergo<=e3.at("maximumCostRatio").get<double>()*optimal.cost)emit({{"kind","ergonomic-fast-roll"},{"minimumDistinctFingers",4},{"spanMs",{packets[a].t,packets[b].t+8}},
      {"sources",ids},{"continuousSources",json::array()},{"downSources",ids},{"twoIndexCost",optimal.cost},{"ergonomicCost",ergo},{"sameHandSpanCoordinationCost",overhead},
      {"costReductionRatio",1-ergo/optimal.cost},{"twoIndexRedlines",optimal.red},{"candidateContacts",contacts}},run);
    a=b+1;
  }

}
}
using namespace grant_detail;
Necessity derive_finger_grants(const judgment::Source &s,bool include_low_carriers){
  Necessity result;if(!s.issues.empty())return result;
  double packet=judgment::definition("techniques").at("taxonomy").at("packetMs");
  const double color_cooldown=judgment::definition("judgment").at("dye").at("maximumCooldownMs");
  std::map<int,std::vector<const judgment::ColorGroup*>> protection_ends;
  for(const auto &g:s.color_groups)if(!s.color_released(s.objects[g.last],g.end))protection_ends[g.color].push_back(&g);
  for(auto &[color,groups]:protection_ends)std::stable_sort(groups.begin(),groups.end(),[](auto a,auto b){return a->end<b->end;});
  std::map<std::size_t,double> protection_spent_at;
  struct MandatoryWindow {std::size_t tick;double lo,hi;};
  std::map<int,std::vector<MandatoryWindow>> mandatory_windows;
  for(const auto &o:s.objects)if(o.kind=="arc"&&!o.auxiliary)for(auto ti:o.ticks){const auto &ws=s.windows(s.ticks[ti]);
    if(!ws.empty())mandatory_windows[int(o.arc.color)].push_back({ti,ws.front()[0],ws.back()[1]});
  }
  for(auto &[color,windows]:mandatory_windows)std::stable_sort(windows.begin(),windows.end(),[](const auto &a,const auto &b){return a.hi<b.hi;});
  // Protection is a stored next-up token, not a timer. An arbitrarily old
  // end remains relevant unless Source proves it could not mint a token or
  // that every two-index execution has since spent it.
  auto unprotected=[&](int color,double begin,double end,const std::vector<std::size_t> &members){
    double previous_spent=-std::numeric_limits<double>::infinity();
    const auto &ends=protection_ends[color];
    // Replay stores ONE boolean next-up token per color, not a stack of
    // tokens from every historical group. Once the latest possible mint has
    // been discharged, an older group cannot leave another token behind.
    // Inspect the latest end in the entire proposed lock, so an end inside
    // that lock is still conservatively rejected.
    auto latest=std::lower_bound(ends.begin(),ends.end(),end+eps,[](auto group,double t){return group->end<t;});
    if(latest==ends.begin())return true;
    // Resolve predecessor witnesses in time order. A pre-end acquisition is
    // useful only AFTER older protection was spent; otherwise that owner can
    // use the older protected up before this end and leave a fresh stored token.
    for(std::size_t gi=0;gi<std::size_t(latest-ends.begin());++gi){const auto &g=*ends[gi];
      bool spent=false;auto cached=protection_spent_at.find(g.last);
      if(cached!=protection_spent_at.end()){previous_spent=cached->second;spent=std::isfinite(previous_spent);}
      else {
      for(std::size_t k=1;k<s.discrete_order.size()&&!spent;++k){
        const auto &x=s.objects[s.discrete_order[k-1]],&y=s.objects[s.discrete_order[k]];
        if(y.time-x.time>packet+eps)continue;
        double lo=1e100,hi=-1e100;bool known=true;
        for(const auto *o:{&x,&y})for(auto ti:o->ticks){const auto &ws=s.windows(s.ticks[ti]);
          if(ws.empty()){known=false;break;}lo=std::min(lo,ws.front()[0]);hi=std::max(hi,ws.back()[1]);}
        if(!known||lo<=g.end+eps)continue;
        if(gi+1<ends.size()&&ends[gi+1]->end<=hi+eps)break;
        // A mandatory same-color acquisition AFTER minting is sufficient as
        // well: either an earlier up already spent this token, or the owner
        // earning this tick must lift for the two fresh downs. Proximity
        // release and intervening group ends are excluded for the whole span.
        // There is deliberately no age/expiry heuristic: tokens do not time out.
        const auto &windows=mandatory_windows[color];
        auto mandatory=std::lower_bound(windows.begin(),windows.end(),lo-eps,[](const auto &w,double t){return w.hi<t;});
        while(mandatory!=windows.begin()&&!spent){
          --mandatory;auto ti=mandatory->tick;const auto &ws=s.windows(s.ticks[ti]);
          if(mandatory->lo>g.end+eps)if(auto geometry=no_release_bound(s,color,mandatory->lo,hi)){
            spent=true;previous_spent=hi;
            result.protection_releases.push_back({{"priorGroupLastSource",s.objects[g.last].id},
              {"mandatoryJudgment",s.ticks[ti].id},{"mandatoryWindows",ws},{"downSources",{x.id,y.id}},
              {"downWindowMs",{lo,hi}},{"spentByMs",hi},{"noProximityRelease",*geometry},
              {"supersededEarlierGroupEnds",gi},{"tokenStorage","single-boolean-per-color"},
              {"method","mandatory-acquisition-then-two-fresh-downs"}});
          }
        }
        if(spent)break;
        // A mandatory acquisition less than one cooldown before the end
        // rules out an unowned stored token at that end. Without a geometric
        // release, two fresh downs subsequently force the owner to lift.
        for(auto oi:g.members)for(auto ti:s.objects[oi].ticks){const auto &ws=s.windows(s.ticks[ti]);
          if(ws.empty()||ws.front()[0]<=std::max(previous_spent,g.end-color_cooldown)+eps||ws.back()[1]>g.end+eps)continue;
          if(auto geometry=no_release_bound(s,color,ws.front()[0],hi)){
            spent=true;previous_spent=hi;
            result.protection_releases.push_back({{"priorGroupLastSource",s.objects[g.last].id},
              {"mandatoryJudgment",s.ticks[ti].id},{"mandatoryWindows",ws},{"downSources",{x.id,y.id}},
              {"downWindowMs",{lo,hi}},{"spentByMs",hi},{"noProximityRelease",*geometry},
              {"supersededEarlierGroupEnds",gi},{"tokenStorage","single-boolean-per-color"},
              {"method","mandatory-pre-end-owner-then-two-fresh-downs"}});
            break;
          }
        }
      }
      protection_spent_at[g.last]=spent?previous_spent:std::numeric_limits<double>::infinity();
      }
      previous_spent=protection_spent_at[g.last];
    }
    const auto &g=**std::prev(latest);
    if(previous_spent<begin-eps)return true;
    json ids=json::array();for(auto oi:members)ids.push_back(s.objects[oi].id);
    json rejected={{"sources",ids},{"color",color},{"requiredFromMs",begin},{"requiredUntilMs",end},{"priorGroupEndMs",g.end},
      {"priorGroupLastSource",s.objects[g.last].id},{"reason","Same-color next-up protection cannot be excluded by Source release witnesses"}};
    if(std::find(result.rejected_control_locks.begin(),result.rejected_control_locks.end(),rejected)==result.rejected_control_locks.end())result.rejected_control_locks.push_back(std::move(rejected));
    return false;
  };
  std::vector<Anchor> anchors;
  for(const auto &group:s.color_groups){const auto &members=group.members;
    double a=std::numeric_limits<double>::infinity(),b=-std::numeric_limits<double>::infinity(),earliest=0;std::size_t first=0,last=0;
    for(auto oi:members)for(auto ti:s.objects[oi].ticks){const auto &windows=s.windows(s.ticks[ti]);if(windows.empty())continue;
      if(windows.back()[1]<a){a=windows.back()[1];earliest=windows.front()[0];first=ti;}
      if(windows.front()[0]>b){b=windows.front()[0];last=ti;}
    }
    if(!(a+eps<b))continue;
    int color=group.color;if(!unprotected(color,earliest,b,members))continue;
    auto geometry=no_release_bound(s,color,earliest,b);
    if(geometry)anchors.push_back({color,a,b,earliest,first,last,members,std::move(*geometry)});
  }
  auto export_lock=[&](const Anchor &anchor){
    json ids=json::array();for(auto oi:anchor.sources)ids.push_back(s.objects[oi].id);
    for(const auto &existing:result.control_locks)
      if(existing.at("firstJudgment")==s.ticks[anchor.first].id&&existing.at("lastJudgment")==s.ticks[anchor.last].id)return;
    result.control_locks.push_back({{"id","control-lock-"+std::to_string(result.control_locks.size())},
      {"scope","registered-contiguous-color-family"},{"color",anchor.color},{"sources",ids},
      {"generationBinding",anchor.global},
      {"requiredSpanMs",{anchor.a,anchor.b}},{"firstJudgment",s.ticks[anchor.first].id},{"lastJudgment",s.ticks[anchor.last].id},
      {"firstWindows",s.windows(s.ticks[anchor.first])},{"lastWindows",s.windows(s.ticks[anchor.last])},
      {"noProximityRelease",anchor.geometry}});
  };
  for(const auto &anchor:anchors)export_lock(anchor);
  auto certificate=[&](const std::vector<std::size_t> &downs,double a,double b,bool include_controls=true){
    double allowed_a=a,allowed_b=b;
    for(auto oi:downs){
      const auto &o=s.objects[oi];
      double last_activation=std::numeric_limits<double>::infinity();
      for(auto ti:o.ticks){
        const auto &windows=s.windows(s.ticks[ti]);if(windows.empty())return;
        if(o.kind=="hold")last_activation=std::min(last_activation,windows.back()[1]);
        else {
          allowed_a=std::min(allowed_a,windows.front()[0]);allowed_b=std::max(allowed_b,windows.back()[1]);
        }
      }
      if(o.kind=="hold")allowed_b=std::max(allowed_b,last_activation);
    }
    std::vector<Anchor> candidates=anchors;
    if(include_controls&&!downs.empty())for(const auto &group:s.color_groups){const auto &members=group.members;
      bool global=false;for(const auto &anchor:anchors)if(anchor.sources==members){global=true;break;}
      if(global)continue;
      std::optional<std::size_t> first,last;double prior=-std::numeric_limits<double>::infinity(),next=std::numeric_limits<double>::infinity();
      for(auto oi:members)for(auto ti:s.objects[oi].ticks){const auto &windows=s.windows(s.ticks[ti]);if(windows.empty())continue;
        if(windows.back()[1]<allowed_a-eps&&windows.back()[1]>prior){prior=windows.back()[1];first=ti;}
        if(windows.front()[0]>allowed_b+eps&&windows.front()[0]<next){next=windows.front()[0];last=ti;}
      }
      if(!first||!last)continue;
      int color=int(s.objects[members.front()].arc.color);double earliest=s.windows(s.ticks[*first]).front()[0];
      if(!unprotected(color,earliest,next,members))continue;
      auto geometry=no_release_bound(s,color,earliest,next);if(!geometry)continue;
      Anchor local{color,prior,next,earliest,*first,*last,members,std::move(*geometry),false};
      export_lock(local);candidates.push_back(std::move(local));
    }
    std::map<int,const Anchor*> locked;
    if(include_controls)for(const auto &anchor:candidates)if(anchor.a<allowed_a-eps&&anchor.b>allowed_b+eps)locked.try_emplace(anchor.color,&anchor);
    if(include_controls&&locked.empty()&&downs.size()>=3)return; // the independent packet core already covers this case
    std::size_t minimum=downs.size()+locked.size();if(minimum<=2)return;
    json sources=json::array(),controls=json::array(),all=json::array();
    for(auto oi:downs){sources.push_back(s.objects[oi].id);all.push_back(s.objects[oi].id);result.eligible_extra_sources.insert(oi);result.extra_limit[oi]=std::max(result.extra_limit[oi],minimum-2);}
    for(auto [color,anchor]:locked){json ids=json::array();for(auto oi:anchor->sources){ids.push_back(s.objects[oi].id);all.push_back(s.objects[oi].id);if(anchor->global){result.eligible_extra_sources.insert(oi);result.extra_limit[oi]=std::max(result.extra_limit[oi],minimum-2);}}
      controls.push_back({{"color",color},{"sources",ids},{"requiredSpanMs",{anchor->a,anchor->b}},
        {"extraEligible",anchor->global},
        {"firstJudgment",s.ticks[anchor->first].id},{"lastJudgment",s.ticks[anchor->last].id},
        {"firstWindows",s.windows(s.ticks[anchor->first])},{"lastWindows",s.windows(s.ticks[anchor->last])},{"noProximityRelease",anchor->geometry}});
    }
    bool routing=!locked.empty()&&minimum<=5;json continuous=json::array(),coverage=json::array();
    for(auto [color,anchor]:locked){
      auto cover=cooldown_cover(s,anchor->sources,anchor->first_possible,allowed_b+eps);
      // A whole-group end can clear cooldown or replenish protection. Neither
      // is silently treated as continuous presence.
      double support_end=allowed_b;
      if(cover)for(const auto &w:cover->at("windows"))support_end=std::max(support_end,w.at("windows").back()[1].get<double>());
      for(const auto &g:s.color_groups)if(g.color==color&&g.end>anchor->first_possible-eps&&g.end<=support_end+eps)routing=false;
      if(!cover)routing=false;else coverage.push_back(*cover);
      if(anchor->global)for(auto oi:anchor->sources)continuous.push_back(s.objects[oi].id);
    }
    result.certificates.push_back({{"id","necessity-"+std::to_string(result.certificates.size())},
      {"kind",routing?"general-continuous-routing":locked.empty()?"distinct-down-no-roll":"contiguous-color-control-and-downs"},
      {"continuousSources",continuous},{"cooldownCoverage",coverage},
      {"physicalLowerBound",routing?"non-releasable-distinct-color-owners-plus-fresh-no-roll-downs":"registered-ordinary-family"},
      {"scope",locked.empty()?"registered-no-roll-family":"registered-contiguous-color-family"},
      {"startMs",a},{"endMs",b},{"minimumDistinctFingers",minimum},{"extraBeyondTwo",minimum-2},
      {"allowedDownIntervalMs",{allowed_a,allowed_b}},
      {"downSources",sources},{"controls",controls},{"sources",all}});
    if(minimum==4&&locked.empty()&&std::all_of(downs.begin(),downs.end(),[&](auto oi){return discrete(s.objects[oi]);})){
      // An opposite-hand index can still cross. Require all four boxes to
      // exclude the opposite auxiliaries before granting a third near digit.
      for(char hand:{'L','R'})if(std::all_of(downs.begin(),downs.end(),[&](auto oi){
        const auto &o=s.objects[oi];
        const auto region=s.region(o,o.time);
        return hand=='L'?region.center[0]+region.radius_x<.25-eps:
          region.center[0]-region.radius_x>.75+eps;
      }))result.certificates.back()["fourDownRingHand"]=std::string(1,hand);
    }
  };
  auto input_order=s.discrete_order;
  for(auto oi:s.hold_objects)if(!s.objects[oi].auxiliary&&!s.objects[oi].ticks.empty())input_order.push_back(oi);
  const bool mirrored=source_search_mirror(s);
  std::stable_sort(input_order.begin(),input_order.end(),[&](auto i,auto j){
    const auto &a=s.objects[i],&b=s.objects[j];
    if(a.time!=b.time)return a.time<b.time;
    if(discrete(a)!=discrete(b))return discrete(a);
    return !discrete(a)&&source_search_key(a,mirrored)<source_search_key(b,mirrored);
  });
  for(std::size_t i=0;i<input_order.size();){
    const double a=s.objects[input_order[i]].time;
    std::vector<std::size_t> downs,holds;
    while(i<input_order.size()&&s.objects[input_order[i]].time<=a+packet){
      auto oi=input_order[i++];
      (discrete(s.objects[oi])?downs:holds).push_back(oi);
    }
    const bool has_discrete=!downs.empty();
    // A single native down can activate overlapping Holds or activate a
    // Hold while consuming a Tap/Sky. Count a Hold only if its input box
    // is disjoint from every down already counted in this packet.
    for(auto oi:holds)if(std::all_of(downs.begin(),downs.end(),[&](auto other){
        return separate_hold_down(s,s.objects[oi],s.objects[other]);
      }))downs.push_back(oi);
    double b=a;for(auto oi:downs)b=std::max(b,s.objects[oi].time);
    if(downs.size()>=3)certificate(downs,a,b,false);
    if(has_discrete)certificate(downs,a,b);
  }
  for(std::size_t i=0;i<anchors.size();++i)for(std::size_t j=i+1;j<anchors.size();++j)for(std::size_t k=j+1;k<anchors.size();++k){
    if(anchors[i].color==anchors[j].color||anchors[i].color==anchors[k].color||anchors[j].color==anchors[k].color)continue;
    double a=std::max({anchors[i].a,anchors[j].a,anchors[k].a}),b=std::min({anchors[i].b,anchors[j].b,anchors[k].b});
    if(a+eps<b)certificate({},(a+b)/2,(a+b)/2);
  }
  // A separate, conservative simulator-family proof: all possible unprotected
  // lift times are covered by a full mandatory window before cooldown expiry.
  struct BudgetGroup {Anchor anchor;std::vector<std::pair<double,double>> windows;};
  std::vector<BudgetGroup> groups;
  for(const auto &g:s.color_groups){
    BudgetGroup bg;auto &a=bg.anchor;a.color=g.color;a.sources=g.members;
    a.a=1e100;a.b=-1e100;a.first_possible=1e100;bool known=true;
    for(auto oi:g.members)for(auto ti:s.objects[oi].ticks){const auto &ws=s.windows(s.ticks[ti]);
      if(ws.size()!=1){known=false;break;}auto w=ws.front();bg.windows.push_back({w[0],w[1]});
      if(w[1]<a.a){a.a=w[1];a.first=ti;a.first_possible=w[0];}
      if(w[0]>a.b){a.b=w[0];a.last=ti;}
    }
    if(!known||a.a+eps>=a.b)continue;
    std::sort(bg.windows.begin(),bg.windows.end());groups.push_back(std::move(bg));
  }
  double cooldown=judgment::definition("judgment").at("dye").at("maximumCooldownMs");
  for(std::size_t i=0;i<groups.size();++i)for(std::size_t j=i;j<groups.size();++j){
    const auto &x=groups[i],&y=groups[j];if(i!=j&&x.anchor.color==y.anchor.color)continue;
    std::vector<const BudgetGroup*> locked{&x};if(i!=j)locked.push_back(&y);
    double a=std::max(x.anchor.a,y.anchor.a),b=std::min(x.anchor.b,y.anchor.b);
    double support=std::min(x.anchor.first_possible,y.anchor.first_possible);
    if(a+eps>=b)continue;int tokens=0;bool sound=true;
    for(const auto *group:locked){int col=group->anchor.color;bool earlier=false;
      for(const auto &g:s.color_groups)if(g.color==col){
        if(g.end<=support+eps)earlier=true;
      }
      tokens+=earlier;
    }if(!sound)continue;
    struct Packet {double a,b;int multiplicity=1;};std::vector<Packet> packets;json downs=json::array();
    for(auto oi:s.discrete_order){const auto &o=s.objects[oi];double lo=o.time-25,hi=o.time+25;
      if(lo<=a+eps||hi>=b-eps)continue;downs.push_back(o.id);
      if(packets.empty()||lo>packets.back().b+eps)packets.push_back({lo,hi});
      else packets.back().b=std::max(packets.back().b,hi);
    }if(packets.empty())continue;
    // Union of (window.end-C, window.start) covers every possible up time
    // from first acquisition to the final excursion. A gap means unknown.
    // Prove only a supported prefix of excursions. Later packets and windows
    // past a group end need not invalidate an earlier complete lower bound.
    double support_end=support;
    while(!packets.empty()){
      sound=true;support_end=support;
      for(const auto *g:locked){double covered=g->anchor.first_possible;
        for(auto [w0,w1]:g->windows){
          if(covered>packets.back().b+eps)break;
          double lo=w1-cooldown;
          if(lo>=covered-eps)break;
          if(w0>covered){covered=w0;support_end=std::max(support_end,w1);}
        }if(covered<packets.back().b+eps)sound=false;
      }
      // Whole-group ends are finite release credits, not a reason to discard
      // every later excursion. One end can either clear one cooldown or mint
      // one next-up token; count both possibilities with the same upper bound.
      if(sound)break;packets.pop_back();
    }
    if(packets.empty())continue;
    downs=json::array();for(auto oi:s.discrete_order){const auto &o=s.objects[oi];double lo=o.time-25,hi=o.time+25;
      if(lo<=a+eps||hi>=b-eps)continue;
      for(auto packet:packets)if(lo>=packet.a-eps&&hi<=packet.b+eps){downs.push_back(o.id);break;}
    }
    auto gx=no_release_bound(s,x.anchor.color,support,support_end),gy=no_release_bound(s,y.anchor.color,support,support_end);
    if(!gx||!gy)continue;
    // Count only no-roll simultaneous inputs inside each complete down interval.
    // Overlapping allowable down intervals form one packet, never extra excursions.
    const double packet_ms=judgment::definition("techniques").at("taxonomy").at("packetMs");
    for(auto &packet:packets)for(auto oi:s.discrete_order){const auto &o=s.objects[oi];
      if(o.time-25<packet.a-eps||o.time+25>packet.b+eps)continue;
      int mult=0;for(auto oj:s.discrete_order){const auto &other=s.objects[oj];
        if(other.time>=o.time-eps&&other.time<=o.time+packet_ms+eps&&other.time-25>=packet.a-eps&&other.time+25<=packet.b+eps)++mult;
      }packet.multiplicity=std::max(packet.multiplicity,mult);
    }
    auto lifts=[&](const Packet &p){return std::max(0,std::min(int(locked.size()),p.multiplicity-(2-int(locked.size()))));};
    json separators=json::array(),multiplicities=json::array();int count=0,required_lifts=0;Packet prev{};bool selected=false;
    for(const auto &packet:packets){
      if(!lifts(packet))continue;
      json witness=json::array();
      if(selected){
        for(const auto *g:locked){
          for(auto [w0,w1]:g->windows)if(w0>prev.b+eps&&w1<packet.a-eps){
            witness.push_back({{"color",g->anchor.color},{"windowMs",{w0,w1}}});break;
          }
        }
        if(witness.size()!=locked.size())continue;
        separators.push_back(witness);
      }
      ++count;required_lifts+=lifts(packet);multiplicities.push_back(packet.multiplicity);prev=packet;selected=true;
    }
    int replenishments=0;
    for(const auto *g:locked)for(const auto &end:s.color_groups)
      if(end.color==g->anchor.color&&end.end>support+eps&&end.end<=support_end+eps)++replenishments;
    if(required_lifts<=tokens+replenishments)continue;
    json controls=json::array(),all=downs,continuous=json::array();
    for(const auto *g:locked){const auto &anchor=g->anchor;json ids=json::array();
      for(auto oi:anchor.sources){ids.push_back(s.objects[oi].id);all.push_back(s.objects[oi].id);continuous.push_back(s.objects[oi].id);
        result.eligible_extra_sources.insert(oi);result.extra_limit[oi]=std::max(result.extra_limit[oi],std::size_t(1));}
      std::size_t last=anchor.first;double last_required=anchor.a;
      for(auto oi:anchor.sources)for(auto ti:s.objects[oi].ticks)for(auto w:s.windows(s.ticks[ti]))
        if(w[1]<=support_end+eps&&w[0]>last_required){last=ti;last_required=w[0];}
      controls.push_back({{"color",anchor.color},{"sources",ids},{"extraEligible",true},
        {"firstJudgment",s.ticks[anchor.first].id},{"lastJudgment",s.ticks[last].id},
        {"requiredSpanMs",{anchor.a,last_required}},{"noProximityRelease",anchor.color==x.anchor.color?*gx:*gy}});
    }
    result.certificates.push_back({{"id","necessity-"+std::to_string(result.certificates.size())},
      {"kind",tokens+replenishments>0?"stored-protection-swap":"protection-budget-excursion-bound"},{"scope","registered-protection-budget-family"},
      {"continuousSources",continuous},{"tokenStorage","single-boolean-per-color"},{"tokenExpiryMs",nullptr},
      {"minimumDistinctFingers",3},{"extraBeyondTwo",1},{"startMs",a},{"endMs",packets.back().b},
      {"supportSpanMs",{support,support_end}},{"simulatorCooldownMs",cooldown},
      {"downSources",downs},{"sources",all},{"controls",controls},
      {"separatedPacketCount",count},{"packetMultiplicities",multiplicities},{"requiredColoredLifts",required_lifts},{"lockedColorCount",locked.size()},{"tokenUpperBound",tokens+replenishments},{"interveningGroupEndBudget",replenishments},{"separatorWindows",separators}});
    for(auto oi:s.discrete_order)if(std::find(downs.begin(),downs.end(),json(s.objects[oi].id))!=downs.end()){
      result.eligible_extra_sources.insert(oi);result.extra_limit[oi]=std::max(result.extra_limit[oi],std::size_t(1));
    }
  }
  forced_touch_certificates(s,result);
  for(auto &proof:result.certificates)proof["basis"]="necessary";
  result.necessary_extra_sources=result.eligible_extra_sources;
  ergonomic_certificates(s,result);
  if(include_low_carriers)low_carrier_under_sky_certificates(s,result);
  dual_arc_certificates(s,result);
  return result;
}

}

namespace arcaea::schedule {
using namespace eda::grant_detail;
bool same_hand_techniques_compliant(const judgment::Source &s,const std::vector<TimelineContact> &contacts){
  bool has_middle=false;for(const auto &c:contacts)if(c.finger.substr(2)=="middle")has_middle=true;
  if(!has_middle)return true;
  std::map<std::string,const judgment::Object*> objects;for(const auto &o:s.objects)objects[o.id]=&o;
  struct Duty {const TimelineContact *contact;const judgment::Object *object;double lo,hi;};
  std::vector<Duty> arcs,grounds;
  for(const auto &c:contacts){
    std::set<std::string> ids(c.sources.begin(),c.sources.end());
    if(c.press)ids.insert(*c.press);
    for(const auto &id:ids){auto it=objects.find(id);if(it==objects.end())continue;const auto &o=*it->second;
      if(o.auxiliary)continue;
      double lo=std::max(c.start,o.time),hi=std::min(c.end,o.kind=="tap"?o.time+8:o.end);
      if(lo>=hi)continue;
      if(o.kind=="arc")arcs.push_back({&c,&o,lo,hi});
      if(o.kind=="tap"||o.kind=="hold")grounds.push_back({&c,&o,lo,hi});
    }
  }
  for(const auto &m:grounds){auto finger=m.contact->finger;if(finger.substr(2)!="middle")continue;
    for(std::size_t i=0;i<arcs.size();++i){const auto &a=arcs[i];double lo=std::max(m.lo,a.lo),hi=std::min(m.hi,a.hi);if(lo>=hi)continue;
      if(a.contact->finger[0]!=finger[0])continue;
      for(std::size_t j=i+1;j<arcs.size();++j){const auto &b=arcs[j];
        if(b.contact->finger[0]==finger[0]&&a.contact!=b.contact&&std::max(lo,b.lo)<std::min(hi,b.hi))return false;
      }
      auto carrier=a.contact->finger;
      if(carrier[0]!=finger[0]||carrier.substr(2)!="thumb")continue;
      for(const auto &g:grounds)if(g.contact->finger==std::string(1,finger[0])+".index"&&std::max(lo,g.lo)<std::min(hi,g.hi))return false;
    }
  }
  return true;
}
bool same_hand_techniques_compliant(const judgment::Source &s,const json &plan){
  const auto &contacts=plan.at("contacts");
  if(std::none_of(contacts.begin(),contacts.end(),[](const auto &c){
    const auto &finger=c.at("finger").template get_ref<const std::string &>();
    return finger.size()>=3&&std::string_view(finger).substr(2)=="middle";
  }))return true;
  return same_hand_techniques_compliant(s,geometry_contacts(plan,true));
}
bool same_hand_pair_geometry_compliant(const std::string &f,const judgment::Point &a,
    const std::string &g,const judgment::Point &b,bool index_active,bool thumb_arc){return pair_geometry(f,a,g,b,index_active,thumb_arc);}
bool same_hand_pair_geometry_compliant(const std::string &f,const judgment::Point &a,
    const std::string &g,const judgment::Point &b,bool index_active){return pair_geometry(f,a,g,b,index_active);}
bool same_hand_geometry_compliant(const json &plan){return same_hand_geometry(plan);}
bool same_hand_geometry_compliant(const json &plan,const judgment::Source *source){return same_hand_geometry(plan,source);}

}

namespace arcaea::schedule {
std::string required_arc_hand(int color){
  const auto &hands=eda::TechfileView{}.execution_rules().at("arcHandAssignment").at("colorToHand");
  auto key=std::to_string(color);return hands.contains(key)?hands.at(key).get<std::string>():std::string();
}
bool arc_hand_color_preferred(const judgment::Object &o,const std::string &finger){
  if(o.kind!="arc")return true;auto hand=required_arc_hand(int(o.arc.color));
  return hand.empty()||(!finger.empty()&&finger.substr(0,1)==hand);
}
bool arc_hand_allowed(const judgment::Object &o,const std::string &finger){
  const auto bound=solve_tool_finger(o);if(!bound.empty())return bound==finger;
  return arc_hand_color_preferred(o,finger);
}
bool arc_hand_allowed_at(const judgment::Object &o,const std::string &finger,bool native_color_released){
  return o.kind!="arc"||native_color_released||arc_hand_color_preferred(o,finger);
}
bool arc_hand_candidate_allowed(const judgment::Source &s,const judgment::Object &o,const std::string &finger,double clock){
  const auto bound=solve_tool_finger(o);if(!bound.empty())return bound==finger;
  return arc_hand_color_preferred(o,finger)||(o.kind=="arc"&&s.color_released(o,clock));
}

}
