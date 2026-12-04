#include "arcaea/execution/motion_frame.hpp"
#include "arcaea/execution/robustness.hpp"
#include "arcaea/execution/local_roles.hpp"
#include "arcaea/execution/event_identity.hpp"
#include "arcaea/execution/contact_scope.hpp"
#include "arcaea/execution/policy.hpp"
#include "arcaea/execution/solver_profile.hpp"
#include "arcaea/execution/invocations.hpp"
#include "arcaea/execution/schedule.hpp"
#include "arcaea/execution/control_roles.hpp"
#include "arcaea/execution/repair.hpp"
#include "arcaea/execution/repair_budget.hpp"
#include "arcaea/execution/motion.hpp"
#include "arcaea/execution/stage2_transactions.hpp"
#include <algorithm>
#include <iostream>
#include <cstdlib>
#include <cmath>
#include <limits>
#include <functional>
#include <numeric>
#include <optional>

namespace arcaea::schedule {
namespace {
constexpr double eps=1e-7;
bool discrete(const judgment::Object &o){return o.kind=="tap"||o.kind=="sky";}
// Whole-control proposals retain their hand restriction at every required tick.
// Local visits below check their own actual candidate clock instead.
bool arc_candidate_span(const judgment::Source &s,const judgment::Object &o,const std::string &finger,double begin,double end){
  for(auto ti:o.ticks){double t=s.ticks[ti].time;if(t>=begin&&t<=end&&!arc_hand_candidate_allowed(s,o,finger,t))return false;}
  return true;
}
struct Anchor {int color;double a,b,first_possible;std::size_t first,last;std::vector<std::size_t> sources;json geometry;bool global=true;};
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
bool ergonomic_separate(const judgment::Source &s,const judgment::Object &a,const judgment::Object &b,double lo,double hi,int depth=0){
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
// Every path is piecewise affine. Axis bounds and outward order therefore
// need only the union of motion knots and the relevant index calendar edges.
bool pair_geometry(const std::string &f,const judgment::Point &a,
    const std::string &g,const judgment::Point &b,bool index_active){
  if(f[0]!=g[0])return true;
  if(f==g)return false;
  constexpr double lane=.5;
  static const double sky=[](){const auto &geometry=judgment::definition("judgment").at("geometry");
    return (geometry.at("affYOffset").get<double>()+geometry.at("affYScale").get<double>())/geometry.at("analyzerUnitScale").get<double>();}();
  const auto u=f.substr(2),v=g.substr(2);
  const double dx=std::abs(a[0]-b[0]),dy=std::abs(a[1]-b[1]);
  auto outside=[&](double outer,double inner){return f[0]=='L'?outer<=inner+eps:outer>=inner-eps;};
  if(u=="ring"||v=="ring"){
    if(dx>2*lane+eps||dy>2*sky+eps)return false;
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
bool same_hand_geometry(const json &plan){
  auto point=[](const json &c,double t){const auto &path=c.at("path");
    auto it=std::upper_bound(path.begin(),path.end(),t,[](double t,const json &k){return t<k.at("timeMs").get<double>();});
    if(it==path.begin())return path.front().at("point").get<judgment::Point>();
    if(it==path.end())return path.back().at("point").get<judgment::Point>();
    auto prev=std::prev(it);double u=(t-prev->at("timeMs").get<double>())/(it->at("timeMs").get<double>()-prev->at("timeMs").get<double>());
    auto a=prev->at("point").get<judgment::Point>(),b=it->at("point").get<judgment::Point>();return judgment::Point{a[0]+u*(b[0]-a[0]),a[1]+u*(b[1]-a[1])};};
  std::vector<const json*> ordered;std::map<char,std::vector<const json*>> indices;
  for(const auto &c:plan.at("contacts")){
    auto f=c.at("finger").get<std::string>();
    if(c.at("path").empty()||f.size()<3)return false;
    ordered.push_back(&c);if(f.substr(2)=="index")indices[f[0]].push_back(&c);
  }
  std::stable_sort(ordered.begin(),ordered.end(),[](auto a,auto b){return a->at("startMs").template get<double>()<b->at("startMs").template get<double>();});
  for(std::size_t i=0;i<ordered.size();++i)for(std::size_t j=i+1;j<ordered.size();++j){
    const auto &left=*ordered[i],&right=*ordered[j];
    double lo=right.at("startMs"),hi=std::min(left.at("endMs").get<double>(),right.at("endMs").get<double>());
    if(lo>=left.at("endMs").get<double>())break;
    if(lo>=hi)continue;
    auto f=left.at("finger").get<std::string>(),g=right.at("finger").get<std::string>();if(f[0]!=g[0])continue;
    if(f==g)return false;
    std::vector<double> times{lo,hi};for(const auto *c:{&left,&right})for(const auto &k:c->at("path")){double t=k.at("timeMs");if(t>lo&&t<hi)times.push_back(t);}
    const bool independent=(f.substr(2)=="thumb"&&g.substr(2)=="middle")||(f.substr(2)=="middle"&&g.substr(2)=="thumb");
    if(independent)for(const auto *c:indices[f[0]])for(const char *key:{"startMs","endMs"}){double t=c->at(key);if(t>lo&&t<hi)times.push_back(t);}
    std::sort(times.begin(),times.end());times.erase(std::unique(times.begin(),times.end()),times.end());
    for(std::size_t k=1;k<times.size();++k){double mid=times[k-1]+(times[k]-times[k-1])/2;
      bool index_active=false;if(independent)for(const auto *c:indices[f[0]])if(c->at("startMs").get<double>()<=mid&&c->at("endMs").get<double>()>mid){index_active=true;break;}
      for(double t:{times[k-1],times[k]})if(!pair_geometry(f,point(left,t),g,point(right,t),index_active))return false;
    }
  }
  return true;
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
      if(proof.at("kind")=="ergonomic-concurrent-occupancy"&&!discrete(s.objects[oi]))continue;
      result.eligible_extra_sources.insert(oi);result.thumb_only_extra_sources.insert(oi);
      result.extra_limit[oi]=std::max(result.extra_limit[oi],proof["extraBeyondTwo"].get<std::size_t>());
    }
    if(proof.contains("continuousSources")&&!proof.at("continuousSources").empty()){
      bool holds=true;for(const auto &id:proof.at("continuousSources"))for(const auto &o:s.objects)if(o.id==id&&o.kind!="hold")holds=false;
      if(holds)proof["family"]="hold-only-locks";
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
      for(auto i:s.discrete_order)if(s.objects[i].time>begin&&s.objects[i].time<end){downs.push_back(s.objects[i].id);all.push_back(s.objects[i].id);eligible.push_back(i);}
      emit({{"kind","ergonomic-sustained-overlap"},{"minimumDistinctFingers",std::min(4,int(signature.size()))},{"spanMs",{begin,end}},
        {"sources",all},{"continuousSources",ids},{"controlChains",chains},{"downSources",downs}},eligible);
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
  struct SubsetSupport {double begin=0,end=0;std::set<std::size_t> covered;};
  using Subset=std::vector<std::size_t>;
  std::map<Subset,SubsetSupport> subset_support;
  auto flush_subset=[&](const Subset &tracks,const SubsetSupport &w){
    if(w.end-w.begin<minimum_span-eps)return;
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
    for(auto i:s.discrete_order)if(s.objects[i].time>w.begin&&s.objects[i].time<w.end){downs.push_back(s.objects[i].id);all.push_back(s.objects[i].id);eligible.push_back(i);}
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
        auto [it,inserted]=subset_support.emplace(key,SubsetSupport{lo,hi,{}});auto &w=it->second;
        if(!inserted&&std::abs(w.end-lo)>eps){flush_subset(key,w);w=SubsetSupport{lo,hi,{}};}
        w.end=hi;for(auto index:indices)w.covered.insert(units[index].first);seen.insert(key);
      };
      for(std::size_t i=0;i<units.size()&&seen.size()<maximum_subsets&&comparisons<maximum_comparisons;++i)
        for(std::size_t j=i+1;j<units.size()&&seen.size()<maximum_subsets&&comparisons<maximum_comparisons;++j)if(apart(i,j))
          for(std::size_t l=j+1;l<units.size()&&seen.size()<maximum_subsets&&comparisons<maximum_comparisons;++l)if(apart(i,l)&&apart(j,l)){
            record({i,j,l});
            for(std::size_t m=l+1;m<units.size()&&seen.size()<maximum_subsets&&comparisons<maximum_comparisons;++m)
              if(apart(i,m)&&apart(j,m)&&apart(l,m))record({i,j,l,m});
          }
      for(auto it=subset_support.begin();it!=subset_support.end();)if(!seen.count(it->first)){flush_subset(it->first,it->second);it=subset_support.erase(it);}else ++it;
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
          if(discrete_merges_with_onset(s.objects[di],s.objects[oi])){onset_used[ci]=true;merged=true;break;}
        }
        if(merged)break;
      }
      if(!merged)unmerged_downs.push_back(di);
    }
    const auto count=independent.size();
    if(!((count>=1&&unmerged_downs.size()>=2&&count+unmerged_downs.size()>2)||(count>=2&&!unmerged_downs.empty())))continue;
    json ids=json::array(),ds=json::array(),all=json::array();std::vector<std::size_t> eligible;
    for(const auto &control:independent)for(auto oi:control.members){ids.push_back(s.objects[oi].id);all.push_back(s.objects[oi].id);eligible.push_back(oi);}
    // Once a genuine >=3-finger chord is proven by unmerged counts, every down
    // in the packet (including onset-merged taps on Arc heads) is eligible to
    // be pressed by one of the certified fingers without double-counting.
    for(auto oi:downs){ds.push_back(s.objects[oi].id);all.push_back(s.objects[oi].id);eligible.push_back(oi);}
    json controls=json::array();
    for(const auto &control:independent){json sources=json::array();for(auto oi:control.members)sources.push_back(s.objects[oi].id);
      controls.push_back({{"sources",sources},{"nominalSupport",{t,t+pure}},{"extraEligible",false}});
    }
    emit({{"kind","ergonomic-concurrent-occupancy"},{"minimumDistinctFingers",std::min(5,int(independent.size()+unmerged_downs.size()))},
      {"spanMs",{lo,hi}},{"sources",all},{"continuousSources",ids},{"downSources",ds},
      {"continuousCount",independent.size()},{"discreteCount",unmerged_downs.size()},{"controls",controls}},eligible);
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

// Joint certified portfolio: index carriers own exclusive color corridors,
// while one thumb visits the certified Hold windows. No existing auxiliary
// episode is relabelled. Every proposal is independently replayed as a whole.
} // namespace
bool same_hand_techniques_compliant(const judgment::Source &s,const json &plan){
  bool has_middle=false;for(const auto &c:plan.at("contacts"))if(c.at("finger").get<std::string>().substr(2)=="middle")has_middle=true;
  if(!has_middle)return true;
  std::map<std::string,const judgment::Object*> objects;for(const auto &o:s.objects)objects[o.id]=&o;
  struct Duty {const json *contact;const judgment::Object *object;double lo,hi;};
  std::vector<Duty> arcs,grounds;
  for(const auto &c:plan.at("contacts")){
    std::set<std::string> ids;for(const auto &id:c.value("sources",json::array()))ids.insert(id);
    if(!c.at("pressSource").is_null())ids.insert(c.at("pressSource"));
    for(const auto &id:ids){auto it=objects.find(id);if(it==objects.end())continue;const auto &o=*it->second;
      if(o.auxiliary)continue;
      double lo=std::max(c.at("startMs").get<double>(),o.time),hi=std::min(c.at("endMs").get<double>(),o.kind=="tap"?o.time+8:o.end);
      if(lo>=hi)continue;
      if(o.kind=="arc")arcs.push_back({&c,&o,lo,hi});
      if(o.kind=="tap"||o.kind=="hold")grounds.push_back({&c,&o,lo,hi});
    }
  }
  for(const auto &m:grounds){auto finger=m.contact->at("finger").get<std::string>();if(finger.substr(2)!="middle")continue;
    for(std::size_t i=0;i<arcs.size();++i){const auto &a=arcs[i];double lo=std::max(m.lo,a.lo),hi=std::min(m.hi,a.hi);if(lo>=hi)continue;
      if(a.contact->at("finger").get<std::string>()[0]!=finger[0])continue;
      for(std::size_t j=i+1;j<arcs.size();++j){const auto &b=arcs[j];
        if(b.contact->at("finger").get<std::string>()[0]==finger[0]&&a.contact!=b.contact&&std::max(lo,b.lo)<std::min(hi,b.hi))return false;
      }
      auto carrier=a.contact->at("finger").get<std::string>();
      if(carrier[0]!=finger[0]||carrier.substr(2)!="thumb")continue;
      for(const auto &g:grounds)if(g.contact->at("finger")==std::string(1,finger[0])+".index"&&std::max(lo,g.lo)<std::min(hi,g.hi))return false;
    }
  }
  return true;
}
bool same_hand_pair_geometry_compliant(const std::string &f,const judgment::Point &a,
    const std::string &g,const judgment::Point &b,bool index_active){return pair_geometry(f,a,g,b,index_active);}
bool same_hand_geometry_compliant(const json &plan){return same_hand_geometry(plan);}
namespace {
// A missed ground down can start a connected Arc carrier. Keep that index
// down through the colour group while the displaced discrete inputs use
// their own Source-authorized thumb episodes and real judgment windows.
std::optional<json> recover_ground_entry_carrier(const judgment::Source &s,const json &old,
                                                const Necessity &necessity,int &checks){
  if(legacy_endpoint_diagnostics())return {};
  std::set<std::string> blocked,missing;
  const auto &before=old.at("report");
  for(const auto &e:before.at("issues")){
    if(e.at("rule")=="E006")blocked.insert(e.at("sources")[0]);
    if(e.at("rule")=="E001")missing.insert(e.at("sources")[0]);
  }
  if(blocked.empty()||missing.empty())return {};
  std::map<std::string,std::size_t> ids;
  for(std::size_t i=0;i<s.objects.size();++i)ids.emplace(s.objects[i].id,i);
  const double dwell=judgment::definition("techniques").at("necessaryPress").at("maximumEpisodeMs");
  const auto &consumed=before.at("timelineAudit").at("physicalInputConsumptions");
  for(const auto &proof:necessity.certificates){
    if(proof.value("kind","")!="general-continuous-routing"||proof.value("basis","")!="necessary")continue;
    for(const auto &control:proof.at("controls")){
      const auto &chain=control.at("sources");if(chain.size()<2)continue;
      const auto &root=s.objects[ids.at(chain.front())],&last=s.objects[ids.at(chain.back())];
      if(!blocked.count(root.id)||root.kind!="arc"||root.auxiliary||last.end<=root.time)continue;
      auto hand=required_arc_hand(int(root.arc.color)),index=hand+".index",thumb=hand+".thumb";
      std::set<std::string> duties;double end=root.time;bool linear=true;
      for(const auto &id:chain){const auto &o=s.objects[ids.at(id)];
        if(o.kind!="arc"||o.auxiliary||o.arc.color!=root.arc.color||std::abs(o.time-end)>eps||
           !arc_candidate_span(s,o,index,o.time,o.end)){linear=false;break;}
        duties.insert(o.id);end=o.end;
      }
      if(!linear)continue;
      for(const auto &id:missing){
        const auto &tap=s.objects[ids.at(id)];
        if(tap.kind!="tap"||tap.time<root.time||tap.time>root.time+dwell||
           !s.accepts(root,tap.point,tap.time))continue;
        auto trial=old;std::vector<std::size_t> pulses;
        bool supported=true;
        for(std::size_t ci=0;ci<old.at("contacts").size();++ci){
          const auto &original=old.at("contacts")[ci];
          if(original.at("finger")!=index||original.at("endMs").get<double>()<=tap.time||
             original.at("startMs").get<double>()>=end)continue;
          auto press=original.at("pressSource");
          if(!press.is_string()||!ids.count(press)||!discrete(s.objects[ids.at(press)])||
             !necessity.eligible_extra_sources.count(ids.at(press))){supported=false;break;}
          for(const auto &d:original.at("sources"))if(d!=press&&!duties.count(d)){supported=false;break;}
          if(!supported)break;
          auto &c=trial["contacts"][ci];const double down=c.at("startMs");
          auto point=c.at("path").front().at("point");c["finger"]=thumb;c["sources"]=json::array({press});c["endMs"]=down+dwell;
          c["path"]=json::array({json{{"timeMs",down},{"point",point}},json{{"timeMs",down+dwell},{"point",point}}});
          pulses.push_back(ci);
        }
        if(!supported||pulses.empty())continue;
        auto carrier=ergonomic_contact(s,ids.at(id),index);
        carrier["id"]="ground-Arc-entry-"+tap.id;
        if(std::any_of(old.at("contacts").begin(),old.at("contacts").end(),[&](const auto &c){return c.at("id")==carrier.at("id");}))continue;
        carrier["endMs"]=end;carrier["method"]="ground-down-connected-Arc";
        for(const auto &d:chain){
          const auto &o=s.objects[ids.at(d)];carrier["sources"].push_back(d);
          for(double t=std::max(o.time,carrier.at("path").back().at("timeMs").get<double>()+4);t<o.end;t+=4)
            carrier["path"].push_back({{"timeMs",t},{"point",s.target(o,t)}});
          if(carrier.at("path").back().at("timeMs").get<double>()<o.end)
            carrier["path"].push_back({{"timeMs",o.end},{"point",s.target(o,o.end)}});
        }
        trial["contacts"].push_back(carrier);
        // Separate two coincident real downs by one pulse duration,
        // splitting the shift so both retain interior temporal margin.
        for(auto it=pulses.rbegin();it!=pulses.rend();++it)for(double shift:{0.,-dwell/2,dwell/2}){
          if(checks>=8||repair_work_exhausted())return {};
          auto proposal=trial;auto &pulse=proposal["contacts"][*it];
          std::map<std::string,double> clock_changes;
          auto retime=[&](json &c,double offset){
            clock_changes[c.at("id")]=offset;
            for(auto key:{"startMs","endMs"})c[key]=c.at(key).get<double>()+offset;
            for(auto &k:c["path"])k["timeMs"]=k.at("timeMs").get<double>()+offset;
          };
          if(shift!=0){
            auto &contacts=proposal["contacts"];const double t=pulse.at("startMs");
            auto peer=std::find_if(contacts.begin(),contacts.end(),[&](const json &c){
              return c.at("id")!=pulse.at("id")&&!c.at("pressSource").is_null()&&
                c.at("finger").get<std::string>().substr(2)=="thumb"&&c.at("startMs")==t&&
                c.at("sources").is_array()&&c.at("sources").size()==1&&c.at("sources")[0]==c.at("pressSource")&&
                c.at("endMs").get<double>()-t<=dwell+eps;
            });
            if(peer==contacts.end())continue;
            retime(*peer,-shift);retime(pulse,shift);
          }
          if(!same_hand_geometry(proposal)||!same_hand_techniques_compliant(s,proposal))continue;
          repair_checkpoint();++checks;auto r=check(s,proposal);
          if(!replay_repair_progress(before,r,{}))continue;
          std::multiset<std::string> rows;
          for(const auto &row:r.at("timelineAudit").at("physicalInputConsumptions"))rows.insert(row.dump());
          bool intact=true;for(auto row:consumed){
            auto moved=clock_changes.find(row.at("contact"));
            if(moved!=clock_changes.end())row["timeMs"]=row.at("timeMs").get<double>()+moved->second;
            auto found=rows.find(row.dump());if(found==rows.end()){intact=false;break;}rows.erase(found);
          }
          if(!intact||rows.size()!=1||json::parse(*rows.begin()).at("source")!=tap.id)continue;
          proposal["report"]=r;auto policy=finger_policy(s,proposal,necessity);
          if(!policy.at("fingerScopeSupported").get<bool>()||!policy.at("sameHandGeometryCompliant").get<bool>()||
             !continuous_red_repair_admitted(s,old,proposal))continue;
          std::map<std::string,double> old_failures;
          for(const auto &w:failing_touch_area_witnesses(s,old,before))old_failures[w.at("judgment")]=w.at("stability");
          bool stable=true;
          for(const auto &w:failing_touch_area_witnesses(s,proposal,r)){
            auto f=old_failures.find(w.at("judgment"));
            if(f==old_failures.end()||w.at("stability").get<double>()+eps<f->second){stable=false;break;}
          }
          if(!stable)continue;
          proposal["fingerPolicy"]=std::move(policy);proposal["measurements"]=demands(s,proposal);
          proposal["ergonomicCandidateAudit"].push_back({{"method","ground-down-connected-Arc"},{"certificateId",proof.at("id")},{"input",tap.id},{"usedInPlan",true}});
          return proposal;
        }
      }
    }
  }
  return {};
}
}
json certified_arc_carriers(const judgment::Source &s,const json &input,const Necessity &necessity){
  auto best=input;json audit=input.value("ergonomicCandidateAudit",json::array());
  auto ledger=[](const json &r,const char *field,const char *key){std::set<std::string> v;for(const auto &h:r.at(field))v.insert(h.at(key));return v;};
  auto risks=[](const json &r){std::set<std::string> v;if(red_repair_phase)return v;for(const auto &w:r.at("warnings"))if(w.at("rule")=="T002")v.insert(w.at("judgment"));return v;};
  const double phase=judgment::definition("techniques").at("margin").at("phaseMs");
  // Applied means that an actual auxiliary episode uses a proof; it does not
  // mean that every Source in that proof was completed. Close the remaining
  // continuous Sources individually, including proofs with >4 raw segments.
  std::set<std::string> pending;
  for(const auto &e:best.at("report").at("issues"))if(e.at("rule")=="E001")pending.insert(e.at("sources")[0]);
  // Base-index visits need no extra-finger evidence. Dedicated auxiliary
  // carriers below still require their own Source certificate.
  if(pending.empty())return best;
  // Without a certified control family, leave the ordinary complete closure
  // its original proposal order and budget. This visitor closes one final
  // continuous judgment after other legality errors are resolved, rather than
  // replacing an early many-Source or many-judgment itinerary.
  if(necessity.certificates.empty()&&(pending.size()!=1||best.at("report").at("issues").size()!=1||
      !best.at("report").at("timelineAudit").at("ambiguities").empty()))return best;
  int local_checks=0;
  try{
  if(auto recovered=recover_ground_entry_carrier(s,best,necessity,local_checks))return *recovered;
  std::vector<std::size_t> source_order(s.objects.size());std::iota(source_order.begin(),source_order.end(),0);
  const bool reflected=source_search_mirror(s);
  std::stable_sort(source_order.begin(),source_order.end(),[&](auto a,auto b){return source_search_key(s.objects[a],reflected)<source_search_key(s.objects[b],reflected);});
  for(auto oi:source_order){const auto &o=s.objects[oi];
    if(local_checks>=8||repair_work_exhausted()||solve_expired(2))break;
    if(!pending.count(o.id)||(o.kind!="hold"&&o.kind!="arc"))continue;
    const json *proof=nullptr;
    for(const auto &p:necessity.certificates)if(continuous_certificate(p)&&
        std::find(p.at("continuousSources").begin(),p.at("continuousSources").end(),json(o.id))!=p.at("continuousSources").end()){proof=&p;break;}
    auto point_at=[](const json &c,double t){const auto &path=c.at("path");
      auto it=std::upper_bound(path.begin(),path.end(),t,[](double x,const json &k){return x<k.at("timeMs").get<double>();});
      if(it==path.begin())return path.front().at("point").get<judgment::Point>();if(it==path.end())return path.back().at("point").get<judgment::Point>();
      const auto &a=*std::prev(it),&b=*it;double u=(t-a.at("timeMs").get<double>())/(b.at("timeMs").get<double>()-a.at("timeMs").get<double>());
      auto x=a.at("point").get<judgment::Point>(),y=b.at("point").get<judgment::Point>();return judgment::Point{x[0]+u*(y[0]-x[0]),x[1]+u*(y[1]-x[1])};};
    const auto old=best;
    auto oldhits=ledger(old.at("report"),"judgmentHits","judgment");
    auto admissible=[&](json &p){
      if(!same_hand_geometry(p)||!same_hand_techniques_compliant(s,p))return false;
      p["report"]=check(s,p);++local_checks;
      auto hits=ledger(p.at("report"),"judgmentHits","judgment");
      if(hits.size()<=oldhits.size()||!std::includes(hits.begin(),hits.end(),oldhits.begin(),oldhits.end())||
         !replay_repair_progress(old.at("report"),p.at("report"),hits)||
         !continuous_red_repair_admitted(s,old,p))return false;
      auto policy=finger_policy(s,p,necessity);
      if(!policy.at("fingerScopeSupported").get<bool>()||!policy.at("sameHandGeometryCompliant").get<bool>())return false;
      p["fingerPolicy"]=std::move(policy);return true;
    };
    // Complete one residual connected Source on its already acquired,
    // Source-certified carrier before searching for an unrelated new down.
    // The old physical episode/prefix remains exact and the normal replay,
    // capacity, actual-hand and motion gates still admit the complete result.
    const bool terminal=old.at("report").at("timelineAudit").at("ambiguities").empty()&&
      std::all_of(old.at("report").at("issues").begin(),old.at("report").at("issues").end(),[](const auto &e){return e.at("rule")=="E001";});
    // A predecessor can need a shared Hold/Arc prefix before the later
    // four-control span authorizes the ordinary dedicated carrier. Transfer
    // the existing continuous suffix to the index and its pure ground calendar
    // to the thumb; never add a fourth controller to an unproved prefix.
    if(terminal&&o.kind=="arc"&&!o.auxiliary){
      std::vector<std::size_t> prefix{oi};bool prefix_valid=true;
      while(prefix.size()<128){std::vector<std::size_t> next;for(auto n:s.objects[prefix.back()].successors)if(pending.count(s.objects[n].id)&&s.objects[n].kind=="arc"&&!s.objects[n].auxiliary&&s.objects[n].arc.color==o.arc.color)next.push_back(n);
        if(next.empty())break;if(next.size()!=1||std::find(prefix.begin(),prefix.end(),next.front())!=prefix.end()){prefix_valid=false;break;}prefix.push_back(next.front());}
      for(const auto &id:pending)if(std::none_of(prefix.begin(),prefix.end(),[&](auto n){return s.objects[n].id==id;}))prefix_valid=false;
      const json *role_proof=nullptr;for(const auto &p:necessity.certificates)if(continuous_certificate(p))for(auto n:prefix)if(std::find(p.at("continuousSources").begin(),p.at("continuousSources").end(),json(s.objects[n].id))!=p.at("continuousSources").end())role_proof=&p;
      auto find_object=[&](const json &id)->const judgment::Object*{for(const auto &v:s.objects)if(v.id==id)return &v;return nullptr;};
      auto pure_hold=[&](const json &c){if(!c.at("pressSource").is_null()||c.at("sources").empty())return false;auto v=find_object(c.at("sources")[0]);if(!v||v->kind!="hold")return false;
        for(const auto &id:c.at("sources")){auto q=find_object(id);if(!q||q->kind!="hold"||compat::hypot(q->point[0]-v->point[0],q->point[1]-v->point[1])>eps)return false;}
        for(const auto &k:c.at("path"))if(compat::hypot(k.at("point")[0].template get<double>()-v->point[0],k.at("point")[1].template get<double>()-v->point[1])>eps)return false;
        for(const auto &h:old.at("report").at("judgmentHits"))if(h.at("contact")==c.at("id")){auto q=find_object(h.at("source"));if(!q||q->kind!="hold"||compat::hypot(q->point[0]-v->point[0],q->point[1]-v->point[1])>eps)return false;}return true;};
      bool shared_done=false;
      for(std::size_t ai=0;prefix_valid&&role_proof&&ai<old.at("contacts").size()&&!shared_done&&local_checks<8;++ai){const auto &carrier=old.at("contacts")[ai];auto thumb=carrier.at("finger").get<std::string>();
        if((thumb!="L.thumb"&&thumb!="R.thumb")||!carrier.at("pressSource").is_null()||std::abs(carrier.at("startMs").get<double>()-s.objects[prefix.back()].end)>eps||carrier.at("endMs").get<double>()-o.time>16000)continue;
        std::string index=thumb.substr(0,1)+".index";bool connected=false,pure=true;
        for(const auto &id:carrier.at("sources")){auto v=find_object(id);if(!v||v->kind!="arc"||v->auxiliary||v->arc.color!=o.arc.color)pure=false;
          if(v&&std::find(s.objects[prefix.back()].successors.begin(),s.objects[prefix.back()].successors.end(),std::size_t(v-s.objects.data()))!=s.objects[prefix.back()].successors.end())connected=true;}
        for(auto n:prefix)if(!arc_candidate_span(s,s.objects[n],index,s.objects[n].time,s.objects[n].end))pure=false;
        for(const auto &h:old.at("report").at("judgmentHits"))if(h.at("contact")!=carrier.at("id")&&std::any_of(prefix.begin(),prefix.end(),[&](auto n){return h.at("source")==s.objects[n].id;}))pure=false;
        if(!pure||!connected)continue;
        double seam=carrier.at("startMs"),finish=carrier.at("endMs");
        for(std::size_t gi=0;gi<old.at("contacts").size()&&!shared_done&&local_checks<8;++gi){const auto &ground=old.at("contacts")[gi];
          if(ground.at("finger")!=index||!pure_hold(ground)||ground.at("startMs").get<double>()>o.time||ground.at("endMs").get<double>()<=seam+phase)continue;
          const auto &hold=*find_object(ground.at("sources")[0]);std::vector<std::size_t> switched;bool valid=true;
          for(std::size_t j=0;j<old.at("contacts").size();++j){const auto &c=old.at("contacts")[j];if(j==gi||c.at("finger")!=index||c.at("startMs").get<double>()>=finish||c.at("endMs").get<double>()<=seam)continue;
            if(c.at("startMs").get<double>()<seam||c.at("endMs").get<double>()>finish||!pure_hold(c)){valid=false;break;}switched.push_back(j);}
          if(!valid||o.ticks.empty())continue;
          const auto &ta=judgment::definition("execution").at("motionReview").at("touchAreaStability");double radius=ta.at("radiusFraction"),threshold=ta.at("minimumStability");
          const double rx=1.9/8.5,ry=2.5/8.5,top=(1+4.5*.4)/8.5;
          auto root=s.target(o,o.time);judgment::Point shared{std::clamp(root[0],hold.point[0]-.25*(1-radius),hold.point[0]+.25*(1-radius)),std::min(root[1],top-ry*radius)};
          auto stable=[&](judgment::Point q,double t){for(double d:{-phase,0.,phase})if(s.present(o,t+d)&&touch_area_stability(s,o,q,t+d,radius)<threshold)return false;return true;};
          std::optional<double> witness;for(const auto &w:s.windows(s.ticks[o.ticks.front()])){
            double t=w[1]-phase;if(t>=w[0]&&t+phase<=s.objects[prefix.front()].end&&t-phase>=o.time){witness=t;break;}}
          if(!witness)continue;double pulse_lo=*witness-phase,pulse_hi=*witness+phase;
          judgment::Point low{-1e9,-1e9},high{1e9,1e9};for(double t:{pulse_lo,*witness,pulse_hi}){auto q=s.target(o,t);low[0]=std::max(low[0],q[0]-rx*(1-radius));high[0]=std::min(high[0],q[0]+rx*(1-radius));low[1]=std::max(low[1],q[1]-ry*(1-radius));high[1]=std::min(high[1],q[1]+ry*(1-radius));}
          if(low[0]>high[0]||low[1]>high[1])continue;judgment::Point pulse{std::clamp(shared[0],low[0],high[0]),std::clamp(shared[1],low[1],high[1])};
          double entry=ground.at("startMs"),exit=seam-phase,leave=ground.at("startMs");std::vector<std::string> delayed_ground;
          for(const auto &h:old.at("report").at("judgmentHits"))if(h.at("contact")==ground.at("id")){double t=h.at("timeMs");
            if(t+phase<=pulse_lo)entry=std::max(entry,t+phase);else if(t-phase>=pulse_hi)exit=std::min(exit,t-phase);else if(!s.accepts(hold,pulse,t)||touch_area_stability(s,hold,pulse,t,radius)<threshold)delayed_ground.push_back(h.at("judgment"));
            if(t+phase<seam)leave=std::max(leave,t+phase);}
          double begin=std::max(ground.at("startMs").get<double>(),o.time-phase-4);entry=std::max(entry,pulse_lo-phase);leave=std::max(leave,exit);
          for(const auto &id:delayed_ground){bool room=false;for(auto ti:hold.ticks)if(s.ticks[ti].id==id)for(const auto &w:s.windows(s.ticks[ti])){double t=std::max(w[0],exit+phase);if(t<=std::min(w[1],ground.at("endMs").get<double>())&&s.accepts(hold,shared,t))room=true;}if(!room)valid=false;}
          if(!valid||begin>=entry||entry>=pulse_lo||pulse_hi>=exit||leave>=seam||!stable(pulse,*witness))continue;
          auto candidate=old;auto &continued=candidate["contacts"][gi];json path=json::array();for(const auto &k:ground.at("path"))if(k.at("timeMs").get<double>()<begin)path.push_back(k);
          auto knot=[&](double t,judgment::Point q){path.push_back({{"timeMs",t},{"point",q}});};
          knot(begin,point_at(ground,begin));knot(entry,shared);knot(pulse_lo,pulse);knot(pulse_hi,pulse);knot(exit,shared);if(leave>exit)knot(leave,shared);
          for(const auto &k:carrier.at("path"))path.push_back(k);continued["path"]=std::move(path);continued["endMs"]=finish;for(auto n:prefix)continued["sources"].push_back(s.objects[n].id);for(const auto &id:carrier.at("sources"))continued["sources"].push_back(id);
          auto returned=ground;returned["id"]=carrier.at("id");returned["finger"]=thumb;returned["startMs"]=seam;returned["path"]=json::array({json{{"timeMs",seam},{"point",hold.point}},json{{"timeMs",ground.at("endMs")},{"point",hold.point}}});candidate["contacts"][ai]=std::move(returned);
          for(auto j:switched)candidate["contacts"][j]["finger"]=thumb;
          auto rows=[](const json &r){std::multiset<std::string> v;for(const auto &x:r.at("timelineAudit").at("physicalInputConsumptions"))v.insert(x.dump());return v;};
          bool pass=admissible(candidate);std::string rejection=pass?"":"native-motion-or-scope";
          if(pass&&rows(candidate.at("report"))!=rows(old.at("report"))){pass=false;rejection="physical-input-ledger";}
          if(pass&&!refinement_touch_area_admitted(s,old,old.at("report"),candidate,candidate.at("report"))){pass=false;rejection="touch-area";}
          audit.push_back({{"method","shared-predecessor-role-transfer"},{"source",o.id},{"carrier",carrier.at("id")},{"certificateId",role_proof->at("id")},{"usedInPlan",pass},{"rejection",rejection}});
          if(pass){best=std::move(candidate);shared_done=true;for(auto n:prefix)pending.erase(s.objects[n].id);}
        }
      }
      if(shared_done)continue;
    }
    if(terminal&&o.kind=="arc"&&!o.auxiliary){
      std::set<std::size_t> ancestors;std::vector<std::size_t> queue(o.predecessors.begin(),o.predecessors.end());
      while(!queue.empty()&&ancestors.size()<128){auto ai=queue.back();queue.pop_back();if(!ancestors.insert(ai).second)continue;const auto &a=s.objects[ai];
        if(a.kind!="arc"||a.auxiliary||a.arc.color!=o.arc.color){ancestors.erase(ai);continue;}for(auto previous:a.predecessors)queue.push_back(previous);}
      std::vector<std::size_t> chain{oi};std::set<std::size_t> seen{oi};bool linear=true;
      while(chain.size()<128){const auto &last=s.objects[chain.back()];std::vector<std::size_t> next;
        for(auto ni:last.successors)if(s.objects[ni].kind=="arc"&&!s.objects[ni].auxiliary&&s.objects[ni].arc.color==o.arc.color)next.push_back(ni);
        if(next.empty())break;if(next.size()!=1||!seen.insert(next.front()).second){linear=false;break;}const auto &following=s.objects[next.front()];
        auto a=s.target(last,last.end),b=s.target(following,following.time);
        if(following.time<last.end-eps||compat::hypot(a[0]-b[0],a[1]-b[1])>eps){linear=false;break;}chain.push_back(next.front());}
      if(chain.size()==128&&!s.objects[chain.back()].successors.empty())linear=false;
      // Segmenting the same linear control must not turn one residual into
      // several unrelated duties. Every pending Source must belong to this
      // one connected tail; a second control still keeps its old closure.
      for(const auto &id:pending)if(std::none_of(chain.begin(),chain.end(),[&](auto member){return s.objects[member].id==id;}))linear=false;
      for(std::size_t ci=0;linear&&ci<old.at("contacts").size()&&local_checks<8;++ci){const auto &c=old.at("contacts")[ci];auto finger=c.at("finger").get<std::string>();
        if((finger!="L.thumb"&&finger!="R.thumb")||!c.at("pressSource").is_null()||std::any_of(chain.begin(),chain.end(),[&](auto member){const auto &a=s.objects[member];return !arc_candidate_span(s,a,finger,a.time,a.end);}))continue;
        double end=c.at("endMs");if(end<o.time-phase-4||end>o.time+phase+4||end>=o.end)continue;
        auto endpoint=c.at("path").back().at("point").get<judgment::Point>();
        const auto head=s.target(o,o.time);
        if(end<o.time?compat::hypot(endpoint[0]-head[0],endpoint[1]-head[1])>eps:!s.accepts(o,endpoint,end))continue;
        const bool acquired=std::any_of(old.at("report").at("timelineAudit").at("dye").begin(),old.at("report").at("timelineAudit").at("dye").end(),[&](const auto &event){return event.at("kind")=="acquire"&&event.value("contact",json())==c.at("id")&&event.at("color")==int(o.arc.color);});
        const json *root_proof=nullptr;
        if(acquired)for(const auto &hit:old.at("report").at("judgmentHits"))if(hit.at("contact")==c.at("id"))
          for(auto ai:ancestors)if(hit.at("source")==s.objects[ai].id)for(const auto &p:necessity.certificates)if(continuous_certificate(p)&&p.value("basis","")!="optional"&&
              std::find(p.at("continuousSources").begin(),p.at("continuousSources").end(),json(s.objects[ai].id))!=p.at("continuousSources").end())root_proof=&p;
        if(!root_proof)continue;
        const double finish=s.objects[chain.back()].end+phase+4;
        if(std::any_of(old.at("contacts").begin(),old.at("contacts").end(),[&](const auto &peer){return peer.at("id")!=c.at("id")&&peer.at("finger")==finger&&peer.at("startMs").template get<double>()<finish&&peer.at("endMs").template get<double>()>end;}))continue;
        auto p=old;auto &continued=p["contacts"][ci];continued["endMs"]=finish;json sources=json::array();
        for(auto member:chain){const auto &a=s.objects[member];sources.push_back(a.id);auto route=ergonomic_contact(s,member,finger);
          for(const auto &k:route.at("path")){double t=k.at("timeMs");if(t>end&&t>=a.time&&t<=a.end&&t>continued.at("path").back().at("timeMs").get<double>())continued["path"].push_back(k);}
          if(std::find(continued["sources"].begin(),continued["sources"].end(),json(a.id))==continued["sources"].end())continued["sources"].push_back(a.id);}
        continued["path"].push_back({{"timeMs",finish},{"point",s.target(s.objects[chain.back()],finish)}});
        bool pass=admissible(p);
        if(pass){auto warnings=[](const json &r){json rows=json::array();for(const auto &w:r.at("warnings"))if(w.at("rule")=="T002")rows.push_back(w);return stable_event_rows(rows);};auto before=warnings(old.at("report")),after=warnings(p.at("report"));
          pass=p.at("report").at("issues").empty()&&std::includes(before.begin(),before.end(),after.begin(),after.end())&&p.at("report").at("timelineAudit").at("physicalInputConsumptions")==old.at("report").at("timelineAudit").at("physicalInputConsumptions");}
        audit.push_back({{"source",o.id},{"carrier",c.at("id")},{"certificateId",root_proof->at("id")},{"controlSources",sources},{"method","connected-carrier-continuation"},{"usedInPlan",pass}});
        if(pass){best=std::move(p);best["ergonomicCandidateAudit"]=audit;return best;}
      }
    }
    // A packet elsewhere in the chart does not certify an ordinary visit.
    // Connected carrier completion above has its own real Source root.
    if(!proof&&(pending.size()!=1||best.at("report").at("issues").size()!=1||
        !best.at("report").at("timelineAudit").at("ambiguities").empty()))continue;
    // A continuous miss may lie in a real gap between index episodes. It is
    // not a down packet and needs no extra-finger certificate. Search the
    // actual tick windows, including calendar edges, before occupied owners.
    bool gap_completed=false;
    const double transfer=1000*judgment::definition("execution").at("cost").at("minimumTransferSeconds").get<double>();
    auto blocks_pending_continuation=[&](double up){
      if(o.kind!="arc")return false;
      const double cooldown=judgment::definition("judgment").at("dye").at("maximumCooldownMs");
      std::vector<std::size_t> queue{oi};std::set<std::size_t> seen;
      while(!queue.empty()&&seen.size()<128){auto ai=queue.back();queue.pop_back();if(!seen.insert(ai).second)continue;
        const auto &arc=s.objects[ai];if(arc.kind!="arc"||arc.auxiliary||arc.arc.color!=o.arc.color)continue;
        for(auto ti:arc.ticks)if(!oldhits.count(s.ticks[ti].id)){
          const auto &windows=s.windows(s.ticks[ti]);
          if(!windows.empty()&&std::all_of(windows.begin(),windows.end(),[&](auto w){return w[0]>up+eps&&w[1]<up+cooldown-eps;}))return true;
        }
        for(auto next:arc.successors)queue.push_back(next);
      }return false;
    };
    for(const std::string f:{reflected?"R.index":"L.index",reflected?"L.index":"R.index"}){
      for(auto ti:o.ticks){if(oldhits.count(s.ticks[ti].id))continue;
        for(auto window:s.windows(s.ticks[ti])){
          const double dwell=8;
          std::vector<double> starts{window[0],(window[0]+window[1]-dwell)/2,window[1]-dwell};
          for(const auto &c:old.at("contacts"))if(c.at("finger")==f){
            starts.push_back(c.at("endMs").get<double>()+transfer);
            starts.push_back(c.at("startMs").get<double>()-transfer-dwell);
          }
          std::sort(starts.begin(),starts.end());
          starts.erase(std::unique(starts.begin(),starts.end()),starts.end());
          for(double begin:starts){
            double end=begin+dwell;
            if(begin<window[0]||end>window[1]||local_checks>=8||!arc_hand_candidate_allowed(s,o,f,begin))continue;
            // A locally earned Arc must not buy a short up whose published
            // cooldown blocks unresolved judgments on that same control or
            // its connected continuation. Keep the existing-owner candidates
            // below available for one uninterrupted physical carrier.
            if(blocks_pending_continuation(end))continue;
            if(std::any_of(old.at("contacts").begin(),old.at("contacts").end(),[&](const json &c){return c.at("finger")==f&&c.at("startMs").get<double>()<end+transfer&&c.at("endMs").get<double>()>begin-transfer;}))continue;
            auto p=old;json path=json::array();
            for(double t=begin;t<end;t+=4)path.push_back({{"timeMs",t},{"point",s.target(o,t)}});
            path.push_back({{"timeMs",end},{"point",s.target(o,end)}});
            std::string id="continuous-index-window-"+o.id;
            while(std::any_of(p.at("contacts").begin(),p.at("contacts").end(),[&](const json &c){return c.at("id")==id;}))id+="-next";
            p["contacts"].push_back({{"id",id},{"finger",f},{"startMs",begin},{"endMs",end},{"pressSource",nullptr},{"sources",{o.id}},{"path",path},{"method","continuous-index-source-window"}});
            if(admissible(p)){best=std::move(p);gap_completed=true;break;}
          }if(gap_completed)break;
        }if(gap_completed)break;
      }if(gap_completed)break;
    }
    if(gap_completed){audit.push_back({{"method","continuous-index-source-window"},{"source",o.id},{"certificateId",proof?proof->at("id"):json(nullptr)},{"usedInPlan",true}});pending.erase(o.id);continue;}
    // A certified successor can already occupy the only admissible thumb.
    // Extend that same no-down controller over its connected predecessor,
    // retaining its identity and every successor knot instead of overlapping
    // it with a second contact on the same physical finger.
    bool continued=false;
    if(proof&&o.kind=="arc")for(std::size_t ci=0;ci<old.at("contacts").size();++ci){
      const auto &c=old.at("contacts")[ci];double start=c.at("startMs");
      if(!c.at("pressSource").is_null()||!arc_candidate_span(s,o,c.at("finger"),o.time,o.end)||start<o.time||start>o.end+phase+4)continue;
      bool connected=false;
      for(auto successor:o.successors)if(std::find(c.at("sources").begin(),c.at("sources").end(),json(s.objects[successor].id))!=c.at("sources").end())connected=true;
      if(!connected)continue;
      const double inward=c.at("finger").get<std::string>()[0]=='L'?1.:-1.;
      for(double offset:{0.,inward*.22,-inward*.22}){
        auto p=old;auto &next=p["contacts"][ci];double begin=o.time-phase-4;
        auto point=[&](double t){auto q=s.target(o,t);q[0]+=offset*std::clamp((o.end-t)/(o.end-o.time),0.,1.);return q;};
        json path=json::array();for(double t=begin;t<o.end;t+=4)path.push_back({{"timeMs",t},{"point",point(t)}});
        path.push_back({{"timeMs",o.end},{"point",s.target(o,o.end)}});
        for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()>o.end)path.push_back(k);
        next["startMs"]=begin;next["path"]=std::move(path);next["sources"].push_back(o.id);
        if(admissible(p)){best=std::move(p);continued=true;break;}
      }
      if(continued)break;
    }
    if(continued){audit.push_back({{"method","certified-owner-predecessor-continuation"},{"source",o.id},{"certificateId",proof->at("id")},{"usedInPlan",true}});pending.erase(o.id);continue;}
    // Prefer an existing owner. Adding a same-color thumb cannot acquire while
    // the index still owns that color, even when the target ticks are missing.
    bool completed=false;
    std::vector<std::size_t> carrier_order(old.at("contacts").size());std::iota(carrier_order.begin(),carrier_order.end(),0);
    auto rank=[](const std::string &f){auto n=f.substr(2);return n=="index"?0:n=="thumb"?1:n=="middle"?2:3;};
    for(int extra=0;extra<3;++extra)carrier_order.push_back(old.at("contacts").size()+extra);
    auto carrier_rank=[&](std::size_t ci){return ci<old.at("contacts").size()?rank(old.at("contacts")[ci].at("finger")):int(ci-old.at("contacts").size()+1);};
    std::stable_sort(carrier_order.begin(),carrier_order.end(),[&](auto a,auto b){return carrier_rank(a)<carrier_rank(b);});
    for(auto ci:carrier_order){
      if(local_checks>=8||repair_work_exhausted())break;
      const bool dedicated=ci>=old.at("contacts").size();
      if(dedicated&&!proof)continue;
      if(!dedicated){const auto &c=old.at("contacts")[ci];
        if(c.at("endMs").get<double>()<=o.time+phase+4||c.at("startMs").get<double>()>=o.end-phase-4)continue;
      }
      auto make=[&](double delta){auto p=old;
        if(dedicated){auto hand=o.kind=="arc"?required_arc_hand(int(o.arc.color)):(o.point[0]<.5?"L":"R");
          if(hand.empty())return json(nullptr);auto c=ergonomic_contact(s,std::size_t(&o-s.objects.data()),hand+std::vector<std::string>{".thumb",".middle",".ring"}.at(ci-old.at("contacts").size()));
          std::string id="certified-source-"+o.id;
          while(std::any_of(p.at("contacts").begin(),p.at("contacts").end(),[&](const json &v){return v.at("id")==id;}))id+="-next";
          c["id"]=id;c["method"]="certified-source-completion";
          if(!ergonomic_endpoints(c,delta))return json(nullptr);p["contacts"].push_back(std::move(c));return p;
        }
        auto &c=p["contacts"][ci];auto f=c.at("finger").get<std::string>();
        double lo=std::max(o.time,c.at("startMs").get<double>()+phase+4),hi=std::min(o.end,c.at("endMs").get<double>()-phase-4);
        if(lo>=hi||!arc_candidate_span(s,o,f,lo,hi))return json(nullptr);
        const auto original=c;json path=json::array();double a=lo-phase-4+delta,b=hi+phase+4-delta;
        for(const auto &k:original.at("path"))if(k.at("timeMs").get<double>()<a)path.push_back(k);
        path.push_back({{"timeMs",a},{"point",point_at(original,a)}});
        for(double t=lo;t<hi;t+=4)path.push_back({{"timeMs",t},{"point",s.target(o,t)}});
        path.push_back({{"timeMs",hi},{"point",s.target(o,hi)}});path.push_back({{"timeMs",b},{"point",point_at(original,b)}});
        for(const auto &k:original.at("path"))if(k.at("timeMs").get<double>()>b)path.push_back(k);
        c["path"]=std::move(path);return p;
      };
      // Missing continuous ticks outside a certificate still admit a visit
      // by an existing index. Certificates authorize extras, not base repair.
      if(!dedicated){
        const auto &carrier=old.at("contacts")[ci];
        if(carrier.at("finger")=="L.index"||carrier.at("finger")=="R.index"){
          bool visited=false;
          for(auto ti:o.ticks){if(oldhits.count(s.ticks[ti].id))continue;
            for(auto window:s.windows(s.ticks[ti])){
              double a=std::max(window[0],carrier.at("startMs").get<double>()+phase+4),b=std::min(window[1],carrier.at("endMs").get<double>()-phase-4);
              if(a>b)continue;
              for(double t:{a,(a+b)/2,b}){if(local_checks>=8)break;if(!arc_hand_candidate_allowed(s,o,carrier.at("finger"),t))continue;auto visit=old;
                visit["contacts"][ci]=stage2_util::overlay_fn(carrier,t-phase,t+phase,[&](double time){return s.target(o,time);});
                if(admissible(visit)){best=std::move(visit);visited=true;break;}
              }if(visited)break;
            }if(visited)break;
          }
          if(visited){completed=true;audit.push_back({{"method","existing-owner-missing-window-visit"},{"source",o.id},{"usedInPlan",true},{"certificateId",proof?proof->at("id"):json(nullptr)}});break;}
        }
      }
      auto p=make(0);if(p.is_null()||!admissible(p))continue;
      auto nominal=ledger(p.at("report"),"judgmentHits","judgment");
      bool robust=true;json phases=json::array({json{{"endpointShiftMs",0},{"passed",true}}});
      for(double delta:endpoint_shifts(phase,false)){OuterNominalReplay probe(delta!=0);auto v=make(delta);
        bool pass=!v.is_null()&&admissible(v);if(pass){auto hits=ledger(v.at("report"),"judgmentHits","judgment");pass=std::includes(hits.begin(),hits.end(),nominal.begin(),nominal.end());}
        phases.push_back({{"endpointShiftMs",delta},{"passed",pass}});robust&=pass;
      }
      audit.push_back({{"certificateId",proof?proof->at("id"):json(nullptr)},{"method","certified-source-completion"},{"source",o.id},{"usedInPlan",robust},{"phaseVariants",phases}});
      if(robust){best=std::move(p);completed=true;break;}
    }
    if(completed)pending.erase(o.id);
  }
  for(const auto &proof:necessity.certificates){
    if(!continuous_certificate(proof))continue;
    std::vector<std::vector<std::size_t>> chains;std::set<std::string> covered;bool missing=false;
    for(const auto &id:proof.at("continuousSources")){
      auto it=std::find_if(s.objects.begin(),s.objects.end(),[&](const auto &o){return o.id==id;});if(it==s.objects.end()||it->kind!="arc"||covered.count(it->id))continue;
      for(const auto &e:best.at("report").at("issues"))if(e.at("rule")=="E001"&&e.at("sources")[0]==id)missing=true;
      std::vector<std::size_t> chain{std::size_t(it-s.objects.begin())};
      for(std::size_t k=0;k<chain.size()&&chain.size()<128;++k)for(auto n:s.objects[chain[k]].successors){const auto &o=s.objects[n];
        if(o.kind=="arc"&&!o.auxiliary&&o.arc.color==it->arc.color&&std::find(chain.begin(),chain.end(),n)==chain.end())chain.push_back(n);
      }
      std::sort(chain.begin(),chain.end(),[&](auto a,auto b){return s.objects[a].time<s.objects[b].time;});
      for(auto n:chain)covered.insert(s.objects[n].id);chains.push_back(std::move(chain));
    }
    if(!missing||chains.empty())continue;
    const auto all_chains=chains;std::vector<std::vector<std::vector<std::size_t>>> portfolios;
    for(const auto &chain:all_chains)portfolios.push_back({chain});
    if(all_chains.size()==2)portfolios.push_back(all_chains);
    bool portfolio_completed=false;
    for(const auto &portfolio:portfolios){
    std::vector<std::vector<std::string>> suffix_choices{{}};
    for(std::size_t k=0;k<portfolio.size();++k){std::vector<std::vector<std::string>> next;
      for(const auto &choice:suffix_choices)for(const std::string suffix:{".thumb",".middle",".ring"}){
        if(suffix!=".thumb"&&proof.value("basis","")=="ergonomic")continue;
        auto v=choice;v.push_back(suffix);next.push_back(std::move(v));
      }
      suffix_choices=std::move(next);
    }
    auto priority=[](const std::vector<std::string> &v){return std::pair{std::count(v.begin(),v.end(),".ring"),std::count(v.begin(),v.end(),".middle")};};
    std::stable_sort(suffix_choices.begin(),suffix_choices.end(),[&](const auto &a,const auto &b){return priority(a)<priority(b);});
    for(const auto &suffixes:suffix_choices){
    if(repair_work_exhausted())break;
    chains=portfolio;covered.clear();for(const auto &chain:chains)for(auto n:chain)covered.insert(s.objects[n].id);
    auto make=[&](double shift){auto candidate=best;json retained=json::array();
      for(const auto &c:best.at("contacts")){
        std::set<std::string> actual;double last_other=-1e99;
        for(const auto &h:best.at("report").at("judgmentHits"))if(h.at("contact")==c.at("id")){
          actual.insert(h.at("source"));if(!covered.count(h.at("source")))last_other=std::max(last_other,h.at("timeMs").get<double>());
        }
        bool affected=false;for(const auto &id:actual)affected|=covered.count(id)>0;for(const auto &id:c.value("sources",json::array()))affected|=covered.count(id)>0;
        if(!affected){retained.push_back(c);continue;}
        if(c.at("finger")!="L.index"&&c.at("finger")!="R.index")return json(nullptr);
        if(last_other< -1e90&&c.at("pressSource").is_null())continue;
        auto d=c;double end=std::min(c.at("endMs").get<double>(),std::max(c.at("startMs").get<double>()+8,last_other+phase+4));
        if(end<c.at("endMs").get<double>()){
          d["endMs"]=end;json path=json::array();for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()<end)path.push_back(k);
          // The retained prefix keeps its original input and non-carrier work.
          if(path.empty())return json(nullptr);path.push_back({{"timeMs",end},{"point",path.back().at("point")}});d["path"]=path;
        }retained.push_back(d);
      }
      std::set<std::string> assigned_thumbs;
      for(std::size_t k=0;k<chains.size();++k){const auto &chain=chains[k];const auto &root=s.objects[chain.front()];double end=root.end;for(auto n:chain)end=std::max(end,s.objects[n].end);
        // Acquisition must precede the first score window even in the late
        // endpoint probe. Starting at the nominal head made that probe lose
        // the first tick, rejecting otherwise legal same-color portfolios.
        double begin=root.time-phase-4+shift,finish=end+phase+4+shift;if(finish-begin>16000)return json(nullptr);
        json path=json::array(),ids=json::array();for(auto n:chain)ids.push_back(s.objects[n].id);
        auto point=[&](double t){auto oi=chain.front();for(auto n:chain)if(s.objects[n].time<=t)oi=n;return s.target(s.objects[oi],t);};
        for(double t=begin;t<finish;t+=4)path.push_back({{"timeMs",t},{"point",point(t)}});path.push_back({{"timeMs",finish},{"point",point(finish)}});
        auto hand=required_arc_hand(int(root.arc.color));std::string thumb=hand.empty()?(k?"R":"L")+suffixes[k]:hand+suffixes[k];
        if(!assigned_thumbs.insert(thumb).second)return json(nullptr);
        retained.push_back({{"id","certified-carrier-"+root.id},{"finger",thumb},{"startMs",begin},{"endMs",finish},{"pressSource",nullptr},{"sources",ids},{"path",path},{"method","certified-same-color-carrier"}});
      }candidate["contacts"]=retained;return candidate;
    };
    const auto &old=best.at("report");auto oldhits=ledger(old,"judgmentHits","judgment"),oldrisks=risks(old);
    auto oldinputs=ledger(old.at("timelineAudit"),"physicalInputConsumptions","source");
    std::string rejection;
    auto admit=[&](json &p){if(p.is_null()){rejection="mixed-carrier-calendar";return false;}if(!same_hand_geometry(p)||!same_hand_techniques_compliant(s,p)){rejection="same-hand-calendar-or-span";return false;}p["report"]=check(s,p);const auto &r=p.at("report");auto hits=ledger(r,"judgmentHits","judgment"),inputs=ledger(r.at("timelineAudit"),"physicalInputConsumptions","source"),risk=risks(r);
      p["fingerPolicy"]=finger_policy(s,p,necessity);
      std::set<std::string> old_constraints;
      for(const auto &e:old.at("issues"))if(e.at("rule")!="E001")old_constraints.insert(json{e.at("rule"),e.at("sources"),e.at("reason")}.dump());
      for(const auto &e:r.at("issues"))if(e.at("rule")!="E001"&&!old_constraints.count(json{e.at("rule"),e.at("sources"),e.at("reason")}.dump())){rejection="new-replay-constraint";return false;}
      bool pass=r.at("issues").size()<old.at("issues").size()&&r.at("timelineAudit").at("ambiguities").size()<=old.at("timelineAudit").at("ambiguities").size()&&
        std::includes(hits.begin(),hits.end(),oldhits.begin(),oldhits.end())&&std::includes(inputs.begin(),inputs.end(),oldinputs.begin(),oldinputs.end())&&std::includes(oldrisks.begin(),oldrisks.end(),risk.begin(),risk.end())&&p.at("fingerPolicy").at("fingerScopeSupported").get<bool>();
      if(!pass)rejection="hit-input-margin-or-scope";return pass;};
    auto candidate=make(0);bool accepted=admit(candidate);json phases=json::array({json{{"endpointShiftMs",0},{"passed",accepted}}});
    if(accepted)for(double shift:endpoint_shifts(phase,false)){OuterNominalReplay outer_probe(shift!=0);auto variant=candidate;
      bool constructed=true;for(auto &c:variant["contacts"])if(c.value("method","")=="certified-same-color-carrier"&&covered.count(c.at("sources").front()))constructed&=ergonomic_endpoints(c,shift);
      bool pass=constructed&&admit(variant);phases.push_back({{"endpointShiftMs",shift},{"passed",pass}});accepted&=pass;}
    audit.push_back({{"certificateId",proof.at("id")},{"method","certified-same-color-carrier"},{"usedInPlan",accepted},{"phaseVariants",phases},{"rejection",accepted?"":rejection}});
    if(accepted){best=std::move(candidate);portfolio_completed=true;break;}
    }
    if(portfolio_completed)break;
    }
  }
  }catch(const RepairDeadlineReached &){best["certifiedSourceCompletionBudgetExhausted"]=true;}
  best["ergonomicCandidateAudit"]=audit;return best;
}

json BuildCertifiedContinuousPortfolio(const judgment::Source &s,const json &input,const Necessity &necessity){
  const bool diagnostic=std::getenv("ARCAEA_REPAIR_DIAGNOSTICS")!=nullptr;
  auto carriers=certified_arc_carriers(s,input,necessity);if(carriers.at("contacts")!=input.at("contacts"))return carriers;
  if(input.at("report").at("issues").empty())return input;
  std::set<std::string> certified;double lo=1e99,hi=-1e99;
  for(const auto &p:necessity.certificates)if(p.at("kind")=="ergonomic-sustained-overlap")for(const auto &id:p.at("continuousSources"))certified.insert(id);
  std::vector<const judgment::Object*> holds;
  for(const auto &o:s.objects)if(o.kind=="hold"&&certified.count(o.id)){holds.push_back(&o);lo=std::min(lo,o.time);hi=std::max(hi,o.end);}
  if(diagnostic)std::cerr<<"portfolio holds="<<holds.size()<<" lo="<<lo<<" hi="<<hi<<"\n";if(holds.size()<3||hi-lo>16000)return input;
  const auto &cs=input.at("contacts");std::array<const json*,2> tails{};
  for(const auto &c:cs){auto f=c.at("finger").get<std::string>();if(f!="L.index"&&f!="R.index")continue;int h=f=="R.index";
    if(c.at("startMs").get<double>()>lo&&c.at("startMs").get<double>()<hi&&c.at("endMs").get<double>()>=hi&&c.at("pressSource").is_null())
      if(!tails[h]||c.at("startMs").get<double>()<tails[h]->at("startMs").get<double>())tails[h]=&c;
  }
  if(!tails[0]||!tails[1]){if(diagnostic)std::cerr<<"portfolio missing tails\n";return input;}
  double seam=std::min(tails[0]->at("startMs").get<double>(),tails[1]->at("startMs").get<double>());
  double finish=std::min(tails[0]->at("endMs").get<double>(),tails[1]->at("endMs").get<double>());
  std::vector<double> starts;for(const auto &c:cs)if(c.at("pressSource").is_null()&&c.at("startMs").get<double>()>=lo&&c.at("startMs").get<double>()<seam)starts.push_back(c.at("startMs"));
  std::sort(starts.begin(),starts.end());if(starts.size()>3)starts.resize(3);
  auto point=[](const json &c,double t){const auto &path=c.at("path");auto it=std::upper_bound(path.begin(),path.end(),t,[](double t,const json &k){return t<k.at("timeMs").get<double>();});if(it==path.begin())return path.front().at("point").get<judgment::Point>();if(it==path.end())return path.back().at("point").get<judgment::Point>();auto prev=std::prev(it);double w=(t-prev->at("timeMs").get<double>())/(it->at("timeMs").get<double>()-prev->at("timeMs").get<double>());auto a=prev->at("point").get<judgment::Point>(),b=it->at("point").get<judgment::Point>();return judgment::Point{a[0]+w*(b[0]-a[0]),a[1]+w*(b[1]-a[1])};};
  auto hits=[](const json &r){std::set<std::string> out;for(const auto &h:r.at("judgmentHits"))out.insert(h.at("judgment"));return out;};auto oldhits=hits(input.at("report"));
  auto risks=[](const json &r){std::set<std::string> out;if(red_repair_phase)return out;for(const auto &w:r.at("warnings"))if(w.at("rule")=="T002")out.insert(w.at("judgment"));return out;};auto oldrisks=risks(input.at("report"));
  for(double begin:starts){double gray=1e99;for(const auto &e:input.at("report").at("timelineAudit").at("dye"))if(e.at("kind")=="proximity-release"&&e.at("timeMs").get<double>()>begin)gray=std::min(gray,e.at("timeMs").get<double>());
    std::array<const json*,2> prefix{};bool blocked=false;
    for(const auto &c:cs)if(c.at("startMs").get<double>()<=begin&&c.at("endMs").get<double>()>begin){auto f=c.at("finger").get<std::string>();if(f!="L.index"&&f!="R.index"){blocked=true;break;}prefix[f=="R.index"]=&c;}
    if(blocked||!prefix[0]||!prefix[1])continue;
    for(int orientation:{0,1}){
      auto make=[&](double upShift,double entryShift,double thumbShift){auto out=input;json retained=json::array();double up=seam-44+upShift,entry=seam+16+entryShift;
        for(const auto &c:cs){double a=c.at("startMs"),b=c.at("endMs");if(b<=begin||a>=finish){retained.push_back(c);continue;}if(!c.at("pressSource").is_null()&&a>=begin){blocked=true;return json(nullptr);}if(c.at("finger")!="L.index"&&c.at("finger")!="R.index"){blocked=true;return json(nullptr);}}
        // ProjectExclusiveRoutesAfterGray: sample the Source clock and maximize
        // separation with clamped top height; withdraw if no exclusive point.
        auto route=[&](int color,double t){const judgment::Object *target=nullptr;for(auto ai:s.arc_objects){const auto &o=s.objects[ai];if(int(o.arc.color)==color&&s.present(o,t)&&(!target||o.time>target->time))target=&o;}if(!target)return judgment::Point{.5,-1};auto p=s.target(*target,t),best=p;double sep=-1e99;
          for(double dx:{-.18,0.,.18})for(double dy:{-.22,0.,.22}){judgment::Point q{p[0]+dx,p[1]+dy};double d=1e99;
            for(auto ai:s.arc_objects){const auto &o=s.objects[ai];if(int(o.arc.color)==color||!s.present(o,t))continue;auto r=s.target(o,t);d=std::min(d,std::max(std::abs(q[0]-r[0])/(1.9/8.5),std::abs(std::min(q[1],5.5/8.5)-r[1])/(2.5/8.5)));}if(d>sep){sep=d;best=q;}}
          return sep>1.02?best:judgment::Point{.5,-1};};
        for(int h=0;h<2;++h){auto c=*prefix[h];json path=json::array();for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()<begin)path.push_back(k);
          for(double t=begin;t<up;t+=4)path.push_back({{"timeMs",t},{"point",route(h^orientation^(t>=gray),t)}});path.push_back({{"timeMs",up},{"point",route(h^orientation^(up>=gray),up)}});c["endMs"]=up;c["path"]=path;retained.push_back(c);
          // CloseOwnerPermutationAtSuccessor: release both roles, leave a
          // 60ms nominal gap, then rejoin the original successor calendars.
          auto d=*tails[h];d["id"]=c.at("id").get<std::string>()+"/portfolio-successor";d["pressSource"]=nullptr;d["startMs"]=entry;path=json::array();double join=std::max(entry,d.at("startMs").get<double>());join=std::max(entry,tails[h]->at("startMs").get<double>());
          for(double t=entry;t<join;t+=4)path.push_back({{"timeMs",t},{"point",route(1-h,t)}});path.push_back({{"timeMs",join},{"point",point(*tails[h],join)}});
          for(const auto &k:tails[h]->at("path"))if(k.at("timeMs").get<double>()>join)path.push_back(k);d["path"]=path;retained.push_back(d);
        }
        struct Visit{double t;const judgment::Object *o;};std::vector<Visit> visits;for(auto o:holds)if(o->time>=begin&&o->time<seam)for(auto ti:o->ticks){const auto &tick=s.ticks[ti];if(!tick.contact_windows.empty())visits.push_back({tick.contact_windows.back()[1],o});}
        std::stable_sort(visits.begin(),visits.end(),[](const auto &a,const auto &b){return a.t<b.t;});
        std::stable_sort(visits.begin(),visits.end(),[&](const auto &a,const auto &b){auto first=[&](const auto &v){for(auto ti:v.o->ticks)if(!s.ticks[ti].contact_windows.empty()&&s.ticks[ti].contact_windows.back()[1]==v.t)return s.ticks[ti].contact_windows.back()[0];return v.t;};return first(a)<first(b);});json path=json::array();double last=begin+16;
        for(const auto &v:visits){const judgment::Tick *tick=nullptr;for(auto ti:v.o->ticks)if(!s.ticks[ti].contact_windows.empty()&&s.ticks[ti].contact_windows.back()[1]==v.t)tick=&s.ticks[ti];if(!tick)continue;auto w=tick->contact_windows.back();double t=std::min(std::max(w[0]+28,last+64),w[1]-24)+thumbShift;if(t-22<=last&& !path.empty())continue;path.push_back({{"timeMs",t-22},{"point",v.o->point}});path.push_back({{"timeMs",t+22},{"point",v.o->point}});last=t-thumbShift;}
        if(path.empty())return json(nullptr);retained.push_back({{"id","certified-continuous-portfolio"},{"finger","L.thumb"},{"startMs",path.front().at("timeMs")},{"endMs",path.back().at("timeMs")},{"path",path},{"pressSource",nullptr},{"sources",json::array()},{"method","BuildCertifiedContinuousPortfolio"}});out["contacts"]=retained;return out;};
      auto candidate=make(0,0,0);if(candidate.is_null())continue;candidate["report"]=check(s,candidate);auto now=hits(candidate.at("report")); if(diagnostic)std::cerr<<"portfolio begin="<<begin<<" gray="<<gray<<" orientation="<<orientation<<" issues="<<candidate.at("report").at("issues").dump()<<" amb="<<candidate.at("report").at("timelineAudit").at("ambiguities").size()<<"\n";
      if(!candidate.at("report").at("issues").empty()||!candidate.at("report").at("timelineAudit").at("ambiguities").empty()||!std::includes(now.begin(),now.end(),oldhits.begin(),oldhits.end()))continue;
      candidate["fingerPolicy"]=finger_policy(s,candidate,necessity);auto risk=risks(candidate.at("report"));for(const auto &w:candidate.at("report").at("warnings"))if(w.at("rule")=="T002")for(const auto &h:candidate.at("report").at("judgmentHits"))if(h.at("judgment")==w.at("judgment"))if(diagnostic)std::cerr<<"portfolio risk hit="<<h<<"\n";if(diagnostic)std::cerr<<"portfolio scope="<<candidate.at("fingerPolicy").at("fingerScopeSupported")<<" accepted="<<candidate.at("fingerPolicy").at("accepted")<<" risk="<<json(risk)<<" old="<<json(oldrisks)<<" warnings="<<candidate.at("report").at("warnings")<<"\n";if(!candidate.at("fingerPolicy").at("accepted").get<bool>()||!std::includes(oldrisks.begin(),oldrisks.end(),risk.begin(),risk.end()))continue;
      bool robust=true;for(double u:endpoint_shifts(20.))for(double e:endpoint_shifts(20.))for(double t:endpoint_shifts(20.)){OuterNominalReplay outer_probe(t!=0||e!=0||u!=0);auto v=make(u,e,t);if(v.is_null()){robust=false;continue;}v["report"]=check(s,v);auto vr=risks(v.at("report"));if(v.at("report").at("status")!="valid"||!v.at("report").at("timelineAudit").at("ambiguities").empty()||!std::includes(oldrisks.begin(),oldrisks.end(),vr.begin(),vr.end())||!finger_policy(s,v,necessity).at("fingerScopeSupported").get<bool>())robust=false;}
      if(diagnostic)std::cerr<<"portfolio robust="<<robust<<" cost="<<demands(s,candidate).at("cost").at("total")<<" old="<<demands(s,input).at("cost").at("total")<<"\n";if(robust&&demands(s,candidate).at("cost").at("total").get<double>()<demands(s,input).at("cost").at("total").get<double>()){candidate["continuousPortfolioAudit"]={{"method","BuildCertifiedContinuousPortfolio"},{"phaseVariants",27},{"accepted",true}};return candidate;}
    }
  }return input;
}

Necessity finger_necessity(const judgment::Source &s){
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
    for(auto oi:downs)for(auto ti:s.objects[oi].ticks){
      const auto &windows=s.windows(s.ticks[ti]);if(windows.empty())return;
      allowed_a=std::min(allowed_a,windows.front()[0]);allowed_b=std::max(allowed_b,windows.back()[1]);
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
  };
  for(std::size_t i=0;i<s.discrete_order.size();){
    std::vector<std::size_t> downs;double a=s.objects[s.discrete_order[i]].time;std::size_t end=i;
    while(end<s.discrete_order.size()&&s.objects[s.discrete_order[end]].time<=a+packet){downs.push_back(s.discrete_order[end]);++end;}
    if(downs.size()>=3)certificate(downs,a,s.objects[downs.back()].time,false);
    certificate(downs,a,s.objects[downs.back()].time);i=end;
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
  dual_arc_certificates(s,result);
  return result;
}
static json complete_certified_holds(const judgment::Source &s,const json &input,const Necessity &necessity){
  auto best=input;json audit=best.value("certifiedHoldCompletionAudit",json::array());
  const double phase=judgment::definition("techniques").at("margin").at("phaseMs");
  const int limit=judgment::definition("techniques").at("ergonomicSustainedOverlap").at("maximumHoldCompletionProposals");
  auto hits=[](const json &r){std::set<std::string> ids;for(const auto &h:r.at("judgmentHits"))ids.insert(h.at("judgment"));return ids;};
  auto inputs=[](const json &r){std::set<std::string> ids;for(const auto &h:r.at("timelineAudit").at("physicalInputConsumptions"))ids.insert(h.at("source"));return ids;};
  auto constraints=[](const json &r){auto ids=stable_rule_keys(r);auto a=stable_event_keys(r.at("timelineAudit").at("ambiguities"));ids.insert(a.begin(),a.end());return ids;};
  auto risks=[](const json &r){std::set<std::string> ids;for(const auto &w:r.at("warnings"))if(w.at("rule")=="T002"||w.at("rule")=="T003")ids.insert(stable_event_key(w));return ids;};
  std::vector<std::size_t> pending;
  for(const auto &e:best.at("report").at("issues"))if(e.at("rule")=="E001"){
    auto it=std::find_if(s.objects.begin(),s.objects.end(),[&](const auto &o){return o.id==e.at("sources")[0];});
    if(it==s.objects.end()||it->kind!="hold"||it->end-it->time<2*phase)continue;
    const auto oi=std::size_t(it-s.objects.begin());
    bool certified=false;for(const auto &p:necessity.certificates)if(p.at("kind")=="ergonomic-sustained-overlap"&&
      std::find(p.at("continuousSources").begin(),p.at("continuousSources").end(),json(it->id))!=p.at("continuousSources").end())certified=true;
    if(certified&&std::find(pending.begin(),pending.end(),oi)==pending.end())pending.push_back(oi);
  }
  int probes=0;
  try{for(auto oi:pending){repair_checkpoint();const auto &o=s.objects[oi];
    const auto current_hits=hits(best.at("report"));
    bool still_missing=false;for(auto ti:o.ticks)if(!current_hits.count(s.ticks[ti].id))still_missing=true;
    if(!still_missing)continue;
    const auto old_hits=hits(best.at("report")),old_inputs=inputs(best.at("report")),old_constraints=constraints(best.at("report")),old_risks=risks(best.at("report"));
    auto input_rows=[](const json &r){std::multiset<std::string> rows;for(const auto &row:r.at("timelineAudit").at("physicalInputConsumptions"))rows.insert(row.dump());return rows;};
    const auto old_input_rows=input_rows(best.at("report"));
    const double minimum=judgment::definition("techniques").at("ergonomicSustainedOverlap").at("minimumSpanMs");
    double score_tail=o.time+3*phase+minimum;for(auto ti:o.ticks)score_tail=std::max(score_tail,s.ticks[ti].time+2*phase);
    std::vector<double> endings{o.end};if(score_tail<o.end-eps)endings.push_back(score_tail);
    bool completed=false;
    const std::string preferred=(o.point[0]<.5||(o.point[0]==.5&&!source_search_mirror(s)))?"L.thumb":"R.thumb";
    for(const auto &finger:std::vector<std::string>{preferred,preferred=="L.thumb"?"R.thumb":"L.thumb"}){
      for(double target_end:endings){if(++probes>limit)break;repair_checkpoint();
      auto make=[&](double down,double up,double trim_shift=0.){auto p=best;auto c=ergonomic_contact(s,oi,finger);
        // An early down outside the Hold cannot activate it. Opening shifts
        // stay at/after its real onset; each new episode preserves its own down.
        double a=o.time+phase+down,b=target_end+up;
        json edits=json::array();std::vector<std::size_t> calendar;
        for(std::size_t i=0;i<p.at("contacts").size();++i)if(p.at("contacts")[i].at("finger")==finger)calendar.push_back(i);
        std::sort(calendar.begin(),calendar.end(),[&](auto i,auto j){return p.at("contacts")[i].at("startMs").template get<double>()<p.at("contacts")[j].at("startMs").template get<double>();});
        for(auto ci:calendar){auto &previous=p["contacts"][ci];double lo=previous.at("startMs"),hi=previous.at("endMs");
          if(hi<=a-phase||lo>=b+phase)continue;
          double served_end=-std::numeric_limits<double>::infinity(),last_hit=lo;bool served=false;
          auto observe=[&](const json &h){if(h.at("contact")!=previous.at("id"))return;
            auto object=std::find_if(s.objects.begin(),s.objects.end(),[&](const auto &v){return v.id==h.at("source");});
            if(object==s.objects.end())return;served=true;last_hit=std::max(last_hit,h.at("timeMs").get<double>());
            served_end=std::max(served_end,discrete(*object)?object->time+8:object->end);};
          for(const auto &h:best.at("report").at("judgmentHits"))observe(h);
          for(const auto &h:best.at("report").at("timelineAudit").at("physicalInputConsumptions"))observe(h);
          double cut=std::max({lo+8,served_end,last_hit+phase})+trim_shift;
          if(served&&cut<hi&&cut<a-phase){
            const auto path=previous.at("path");auto it=std::upper_bound(path.begin(),path.end(),cut,[](double t,const json &k){return t<k.at("timeMs").get<double>();});
            auto q=path.back().at("point").get<judgment::Point>();
            if(it==path.begin())q=path.front().at("point").get<judgment::Point>();
            else if(it!=path.end()){auto prior=std::prev(it);double u=(cut-prior->at("timeMs").get<double>())/(it->at("timeMs").get<double>()-prior->at("timeMs").get<double>());
              auto x=prior->at("point").get<judgment::Point>(),y=it->at("point").get<judgment::Point>();q={x[0]+u*(y[0]-x[0]),x[1]+u*(y[1]-x[1])};}
            previous["endMs"]=cut;previous["path"]=json::array();for(const auto &k:path)if(k.at("timeMs").get<double>()<cut)previous["path"].push_back(k);
            previous["path"].push_back({{"timeMs",cut},{"point",q}});
            edits.push_back({{"contact",previous.at("id")},{"oldEndMs",hi},{"endMs",cut},{"reason","completed-source-tail"}});
          }else if(lo<b&&hi>a-phase){a=std::max(a,hi+phase+down);}
        }
        // The optional trimmed tail retains the original sustained span even
        // under the two independent endpoint clocks. All required scores still
        // have to survive complete native replay and per-hit TA admission.
        if(a>=b||(target_end<o.end-eps&&b-a<minimum-eps))return json(nullptr);
        c["id"]="certified-hold-"+o.id+"-"+finger;c["method"]="certified-hold-completion";
        c["startMs"]=a;c["endMs"]=b;c["path"]=json::array({json{{"timeMs",a},{"point",o.point}},json{{"timeMs",b},{"point",o.point}}});
        p["certifiedHoldCalendarEdits"]=edits;
        p["contacts"].push_back(c);return p;};
      std::string rejection;std::set<std::string> nominal;
      auto admissible=[&](json &p){if(p.is_null()){rejection="no-free-activation-window";return false;}
        if(!same_hand_geometry(p)||!same_hand_techniques_compliant(s,p)){rejection="same-hand-geometry";return false;}
        p["report"]=check(s,p);const auto &r=p.at("report");auto h=hits(r),in=inputs(r),c=constraints(r),w=risks(r);
        if(!std::includes(h.begin(),h.end(),old_hits.begin(),old_hits.end())||!std::includes(h.begin(),h.end(),nominal.begin(),nominal.end())){rejection="judgment-ledger";return false;}
        if(!std::includes(in.begin(),in.end(),old_inputs.begin(),old_inputs.end())||input_rows(r)!=old_input_rows||!std::includes(old_constraints.begin(),old_constraints.end(),c.begin(),c.end())||!std::includes(old_risks.begin(),old_risks.end(),w.begin(),w.end())||r.at("issues").size()>=best.at("report").at("issues").size()){rejection="replay-ledger";return false;}
        if(!continuous_red_repair_admitted(s,best,p)){rejection="transition-motion";return false;}
        // Topology changes here: the new Hold episode and any trimmed old
        // episodes need per-judgment TA, without the refinement helper's
        // fixed-contact-topology assumption.
        std::map<std::string,std::string> old_owner;for(const auto &v:best.at("report").at("judgmentHits"))old_owner[v.at("judgment")]=v.at("contact");
        std::set<std::string> trimmed;for(const auto &edit:p.at("certifiedHoldCalendarEdits"))trimmed.insert(edit.at("contact"));
        json required={{"judgmentHits",json::array()}},old_trimmed=required,new_trimmed=required;
        for(const auto &v:r.at("judgmentHits")){auto it=old_owner.find(v.at("judgment"));if(it==old_owner.end()||it->second!=v.at("contact")||v.at("contact")==p.at("contacts").back().at("id"))required["judgmentHits"].push_back(v);
          else if(trimmed.count(v.at("contact")))new_trimmed["judgmentHits"].push_back(v);}
        for(const auto &v:best.at("report").at("judgmentHits"))if(trimmed.count(v.at("contact")))old_trimmed["judgmentHits"].push_back(v);
        const double threshold=judgment::definition("execution").at("motionReview").at("touchAreaStability").at("minimumStability");
        if(measure_touch_area_stability(s,p,required).at("minimumStability").get<double>()<threshold){rejection="touch-area-stability";return false;}
        std::map<std::string,double> old_ta;for(const auto &v:failing_touch_area_witnesses(s,best,old_trimmed))old_ta[v.at("judgment")]=v.at("stability");
        for(const auto &v:failing_touch_area_witnesses(s,p,new_trimmed)){auto it=old_ta.find(v.at("judgment"));if(it==old_ta.end()||v.at("stability").get<double>()+1e-14<it->second){rejection="trimmed-contact-TA-regression";return false;}}
        p["fingerPolicy"]=finger_policy(s,p,necessity);
        if(!p.at("fingerPolicy").at("fingerScopeSupported").get<bool>()){rejection="finger-scope";return false;}
        return true;};
      auto candidate=make(0,0);bool pass=admissible(candidate);json phases=json::array();
      if(pass){nominal=hits(candidate.at("report"));for(double down:endpoint_shifts(phase)){
        if(!pass)break;for(double up:endpoint_shifts(phase)){if(!pass)break;
          const auto trims=candidate.at("certifiedHoldCalendarEdits").empty()?std::vector<double>{0.}:endpoint_shifts(phase);
          for(double trim:trims){OuterNominalReplay outer(down!=0||up!=0||trim!=0);repair_checkpoint();
            auto v=make(down,up,trim);bool ok=admissible(v);phases.push_back({{"downShiftMs",down},{"upShiftMs",up},{"trimShiftMs",trim},{"passed",ok}});if(!ok){pass=false;break;}}}
      }}
      audit.push_back({{"source",o.id},{"finger",finger},{"endMs",target_end},{"sourceEndMs",o.end},{"applied",pass},{"rejection",pass?"":rejection},{"calendarEdits",candidate.is_null()?json::array():candidate.at("certifiedHoldCalendarEdits")},{"phaseVariants",phases}});
      if(pass){best=std::move(candidate);best["measurements"]=demands(s,best);completed=true;break;}
      }
      if(completed||probes>=limit)break;
    }
    if(probes>=limit)break;
  }}catch(const RepairDeadlineReached &){audit.push_back({{"status","budget-exhausted"}});}
  best["certifiedHoldCompletionAudit"]=audit;return best;
}
// Construct a Source-certified handoff from preparation thumbs to the two
// Arc indices, then place the independent outer Holds on middle fingers.
// This spends the caller's existing Hold-completion slice and replay quota.
static json shared_hold_openings(const judgment::Source &s,const json &input,const Necessity &necessity){
  auto best=input;json audit=input.value("sharedHoldOpeningAudit",json::array());
  const double phase=judgment::definition("techniques").at("margin").at("phaseMs");
  const double minimum=judgment::definition("techniques").at("ergonomicSustainedOverlap").at("minimumSpanMs");
  const double fraction=judgment::definition("techniques").at("margin").at("spatialRadiusFraction");
  const double dwell=judgment::definition("techniques").at("necessaryPress").at("maximumEpisodeMs");
  const double xr=1.9/8.5*(1-2*fraction),yr=2.5/8.5*(1-2*fraction);
  const double threshold=judgment::definition("execution").at("motionReview").at("touchAreaStability").at("minimumStability");
  std::map<std::string,std::size_t> object_index;for(std::size_t i=0;i<s.objects.size();++i)object_index[s.objects[i].id]=i;
  try{for(const auto &proof:necessity.certificates){repair_checkpoint();
    if(proof.value("basis","")!="ergonomic"||proof.at("kind")!="ergonomic-sustained-overlap"||proof.at("minimumDistinctFingers")!=4)continue;
    std::vector<std::size_t> holds;for(const auto &id:proof.at("continuousSources"))if(object_index.count(id)&&s.objects[object_index.at(id)].kind=="hold")holds.push_back(object_index.at(id));
    if(holds.size()!=4)continue;std::stable_sort(holds.begin(),holds.end(),[&](auto a,auto b){return s.objects[a].point[0]<s.objects[b].point[0];});
    std::array<std::size_t,2> inner{holds[1],holds[2]},outer{holds[0],holds[3]};
    double head=proof.at("startMs"),finish=proof.at("endMs"),begin=s.objects[inner[0]].time;
    if(head-begin<6*phase||finish-head<minimum||finish-begin>16000||std::abs(s.objects[inner[1]].time-begin)>eps)continue;
    bool valid=true;for(auto oi:holds){const auto &o=s.objects[oi];if(std::abs(o.end-finish)>eps)valid=false;}
    for(auto oi:outer)if(std::abs(s.objects[oi].time-head)>eps)valid=false;
    for(std::size_t i=0;i<holds.size();++i)for(std::size_t j=0;j<i;++j)if(!ergonomic_separate(s,s.objects[holds[i]],s.objects[holds[j]],head,finish))valid=false;
    if(!valid)continue;
    std::array<std::vector<std::size_t>,2> chains;
    for(int hand=0;hand<2&&valid;++hand){
      std::vector<std::size_t> heads;for(auto oi:s.arc_objects){const auto &o=s.objects[oi];if(o.auxiliary||o.kind!="arc"||required_arc_hand(int(o.arc.color))!=(hand?"R":"L")||o.time>head||o.end<=head+minimum)continue;
        auto q=s.target(o,head);if(std::abs(q[0]-s.objects[inner[hand]].point[0])<=2*xr&&std::abs(q[1])<=2*yr)heads.push_back(oi);}
      if(heads.size()!=1){valid=false;break;}auto current=heads.front();std::set<std::size_t> seen{current};
      while(s.objects[current].time>begin+eps){std::vector<std::size_t> previous;for(auto oi:s.objects[current].predecessors)if(!s.objects[oi].auxiliary&&s.objects[oi].arc.color==s.objects[current].arc.color)previous.push_back(oi);
        if(previous.size()!=1||!seen.insert(previous.front()).second){valid=false;break;}current=previous.front();}
      if(!valid||std::abs(s.objects[current].time-begin)>2){valid=false;break;}
      chains[hand].push_back(current);seen={current};while(s.objects[current].end<finish-eps){std::vector<std::size_t> next;
        for(auto oi:s.objects[current].successors)if(!s.objects[oi].auxiliary&&s.objects[oi].arc.color==s.objects[current].arc.color&&s.objects[oi].time>s.objects[current].time)next.push_back(oi);
        if(next.size()!=1||!seen.insert(next.front()).second||seen.size()>128){valid=false;break;}current=next.front();chains[hand].push_back(current);}
      if(std::abs(s.objects[current].end-finish)>eps)valid=false;
    }
    if(!valid)continue;std::set<std::string> covered;for(auto oi:holds)covered.insert(s.objects[oi].id);for(const auto &chain:chains)for(auto oi:chain)covered.insert(s.objects[oi].id);
    bool missing=false;for(const auto &e:best.at("report").at("issues"))if(e.at("rule")=="E001"&&covered.count(e.at("sources")[0]))missing=true;
    if(!missing)continue;
    const double restore=finish+4*phase;std::array<const json*,2> tails{};std::set<std::string> replaced;
    for(const auto &c:best.at("contacts")){double a=c.at("startMs"),b=c.at("endMs");if(b<=begin||a>=restore)continue;
      bool related=false;for(const auto &id:c.at("sources"))related|=covered.count(id)>0;
      for(const auto &h:best.at("report").at("judgmentHits"))if(h.at("contact")==c.at("id"))related|=covered.count(h.at("source"))>0;
      if(!related)continue;
      if(!c.at("pressSource").is_null()){valid=false;break;}
      for(const auto &h:best.at("report").at("judgmentHits"))if(h.at("contact")==c.at("id")&&!covered.count(h.at("source"))&&h.at("timeMs").get<double>()<restore)valid=false;
      if(b>restore){auto f=c.at("finger").get<std::string>();if(f!="L.index"&&f!="R.index"){valid=false;break;}int hand=f=="R.index";if(tails[hand]){valid=false;break;}tails[hand]=&c;}
      replaced.insert(c.at("id"));
    }
    if(!valid)continue;
    auto arc_point=[&](int hand,double t){auto oi=chains[hand].front();for(auto next:chains[hand])if(s.objects[next].time<=t)oi=next;return s.target(s.objects[oi],t);};
    // The shared index retains the inner Hold's horizontal control. An Arc
    // may outlive its last required score; native replay and the unchanged
    // per-hit TA gate, rather than an endpoint clamp, prove every Arc duty.
    auto shared_point=[&](int hand,double t)->std::optional<judgment::Point>{auto a=arc_point(hand,t),h=s.objects[inner[hand]].point;
      return judgment::Point{h[0],std::clamp(a[1],h[1]-yr,h[1]+yr)};};
    const auto old=best;
    auto make=[&](double down_shift,double transfer_shift)->std::optional<json>{
      auto out=old;json contacts=json::array();for(const auto &c:old.at("contacts"))if(!replaced.count(c.at("id")))contacts.push_back(c);
      auto fresh_id=[&](std::string id){while(std::any_of(contacts.begin(),contacts.end(),[&](const json &c){return c.at("id")==id;}))id+="-next";return id;};
      const double blend=head-2*phase+transfer_shift,arrive=head-phase+transfer_shift;
      for(int hand=0;hand<2;++hand){std::string prefix=hand?"R":"L";double down=begin+3*phase+dwell+down_shift,tail=finish+2*phase;
        if(down>=blend)return {};auto arrival=shared_point(hand,arrive);if(!arrival)return {};
        auto point=[&](double t)->std::optional<judgment::Point>{if(t<blend)return arc_point(hand,t);if(t<arrive){auto q=arc_point(hand,blend);double u=(t-blend)/(arrive-blend);return judgment::Point{q[0]+u*((*arrival)[0]-q[0]),q[1]+u*((*arrival)[1]-q[1])};}return shared_point(hand,std::min(t,finish));};
        std::vector<double> times{down,blend,arrive,tail};for(double t=down;t<finish;t+=phase/5)times.push_back(t);for(auto oi:chains[hand])for(double t:s.objects[oi].target_times)if(t>down&&t<finish)times.push_back(t);
        std::sort(times.begin(),times.end());times.erase(std::unique(times.begin(),times.end()),times.end());json path=json::array(),sources=json::array();for(auto oi:chains[hand])sources.push_back(s.objects[oi].id);sources.push_back(s.objects[inner[hand]].id);
        for(double t:times){repair_checkpoint();auto q=point(t);if(!q)return {};path.push_back({{"timeMs",t},{"point",*q}});}
        if(tails[hand]){const auto &future=*tails[hand];path.push_back({{"timeMs",restore},{"point",stage2_util::path_at(future,restore)}});for(const auto &k:future.at("path"))if(k.at("timeMs").get<double>()>restore)path.push_back(k);tail=future.at("endMs");for(const auto &id:future.at("sources"))if(std::find(sources.begin(),sources.end(),id)==sources.end())sources.push_back(id);}
        contacts.push_back({{"id",fresh_id("shared-hold-index-"+s.objects[inner[hand]].id)},{"finger",prefix+".index"},{"startMs",down},{"endMs",tail},{"pressSource",nullptr},{"sources",sources},{"path",path},{"method","source-shared-hold-opening"}});
        auto ground=[&](std::size_t oi,const std::string &digit,double a,double b){auto q=s.objects[oi].point;contacts.push_back({{"id",fresh_id("shared-hold-"+digit+"-"+s.objects[oi].id)},{"finger",prefix+"."+digit},{"startMs",a},{"endMs",b},{"pressSource",nullptr},{"sources",{s.objects[oi].id}},{"path",json::array({json{{"timeMs",a},{"point",q}},json{{"timeMs",b},{"point",q}}})},{"method","source-shared-hold-opening"}});};
        ground(inner[hand],"thumb",begin+phase+down_shift,head-4*phase+transfer_shift);
        ground(outer[hand],"middle",head+phase+down_shift,finish);
      }out["contacts"]=std::move(contacts);return out;
    };
    std::set<std::string> oldhits;for(const auto &h:old.at("report").at("judgmentHits"))oldhits.insert(h.at("judgment"));
    auto input_rows=[](const json &r){std::multiset<std::string> rows;for(const auto &v:r.at("timelineAudit").at("physicalInputConsumptions"))rows.insert(v.dump());return rows;};
    const auto old_inputs=input_rows(old.at("report"));
    std::string rejection;
    auto admissible=[&](json &p,const std::set<std::string> *nominal){
      if(!same_hand_geometry(p)||!same_hand_techniques_compliant(s,p)){rejection="same-hand-geometry-or-technique";return false;}p["report"]=check(s,p);const auto &r=p.at("report");std::set<std::string> hits;for(const auto &h:r.at("judgmentHits"))hits.insert(h.at("judgment"));
      if(hits.size()<=oldhits.size()||!std::includes(hits.begin(),hits.end(),oldhits.begin(),oldhits.end())||(nominal&&!std::includes(hits.begin(),hits.end(),nominal->begin(),nominal->end()))){rejection="judgment-ledger";return false;}
      if(!replay_repair_progress(old.at("report"),r,hits)){rejection="replay-events";return false;}
      if(r.at("physicalContactPeak").get<int>()>old.at("report").at("physicalContactPeak").get<int>()){rejection="physical-peak";return false;}
      if(input_rows(r)!=old_inputs){rejection="physical-input-ledger";return false;}
      if(!continuous_red_repair_admitted(s,old,p)){rejection="transition-motion";return false;}
      auto local=r;local["judgmentHits"]=json::array();for(const auto &h:r.at("judgmentHits"))if(covered.count(h.at("source")))local["judgmentHits"].push_back(h);
      if(measure_touch_area_stability(s,p,local).at("minimumStability").get<double>()<threshold){rejection="touch-area-stability";return false;}
      p["fingerPolicy"]=finger_policy(s,p,necessity);bool scope=p.at("fingerPolicy").at("fingerScopeSupported").get<bool>()&&p.at("fingerPolicy").at("sameHandGeometryCompliant").get<bool>();if(!scope)rejection="Source-scope";return scope;
    };
    auto candidate=make(0,0);bool accepted=candidate&&admissible(*candidate,nullptr);json phases=json::array({json{{"downShiftMs",0},{"transferShiftMs",0},{"passed",accepted}}});
    if(accepted){std::set<std::string> nominal;for(const auto &h:candidate->at("report").at("judgmentHits"))nominal.insert(h.at("judgment"));
      for(double a:endpoint_shifts(phase)){if(!accepted)break;for(double b:endpoint_shifts(phase)){if(a==0&&b==0)continue;OuterNominalReplay probe(a!=0||b!=0);auto p=make(a,b);bool pass=p&&admissible(*p,&nominal);phases.push_back({{"downShiftMs",a},{"transferShiftMs",b},{"passed",pass}});accepted&=pass;if(!accepted)break;}}
    }
    audit.push_back({{"method","source-shared-hold-opening"},{"certificateId",proof.at("id")},{"usedInPlan",accepted},{"phaseVariants",phases},{"rejection",accepted?"":rejection}});
    if(accepted){best=std::move(*candidate);break;}
    // One geometric family uses one existing proposal slot; a failed phase
    // does not manufacture another independent search or repair allowance.
    break;
  }}catch(const RepairDeadlineReached &){audit.push_back({{"status","budget-exhausted"}});}
  best["sharedHoldOpeningAudit"]=std::move(audit);return best;
}
namespace {
// A certified stationary press can steal an opening Arc tick before its
// correct moving index arrives. Spend only the early part of the physical
// input window, then let the established controllers score their own Arcs.
void release_incidental_head_press(const judgment::Source &s,json &best,const Necessity &necessity){
  if(legacy_endpoint_diagnostics()||necessity.certificates.empty())return;
  std::map<std::string,std::set<std::string>> heads;
  for(const auto &issue:best.at("report").at("issues"))
    if(issue.at("rule")=="T003"&&issue.at("reason")=="Stationary shortcut depends on insufficient margin"&&issue.at("sources").size()==2)
      heads[issue.at("sources")[1]].insert(issue.at("sources")[0]);
  if(heads.empty())return;
  const double phase=judgment::definition("techniques").at("margin").at("phaseMs");
  const double dwell=judgment::definition("techniques").at("necessaryPress").at("maximumEpisodeMs");
  std::map<std::string,const judgment::Object*> objects;for(const auto &o:s.objects)objects[o.id]=&o;
  for(std::size_t i=0;i<best.at("contacts").size();++i){
    const auto &c=best.at("contacts")[i];auto h=heads.find(c.at("id"));
    if(h==heads.end()||c.at("finger").get<std::string>().substr(2)=="index"||!c.at("sources").is_array()||c.at("sources").size()!=1||
       c.at("pressSource")!=c.at("sources")[0]||c.at("endMs").get<double>()-c.at("startMs").get<double>()>dwell+eps)continue;
    const auto &sky=*objects.at(c.at("pressSource"));if(sky.kind!="sky"||sky.ticks.size()!=1)continue;
    bool at_head=true;
    for(const auto &id:h->second){const auto &arc=*objects.at(id);
      if(arc.kind!="arc"||arc.auxiliary||std::abs(arc.time-sky.time)>eps||!s.accepts(arc,sky.point,arc.time))at_head=false;}
    if(!at_head)continue;
    const auto &tick=s.ticks[sky.ticks.front()];
    const double down=tick.early+phase,up=sky.time-1.;
    if(down>=up||up-down>dwell||down+phase>tick.end||up>c.at("endMs").get<double>())continue;
    repair_checkpoint();auto candidate=best;auto &press=candidate["contacts"][i];
    const auto point=c.at("path").front().at("point");
    press["startMs"]=down;press["endMs"]=up;
    press["path"]=json::array({json{{"timeMs",down},{"point",point}},json{{"timeMs",up},{"point",point}}});
    auto r=check(s,candidate);const auto &old=best.at("report");
    if(!replay_repair_progress(old,r,{}))continue;
    std::set<std::string> acquired;
    for(const auto &v:r.at("judgmentHits"))if(h->second.count(v.at("source"))){
      const auto &arc=*objects.at(v.at("source"));const auto owner=required_arc_hand(int(arc.arc.color))+".index";
      for(const auto &controller:candidate.at("contacts"))if(controller.at("id")==v.at("contact")&&controller.at("finger")==owner&&
          std::find(controller.at("sources").begin(),controller.at("sources").end(),v.at("source"))!=controller.at("sources").end())
        acquired.insert(v.at("source"));
    }
    if(acquired!=h->second)continue;
    std::multiset<std::string> inputs,expected;
    for(const auto &v:r.at("timelineAudit").at("physicalInputConsumptions"))inputs.insert(v.dump());
    for(auto v:old.at("timelineAudit").at("physicalInputConsumptions")){
      if(v.at("contact")==c.at("id")&&v.at("source")==sky.id)v["timeMs"]=down;
      expected.insert(v.dump());
    }
    if(inputs!=expected||!refinement_touch_area_admitted(s,best,old,candidate,r)||
       !continuous_red_repair_admitted(s,best,candidate))continue;
    candidate["report"]=std::move(r);auto policy=finger_policy(s,candidate,necessity);
    if(!policy.at("fingerScopeSupported").get<bool>()||!policy.at("sameHandGeometryCompliant").get<bool>())continue;
    candidate["fingerPolicy"]=std::move(policy);candidate["measurements"]=demands(s,candidate);
    candidate["incidentalHeadRelease"]={{"input",sky.id},{"movingControllersRecovered",acquired},{"downMs",down},{"upMs",up}};
    best=std::move(candidate);
  }
}
}
json apply_ergonomic_candidates(const judgment::Source &s,const json &input,const Necessity &necessity){
  MotionFrame motion_frame(s);
  auto best=input;
  try{release_incidental_head_press(s,best,necessity);}catch(const RepairDeadlineReached &){}
  {WorkSlice work_slice(.12);RepairBudget budget(2.);
    best=shared_hold_openings(s,best,necessity);
    best=recover_hold_activations(s,best,necessity);
    best=complete_certified_holds(s,best,necessity);}
  reserved_multifinger_stage_two(s,best,necessity);
  // Missing certified downs get the inexpensive matched batch before costly
  // whole-control offloads. A partially applied proof is still pending work.
  bool missing_certified_down=false;
  for(const auto &e:best.at("report").at("issues"))if(e.at("rule")=="E001")
    for(const auto &p:necessity.certificates)if(std::find(p.at("downSources").begin(),p.at("downSources").end(),e.at("sources")[0])!=p.at("downSources").end())missing_certified_down=true;
  if(missing_certified_down&&!solve_expired(3))try{RepairBudget packets(2.);best=complete_necessary_packets(s,best,necessity);}catch(const RepairDeadlineReached &){}
  try{best=BuildCertifiedContinuousPortfolio(s,best,necessity);}catch(const RepairDeadlineReached &){}
  json audit=best.value("ergonomicCandidateAudit",json::array());
  auto hitset=[](const json &r){std::set<std::string> v;for(const auto &h:r.at("judgmentHits"))v.insert(h.at("judgment"));return v;};
  auto failures=[](const json &r){auto v=stable_rule_keys(r);auto a=stable_event_keys(r.at("timelineAudit").at("ambiguities"));v.insert(a.begin(),a.end());return v;};
  auto risks=[](const json &r){std::set<std::string> v;if(red_repair_phase)return v;for(const auto &w:r.at("warnings"))if(w.at("rule")=="T002"||w.at("rule")=="T003")v.insert(stable_event_key(w));return v;};
  // Hold activation has an interval and must not enter Tap/Sky-only packet
  // builders, which place their discrete down at the exact nominal onset.
  auto input_sources=[](const json &proof){auto ids=proof.value("downSources",json::array());
    for(const auto &id:proof.value("holdActivationSources",json::array()))ids.push_back(id);return ids;};
  auto missing_down=[&](const json &proof){for(const auto &id:input_sources(proof)){
    bool hit=false;for(const auto &h:best.at("report").at("judgmentHits"))if(h.at("source")==id)hit=true;
    if(!hit)return true;
  }return false;};
  auto proofs=necessity.certificates;
  std::stable_sort(proofs.begin(),proofs.end(),[&](const json &a,const json &b){return missing_down(a)>missing_down(b);});
  try{for(const auto &proof:proofs){if(proof.value("basis","")!="ergonomic")continue;
    if(proof.at("kind")=="ergonomic-concurrent-occupancy"&&!missing_down(proof)&&repair_work_exhausted())continue;
    if(proof.at("kind")=="ergonomic-concurrent-occupancy"&&!proof.contains("candidateContacts")){
      for(const auto &id:input_sources(proof)){
        auto it=std::find_if(s.objects.begin(),s.objects.end(),[&](const auto &o){return o.id==id;});
        if(it==s.objects.end()||(!discrete(*it)&&it->kind!="hold"))continue;
        const bool hold_down=it->kind=="hold"&&proof.value("supportMethod","")=="single-judgment-hold-input-window";
        if(it->kind=="hold"&&!hold_down)continue;
        bool hit=false;for(const auto &h:best.at("report").at("judgmentHits"))if(h.at("source")==id)hit=true;
        if(hold_down&&hit)continue;
        bool mirror_frame=false;for(const auto &object:s.objects)if(std::abs(object.point[0]-.5)>eps){mirror_frame=object.point[0]>.5;break;}
        std::vector<std::string> thumbs=(it->point[0]>.5||(it->point[0]==.5&&mirror_frame))?std::vector<std::string>{"R.thumb","L.thumb"}:std::vector<std::string>{"L.thumb","R.thumb"};
        for(const auto &thumb:thumbs){
          auto candidate=best;
          if(hit){
            bool offloaded=false;
            for(auto &c:candidate["contacts"]){
              bool owns=false;for(const auto &h:best.at("report").at("judgmentHits"))if(h.at("source")==id&&h.at("contact")==c.at("id"))owns=true;
              if(!owns||(c.at("finger")!="L.index"&&c.at("finger")!="R.index"))continue;
              const judgment::Object *control=nullptr;
              for(const auto &sid:c.at("sources"))for(const auto &o:s.objects)if(o.id==sid&&(o.kind=="arc"||o.kind=="hold")&&!o.auxiliary&&o.time<=it->time&&o.end>=it->time+8)control=&o;
              if(!control)continue;
              // Removing the down removes its complete index excursion. A
              // nearby-knot patch can leave short controls on a return chord.
              auto &path=c["path"];
              double lo=std::max(c.at("startMs").get<double>(),control->time);
              double hi=std::min(c.at("endMs").get<double>(),control->end);
              for(auto &k:path){double t=k.at("timeMs");if(t>=lo&&t<=hi)k["point"]=s.target(*control,t);}
              for(double t:control->target_times)if(t>=lo&&t<=hi)path.push_back({{"timeMs",t},{"point",s.target(*control,t)}});
              for(double t:{lo,hi})path.push_back({{"timeMs",t},{"point",s.target(*control,t)}});
              std::stable_sort(path.begin(),path.end(),[](const json &a,const json &b){return a.at("timeMs").get<double>()<b.at("timeMs").get<double>();});
              path.erase(std::unique(path.begin(),path.end(),[](const json &a,const json &b){return a.at("timeMs")==b.at("timeMs");}),path.end());
              if(c.at("pressSource")==id)c["pressSource"]=nullptr;
              json retained=json::array();for(const auto &sid:c.at("sources"))if(sid!=id)retained.push_back(sid);c["sources"]=retained;offloaded=true;
            }
            if(!offloaded)continue;
          }
          auto contact=ergonomic_contact(s,std::size_t(it-s.objects.begin()),thumb);
          if(hold_down){const auto &window=proof.at("activationWindowMs");
            double dwell=judgment::definition("techniques").at("necessaryPress").at("maximumEpisodeMs");
            double down=(window[0].get<double>()+window[1].get<double>()-dwell)/2;
            contact["startMs"]=down;contact["endMs"]=down+dwell;contact["path"]={json{{"timeMs",down},{"point",it->point}},json{{"timeMs",down+dwell},{"point",it->point}}};}
          candidate["contacts"].push_back(contact);
          auto oldhits=hitset(best.at("report")),oldfail=failures(best.at("report")),oldrisks=risks(best.at("report"));
          std::set<std::string> oldinputs;for(const auto &v:best.at("report").at("timelineAudit").at("physicalInputConsumptions"))oldinputs.insert(v.at("source"));
          auto admissible=[&](json &p){if(!same_hand_geometry(p)||!same_hand_techniques_compliant(s,p))return false;p["report"]=check(s,p);const auto &r=p.at("report");
            auto h=hitset(r),f=failures(r),w=risks(r);std::set<std::string> inputs;for(const auto &v:r.at("timelineAudit").at("physicalInputConsumptions"))inputs.insert(v.at("source"));
            if(r.at("physicalContactPeak").get<int>()>5||!std::includes(h.begin(),h.end(),oldhits.begin(),oldhits.end())||!std::includes(oldfail.begin(),oldfail.end(),f.begin(),f.end())||!std::includes(oldrisks.begin(),oldrisks.end(),w.begin(),w.end())||!std::includes(inputs.begin(),inputs.end(),oldinputs.begin(),oldinputs.end()))return false;
            if(hold_down){auto warnings=[](const json &report){json rows=json::array();for(const auto &e:report.at("warnings"))if(e.at("rule")=="T002"||e.at("rule")=="T003")rows.push_back(e);return stable_event_rows(rows);};
              auto before=warnings(best.at("report")),after=warnings(r);
              if(!replay_repair_progress(best.at("report"),r,h)||!std::includes(before.begin(),before.end(),after.begin(),after.end())||
                 stable_event_rows(r.at("timelineAudit").at("physicalInputConsumptions"))!=stable_event_rows(best.at("report").at("timelineAudit").at("physicalInputConsumptions")))return false;}
            p["fingerPolicy"]=finger_policy(s,p,necessity);return p.at("fingerPolicy").at("fingerScopeSupported").get<bool>();};
          bool clean=admissible(candidate);
          double before=demands(s,best).at("cost").at("total"),after=clean?demands(s,candidate).at("cost").at("total").get<double>():before;
          bool accepted=clean&&(candidate.at("report").at("issues").size()<best.at("report").at("issues").size()||after+proof.value("sameHandSpanCoordinationCost",0.)<before);
          json phases=json::array({json{{"endpointShiftMs",0},{"passed",clean}}});
          if(accepted)for(double delta:endpoint_shifts(robustness_settings().at("phaseMs").get<double>(),false)){
            OuterNominalReplay probe(delta!=0);auto v=candidate;auto &c=v["contacts"].back();
            double shift=hold_down?delta:delta/4;c["startMs"]=c.at("startMs").get<double>()+shift;c["endMs"]=c.at("endMs").get<double>()+shift;for(auto &k:c["path"])k["timeMs"]=k.at("timeMs").get<double>()+shift;
            bool pass=admissible(v);accepted&=pass;phases.push_back({{"endpointShiftMs",delta},{"passed",pass}});
          }
          audit.push_back({{"certificateId",proof.at("id")},{"usedInPlan",accepted},{"phaseVariants",phases}});
          if(accepted){best=std::move(candidate);best["measurements"]=demands(s,best);break;}
        }
      }
      continue;
    }
    auto candidate=best;std::set<std::string> covered;for(const auto &id:proof.at("sources"))covered.insert(id);
    json additions=json::array();
    if(proof.contains("candidateContacts")){
      additions=proof.at("candidateContacts");covered.clear();for(const auto &c:additions)covered.insert(c.at("pressSource"));
    }
    else {
      std::vector<std::size_t> objects;for(std::size_t i=0;i<s.objects.size();++i)if(std::find(proof.at("continuousSources").begin(),proof.at("continuousSources").end(),json(s.objects[i].id))!=proof.at("continuousSources").end())objects.push_back(i);
      if(objects.size()<3||objects.size()>4)continue;
      const bool reflected=source_search_mirror(s);
      std::stable_sort(objects.begin(),objects.end(),[&](auto i,auto j){return source_search_key(s.objects[i],reflected)<source_search_key(s.objects[j],reflected);});
      // Sorting sources by x does not assign physical color roles: a blue
      // source can be to the right of red. Enumerate the small role matching
      // with native-dye-conditioned hands at each tick and exact same-hand geometry.
      std::vector<std::string> fingers{"L.index","R.index","L.thumb","R.thumb"};
      if(reflected)for(auto &f:fingers)f[0]=f[0]=='L'?'R':'L';
      std::vector<std::string> owners,trial;json routes=json::array();double minimum_cost=std::numeric_limits<double>::infinity();
      std::function<void(std::size_t,double)> match=[&](std::size_t k,double cost){
        if(k==objects.size()){if(cost<minimum_cost-eps&&same_hand_geometry(json{{"contacts",routes}})){minimum_cost=cost;owners=trial;}return;}
        for(const auto &f:fingers){if(std::find(trial.begin(),trial.end(),f)!=trial.end()||!arc_candidate_span(s,s.objects[objects[k]],f,s.objects[objects[k]].time,s.objects[objects[k]].end))continue;
          auto c=ergonomic_contact(s,objects[k],f);double extra=f.substr(2)=="index"?0.:1.;
          if(s.objects[objects[k]].kind=="arc"&&extra)extra+=1.;
          routes.push_back(c);trial.push_back(f);match(k+1,cost+extra);trial.pop_back();routes.erase(routes.size()-1);
        }
      };match(0,0.);
      if(owners.empty()){
        double lo=proof.at("startMs"),hi=proof.at("endMs");
        // Candidate extent follows the actual continuous Source support;
        // fresh finger_policy below still decides every object's permission.
        for(auto oi:objects){lo=std::min(lo,s.objects[oi].time);hi=std::max(hi,s.objects[oi].end);}
        auto alternatives=local_layer_candidates(s,best,necessity,lo,hi);
        const auto oldhits=hitset(best.at("report")),oldfail=failures(best.at("report")),oldrisks=risks(best.at("report"));
        std::set<std::string> oldinputs;for(const auto &v:best.at("report").at("timelineAudit").at("physicalInputConsumptions"))oldinputs.insert(v.at("source"));
        auto valid=[&](json &q){
          if(!same_hand_geometry(q)||!same_hand_techniques_compliant(s,q))return false;
          q["report"]=check(s,q);const auto &r=q.at("report");auto h=hitset(r),f=failures(r),w=risks(r);
          std::set<std::string> inputs;for(const auto &v:r.at("timelineAudit").at("physicalInputConsumptions"))inputs.insert(v.at("source"));
          if(!std::includes(h.begin(),h.end(),oldhits.begin(),oldhits.end())||!std::includes(oldfail.begin(),oldfail.end(),f.begin(),f.end())||!std::includes(oldrisks.begin(),oldrisks.end(),w.begin(),w.end())||!std::includes(inputs.begin(),inputs.end(),oldinputs.begin(),oldinputs.end()))return false;
          if(r.at("physicalContactPeak").get<int>()>std::max(best.at("report").at("physicalContactPeak").get<int>(),proof.at("minimumDistinctFingers").get<int>()))return false;
          q["fingerPolicy"]=finger_policy(s,q,necessity);return q.at("fingerPolicy").at("fingerScopeSupported").get<bool>();
        };
        std::size_t tried=0;bool applied=false;
        for(auto &q:alternatives){repair_checkpoint();++tried;
          if(measure_route_speed_excess(q)>=measure_route_speed_excess(best)-eps||!valid(q))continue;
          bool robust=true;
          for(double delta:endpoint_shifts(robustness_settings().at("phaseMs").get<double>(),false)){
            OuterNominalReplay probe(delta!=0);auto v=q;
            for(auto &c:v["contacts"]){auto original=std::find_if(best.at("contacts").begin(),best.at("contacts").end(),[&](const json &x){return x.at("id")==c.at("id");});
              if(original!=best.at("contacts").end()&&*original==c)continue;
              if(c.at("pressSource").is_null()){if(!ergonomic_endpoints(c,delta)){robust=false;break;}}
              else {c["startMs"]=c.at("startMs").get<double>()+delta;c["endMs"]=c.at("endMs").get<double>()+delta;for(auto &k:c["path"])k["timeMs"]=k.at("timeMs").get<double>()+delta;}
            }
            if(!robust||!valid(v)){robust=false;break;}
          }
          if(robust){best=std::move(q);best["measurements"]=demands(s,best);applied=true;}
        }
        audit.push_back({{"certificateId",proof.at("id")},{"status",applied?"local-takeover-applied":"local-takeover-unresolved"},{"candidates",tried},{"usedInPlan",applied}});continue;
      }
      for(std::size_t j=0;j<objects.size();++j)additions.push_back(ergonomic_contact(s,objects[j],owners[j]));
      // Discrete downs remain on their original base contacts. Full replay
      // rejects busy-finger collisions instead of silently moving other inputs.
      covered.clear();for(const auto &id:proof.at("continuousSources"))covered.insert(id);
    }
    std::map<std::string,std::set<std::string>> actual;
    std::map<std::string,double> last_hit_time;
    for(const auto &h:best.at("report").at("judgmentHits")){
      actual[h.at("contact")].insert(h.at("source"));
      auto &lt=last_hit_time[h.at("contact")];
      lt=std::max(lt,h.at("timeMs").get<double>());
    }
    const double phase=judgment::definition("techniques").at("margin").at("phaseMs");
    std::map<std::string,double> addition_first_start;
    for(const auto &d:additions){
      auto f=d.at("finger").get<std::string>();double st=d.at("startMs").get<double>();
      auto it=addition_first_start.find(f);
      if(it==addition_first_start.end()||st<it->second)addition_first_start[f]=st;
    }
    json retained=json::array();bool blocked=false;
    for(const auto &c:best.at("contacts")){
      bool affected=false;auto sources=actual[c.at("id")];for(const auto &id:c.value("sources",json::array()))sources.insert(id);
      for(const auto &id:sources)if(covered.count(id))affected=true;
      if(!affected){
        auto it_add=addition_first_start.find(c.at("finger").get<std::string>());
        if(proof.at("kind")=="ergonomic-sustained-overlap"&&it_add!=addition_first_start.end()){
          double t_add=it_add->second;
          double c_start=c.at("startMs").get<double>(),c_end=c.at("endMs").get<double>();
          auto lt_it=last_hit_time.find(c.at("id"));
          double lh=(lt_it==last_hit_time.end()?c_start:lt_it->second);
          if(c_start<t_add&&c_end>t_add-phase-8&&lh+phase+4<=t_add-phase-4){
            auto d=c;double trim_end=std::max(c_start+8,lh+phase+4);
            d["endMs"]=trim_end;
            const auto &path=c.at("path");
            auto pt_at=[&](double t){auto it=std::upper_bound(path.begin(),path.end(),t,[](double x,const json &k){return x<k.at("timeMs").get<double>();});
              if(it==path.begin())return path.front().at("point").get<judgment::Point>();if(it==path.end())return path.back().at("point").get<judgment::Point>();
              auto prev=std::prev(it);double f=(t-prev->at("timeMs").get<double>())/(it->at("timeMs").get<double>()-prev->at("timeMs").get<double>());
              auto a=prev->at("point").get<judgment::Point>(),b=it->at("point").get<judgment::Point>();return judgment::Point{a[0]+f*(b[0]-a[0]),a[1]+f*(b[1]-a[1])};};
            d["path"]=json::array();for(const auto &k:path)if(k.at("timeMs").get<double>()<trim_end)d["path"].push_back(k);
            d["path"].push_back({{"timeMs",trim_end},{"point",pt_at(trim_end)}});
            retained.push_back(std::move(d));continue;
          }
        }
        retained.push_back(c);continue;
      }
      bool mixed=false;for(const auto &id:sources)if(!covered.count(id))mixed=true;
      // An earlier partial completion can already own one of these controls.
      // Rebuild that episode together with the complete certified group when
      // every actual/declared duty is included; the full replay below retains
      // its hits and input consumptions. Mixed auxiliary duties stay intact.
      if(mixed&&c.at("finger")!="L.index"&&c.at("finger")!="R.index"){blocked=true;break;}
      if(mixed){
        double lo=1e99,hi=-1e99;for(const auto &d:additions){lo=std::min(lo,d.at("startMs").get<double>());hi=std::max(hi,d.at("endMs").get<double>());}
        lo-=phase+4;hi+=phase+4;
        for(const auto &h:best.at("report").at("judgmentHits"))if(h.at("contact")==c.at("id")&&!covered.count(h.at("source"))&&h.at("timeMs").get<double>()>lo&&h.at("timeMs").get<double>()<hi)blocked=true;
        auto point_at=[&](double t){const auto &path=c.at("path");auto it=std::upper_bound(path.begin(),path.end(),t,[](double x,const json &k){return x<k.at("timeMs").get<double>();});
          if(it==path.begin())return path.front().at("point").get<judgment::Point>();if(it==path.end())return path.back().at("point").get<judgment::Point>();
          auto prev=std::prev(it);double f=(t-prev->at("timeMs").get<double>())/(it->at("timeMs").get<double>()-prev->at("timeMs").get<double>());
          auto a=prev->at("point").get<judgment::Point>(),b=it->at("point").get<judgment::Point>();return judgment::Point{a[0]+f*(b[0]-a[0]),a[1]+f*(b[1]-a[1])};};
        auto crop=[&](double a,double b,bool suffix){if(b<=a)return;auto d=c;d["startMs"]=a;d["endMs"]=b;if(suffix){d["id"]=c.at("id").get<std::string>()+"-ergonomic-suffix";d["pressSource"]=nullptr;}
          d["path"]=json::array({json{{"timeMs",a},{"point",point_at(a)}}});for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()>a&&k.at("timeMs").get<double>()<b)d["path"].push_back(k);
          d["path"].push_back({{"timeMs",b},{"point",point_at(b)}});d["sources"]=json::array();for(const auto &id:sources)if(!covered.count(id))d["sources"].push_back(id);retained.push_back(std::move(d));};
        crop(c.at("startMs"),std::min(lo,c.at("endMs").get<double>()),false);crop(std::max(hi,c.at("startMs").get<double>()),c.at("endMs"),true);
      }
    }
    if(blocked&&proof.at("kind")=="ergonomic-sustained-overlap"){
      // Surgical Hold-to-Thumb offload when L.index/R.index carry ongoing Arcs
      // across adjacent segments: keep index carriers intact (stripping only
      // rapid up/down sweep detours to the non-mergeable ground Holds) and place
      // dedicated stationary thumb contacts on the 1-2 non-mergeable Holds.
      std::vector<std::size_t> holds_in_proof,arcs_in_proof;
      for(std::size_t i=0;i<s.objects.size();++i){
        const auto &o=s.objects[i];
        if(std::find(proof.at("continuousSources").begin(),proof.at("continuousSources").end(),json(o.id))==proof.at("continuousSources").end())continue;
        if(o.kind=="hold")holds_in_proof.push_back(i);
        else if(o.kind=="arc")arcs_in_proof.push_back(i);
      }
      if(!holds_in_proof.empty()&&holds_in_proof.size()<=2&&!arcs_in_proof.empty()){
        std::sort(holds_in_proof.begin(),holds_in_proof.end(),[&](auto i,auto j){return s.objects[i].point[0]<s.objects[j].point[0];});
        std::vector<std::string> thumb_names;
        if(holds_in_proof.size()==1)thumb_names.push_back(s.objects[holds_in_proof[0]].point[0]<.5?"L.thumb":"R.thumb");
        else thumb_names={"L.thumb","R.thumb"};
        json thumb_additions=json::array();std::set<std::string> offload_ids;
        bool thumb_conflict=false;
        for(std::size_t k=0;k<holds_in_proof.size();++k){
          const auto &h=s.objects[holds_in_proof[k]];
          const auto &tf=thumb_names[k];
          for(const auto &c:best.at("contacts")){
            if(c.at("finger")!=tf)continue;
            if(c.at("startMs").get<double>()<h.end+phase+8&&c.at("endMs").get<double>()>h.time-phase-8){thumb_conflict=true;break;}
          }
          if(thumb_conflict)break;
          auto tc=ergonomic_contact(s,holds_in_proof[k],tf);
          double proof_a_t=proof.at("startMs").get<double>();
          if(h.time+24<proof_a_t){
            double start_t=proof_a_t;
            tc["startMs"]=start_t;
            double end_t=tc.at("endMs");
            tc["path"]=json::array({json{{"timeMs",start_t},{"point",s.target(h,start_t)}},json{{"timeMs",end_t},{"point",s.target(h,end_t)}}});
          }
          thumb_additions.push_back(std::move(tc));
          offload_ids.insert(h.id);
        }
        if(!thumb_conflict&&!thumb_additions.empty()){
          double h_lo=1e99,h_hi=-1e99;
          for(auto hi_idx:holds_in_proof){h_lo=std::min(h_lo,s.objects[hi_idx].time);h_hi=std::max(h_hi,s.objects[hi_idx].end);}
          // Map each index contact to its active non-hold Arc objects during [h_lo, h_hi]
          std::map<std::string,std::vector<std::pair<double,std::size_t>>> contact_arc_hits;
          std::map<std::string,std::size_t> obj_idx;
          for(std::size_t i=0;i<s.objects.size();++i)obj_idx[s.objects[i].id]=i;
          for(const auto &hit:best.at("report").at("judgmentHits")){
            double ht=hit.at("timeMs").get<double>();
            if(ht<h_lo-60||ht>h_hi+60)continue;
            auto it=obj_idx.find(hit.at("source").get<std::string>());
            if(it!=obj_idx.end()&&s.objects[it->second].kind=="arc")
              contact_arc_hits[hit.at("contact").get<std::string>()].push_back({ht,it->second});
          }
          json surgical_retained=json::array();
          for(const auto &c:best.at("contacts")){
            auto d=c;
            bool touches_hold=false;
            for(const auto &sid:actual[c.at("id")])if(offload_ids.count(sid))touches_hold=true;
            for(const auto &sid:c.value("sources",json::array()))if(offload_ids.count(sid))touches_hold=true;
            if(touches_hold&&(c.at("finger")=="L.index"||c.at("finger")=="R.index")){
              // Strip offloaded Hold IDs from sources; if this index contact has
              // no non-hold hits at all, drop it (thumb now owns the Hold exclusively).
              bool has_other_hit=false;
              for(const auto &sid:actual[c.at("id")])if(!offload_ids.count(sid))has_other_hit=true;
              if(!has_other_hit&&c.at("pressSource").is_null())continue;
              json new_srcs=json::array();
              for(const auto &sid:c.value("sources",json::array()))if(!offload_ids.count(sid))new_srcs.push_back(sid);
              d["sources"]=std::move(new_srcs);
              // Smooth out rapid ground-Hold dips inside [h_lo, h_hi] onto the contact's own Arcs
              auto &ah=contact_arc_hits[c.at("id").get<std::string>()];
              if(!ah.empty()){
                std::sort(ah.begin(),ah.end());
                double c_start=d.at("startMs").get<double>(),c_end=d.at("endMs").get<double>();
                double proof_a=proof.at("startMs").get<double>(),proof_b=proof.at("endMs").get<double>();
                double eff_lo=std::max(h_lo,proof_a);
                double win_lo=std::max(c_start,eff_lo-8),win_hi=std::min(c_end,std::max(h_hi,proof_b)+8);
                // If an unrelated non-arc hit (e.g. an opening Tap at hold onset) lies before
                // proof_a, clamp win_lo after that hit so we still smooth the sustained overlap!
                bool has_other_non_arc_hit=false;
                for(const auto &hit:best.at("report").at("judgmentHits")){
                  if(hit.at("contact")!=c.at("id"))continue;
                  double ht=hit.at("timeMs").get<double>();
                  if(ht<win_lo-4||ht>win_hi+4)continue;
                  auto sid=hit.at("source").get<std::string>();
                  if(offload_ids.count(sid))continue;
                  auto it=obj_idx.find(sid);
                  if(it!=obj_idx.end()&&s.objects[it->second].kind!="arc"){
                    if(ht+12<proof_a)win_lo=std::max(win_lo,ht+12);
                    else if(ht-12>proof_b)win_hi=std::min(win_hi,ht-12);
                    else {has_other_non_arc_hit=true;break;}
                  }
                }
                if(!has_other_non_arc_hit&&win_hi>win_lo+4){
                  auto arc_pt=[&](double t)->judgment::Point{
                    std::size_t best_oi=ah.front().second;double best_dt=1e99;
                    for(auto [ht,oi]:ah){
                      const auto &ao=s.objects[oi];
                      if(t>=ao.time-eps&&t<=ao.end+eps){best_oi=oi;best_dt=0;break;}
                      double dd=std::abs(ht-t);if(dd<best_dt){best_dt=dd;best_oi=oi;}
                    }
                    return s.target(s.objects[best_oi],t);
                  };
                  json new_path=json::array();
                  for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()<win_lo-eps)new_path.push_back(k);
                  std::vector<double> ts{win_lo,win_hi};
                  for(double t=win_lo+20;t<win_hi-eps;t+=20)ts.push_back(t);
                  for(auto [ht,oi]:ah){
                    const auto &ao=s.objects[oi];
                    for(double t:{ao.time,ao.end})if(t>win_lo&&t<win_hi)ts.push_back(t);
                  }
                  std::sort(ts.begin(),ts.end());ts.erase(std::unique(ts.begin(),ts.end(),[](double x,double y){return std::abs(x-y)<1e-6;}),ts.end());
                  for(double t:ts)new_path.push_back({{"timeMs",t},{"point",arc_pt(t)}});
                  for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()>win_hi+eps)new_path.push_back(k);
                  if(new_path.size()>=2)d["path"]=std::move(new_path);
                }
              }
            }
            surgical_retained.push_back(std::move(d));
          }
          additions=std::move(thumb_additions);
          retained=std::move(surgical_retained);
          blocked=false;
        }
      }
    }
    if(blocked){audit.push_back({{"certificateId",proof.at("id")},{"status","mixed-or-existing-extra-contact-preserved"}});continue;}
    for(const auto &c:additions)retained.push_back(c);candidate["contacts"]=retained;
    if(!same_hand_geometry(candidate)||!same_hand_techniques_compliant(s,candidate)){
      audit.push_back({{"certificateId",proof.at("id")},{"usedInPlan",false},{"rejection","same-hand-calendar-or-span"},
        {"phaseVariants",json::array({json{{"endpointShiftMs",0},{"passed",false}}})}});continue;
    }
    candidate["report"]=check(s,candidate);
    auto oldhits=hitset(best.at("report")),oldfail=failures(best.at("report")),oldrisks=risks(best.at("report"));
    std::set<std::string> oldinputs;for(const auto &c:best.at("report").at("timelineAudit").at("physicalInputConsumptions"))oldinputs.insert(c.at("source"));
    std::string rejection;
    auto admissible=[&](json &p){const auto &r=p.at("report");auto h=hitset(r),f=failures(r),w=risks(r);
      std::set<std::string> inputs;for(const auto &c:r.at("timelineAudit").at("physicalInputConsumptions"))inputs.insert(c.at("source"));
      if(!std::includes(inputs.begin(),inputs.end(),oldinputs.begin(),oldinputs.end())){rejection="physical-input-ledger";return false;}
      if(!std::includes(h.begin(),h.end(),oldhits.begin(),oldhits.end())){rejection="judgment-ledger";return false;}
      if(!std::includes(oldfail.begin(),oldfail.end(),f.begin(),f.end())){rejection="replay-constraints";return false;}
      if(!std::includes(oldrisks.begin(),oldrisks.end(),w.begin(),w.end())){rejection="margins";return false;}
      if(r.at("physicalContactPeak").get<int>()>std::max(best.at("report").at("physicalContactPeak").get<int>(),proof.at("minimumDistinctFingers").get<int>())){rejection="physical-peak";return false;}
      p["fingerPolicy"]=finger_policy(s,p,necessity);bool pass=p.at("fingerPolicy").at("fingerScopeSupported").get<bool>();if(!pass)rejection="actual-finger-scope";return pass;};
    auto sweep_pressure=[](const json &plan){
      double total=0.;constexpr double ref_speed=4.0;
      for(const auto &c:plan.at("contacts")){
        const auto &path=c.at("path");
        for(std::size_t i=1;i<path.size();++i){
          double dt=(path[i].at("timeMs").get<double>()-path[i-1].at("timeMs").get<double>())/1000.;
          if(dt<=1e-6)continue;
          auto p0=path[i-1].at("point").get<judgment::Point>(),p1=path[i].at("point").get<judgment::Point>();
          double dist=compat::hypot(p1[0]-p0[0],p1[1]-p0[1]);
          double speed=dist/dt;
          if(speed>ref_speed)total+=dist*std::log2(speed/ref_speed);
        }
      }
      return total;
    };
    auto before_dem=demands(s,best).at("cost"),after_dem=demands(s,candidate).at("cost");
    double before=before_dem.at("total"),after=after_dem.at("total");
    bool reduces_sustained_sweep=false;
    if(proof.at("kind")=="ergonomic-sustained-overlap"){
      double sb=sweep_pressure(best),sa=sweep_pressure(candidate);
      before+=sb;after+=sa;
      double tb=before_dem.value("continuousTravel",0.)+sb,ta=after_dem.value("continuousTravel",0.)+sa;
      reduces_sustained_sweep=(ta+0.1<tb);
    }
    double overhead=proof.value("sameHandSpanCoordinationCost",0.);
    bool nominal=admissible(candidate);
    bool accepted=nominal&&(after+overhead<before||reduces_sustained_sweep||candidate.at("report").at("issues").size()<best.at("report").at("issues").size());
    if(nominal&&!accepted)rejection="no-cost-or-replay-improvement";
    json phases=json::array({json{{"endpointShiftMs",0},{"passed",nominal}}});
    if(accepted)for(double delta:endpoint_shifts(robustness_settings().at("phaseMs").get<double>(),false)){OuterNominalReplay outer_probe(delta!=0);
      auto v=candidate;for(auto &c:v["contacts"])if(c.value("method","")=="source-ergonomic-candidate"){
        // Preserve plateau and motion clocks; move only continuous endpoints.
        if(c.at("pressSource").is_null()){
          if(!ergonomic_endpoints(c,delta)){accepted=false;break;}
        }else{double shift=delta/4; c["startMs"]=c.at("startMs").get<double>()+shift;c["endMs"]=c.at("endMs").get<double>()+shift;for(auto &k:c["path"])k["timeMs"]=k.at("timeMs").get<double>()+shift;}
      }
      v["report"]=check(s,v);bool pass=admissible(v);phases.push_back({{"endpointShiftMs",delta},{"passed",pass}});accepted&=pass;
    }
    audit.push_back({{"certificateId",proof.at("id")},{"twoIndexCost",before},{"ergonomicCost",after+overhead},{"usedInPlan",accepted},{"phaseVariants",phases},{"rejection",accepted?"":rejection}});
    if(accepted){best=std::move(candidate);best["measurements"]=demands(s,best);}
  }
  }catch(const RepairDeadlineReached &){best["ergonomicCandidateBudgetExhausted"]=true;}
  if(best.at("contacts")!=input.at("contacts")&&input.at("report").at("status")=="valid"&&
      review_route_motion(input).at("yellowLineClear").get<bool>()&&!review_route_motion(best).at("yellowLineClear").get<bool>()){
    best=input;audit.push_back({{"certificateId",nullptr},{"method","preserve-clean-motion"},{"usedInPlan",false},{"rejection","yellow-motion-regression"}});
  }
  best["ergonomicCandidateAudit"]=audit;best["fingerPolicy"]=finger_policy(s,best,necessity);return best;
}
// A middle can replace the released preparation thumb in a real four-Hold
// arrangement when both indices already share their Hold and Arc duties.
// This uses the existing four-control Source witness and its original quota;
// it never turns an ergonomic preference into unrestricted digit permission.
static std::map<std::string,std::set<std::string>> shared_four_hold_middles(
    const judgment::Source &s,const json &plan,const Necessity &necessity){
  std::map<std::string,std::set<std::string>> result;
  if(std::none_of(plan.at("contacts").begin(),plan.at("contacts").end(),[](const json &c){return c.at("finger")=="L.middle"||c.at("finger")=="R.middle";}))return result;
  std::map<std::string,const json*> contacts;for(const auto &c:plan.at("contacts"))contacts[c.at("id")]=&c;
  std::map<std::string,const judgment::Object*> objects;for(const auto &o:s.objects)objects[o.id]=&o;
  const auto &hits=plan.at("report").at("judgmentHits");
  const double phase=judgment::definition("techniques").at("margin").at("phaseMs");
  const double minimum=judgment::definition("techniques").at("ergonomicSustainedOverlap").at("minimumSpanMs");
  auto point=[](const json &c,double t){const auto &path=c.at("path");auto it=std::upper_bound(path.begin(),path.end(),t,[](double t,const json &k){return t<k.at("timeMs").get<double>();});
    if(it==path.begin())return it->at("point").get<judgment::Point>();if(it==path.end())return path.back().at("point").get<judgment::Point>();
    auto a=std::prev(it);double w=(t-a->at("timeMs").get<double>())/(it->at("timeMs").get<double>()-a->at("timeMs").get<double>());auto p=a->at("point").get<judgment::Point>(),q=it->at("point").get<judgment::Point>();return judgment::Point{p[0]+w*(q[0]-p[0]),p[1]+w*(q[1]-p[1])};};
  for(const auto &proof:necessity.certificates){
    if(proof.value("basis","")!="ergonomic"||proof.at("kind")!="ergonomic-sustained-overlap"||proof.at("minimumDistinctFingers")!=4)continue;
    // A stronger existing witness may also list the two shareable Arcs.
    // Recover only its four separated Hold controls, never count those Arcs
    // as additional independent fingers or expand the witness's clocks.
    std::vector<std::string> holds;for(const auto &id:proof.at("continuousSources"))
      if(auto it=objects.find(id.get<std::string>());it!=objects.end()&&it->second->kind=="hold")holds.push_back(id);
    if(holds.size()!=4)continue;
    double lo=proof.at("startMs"),hi=proof.at("endMs");std::map<std::string,std::string> owners;bool valid=true;
    for(std::size_t i=0;i<holds.size();++i)for(std::size_t j=0;j<i;++j)
      if(!ergonomic_separate(s,*objects.at(holds[i]),*objects.at(holds[j]),lo,hi))valid=false;
    if(!valid)continue;
    for(const auto &id:holds){
      std::string owner;for(const auto &h:hits)if(h.at("source")==id&&h.at("timeMs").get<double>()>=lo+phase&&h.at("timeMs").get<double>()<=hi-phase){
        auto cid=h.at("contact").get<std::string>();if(!owner.empty()&&owner!=cid){valid=false;break;}owner=cid;}
      if(!valid||owner.empty()||!contacts.count(owner)){valid=false;break;}owners[id]=owner;
    }
    if(!valid)continue;std::set<std::string> ids,names,middles;
    for(const auto &[source,cid]:owners){(void)source;const auto &c=*contacts.at(cid);ids.insert(cid);names.insert(c.at("finger"));lo=std::max(lo,c.at("startMs").get<double>());hi=std::min(hi,c.at("endMs").get<double>());}
    if(ids.size()!=4||names!=std::set<std::string>{"L.index","R.index","L.middle","R.middle"}||hi-lo<minimum)continue;
    const auto &presence=s.presence_windows(lo,hi);
    for(const auto &[source,cid]:owners){const auto &o=*objects.at(source);const auto &c=*contacts.at(cid);auto finger=c.at("finger").get<std::string>();
      bool present=false;for(auto w:presence[std::size_t(&o-s.objects.data())])if(w[0]<=lo+eps&&w[1]>=hi-eps)present=true;
      if(!present||!s.accepts(o,point(c,lo),lo)||!s.accepts(o,point(c,hi),hi)){valid=false;break;}
      for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()>lo&&k.at("timeMs").get<double>()<hi&&!s.accepts(o,k.at("point").get<judgment::Point>(),k.at("timeMs"))){valid=false;break;}
      for(auto ti:o.ticks)if(s.ticks[ti].time>=lo&&s.ticks[ti].time<=hi){bool earned=false;for(const auto &h:hits)if(h.at("judgment")==s.ticks[ti].id&&h.at("contact")==cid)earned=true;if(!earned)valid=false;}
      if(finger=="L.index"||finger=="R.index"){
        double first=std::numeric_limits<double>::infinity(),last=-first;
        for(const auto &h:hits)if(h.at("contact")==cid&&h.at("timeMs").get<double>()>=lo&&h.at("timeMs").get<double>()<=hi&&objects.at(h.at("source"))->kind=="arc"){
          first=std::min(first,h.at("timeMs").get<double>());last=std::max(last,h.at("timeMs").get<double>());}
        if(last-first<minimum)valid=false;
      }else{
        double down=c.at("startMs"),end=c.at("endMs");
        if(!c.at("pressSource").is_null()||down<proof.at("startMs").get<double>()||end>proof.at("endMs").get<double>()||!s.accepts(o,point(c,down),down))valid=false;
        for(const auto &h:hits)if(h.at("contact")==cid&&h.at("source")!=source)valid=false;
        for(const auto &other:plan.at("contacts")){if(other.at("id")==cid)continue;auto f=other.at("finger").get<std::string>();
          double t=other.at("startMs");if(t>=o.time&&t<=down+eps&&s.accepts(o,point(other,t),t))valid=false;
          if(f[0]==finger[0]&&f.substr(2)=="thumb"&&other.at("startMs").get<double>()<end&&other.at("endMs").get<double>()>down)valid=false;
        }
        middles.insert(cid);
      }
      if(!valid)break;
    }
    if(valid&&middles.size()==2)for(const auto &cid:middles)result[cid].insert(proof.at("id"));
  }
  return result;
}
json finger_policy(const judgment::Source &s,const json &plan,const Necessity &source_necessity){
  const auto invoked=invocation_certificates(s,plan);
  std::optional<Necessity> extended;
  if(!invoked.empty()){
    extended=source_necessity;
    for(const auto &proof:invoked)extended->certificates.push_back(proof);
  }
  const auto &necessity=extended?*extended:source_necessity;
  const auto shared_middles=shared_four_hold_middles(s,plan,necessity);
  json episodes=json::array(),family_issues=json::array();bool all=true;std::map<std::string,std::vector<std::string>> actual;
  std::map<std::string,std::string> judgment_contact;
  const bool has_extras=std::any_of(plan.at("contacts").begin(),plan.at("contacts").end(),[](const json &c){return c.at("finger")!="L.index"&&c.at("finger")!="R.index";});
  struct HitSpan {double first=std::numeric_limits<double>::infinity(),last=-std::numeric_limits<double>::infinity();};
  std::map<std::string,std::map<std::string,HitSpan>> hit_spans;
  for(const auto &h:plan.at("report").at("judgmentHits")){
    actual[h.at("contact")].push_back(h.at("source"));judgment_contact[h.at("judgment")]=h.at("contact");
    if(has_extras){auto &span=hit_spans[h.at("contact")][h.at("source")];double t=h.at("timeMs");span.first=std::min(span.first,t);span.last=std::max(span.last,t);}
  }
  // Replays call admission repeatedly. Index event clocks once: scanning all
  // contacts/hits for every auxiliary entry can consume the repair slice.
  std::map<int,std::vector<double>> interruptions;
  std::map<int,std::vector<std::pair<double,std::string>>> acquisitions;
  std::map<std::string,std::map<std::string,double>> carrier_acquisitions;
  if(has_extras)for(const auto &e:plan.at("report").at("timelineAudit").at("dye")){
    const auto kind=e.at("kind").get<std::string>();int color=e.at("color");double t=e.at("timeMs");
    if(kind=="proximity-release"||kind=="cooldown-start"||kind=="protected-up")interruptions[color].push_back(t);
    else if(kind=="acquire"){
      acquisitions[color].push_back({t,e.at("contact")});
      // A connected predecessor may have no scoring ticks. Its real color
      // acquisition still starts this carrier; declared Source IDs do not.
      if(e.contains("source")&&e.at("source").is_string()){
        auto &roots=carrier_acquisitions[e.at("contact")];auto [it,inserted]=roots.emplace(e.at("source"),t);
        if(!inserted)it->second=std::min(it->second,t);
      }
    }
  }
  for(auto &[color,clocks]:interruptions){(void)color;std::sort(clocks.begin(),clocks.end());}
  for(auto &[color,events]:acquisitions){(void)color;std::sort(events.begin(),events.end());}
  auto interruption_after=[&](int color,const std::string &contact,double begin){
    double end=std::numeric_limits<double>::infinity();
    if(auto found=interruptions.find(color);found!=interruptions.end()){
      auto next=std::upper_bound(found->second.begin(),found->second.end(),begin);if(next!=found->second.end())end=*next;}
    if(auto found=acquisitions.find(color);found!=acquisitions.end()){
      auto next=std::upper_bound(found->second.begin(),found->second.end(),begin,[](double t,const auto &event){return t<event.first;});
      for(;next!=found->second.end();++next)if(next->second!=contact){end=std::min(end,next->first);break;}}
    return end;
  };
  std::map<double,std::map<std::string,int>> extra_events;
  if(has_extras)for(const auto &c:plan.at("contacts")){
    ++extra_events[c.at("startMs")][c.at("finger")];--extra_events[c.at("endMs")][c.at("finger")];
  }
  std::vector<std::pair<double,std::size_t>> extra_activity,auxiliary_activity;std::map<std::string,int> active_extra_counts;
  for(const auto &[t,deltas]:extra_events){for(const auto &[finger,delta]:deltas){auto &count=active_extra_counts[finger];count+=delta;if(count<=0)active_extra_counts.erase(finger);}
    std::size_t auxiliary=0;for(const auto &[finger,count]:active_extra_counts){(void)count;if(finger!="L.index"&&finger!="R.index")++auxiliary;}
    extra_activity.push_back({t,contacts_beyond_base(active_extra_counts.size())});auxiliary_activity.push_back({t,auxiliary});}
  auto active_at=[&](double t){auto it=std::upper_bound(extra_activity.begin(),extra_activity.end(),t,[](double clock,const auto &state){return clock<state.first;});
    return it==extra_activity.begin()?std::size_t(0):std::prev(it)->second;};
  auto auxiliary_at=[&](double t){auto it=std::upper_bound(auxiliary_activity.begin(),auxiliary_activity.end(),t,[](double clock,const auto &state){return clock<state.first;});
    return it==auxiliary_activity.begin()?std::size_t(0):std::prev(it)->second;};
  // A down may consume a necessary physical Source while missing its target
  // score window. It remains an execution error, not an absent physical input.
  for(const auto &p:plan.at("report").at("timelineAudit").at("physicalInputConsumptions"))
    if(!p.at("targetJudgmentHit").get<bool>())actual[p.at("contact")].push_back(p.at("source"));
  // A short real down can activate a Hold before its first scoring window,
  // then hand every tick to an existing controller. Recover that physical
  // duty from Source geometry and chronology, never from declared sources.
  std::map<std::string,std::set<std::string>> hold_activations;
  if(has_extras){
    const double short_press=judgment::definition("techniques").at("necessaryPress").at("maximumEpisodeMs");
    std::vector<const json*> short_extras;
    for(const auto &c:plan.at("contacts"))if(c.at("finger")!="L.index"&&c.at("finger")!="R.index"&&
        c.at("endMs").get<double>()-c.at("startMs").get<double>()<=short_press+eps)short_extras.push_back(&c);
    for(auto oi:s.hold_objects){if(short_extras.empty())break;const auto &o=s.objects[oi];
      const json *first=nullptr;double earliest=std::numeric_limits<double>::infinity();bool tied=false;
      for(const auto *c:short_extras){double t=c->at("startMs");
        if(t<o.time||t>o.end||c->at("path").empty()||!s.accepts(o,c->at("path").front().at("point").get<judgment::Point>(),t))continue;
        if(t<earliest-eps){earliest=t;first=c;tied=false;}else if(std::abs(t-earliest)<=eps)tied=true;
      }
      if(!first||tied)continue;
      bool redundant=false;
      for(const auto &c:plan.at("contacts")){double t=c.at("startMs");if(&c==first||t<o.time||t>earliest+eps||c.at("path").empty())continue;
        if(s.accepts(o,c.at("path").front().at("point").get<judgment::Point>(),t)){redundant=true;break;}}
      if(redundant)continue;
      double first_hit=std::numeric_limits<double>::infinity();
      for(const auto &h:plan.at("report").at("judgmentHits"))if(h.at("source")==o.id)first_hit=std::min(first_hit,h.at("timeMs").get<double>());
      if(earliest>first_hit||!std::isfinite(first_hit))continue;
      const auto cid=first->at("id").get<std::string>();hold_activations[cid].insert(o.id);
      if(std::find(actual[cid].begin(),actual[cid].end(),o.id)==actual[cid].end())actual[cid].push_back(o.id);
    }
  }
  std::map<std::string,bool> applicable;std::set<std::string> applied;
  std::map<std::string,std::string> source_kinds;std::map<std::string,const judgment::Object*> source_objects;
  for(const auto &o:s.objects){source_kinds[o.id]=o.kind;source_objects[o.id]=&o;}
  std::map<std::string,std::vector<judgment::Interval>> carrier_support;
  auto support=[&](const std::string &id)->const std::vector<judgment::Interval>&{
    auto found=carrier_support.find(id);if(found!=carrier_support.end())return found->second;
    const auto &o=*source_objects.at(id);double lo=o.time,hi=o.end;
    for(auto ti:o.ticks){const auto &ws=s.windows(s.ticks[ti]);if(!ws.empty()){lo=std::min(lo,ws.front()[0]);hi=std::max(hi,ws.back()[1]);}}
    auto windows=s.compute_windows(judgment::Tick{"",std::size_t(&o-s.objects.data()),lo,hi,0,{}});
    return carrier_support.emplace(id,std::move(windows)).first->second;
  };
  const int maximum=judgment::definition("execution").at("profile").at("maximumSimultaneousContacts");
  for(const auto &proof:necessity.certificates){bool valid=proof.at("minimumDistinctFingers").get<int>()<=maximum;
    for(const auto &control:proof.at("controls")){
      if(proof.at("kind")=="ergonomic-concurrent-occupancy"&&!control.contains("firstJudgment"))continue;
      auto first=judgment_contact.find(control.at("firstJudgment")),last=judgment_contact.find(control.at("lastJudgment"));
      if(first==judgment_contact.end()||last==judgment_contact.end()||(!protection_budget(proof)&&first->second!=last->second)){
        valid=false;family_issues.push_back({{"certificate",proof.at("id")},{"sources",control.at("sources")},{"reason","No single actual episode witnesses the registered contiguous-color obligation"}});
      }
    }
    applicable[proof.at("id")]=valid;
  }
  for(const auto &c:plan.at("contacts")){
    auto name=c.at("finger").get<std::string>();if(name=="L.index"||name=="R.index")continue;
    const auto cid=c.at("id").get<std::string>();
    const auto &sources=actual[cid];std::set<std::string> unique(sources.begin(),sources.end()),covered,evidence_ids,incidental;
    double short_press=judgment::definition("techniques").at("necessaryPress").at("maximumEpisodeMs");
    bool stationary=!c.at("path").empty();
    for(const auto &k:c.at("path"))if(k.at("point")!=c.at("path").front().at("point"))stationary=false;
    if(stationary&&!c.at("pressSource").is_null()&&c.at("endMs").get<double>()-c.at("startMs").get<double>()<=short_press+eps){
      auto down=c.at("pressSource").get<std::string>();auto found=source_kinds.find(down);
      if(unique.count(down)&&found!=source_kinds.end()&&(found->second=="tap"||found->second=="sky")){
        for(auto it=unique.begin();it!=unique.end();){
          if(source_kinds.at(*it)!="tap"&&source_kinds.at(*it)!="sky"){incidental.insert(*it);it=unique.erase(it);}
          else ++it;
        }
      }
    }
    // A physical auxiliary episode can serve adjacent certificates. Merge
    // their closed certified spans, never bridge an uncertified time gap.
    std::vector<judgment::Interval> spans,carrier_intervals;std::set<std::string> carrier_roots;
    const auto &physical_roots=carrier_acquisitions[cid];
    for(const auto &proof:necessity.certificates){
      if(!applicable.at(proof.at("id"))||proof.at("kind")=="single-hand-dual-arc")continue;
      bool relevant=false;for(const auto &id:proof.at("sources"))relevant|=unique.count(id)>0;
      if(relevant)spans.push_back({proof.at("startMs"),proof.at("endMs")});
      // Continuous roots already authorize their actual carrier, including
      // preparation and valid post-tail score support. Include that exact
      // Source presence when joining a down to the same physical episode;
      // nominal certificate clocks alone can cut an ongoing Arc/Hold in half.
      if(continuous_certificate(proof)&&(proof.value("basis","")!="ergonomic"||name=="L.thumb"||name=="R.thumb"))
        for(const auto &id:proof.value("continuousSources",json::array()))if(unique.count(id)||physical_roots.count(id)){
          const auto &windows=support(id);carrier_intervals.insert(carrier_intervals.end(),windows.begin(),windows.end());
          if(physical_roots.count(id))carrier_roots.insert(id);
        }
    }
    std::sort(spans.begin(),spans.end());std::vector<judgment::Interval> segments;
    for(auto span:spans){if(segments.empty()||span[0]>segments.back()[1]+eps)segments.push_back(span);
      else segments.back()[1]=std::max(segments.back()[1],span[1]);}
    std::map<std::string,std::set<std::string>> closure;
    double necessary_carrier_end=-std::numeric_limits<double>::infinity();
    for(const auto &proof:necessity.certificates){
      if(!applicable.at(proof.at("id"))||!continuous_certificate(proof))continue;
      if(proof.value("basis","")=="ergonomic"&&name!="L.thumb"&&name!="R.thumb")continue;
      auto &allowed=closure[proof.at("id")];
      // Retain the existing ergonomic whole-chain carrier admission. Necessary
      // closure below remains bounded by its certified contiguous lock/segment.
      double certified_end=proof.value("basis","")=="ergonomic"?
        std::numeric_limits<double>::infinity():proof.at("endMs").get<double>();
      if(proof.value("basis","")=="necessary")for(const auto &control:proof.at("controls"))
        if(control.value("extraEligible",true))certified_end=std::max(certified_end,control.at("requiredSpanMs")[1].get<double>());
      for(auto span:segments)if(span[0]<=proof.at("startMs").get<double>()+eps&&span[1]>=certified_end-eps)certified_end=span[1];
      for(const auto &root:proof.value("continuousSources",json::array()))if(unique.count(root)||physical_roots.count(root)){
        auto it=std::find_if(s.objects.begin(),s.objects.end(),[&](const auto &o){return o.id==root;});
        if(it==s.objects.end()||it->kind!="arc")continue;
        std::vector<std::size_t> pending{std::size_t(it-s.objects.begin())};std::set<std::size_t> visited;
        double root_hit=unique.count(root)?hit_spans.at(cid).at(root).first:physical_roots.at(root);
        if(physical_roots.count(root))carrier_roots.insert(root);
        int color=int(it->arc.color);double interrupted_at=interruption_after(color,cid,root_hit);
        const bool necessary_root=proof.value("basis","")=="necessary"&&physical_roots.count(root);
        const double physical_end=necessary_root?interruption_after(color,cid,physical_roots.at(root)):-std::numeric_limits<double>::infinity();
        if(necessary_root&&unique.count(root)&&hit_spans.at(cid).at(root).last<physical_end)
          for(auto w:support(root))necessary_carrier_end=std::max(necessary_carrier_end,w[1]);
        while(!pending.empty()){auto oi=pending.back();pending.pop_back();if(!visited.insert(oi).second)continue;
          const auto &o=s.objects[oi];if(o.kind!="arc"||o.arc.color!=it->arc.color||o.time>certified_end+eps)continue;
          if(o.id!=root&&unique.count(o.id)){
            const auto &span=hit_spans.at(cid).at(o.id);double first=span.first,last=span.last;
            bool uninterrupted=root_hit<=first&&last<=certified_end+eps&&last<interrupted_at;
            if(uninterrupted){allowed.insert(o.id);
              // Dye continuity also covers genuine short geometry gaps in a
              // connected snake, without inventing a new scoring obligation.
              carrier_intervals.push_back({root_hit,last});
              if(necessary_root&&last<physical_end)for(auto w:support(o.id))necessary_carrier_end=std::max(necessary_carrier_end,w[1]);
            }
          }
          for(auto next:o.successors)pending.push_back(next);
        }
      }
    }
    // Joining a down may use the support of its already certified carrier.
    // Keep that separate from necessary successor closure, whose end is still
    // bounded by the actual certified lock/obligation segment above.
    for(const auto &[certificate,allowed]:closure){(void)certificate;
      for(const auto &id:allowed){const auto &windows=support(id);carrier_intervals.insert(carrier_intervals.end(),windows.begin(),windows.end());}}
    carrier_intervals.insert(carrier_intervals.end(),spans.begin(),spans.end());
    std::sort(carrier_intervals.begin(),carrier_intervals.end());std::vector<judgment::Interval> episode_segments;
    for(auto span:carrier_intervals){if(episode_segments.empty()||span[0]>episode_segments.back()[1]+eps)episode_segments.push_back(span);
      else episode_segments.back()[1]=std::max(episode_segments.back()[1],span[1]);}
    int entry_limit=maximum;std::set<std::string> quota_evidence_ids;
    for(const auto &source:unique){const json *chosen=nullptr;std::vector<const json*> serving_proofs;
      for(const auto &proof:necessity.certificates){if(proof.at("kind")=="single-hand-dual-arc"||!applicable.at(proof.at("id")))continue;
        if(proof.at("kind")=="invoked-single-hand-dual-arc"){
          bool bound=false;for(const auto &binding:proof.at("bindings")){
            const auto ids=invocation_sources(binding);
            if(std::find(ids.begin(),ids.end(),json(source))!=ids.end()&&binding.at("finger")==name)bound=true;
          }
          if(bound&&c.at("startMs").get<double>()>=proof.at("startMs").get<double>()&&
              c.at("endMs").get<double>()<=proof.at("endMs").get<double>())chosen=&proof;
          continue;
        }
        bool serves=std::find(proof.at("downSources").begin(),proof.at("downSources").end(),json(source))!=proof.at("downSources").end();
        if(proof.value("supportMethod","")=="single-judgment-hold-input-window"&&hold_activations[cid].count(source)){
          const auto &inputs=proof.at("holdActivationSources");
          serves=std::find(inputs.begin(),inputs.end(),json(source))!=inputs.end();}
        for(const auto &control:proof.at("controls"))if(control.value("extraEligible",true)&&c.at("startMs").get<double>()<proof.at("startMs").get<double>()&&c.at("endMs").get<double>()>proof.at("endMs").get<double>())
          if(std::find(control.at("sources").begin(),control.at("sources").end(),json(source))!=control.at("sources").end())serves=true;
        if(continuous_certificate(proof)&&proof.value("basis","")!="ergonomic"){
          const auto continuous=proof.value("continuousSources",json::array());
          if(std::find(continuous.begin(),continuous.end(),json(source))!=continuous.end())
            serves=c.at("startMs").get<double>()<=proof.at("endMs").get<double>()&&c.at("endMs").get<double>()>=proof.at("startMs").get<double>();
          if(closure[proof.at("id")].count(source))serves=true;
        }
        if(proof.value("basis","")=="ergonomic"){
          bool shared_middle=false;if(auto it=shared_middles.find(cid);it!=shared_middles.end())shared_middle=it->second.count(proof.at("id"));
          if(name!="L.thumb"&&name!="R.thumb"&&!shared_middle)continue;
          double lo=proof.at("startMs"),hi=proof.at("endMs");
          if(proof.at("kind")=="ergonomic-concurrent-occupancy"&&std::find(proof.at("continuousSources").begin(),proof.at("continuousSources").end(),json(source))!=proof.at("continuousSources").end())continue;
          if(std::find(proof.at("continuousSources").begin(),proof.at("continuousSources").end(),json(source))!=proof.at("continuousSources").end())serves=c.at("startMs").get<double>()<=hi&&c.at("endMs").get<double>()>=lo;
          else if(closure[proof.at("id")].count(source))serves=true;
          else {
            bool episode_covered=c.at("startMs").get<double>()>=lo-5-eps&&c.at("endMs").get<double>()<=hi+5+eps;
            // Extending a discrete proof to a continuous carrier requires a
            // connected union of certified obligations, not just a valid down
            // at its entry. Preserve the original short-episode admission.
            const double padding=judgment::definition("techniques").at("margin").at("phaseMs").get<double>()+4;
            for(auto span:episode_segments)if(c.at("startMs").get<double>()>=span[0]-padding-eps&&
                c.at("endMs").get<double>()<=span[1]+padding+eps)episode_covered=true;
            // A certified down can prepare the same necessary Arc carrier.
            // Keeping that touch alive preserves its actual acquisition age;
            // lifting in this free-transfer interval is not an equivalent
            // routing. Require a real uninterrupted acquisition and bound the
            // suffix by that carrier's Source support, never an arbitrary tail.
            if(c.at("startMs").get<double>()>=lo-5-eps&&c.at("startMs").get<double>()<=hi+5+eps&&
                c.at("endMs").get<double>()<=necessary_carrier_end+padding+eps)episode_covered=true;
            serves=serves&&episode_covered;
          }
        }
        if(!serves)continue;
        // Source admission still chooses its strongest individual witness.
        // Equal-capacity adjacent witnesses also retain their own local
        // quota clocks; choosing the first one must not erase the next span.
        serving_proofs.push_back(&proof);
        if(!chosen||proof.at("extraBeyondTwo").get<int>()>chosen->at("extraBeyondTwo").get<int>()||
           (proof.at("extraBeyondTwo")==chosen->at("extraBeyondTwo")&&proof.at("controls").empty()&&!chosen->at("controls").empty()))chosen=&proof;
      }
      if(chosen){covered.insert(source);evidence_ids.insert(chosen->at("id"));entry_limit=std::min(entry_limit,chosen->at("extraBeyondTwo").get<int>());
        for(const auto *p:serving_proofs)if(p->at("extraBeyondTwo")==chosen->at("extraBeyondTwo"))quota_evidence_ids.insert(p->at("id"));}
    }
    json evidence=json::array();for(const auto &id:evidence_ids){evidence.push_back(id);applied.insert(id);}
    double start=c.at("startMs");const auto entry_extras=active_at(start+eps);
    quota_evidence_ids.insert(evidence_ids.begin(),evidence_ids.end());
    std::vector<const json*> selected_proofs;for(const auto &proof:necessity.certificates)
      if(quota_evidence_ids.count(proof.at("id")))selected_proofs.push_back(&proof);
    const bool optional_dual=std::any_of(selected_proofs.begin(),selected_proofs.end(),[](const json *p){return p->at("kind")=="invoked-single-hand-dual-arc";});
    auto quota_proofs=selected_proofs;
    if(optional_dual)for(const auto &proof:necessity.certificates)
      if(proof.at("basis")!="optional"&&proof.at("kind")!="single-hand-dual-arc"&&applicable.at(proof.at("id")))quota_proofs.push_back(&proof);
    const int common_limit=entry_limit;
    auto limit_at=[&](double t){int limit=0;
      const double padding=judgment::definition("techniques").at("margin").at("phaseMs").get<double>()+4;
      for(const auto *proof:selected_proofs){
        if(t>=proof->at("startMs").get<double>()-padding-eps&&t<=proof->at("endMs").get<double>()+padding+eps)
          limit=std::max(limit,proof->at("extraBeyondTwo").get<int>());
      }
      // The named Arc thumb may coexist with separately certified downs.
      // It does not impose a three-contact ceiling on a four-down packet,
      // nor grant that packet admission: each other auxiliary is checked
      // against its own actual Source evidence by this same policy loop.
      if(optional_dual)for(const auto *proof:quota_proofs){
        if(proof->at("basis")=="optional"||t<proof->at("startMs").get<double>()-padding-eps||t>proof->at("endMs").get<double>()+padding+eps)continue;
        bool peer_witness=false;
        for(const auto &peer:plan.at("contacts")){
          const auto peer_name=peer.at("finger").get<std::string>();
          if(peer.at("id")==c.at("id")||peer_name=="L.index"||peer_name=="R.index"||peer.at("startMs").get<double>()>t||peer.at("endMs").get<double>()<=t)continue;
          for(const auto &id:actual[peer.at("id").get<std::string>()])
            if(std::find(proof->at("sources").begin(),proof->at("sources").end(),json(id))!=proof->at("sources").end())peer_witness=true;
        }
        if(peer_witness)limit=std::max(limit,proof->at("extraBeyondTwo").get<int>());
      }
      return limit?limit:common_limit;
    };
    entry_limit=limit_at(start);bool within_quota=entry_extras<=std::size_t(entry_limit);
    std::size_t peak_extras=entry_extras,peak_auxiliary=auxiliary_at(start+eps);
    for(const auto &[t,count]:extra_activity){(void)count;
      if(t<start)continue;if(t>=c.at("endMs").get<double>())break;
      const auto active=active_at(t+eps);peak_extras=std::max(peak_extras,active);peak_auxiliary=std::max(peak_auxiliary,auxiliary_at(t+eps));within_quota&=active<=std::size_t(limit_at(t));
    }
    // Quotas can decrease while all contacts remain down. Inspect those
    // certificate edges too, not only the clocks of new contact entries.
    for(const auto *proof:quota_proofs){
      double t=proof->at("endMs").get<double>()+judgment::definition("techniques").at("margin").at("phaseMs").get<double>()+4+2*eps;
      if(t<=start||t>=c.at("endMs").get<double>())continue;
      within_quota&=active_at(t)<=std::size_t(limit_at(t));
    }
    bool certified=!unique.empty()&&covered.size()==unique.size()&&within_quota;all=all&&certified;
    episodes.push_back({{"contact",c.at("id")},{"finger",name},{"sources",sources},{"certificates",evidence},
      {"holdActivationSources",hold_activations[cid]},
      {"quotaCertificates",quota_evidence_ids},
      {"admissionSources",unique},{"incidentalContinuousSources",incidental},{"carrierAcquisitionSources",carrier_roots},
      {"necessaryCarrierSourceEndMs",std::isfinite(necessary_carrier_end)?json(necessary_carrier_end):json(nullptr)},
      {"extraLimitAtEntry",entry_limit},{"activeExtraFingersAtEntry",auxiliary_at(start+eps)},{"peakActiveExtraFingers",peak_auxiliary},
      {"activeContactsBeyondTwoAtEntry",entry_extras},{"peakContactsBeyondTwo",peak_extras},
      {"status",certified?(std::any_of(invoked.begin(),invoked.end(),[&](const json &p){return evidence_ids.count(p.at("id"));})?"optional-technique-certified":"necessary-chord-certified"):"two-index-search-unresolved"}});
  }
  const bool geometry_compliant=episodes.empty()||(same_hand_geometry(plan)&&same_hand_techniques_compliant(s,plan));
  const bool ergonomic_extras=std::any_of(necessity.certificates.begin(),necessity.certificates.end(),[&](const json &proof){return proof.value("basis","")=="ergonomic"&&applied.count(proof.at("id"));});
  if(ergonomic_extras)all=all&&geometry_compliant;
  auto hand_violations=arc_hand_violations(s,plan,plan.at("report"));
  bool legal=plan.at("report").at("status")=="valid"&&hand_violations.empty()&&geometry_compliant;
  // Every episode above checks the complete physical contact timeline against
  // its certificate budget. Counting named auxiliary episodes again would
  // reject two thumbs plus one index even though its physical peak is three.
  std::string status=legal&&episodes.empty()?"two-index-witness":legal&&all?"necessary-chord-certified":"two-index-search-unresolved";
  if(legal&&all&&std::any_of(invoked.begin(),invoked.end(),[&](const json &p){return applied.count(p.at("id"));}))status="optional-technique-certified";
  int local_lower_bound=0;json outside_profile=json::array();
  for(const auto &proof:necessity.certificates){int lower=proof.at("minimumDistinctFingers");if(proof.value("basis","")=="necessary")local_lower_bound=std::max(local_lower_bound,lower);
    if(lower>maximum)outside_profile.push_back(proof.at("id"));}
  json segments=json::array();
  for(const auto &proof:necessity.certificates){
    double lo=proof.at("startMs"),hi=proof.at("endMs");std::set<std::string> fingers;int peak=0;
    for(const auto &c:plan.at("contacts")){double t=std::max(lo,c.at("startMs").get<double>());if(t>hi||c.at("endMs").get<double>()<=lo)continue;
      bool relevant=false;for(const auto &id:actual[c.at("id")])if(std::find(proof.at("sources").begin(),proof.at("sources").end(),json(id))!=proof.at("sources").end())relevant=true;
      if(!relevant){auto roots=carrier_acquisitions.find(c.at("id"));if(roots!=carrier_acquisitions.end())
        for(const auto &[id,time]:roots->second){(void)time;if(std::find(proof.at("sources").begin(),proof.at("sources").end(),json(id))!=proof.at("sources").end())relevant=true;}}
      if(!relevant)continue;fingers.insert(c.at("finger"));std::set<std::string> simultaneous;
      for(const auto &d:plan.at("contacts"))if(d.at("startMs").get<double>()<=t&&d.at("endMs").get<double>()>t)simultaneous.insert(d.at("finger"));
      peak=std::max(peak,int(simultaneous.size()));
    }
    json segment={{"certificateId",proof.at("id")},{"basis",proof.at("basis")},{"kind",proof.at("kind")},{"startMs",lo},{"endMs",hi},
      {"requiredFingers",proof.at("minimumDistinctFingers")},{"usedInPlan",applied.count(proof.at("id"))>0},{"peakFingersObserved",peak},{"fingersUsed",fingers}};
    if(proof.at("basis")=="ergonomic")for(const char *key:{"twoIndexCost","ergonomicCost","costReductionRatio"})segment[key]=proof.contains(key)?proof.at(key):json(nullptr);
    if(proof.at("basis")=="ergonomic"&&plan.contains("ergonomicCandidateAudit"))for(const auto &a:plan.at("ergonomicCandidateAudit"))
      if(a.at("certificateId")==proof.at("id")&&a.contains("twoIndexCost")&&a.value("usedInPlan",false)){
        // Chord certificates retain their local optimal-comparison evidence.
        // Sustained spans use the actual two-index parent replay cost.
        if(!proof.contains("twoIndexCost")){
          segment["twoIndexCost"]=a.at("twoIndexCost");segment["ergonomicCost"]=a.at("ergonomicCost");
          segment["costReductionRatio"]=1-a.at("ergonomicCost").get<double>()/a.at("twoIndexCost").get<double>();
        }
      }
    segments.push_back(std::move(segment));
  }
  return {{"quotaUnit","simultaneous-physical-contacts-beyond-base-count"},{"sameHandGeometryCompliant",geometry_compliant},{"shikiMacroCells",necessity.shiki_macro_cells},{"multiFingerSegments",segments},{"status",status},{"accepted",status!="two-index-search-unresolved"},{"arcHandAssignment",{{"rule","E007"},{"accepted",hand_violations.empty()},{"violations",hand_violations}}},{"certificates",necessity.certificates},{"extraEpisodes",episodes},
    {"fingerScopeSupported",episodes.empty()||all},{"appliedCertificates",applied},
    {"registeredRequirementScope",{{"method","source-registered-family-scope/1"},{"maximumSupportedPhysicalContacts",maximum},
      {"maximumRegisteredLocalLowerBound",local_lower_bound?json(local_lower_bound):json(nullptr)},
      {"outsideSupportedProfile",!outside_profile.empty()},{"unsupportedCertificates",outside_profile},
      {"allNecessityFamiliesCovered",false},{"globalTwoIndexImpossibilityClaim",false}}},
    {"familyIssuePolicy","Only applicable certificates used by actual extra sources authorize an episode; unrelated family failures remain diagnostic"},
    {"controlLocks",necessity.control_locks},
    {"rejectedControlLocks",necessity.rejected_control_locks},
    {"protectionReleases",necessity.protection_releases},
    {"scope","registered-ordinary-technique-families"},{"familyIssues",family_issues},{"globalTwoIndexImpossibilityClaim",false},
    {"modeledNecessityFamilies",{"hold-only-locks","general-continuous-routing","stored-protection-swap"}},
    {"unmodeledNecessityFamilies",{"non-singleton-hold-routing","unresolved-stored-token-consumption"}},
    {"judgmentSemantics",judgment::version}};
}
}
