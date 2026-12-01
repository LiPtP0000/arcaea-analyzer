#include "arcaea/execution/robustness.hpp"
#include "arcaea/execution/event_identity.hpp"
#include "arcaea/execution/refine.hpp"
#include "arcaea/execution/joint_planner.hpp"
#include "arcaea/execution/planner.hpp"
#include "arcaea/execution/repair_budget.hpp"
#include "arcaea/execution/roles.hpp"
#include "arcaea/execution/schedule.hpp"
#include "arcaea/execution/motion.hpp"
#include "arcaea/execution/entries.hpp"
#include "arcaea/execution/control_roles.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <tuple>

namespace arcaea::schedule {
namespace {
using judgment::Point;
using judgment::Source;
constexpr double eps=1e-7;
constexpr long long grid_size=1000000000LL;
long long grid(double x){return static_cast<long long>(std::nearbyint(x*grid_size));}
Point quantized(Point p){p[0]=double(grid(p[0]))/grid_size;return p;}
bool base(const json &c){return c.at("finger")=="L.index"||c.at("finger")=="R.index";}
double distance(Point a,Point b){return compat::hypot(a[0]-b[0],a[1]-b[1]);}
Point at(const json &c,double t){
  const auto &p=c.at("path");
  auto it=std::upper_bound(p.begin(),p.end(),t,[](double time,const json &k){return time<k.at("timeMs").get<double>();});
  if(it==p.begin())return p.front().at("point").get<Point>();
  if(it==p.end())return p.back().at("point").get<Point>();
  auto prev=std::prev(it);double a=prev->at("timeMs"),b=it->at("timeMs"),r=(t-a)/(b-a);
  auto x=prev->at("point").get<Point>(),y=it->at("point").get<Point>();
  return {x[0]+r*(y[0]-x[0]),x[1]+r*(y[1]-x[1])};
}
using ContactIndex=std::map<std::string,std::size_t>;
ContactIndex contact_index(const json &p){ContactIndex out;for(std::size_t i=0;i<p.at("contacts").size();++i)out.emplace(p.at("contacts")[i].at("id"),i);return out;}
// Only merge splice-scale clock coincidences. Real short motion elsewhere
// remains subject to the continuous speed ruler.
void splice_knot(std::map<double,Point> &knots,double t,Point q){
  auto i=knots.lower_bound(t-1e-5);while(i!=knots.end()&&i->first<=t+1e-5)i=knots.erase(i);knots[t]=q;
}
json bare(const json &p){return {{"format","execution-plan/2"},{"contacts",p.at("contacts")}};}
std::multiset<std::string> rows(const json &values){std::multiset<std::string> out;for(const auto &v:values)out.insert(v.dump());return out;}
template<class T> bool includes(const T &whole,const T &part){return std::includes(whole.begin(),whole.end(),part.begin(),part.end());}
std::set<std::string> hits(const json &r){std::set<std::string> v;for(const auto &h:r.at("judgmentHits"))v.insert(h.at("judgment"));return v;}
std::set<std::string> risks(const json &r){std::set<std::string> v;if(red_repair_phase)return v;for(const auto &w:r.at("warnings"))v.insert(w.at("rule").get<std::string>()+":"+w.at("judgment").get<std::string>());return v;}
json selected_rows(const json &values,const std::set<std::string> &ids){json out=json::array();for(const auto &v:values)if(v.contains("contact")&&ids.count(v.at("contact")))out.push_back(v);return out;}

// Pair identities through Source geometry, never through supplied labels. The
// original and reflected AFF each build their own connection and tick clocks.
std::string object_key(const judgment::Object &o,bool flip){
  json k={o.kind,o.time,o.end,o.group,o.score,o.auxiliary};
  if(o.kind=="arc"||o.kind=="auxiliary"){
    double color=o.arc.color;if(flip&&(color==0||color==1))color=1-color;
    k.push_back({o.arc.curve,color});
  }
  return k.dump();
}
bool reflected_identity(const judgment::Object &a,const judgment::Object &b){
  auto near=[](double x,double y){return std::abs(x-y)<=1e-12;};
  if(!near(a.width,b.width)||!near(1-a.point[0],b.point[0])||!near(a.point[1],b.point[1]))return false;
  if(a.kind=="arc"||a.kind=="auxiliary")return near(1-a.arc.x0,b.arc.x0)&&near(1-a.arc.x1,b.arc.x1)&&near(a.arc.y0,b.arc.y0)&&near(a.arc.y1,b.arc.y1);
  return true;
}
struct Reflection {
  std::shared_ptr<Source> source;
  std::map<std::string,std::string> objects,judgments,inverse_objects,inverse_judgments;
  explicit Reflection(const Source &s){
    auto parsed=s.input();
    for(auto &e:parsed["events"]){auto kind=e.value("kind",std::string());
      if(kind=="tap"||kind=="hold")e["lane"]=5-e.at("lane").get<double>();
      if(kind=="arc"){
        for(const char *key:{"x0","x1"})e[key]=1-e.at(key).get<double>();
        if(e.at("color")==0||e.at("color")==1)e["color"]=1-e.at("color").get<double>();
      }
    }
    source=execution::prepare(std::move(parsed),false).judgments;
    if(source->objects.size()!=s.objects.size())throw std::invalid_argument("Reflected Source object count changed");
    std::map<std::string,std::vector<std::size_t>> pool;
    for(std::size_t i=0;i<source->objects.size();++i)pool[object_key(source->objects[i],false)].push_back(i);
    std::set<std::size_t> used;
    for(const auto &o:s.objects){const auto &v=pool.at(object_key(o,true));
      auto match=std::find_if(v.begin(),v.end(),[&](auto index){return !used.count(index)&&reflected_identity(o,source->objects[index]);});
      if(match==v.end())throw std::invalid_argument("Reflected Source identity is not bijective");
      used.insert(*match);const auto &other=source->objects[*match];
      if(o.ticks.size()!=other.ticks.size())throw std::invalid_argument("Reflected Source judgment count changed");
      objects[o.id]=other.id;inverse_objects[other.id]=o.id;
      for(std::size_t j=0;j<o.ticks.size();++j){auto a=s.ticks[o.ticks[j]].id,b=source->ticks[other.ticks[j]].id;judgments[a]=b;inverse_judgments[b]=a;}
    }
  }
  json plan(const json &input,bool inverse=false) const {
    auto out=bare(input);const auto &om=inverse?inverse_objects:objects;const auto &jm=inverse?inverse_judgments:judgments;
    for(auto &c:out["contacts"]){auto name=c.at("finger").get<std::string>();name[0]=name[0]=='L'?'R':'L';c["finger"]=name;
      for(auto &k:c["path"])k["point"][0]=1-k.at("point")[0].get<double>();
      for(auto &id:c["sources"])if(auto it=om.find(id.get<std::string>());it!=om.end())id=it->second;
      if(!c.at("pressSource").is_null())if(auto it=om.find(c.at("pressSource").get<std::string>());it!=om.end())c["pressSource"]=it->second;
      if(c.contains("judgmentHits"))for(auto &h:c["judgmentHits"])if(auto it=jm.find(h.at("judgment").get<std::string>());it!=jm.end())h["judgment"]=it->second;
    }
    return out;
  }
};
using Offset=std::array<double,3>;
json perturb(json p,Offset d){for(auto &c:p["contacts"])if(base(c)){
  c["startMs"]=c.at("startMs").get<double>()+d[2];c["endMs"]=c.at("endMs").get<double>()+d[2];
  for(auto &k:c["path"]){k["timeMs"]=k.at("timeMs").get<double>()+d[2];k["point"][0]=k.at("point")[0].get<double>()+d[0];k["point"][1]=k.at("point")[1].get<double>()+d[1];}
}return p;}
struct Exhausted {};
struct Budget {
  int limit=0,replays=0;
  double peak_replay_seconds=0,total_replay_seconds=0;
  json replay(const Source &s,const json &p,bool outer=false){if(replays>=limit)throw Exhausted{};repair_checkpoint();++replays;
    struct Timer{Budget &b;std::chrono::steady_clock::time_point start=std::chrono::steady_clock::now();~Timer(){double elapsed=std::chrono::duration<double>(std::chrono::steady_clock::now()-start).count();b.total_replay_seconds+=elapsed;b.peak_replay_seconds=std::max(b.peak_replay_seconds,elapsed);}} timer{*this};if(outer){OuterNominalReplay scope;return check(s,p);}return check(s,p);
  }
};
struct Reference {
  json report,policy,geometry,extras=json::object();
  std::set<std::string> extra_ids;
};
Reference reference(const Source &s,const json &p,json report,const Necessity &necessity){
  Reference out;out.report=std::move(report);auto checked=p;checked["report"]=out.report;
  out.policy=finger_policy(s,checked,necessity);
  for(const auto &c:p.at("contacts"))if(!base(c)){out.extra_ids.insert(c.at("id"));out.extras[c.at("id").get<std::string>()]=c;}
  if(!out.extra_ids.empty())out.geometry=execution_ergonomics(checked).at("sameHandGeometry");
  return out;
}
bool admission(const Source &s,const json &p,const json &r,const Reference &old,const Necessity &necessity,json *reason=nullptr,bool strict_eco=false){
  auto fail=[&](const char *why){if(reason)*reason=why;return false;};
  if(strict_eco&&(r.at("status")!="valid"||!r.at("timelineAudit").at("ambiguities").empty()))return fail("eco-not-red-clean");
  if(strict_eco){auto checked=p;checked["report"]=r;if(!finger_policy(s,checked,necessity).value("accepted",false))return fail("eco-finger-policy");}
  if(!includes(hits(r),hits(old.report)))return fail("lost-existing-judgment");
  if(!includes(risks(old.report),risks(r)))return fail("new-precision-risk");
  if(r.at("sourceIssues")!=old.report.at("sourceIssues"))return fail("changed-source-issues");
  if(!includes(stable_rule_events(old.report),stable_rule_events(r)))return fail("new-rule-issue");
  if(!includes(stable_event_rows(old.report.at("timelineAudit").at("ambiguities")),stable_event_rows(r.at("timelineAudit").at("ambiguities"))))return fail("new-dye-ambiguity");
  auto input_duties=[&](const json &report){auto rows=report.at("timelineAudit").at("physicalInputConsumptions");if(strict_eco)for(auto &row:rows){row.erase("contact");row.erase("finger");}return stable_event_rows(rows);};
  if(input_duties(r)!=input_duties(old.report))return fail("changed-physical-inputs");
  if(r.at("physicalContactPeak").get<int>()>old.report.at("physicalContactPeak").get<int>())return fail("increased-contact-peak");
  // Fixed topology/fingers make ordinary two-index scope invariant. Rebuild
  // Source certificates only when actual auxiliary contacts require them.
  auto checked=p;checked["report"]=r;json policy;
  if(old.extra_ids.empty()){
    if(old.policy.at("accepted").get<bool>()&&r.at("status")!="valid")return fail("finger-policy-regression");
  }else{
    policy=finger_policy(s,checked,necessity);
    if((old.policy.at("accepted").get<bool>()&&!policy.at("accepted").get<bool>())||
       (old.policy.at("fingerScopeSupported").get<bool>()&&!policy.at("fingerScopeSupported").get<bool>()))return fail("finger-policy-regression");
  }
  if(!old.extra_ids.empty()){
    json extras=json::object();for(const auto &c:p.at("contacts"))if(!base(c))extras[c.at("id").get<std::string>()]=c;
    if(extras!=old.extras||rows(policy.at("extraEpisodes"))!=rows(old.policy.at("extraEpisodes")))return fail("changed-extra-contact-or-policy");
    for(const char *key:{"judgmentHits","dye","physicalInputConsumptions"}){
      const auto &a=std::string(key)=="judgmentHits"?r.at(key):r.at("timelineAudit").at(key);
      const auto &b=std::string(key)=="judgmentHits"?old.report.at(key):old.report.at("timelineAudit").at(key);
      if(rows(selected_rows(a,old.extra_ids))!=rows(selected_rows(b,old.extra_ids)))return fail("changed-extra-contribution");
    }
    auto g=execution_ergonomics(checked).at("sameHandGeometry");if(g.is_null()!=old.geometry.is_null())return fail("changed-extra-geometry-scope");
    if(!g.is_null())for(auto it=g.begin();it!=g.end();++it)if(it.value().get<double>()>old.geometry.at(it.key()).get<double>()+eps)return fail("increased-extra-span-or-coordination");
  }
  return true;
}
struct Metrics {double motion=0,peak=0,work=0,tail=0,side=0,yellow=0;std::size_t knots=0;json measurements;};
Metrics metrics(const Source &s,const json &p){
  Metrics m;auto yellow=review_route_motion(p);
  m.yellow=std::max({yellow.at("peakSpeedRatio").get<double>(),yellow.at("maximumDisplacementRatio").get<double>(),yellow.at("maximumReversalRatio").get<double>()});
  m.motion=yellow.at("route").at("motionDemand");m.peak=yellow.at("route").at("peakSpeed");
  auto measured=refinement_gate_measurements(s,p);m.work=measured.at("cost").at("total");m.tail=measured.at("tail2s");m.side=measured.at("ergonomics").at("baseIndexSideExposureCoordinateSquaredSeconds");
  for(const auto &c:p.at("contacts"))m.knots+=c.at("path").size();m.measurements=std::move(measured);return m;
}
json summary(const Metrics &m){return {{"yellowSeverity",m.yellow},{"motionDemand",m.motion},{"peakSpeed",m.peak},{"W",m.work},{"tail2s",m.tail},{"sideExposure",m.side},{"knots",m.knots}};}
bool gates(const Metrics &m,const Metrics &initial,double tolerance){
  double side_band=judgment::definition("execution").at("cost").at("nearTieFraction").get<double>()*std::max(1.,initial.side);
  return std::isfinite(m.motion)&&m.yellow<=initial.yellow+eps&&m.motion<=initial.motion+eps&&m.work<=initial.work+eps&&m.peak<=initial.peak+eps&&m.side<=initial.side+side_band+eps&&m.tail<=initial.tail+tolerance+eps;
}
json fixed_gate_failures(const Metrics &m,const Metrics &initial,double tolerance){
  json out=json::array();
  auto add=[&](const char *metric,double value,double bound){if(!(value<=bound+eps))out.push_back({{"metric",metric},{"value",value},{"upperBound",bound}});};
  if(!std::isfinite(m.motion))out.push_back({{"metric","finite-motion"},{"value",m.motion}});
  add("yellowSeverity",m.yellow,initial.yellow);add("motionDemand",m.motion,initial.motion);add("W",m.work,initial.work);add("peakSpeed",m.peak,initial.peak);
  double band=judgment::definition("execution").at("cost").at("nearTieFraction").get<double>()*std::max(1.,initial.side);
  add("sideExposure",m.side,initial.side+band);add("tail2s",m.tail,initial.tail+tolerance);return out;
}
auto score(const Metrics &m){auto q=[](double x){return std::nearbyint(x*1e7)/1e7;};return std::tuple{q(m.yellow),q(m.peak),q(m.motion),q(m.work),q(m.tail),q(m.side)};}

struct ShapePoint {std::string contact;double time;Point target,allowance;};
std::vector<ShapePoint> shape_points(const Source &s,const json &p,const json &report,double fraction){
  std::map<std::string,const judgment::Object*> object_by_id;for(const auto &o:s.objects)object_by_id[o.id]=&o;
  std::map<std::string,std::set<std::string>> actual;for(const auto &h:report.at("judgmentHits"))actual[h.at("source")].insert(h.at("contact"));
  std::map<std::string,const json*> contacts;for(const auto &c:p.at("contacts"))contacts[c.at("id")]=&c;
  std::map<std::string,std::vector<const json*>> hits_by_contact;for(const auto &h:report.at("judgmentHits"))hits_by_contact[h.at("contact")].push_back(&h);
  std::vector<ShapePoint> out;
  for(const auto &o:s.objects)if(o.kind=="arc"){
    repair_checkpoint();
    double ax=std::abs(o.arc.x1-o.arc.x0),ay=std::abs(o.arc.y1-o.arc.y0)*4.5/8.5;
    if(ax<=2*1.9/8.5&&ay<=2*2.5/8.5)continue;
    for(const auto &id:actual[o.id]){const auto &c=*contacts.at(id);if(!base(c)||c.at("startMs").get<double>()>o.time||c.at("endMs").get<double>()<o.end)continue;
      // Protect only a coherent actual following role, not a source label or a
      // repair excursion. Each AFF segment is axis-monotone; connected segment
      // endpoints therefore include all genuine snake turning extrema.
      bool following=true;for(double f:{0.,.25,.5,.75,1.}){double t=o.time+(o.end-o.time)*f;auto q=s.target(o,t),v=at(c,t);if(std::abs(v[0]-q[0])>1.9/8.5||std::abs(v[1]-q[1])>2.5/8.5)following=false;}
      if(!following)continue;
      bool entry_bridge=false;
      for(const auto *hp:hits_by_contact[id]){const auto &h=*hp;
        const auto *other=object_by_id.at(h.at("source"));
        if((other->kind=="tap"||other->kind=="sky"||other->kind=="hold")&&h.at("timeMs").get<double>()<=o.time&&o.time-h.at("timeMs").get<double>()<=2*judgment::definition("techniques").at("margin").at("phaseMs").get<double>())entry_bridge=true;
      }
      // A true connected turning point is protected only when the incoming
      // role actually reaches that same-color endpoint. An arbitrary switch
      // from another centre is an acquisition bridge, not an AFF extremum.
      if(!o.predecessors.empty()){
        bool coherent_incoming=false;
        for(auto oi:o.predecessors){const auto &prev=s.objects[oi];if(prev.kind!="arc"||prev.arc.color!=o.arc.color)continue;
          auto a=at(c,prev.end),b=s.target(prev,prev.end);
          if(std::abs(a[0]-b[0])<=1.9/8.5&&std::abs(a[1]-b[1])<=2.5/8.5)coherent_incoming=true;
        }
        if(!coherent_incoming)entry_bridge=true;
      }
      for(double t:{o.time,o.end}){if(t==o.time&&entry_bridge)continue;auto q=s.target(o,t),v=at(c,t);Point allowed{std::max(std::abs(v[0]-q[0]),fraction*ax),std::max(std::abs(v[1]-q[1]),fraction*ay)};out.push_back({id,t,q,allowed});}
    }
  }
  return out;
}
bool preserves_shape(const json &p,const std::vector<ShapePoint> &shape){
  std::map<std::string,const json*> cs;for(const auto &c:p.at("contacts"))cs[c.at("id")]=&c;
  const double phase=judgment::definition("techniques").at("margin").at("phaseMs");
  for(const auto &q:shape){const auto &c=*cs.at(q.contact);double lo=std::max(c.at("startMs").get<double>(),q.time-phase),hi=std::min(c.at("endMs").get<double>(),q.time+phase);if(lo>hi)return false;
    std::vector<double> times{lo,hi};const auto &path=c.at("path");auto begin=std::upper_bound(path.begin(),path.end(),lo,[](double t,const json &k){return t<k.at("timeMs").get<double>();});for(auto it=begin;it!=path.end()&&it->at("timeMs").get<double>()<hi;++it)times.push_back(it->at("timeMs"));std::sort(times.begin(),times.end());
    bool witnessed=false;
    for(std::size_t i=1;i<times.size()&&!witnessed;++i){auto a=at(c,times[i-1]),b=at(c,times[i]);double first=0,last=1;
      for(int axis=0;axis<2;++axis){double low=q.target[axis]-q.allowance[axis]-eps,high=q.target[axis]+q.allowance[axis]+eps,d=b[axis]-a[axis];
        if(std::abs(d)<eps){if(a[axis]<low||a[axis]>high){first=1;last=0;}continue;}
        double u=(low-a[axis])/d,v=(high-a[axis])/d;if(u>v)std::swap(u,v);first=std::max(first,u);last=std::min(last,v);
      }witnessed=first<=last;
    }
    if(!witnessed)return false;
  }return true;
}

struct LocalEdit {std::string id,family;double a,b;json path;bool fixed_a=false,fixed_b=false;};
struct Recipe {std::string family,id;std::size_t first=0,last=0;double time=0,end_time=0,gain=0,urgency=0;std::vector<LocalEdit> edits;std::vector<std::size_t> targets;json eco=nullptr,eco_window=nullptr;};
bool in_region(const json &regions,const std::string &id,double t){
  for(const auto &r:regions)if(t>=r.at("startMs").get<double>()-eps&&t<=r.at("endMs").get<double>()+eps)for(const auto &member:r.at("contacts"))if(member==id)return true;
  return false;
}
using RegionIndex=std::map<std::string,std::vector<std::pair<double,double>>>;
RegionIndex region_index(const json &scope){RegionIndex out;for(const auto &r:scope)for(const auto &id:r.at("contacts"))out[id].push_back({r.at("startMs"),r.at("endMs")});return out;}
bool in_region(const RegionIndex &regions,const std::string &id,double t){auto it=regions.find(id);if(it==regions.end())return false;for(auto [a,b]:it->second)if(t>=a-eps&&t<=b+eps)return true;return false;}
bool freezes_normal_motion(const json &candidate,const json &baseline,const json &regions,const ContactIndex &index,const std::set<std::string> &moved){
  const auto indexed=region_index(regions);
  for(const auto &id:moved){
    const auto &old=baseline.at("contacts").at(index.at(id));
    const auto &next=candidate.at("contacts").at(index.at(id));if(next.at("finger")!=old.at("finger")||next.at("startMs")!=old.at("startMs"))return false;
    if(next.at("endMs")!=old.at("endMs")&&!in_region(indexed,old.at("id"),old.at("endMs")))return false;
    std::vector<double> times;for(const auto *p:{&old,&next})for(const auto &k:p->at("path"))times.push_back(k.at("timeMs"));
    for(double t:times)if(!in_region(indexed,old.at("id"),t)&&distance(at(old,t),at(next,t))>eps)return false;
  }return candidate.at("contacts").size()==baseline.at("contacts").size();
}
json finger_route(const json &plan,const std::string &finger){
  std::vector<const json*> cs;for(const auto &c:plan.at("contacts"))if(c.at("finger")==finger)cs.push_back(&c);
  std::sort(cs.begin(),cs.end(),[](auto a,auto b){return a->at("startMs")<b->at("startMs");});json path=json::array();
  for(auto c:cs)for(const auto &k:c->at("path")){if(!path.empty()&&path.back().at("timeMs")==k.at("timeMs")){if(distance(path.back().at("point"),k.at("point"))>eps)return nullptr;continue;}path.push_back(k);}
  return {{"path",path}};
}
double route_speed(const json &route,double t){const auto &path=route.at("path");auto i=std::upper_bound(path.begin(),path.end(),t,[](double x,const json &k){return x<k.at("timeMs").get<double>();});if(i==path.begin()||i==path.end())return 0.;auto previous=std::prev(i);return distance(previous->at("point"),i->at("point"))*1000/(i->at("timeMs").get<double>()-previous->at("timeMs").get<double>());}
json clipped_route(const json &route,const std::string &finger,double a,double b){json path={{{"timeMs",a},{"point",at(route,a)}}};const auto &raw=route.at("path");auto begin=std::upper_bound(raw.begin(),raw.end(),a,[](double t,const json &k){return t<k.at("timeMs").get<double>();});for(auto it=begin;it!=raw.end()&&it->at("timeMs").get<double>()<b;++it)path.push_back(*it);path.push_back({{"timeMs",b},{"point",at(route,b)}});return {{"contacts",{{{"id","physical-window"},{"finger",finger},{"startMs",a},{"endMs",b},{"path",path}}}}};}
bool outside_physics_contract(const json &old,const json &next,const std::string &finger,const json &scope,json &evidence){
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
  for(std::size_t i=1;i<cuts.size();++i){double a=cuts[i-1],b=cuts[i],mid=(a+b)/2;if(b<=a)continue;
    while(region<merged.size()&&merged[region].second<mid)++region;
    if(region<merged.size()&&merged[region].first<=mid)continue;
    std::array<double,2> speed{};
    for(int v=0;v<2;++v){auto &j=cursor[v];const auto &segments=routes[v];while(j<segments.size()&&segments[j].b<=a)++j;if(j<segments.size()&&segments[j].a<=a)speed[v]=segments[j].speed;}
    if(speed[1]-speed[0]>worst){worst=speed[1]-speed[0];worst_span={{"startMs",a},{"endMs",b},{"oldSpeed",speed[0]},{"newSpeed",speed[1]},{"oldStart",at(old,a)},{"oldEnd",at(old,b)},{"newStart",at(next,a)},{"newEnd",at(next,b)}};}before+=speed[0]*speed[0]*(b-a)/1000;after+=speed[1]*speed[1]*(b-a)/1000;
  }
  evidence={{"finger",finger},{"maximumOutsideSpeedIncrease",worst},{"outsideMotionBefore",before},{"outsideMotionAfter",after},{"speedWitness",worst_span}};return worst<=eps&&after<=before+eps;
}
bool local_physics_contract(const json &old,const json &next,const Recipe &recipe,const json &scope,json &evidence){
  const auto &target=scope.at(recipe.first-1);std::string finger=target.at("finger");if(old.is_null()||next.is_null())return false;
  double a=std::max(target.at("startMs").get<double>(),std::min(old.at("path").front().at("timeMs").get<double>(),next.at("path").front().at("timeMs").get<double>())),b=std::min(target.at("endMs").get<double>(),std::max(old.at("path").back().at("timeMs").get<double>(),next.at("path").back().at("timeMs").get<double>()));if(b<=a)return false;
  auto local=review_route_motion(clipped_route(next,finger,a,b));double before=measure_route_motion(clipped_route(old,finger,a,b)).at("motionDemand"),after=local.at("route").at("motionDemand");bool clear=local.at("yellowLineClear");
  evidence={{"targetYellowClear",clear},{"localMotionBefore",before},{"localMotionAfter",after}};return clear&&after<before-eps;
}
struct WindowNode {double time=0;Point low{-1e30,-1e30},high{1e30,1e30},point{};bool constrained=false,fixed=false;};
void intersect(WindowNode &n,Point low,Point high){for(int d=0;d<2;++d){n.low[d]=std::max(n.low[d],low[d]);n.high[d]=std::min(n.high[d],high[d]);}n.constrained=true;}
bool source_box(const Source &s,const judgment::Object &o,double t,double phase,WindowNode &node,bool stationary_box=true){
  const double rx=1.9/8.5,ry=2.5/8.5,sky=5.5/8.5;
  static const double fraction=judgment::definition("techniques").at("margin").at("spatialRadiusFraction");
  static const double input_inset=judgment::definition("execution").at("search").at("discretePlacement").at("interiorMarginMultiplier");
  if(o.kind=="tap"||o.kind=="hold"){intersect(node,{o.point[0]-.25+input_inset*rx*fraction,-1e30},{o.point[0]+.25-input_inset*rx*fraction,(1+4.5*.4)/8.5-input_inset*ry*fraction});return true;}
  if(o.kind=="sky"){intersect(node,{o.point[0]-rx*o.width+rx*fraction,o.point[1]-ry+ry*fraction},{o.point[0]+rx*o.width-rx*fraction,o.point[1]<=sky&&o.point[1]+ry>=sky?1e30:o.point[1]+ry-ry*fraction});return true;}
  if(o.kind!="arc")return false;
  for(double dt:stationary_box?std::vector<double>{-phase,0.,phase}:std::vector<double>{0.})if(s.present(o,t+dt)){
    auto q=s.target(o,t+dt);intersect(node,{q[0]-rx+rx*fraction,q[1]-ry+ry*fraction},{q[0]+rx-rx*fraction,q[1]<=sky&&q[1]+ry>=sky?1e30:q[1]+ry-ry*fraction});
  }return true;
}
std::optional<Recipe> window_recipe(const Source &s,const json &p,const json &report,const json &region,std::size_t region_index,const std::string &family,int clock_variant,double phase,double speed_limit,const json &route,const std::map<std::string,const judgment::Object*> &objects,const std::map<std::string,const judgment::Tick*> &ticks,json &detail,std::map<std::string,json> *seen=nullptr,std::string *system_key=nullptr){
  detail["status"]="constructing";
  struct Timer{json &d;std::chrono::steady_clock::time_point start=std::chrono::steady_clock::now();~Timer(){d["seconds"]=std::chrono::duration<double>(std::chrono::steady_clock::now()-start).count();}} timer{detail};
  auto reject=[&](const char *reason)->std::optional<Recipe>{detail["status"]="rejected";detail["reason"]=reason;return {};};
  std::string finger=region.at("finger");if(route.is_null()||route.at("path").empty())return reject("no-finger-route");
  double a=std::max(region.at("startMs").get<double>(),route.at("path").front().at("timeMs").get<double>()),b=std::min(region.at("endMs").get<double>(),route.at("path").back().at("timeMs").get<double>());if(b<=a)return reject("no-physical-span");
  // Numerical event coincidences only shrink the editable interval inward.
  const auto &raw=route.at("path");auto ai=std::lower_bound(raw.begin(),raw.end(),a,[](const json &k,double t){return k.at("timeMs").get<double>()<t;});
  if(ai!=raw.end()&&ai->at("timeMs").get<double>()-a<=eps)a=ai->at("timeMs");
  auto bi=std::upper_bound(raw.begin(),raw.end(),b,[](double t,const json &k){return t<k.at("timeMs").get<double>();});
  if(bi!=raw.begin()){--bi;if(b-bi->at("timeMs").get<double>()<=eps)b=bi->at("timeMs");}
  if(b<=a)return reject("no-physical-span");detail["startMs"]=a;detail["endMs"]=b;detail["spanMs"]=b-a;
  std::map<double,WindowNode> nodes;
  auto node=[&](double t)->WindowNode&{auto [i,inserted]=nodes.try_emplace(t);if(inserted){i->second.time=t;i->second.point=at(route,t);}return i->second;};
  auto &left=node(a),&right=node(b);
  if(a>route.at("path").front().at("timeMs").get<double>()){left.low=left.high=left.point;left.fixed=true;}
  if(b<route.at("path").back().at("timeMs").get<double>()){right.low=right.high=right.point;right.fixed=true;}
  std::map<std::string,const json*> contacts;std::vector<std::pair<double,double>> dwells;
  for(const auto &c:p.at("contacts"))if(c.at("finger")==finger&&c.at("startMs").get<double>()<=b&&c.at("endMs").get<double>()>=a){
    bool authorized=false;for(const auto &id:region.at("contacts"))if(id==c.at("id"))authorized=true;
    double start=c.at("startMs"),end=c.at("endMs");node(std::clamp(start,a,b));node(std::clamp(end,a,b));
    if(!authorized){for(const auto &k:c.at("path")){double t=k.at("timeMs");if(t>=a&&t<=b){auto &n=node(t);n.low=n.high=n.point;n.fixed=true;}}continue;}
    contacts[c.at("id")]=&c;
    if(!c.at("pressSource").is_null()){
      double stop=std::min(start+8,end);if(stop>=a&&start<=b){dwells.push_back({std::max(a,start),std::min(b,stop)});node(std::clamp(stop,a,b));}
      if(start>=a&&start<=b)source_box(s,*objects.at(c.at("pressSource")),start,phase,node(start));
    }
  }
  // A virtual point inside unobserved air cannot be stored in the plan.
  // If a transfer crosses the authorization boundary, freeze its real
  // contact endpoints so serialization cannot change motion outside scope.
  std::vector<const json*> ordered;for(const auto &c:p.at("contacts"))if(c.at("finger")==finger)ordered.push_back(&c);
  std::sort(ordered.begin(),ordered.end(),[](auto x,auto y){return x->at("startMs")<y->at("startMs");});
  for(std::size_t i=1;i<ordered.size();++i){double lo=ordered[i-1]->at("endMs"),hi=ordered[i]->at("startMs");if(hi<=lo||hi<a||lo>b||(lo>=a&&hi<=b))continue;
    for(double t:{lo,hi})if(t>=a&&t<=b){auto &n=node(t);n.low=n.high=n.point;n.fixed=true;}
  }
  for(const auto &h:report.at("judgmentHits")){
    auto ci=contacts.find(h.at("contact"));if(ci==contacts.end())continue;double old=h.at("timeMs");if(old<a||old>b)continue;
    const auto &o=*objects.at(h.at("source"));if(o.kind!="arc"&&o.kind!="hold")continue;
    auto tick=ticks.find(h.at("judgment"));if(tick==ticks.end())continue;
    double chosen=old,best=1e100;bool found=false;
    for(auto w:s.windows(*tick->second)){
      double lo=std::max({a,ci->second->at("startMs").get<double>(),w[0]}),hi=std::min({b,ci->second->at("endMs").get<double>(),w[1]});if(hi<lo)continue;
      if(hi-lo>=2*phase){lo+=phase;hi-=phase;}
      double t=clock_variant<0?lo:clock_variant>0?hi:std::clamp(old,lo,hi);double score=std::abs(t-old);
      if(score<best-eps){chosen=t;best=score;found=true;}
    }
    if(!found)return reject("no-source-window-inside-contact");
    bool moving=o.kind=="arc"&&(o.arc.x0!=o.arc.x1||o.arc.y0!=o.arc.y1)&&family!="stationary-placement";
    source_box(s,o,chosen,phase,node(chosen),!moving);
    if(moving)for(double t:{a,b})if(t>=ci->second->at("startMs").get<double>()&&t<=ci->second->at("endMs").get<double>()&&std::abs(t-chosen)<=phase+eps&&t>=o.time&&t<=o.end&&s.present(o,t))source_box(s,o,t,phase,node(t),false);
    if(moving)for(double dt:{-phase,phase}){
      double t=std::clamp(chosen+dt,std::max(a,ci->second->at("startMs").get<double>()),std::min(b,ci->second->at("endMs").get<double>()));
      if(t>a+eps&&t<b-eps&&s.present(o,t))source_box(s,o,t,phase,node(t),false);
    }
  }
  json clocks=json::array();for(const auto &[t,n]:nodes)clocks.push_back(t);detail["nodeClocks"]=clocks;
  json constraints=json::array();for(const auto &[t,n]:nodes)constraints.push_back({t,n.low,n.high,n.fixed});
  const auto key=constraints.dump();if(system_key)*system_key=key;
  if(seen&&family!="stationary-placement")if(auto it=seen->find(key);it!=seen->end()){
    detail["duplicateSelectedClocks"]=true;
    if(it->second.value("reason",std::string())=="unreachable-selected-clock-boxes"){
      for(const char *key:{"minimumRequiredPeakSpeed","peakSpeedLimit","peakBoundWitness","infeasibilityScope"})detail[key]=it->second.at(key);
      return reject("unreachable-selected-clock-boxes");
    }return reject("duplicate-selected-clocks");
  }
  std::vector<WindowNode> v;for(const auto &[t,n]:nodes)v.push_back(n);
  std::vector<std::size_t> parent(v.size());for(std::size_t i=0;i<v.size();++i)parent[i]=i;
  auto root=[&](std::size_t i){while(parent[i]!=i)i=parent[i];return i;};
  for(auto [lo,hi]:dwells){std::size_t first=v.size();for(std::size_t i=0;i<v.size();++i)if(v[i].time>=lo&&v[i].time<=hi){if(first==v.size())first=i;else parent[root(i)]=root(first);}}
  struct Group {std::size_t first,last;Point low,high,q;};std::vector<Group> groups;
  for(std::size_t i=0;i<v.size();++i){if(i==0||root(i)!=root(i-1))groups.push_back({i,i,v[i].low,v[i].high,v[i].point});else{auto &g=groups.back();g.last=i;for(int d=0;d<2;++d){g.low[d]=std::max(g.low[d],v[i].low[d]);g.high[d]=std::min(g.high[d],v[i].high[d]);}}
  }
  bool conflict=false;
  for(auto &g:groups)for(int d=0;d<2;++d){if(g.low[d]>g.high[d]){conflict=true;detail["conflictingGroup"]=json{{"startMs",v[g.first].time},{"endMs",v[g.last].time},{"low",g.low},{"high",g.high}};}else g.q[d]=std::clamp(g.q[d],g.low[d],g.high[d]);}
  // A necessary bound for THIS chosen-clock box problem, not a proof that
  // the Source or chart is infeasible. Real down dwells provide no movement
  // time. Any path between two rectangles needs at least their separation.
  std::vector<long double> movement_time(groups.size(),0);
  for(std::size_t i=1;i<groups.size();++i)movement_time[i]=movement_time[i-1]+static_cast<long double>(v[groups[i].first].time)-v[groups[i-1].last].time;
  double required_peak=0;std::size_t from=0,to=0;Point required_delta{};
  for(std::size_t i=0;i<groups.size();++i)for(std::size_t j=i+1;j<groups.size();++j){
    // Invalid intersections cannot serve as speed-bound premises. A bound
    // using two remaining valid groups is still independently necessary.
    if(groups[i].low[0]>groups[i].high[0]||groups[i].low[1]>groups[i].high[1]||groups[j].low[0]>groups[j].high[0]||groups[j].low[1]>groups[j].high[1])continue;
    Point delta{};for(int d=0;d<2;++d)delta[d]=std::max({0.,groups[j].low[d]-groups[i].high[d],groups[i].low[d]-groups[j].high[d]});
    double available=static_cast<double>(movement_time[j]-movement_time[i]);if(available<=0)continue;
    double minimum_distance=compat::hypot(delta[0],delta[1]);
    // Round the pruning premise outward. This only leaves more candidates
    // for the unchanged exact motion review; it never relaxes acceptance.
    double bound=std::max(0.,minimum_distance-eps*std::max(1.,minimum_distance))*1000/(available+eps*std::max(1.,available));
    if(bound>required_peak){required_peak=bound;from=i;to=j;required_delta=delta;}
  }
  detail["minimumRequiredPeakSpeed"]=required_peak;detail["peakSpeedLimit"]=speed_limit;
  if(required_peak>speed_limit+eps){
    detail["peakBoundWitness"]={{"fromMs",v[groups[from].last].time},{"toMs",v[groups[to].first].time},{"availableMovementMs",static_cast<double>(movement_time[to]-movement_time[from])},{"minimumDisplacement",required_delta},{"fromLow",groups[from].low},{"fromHigh",groups[from].high},{"toLow",groups[to].low},{"toHigh",groups[to].high}};
    detail["pruningRoundingGuard"]=eps;
    detail["infeasibilityScope"]="Selected scoring clocks, existing box margins, fixed context and real down dwells only; no whole-Source or game infeasibility claim";
    return reject("unreachable-selected-clock-boxes");
  }
  if(conflict)return reject("source-window-candidate-boxes-conflict");
  if(family=="stationary-placement"){
    Point low{-1e30,-1e30},high{1e30,1e30};double first=b,last=a;bool any=false;
    for(const auto &n:v)if(n.constrained&&!n.fixed){any=true;first=std::min(first,n.time);last=std::max(last,n.time);for(int d=0;d<2;++d){low[d]=std::max(low[d],n.low[d]);high[d]=std::min(high[d],n.high[d]);}}
    if(!any){first=a+(b-a)/3;last=b-(b-a)/3;}
    if(low[0]>high[0]||low[1]>high[1])return reject("no-common-stationary-placement");
    auto x=at(route,a),y=at(route,b);Point target{std::clamp((x[0]+y[0])/2,low[0],high[0]),std::clamp((x[1]+y[1])/2,low[1],high[1])};
    for(auto &g:groups){double t=(v[g.first].time+v[g.last].time)/2;auto q=target;
      if(t<first&&left.fixed&&first>a){double f=(t-a)/(first-a);q={x[0]+f*(target[0]-x[0]),x[1]+f*(target[1]-x[1])};}
      if(t>last&&right.fixed&&b>last){double f=(t-last)/(b-last);q={target[0]+f*(y[0]-target[0]),target[1]+f*(y[1]-target[1])};}
      for(int d=0;d<2;++d)g.q[d]=std::clamp(q[d],g.low[d],g.high[d]);
    }
  }else{
    // Convex box-constrained Dirichlet energy, with each physical down dwell
    // represented by one variable. Fixed iterations affect proposals only.
    for(int pass=0;pass<96;++pass){repair_checkpoint();for(int reverse:{0,1})for(std::size_t j=0;j<groups.size();++j){std::size_t i=reverse?groups.size()-1-j:j;auto &g=groups[i];double weight=0;Point q{0,0};
      if(i){double w=1/(v[g.first].time-v[groups[i-1].last].time);weight+=w;for(int d=0;d<2;++d)q[d]+=w*groups[i-1].q[d];}
      if(i+1<groups.size()){double w=1/(v[groups[i+1].first].time-v[g.last].time);weight+=w;for(int d=0;d<2;++d)q[d]+=w*groups[i+1].q[d];}
      if(weight)for(int d=0;d<2;++d)g.q[d]=std::clamp(q[d]/weight,g.low[d],g.high[d]);
    }}
  }
  for(const auto &g:groups){bool fixed=false;for(std::size_t i=g.first;i<=g.last;++i)fixed|=v[i].fixed;for(std::size_t i=g.first;i<=g.last;++i){v[i].point=g.q;v[i].fixed=fixed;}}
  json fitted=json::array();for(const auto &n:v)fitted.push_back({{"timeMs",n.time},{"point",n.point}});json fitted_route={{"path",fitted}};
  auto local_plan=[&](const json &path){return json{{"contacts",{{{"id","local-window"},{"finger",finger},{"startMs",a},{"endMs",b},{"path",path}}}}};};
  auto candidate_review=review_route_motion(local_plan(fitted));if(!candidate_review.at("yellowLineClear").get<bool>()){detail["peakSpeed"]=candidate_review.at("route").at("peakSpeed");return reject("continuous-window-yellow-remains");}
  json old_path=clipped_route(route,finger,a,b).at("contacts")[0].at("path");
  double gain=measure_route_motion(local_plan(old_path)).at("motionDemand").get<double>()-candidate_review.at("route").at("motionDemand").get<double>();if(gain<=eps)return reject("no-local-motion-reduction");
  Recipe out;out.family=family;out.first=region_index;out.time=a;out.end_time=b;out.targets={region_index};out.gain=gain;
  for(const auto &[id,ptr]:contacts){const auto &c=*ptr;double lo=std::max(a,c.at("startMs").get<double>()),hi=std::min(b,c.at("endMs").get<double>());if(hi<=lo)continue;json path={{{"timeMs",lo},{"point",at(fitted_route,lo)}}};
    for(const auto &k:fitted)if(k.at("timeMs").get<double>()>lo&&k.at("timeMs").get<double>()<hi)path.push_back(k);
    path.push_back({{"timeMs",hi},{"point",at(fitted_route,hi)}});auto fixed_at=[&](double t){auto i=std::lower_bound(v.begin(),v.end(),t,[](const WindowNode &n,double x){return n.time<x;});return i!=v.end()&&i->time==t&&i->fixed;};out.edits.push_back({id,family,lo,hi,path,fixed_at(lo),fixed_at(hi)});
  }
  if(out.edits.empty())return reject("no-authorized-contact");detail["status"]="physically-clearing-proposal";detail["fittedNodes"]=v.size();detail["downDwells"]=dwells.size();detail["localMotionReduction"]=gain;out.id=out.edits.front().id;return out;
}
json apply_recipe(const json &p,const Recipe &r,const ContactIndex &index){
  if(!r.eco.is_null())return r.eco;
  auto out=bare(p);for(const auto &e:r.edits){auto &c=out["contacts"].at(index.at(e.id));std::map<double,Point> knots;
    for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()<e.a||k.at("timeMs").get<double>()>e.b)knots[k.at("timeMs")]=k.at("point").get<Point>();
    for(const auto &k:e.path)splice_knot(knots,k.at("timeMs"),k.at("point").get<Point>());
    if(e.fixed_a)splice_knot(knots,e.a,at(c,e.a));if(e.fixed_b)splice_knot(knots,e.b,at(c,e.b));
    json path=json::array();for(const auto &[t,q]:knots)path.push_back({{"timeMs",t},{"point",q}});c["path"]=std::move(path);c["method"]="local-yellow-source-window-refinement";
  }return out;
}
using RecipeMemo=std::map<json,std::pair<std::optional<Recipe>,json>>;
std::vector<Recipe> recipes(const Source &s,const json &p,const json &report,double phase,const json &scope,json &construction,RecipeMemo &memo){
  std::vector<std::vector<Recipe>> alternatives;auto review=review_route_motion(p);std::size_t index=0;
  std::map<std::string,json> routes;for(const std::string finger:{"L.index","R.index"})routes[finger]=finger_route(p,finger);
  std::map<std::string,const judgment::Object*> objects;for(const auto &o:s.objects)objects[o.id]=&o;
  std::map<std::string,const judgment::Tick*> ticks;for(const auto &t:s.ticks)ticks[t.id]=&t;
  for(const auto &region:scope){
    ++index;if(region.at("finger")!="L.index"&&region.at("finger")!="R.index")continue;double severity=0;
    for(const auto &e:review.at("yellowEvents"))if(e.at("finger")==region.at("finger")&&e.at("startMs").get<double>()<=region.at("endMs").get<double>()&&e.at("endMs").get<double>()>=region.at("startMs").get<double>())severity=std::max(severity,e.at("ratio").get<double>());
    if(!severity)continue;
    // Cache a box solve only when its real contacts, adjacent free-transfer
    // endpoints and credited scoring clocks are unchanged. Unrelated region
    // commits then need neither reconstruction nor a repeated 96-pass fit.
    json context=json::array(),witnesses=json::array();std::set<std::string> members;
    const json *before=nullptr,*after=nullptr;const double lo=region.at("startMs"),hi=region.at("endMs");
    for(const auto &c:p.at("contacts"))if(c.at("finger")==region.at("finger")){
      if(c.at("endMs").get<double>()<lo){if(!before||c.at("endMs")>before->at("endMs"))before=&c;}
      else if(c.at("startMs").get<double>()>hi){if(!after||c.at("startMs")<after->at("startMs"))after=&c;}
      else{context.push_back(c);members.insert(c.at("id"));}
    }
    if(before)context.push_back(*before);if(after)context.push_back(*after);
    for(const auto &h:report.at("judgmentHits"))if(members.count(h.at("contact"))&&h.at("timeMs").get<double>()>=lo&&h.at("timeMs").get<double>()<=hi)witnesses.push_back(h);
    const auto &route=routes.at(region.at("finger"));
    json extent={route.at("path").front().at("timeMs"),route.at("path").back().at("timeMs")};
    std::vector<Recipe> choices;std::map<std::string,json> seen_clocks;
    for(const std::string family:{"stationary-placement","amplitude-smoothing","transition-widening"})for(int clock:family=="transition-widening"?std::vector<int>{-1,1}:std::vector<int>{0}){
      construction.push_back({{"region",index},{"finger",region.at("finger")},{"family",family},{"clockVariant",clock}});repair_checkpoint();
      json key={index,region,family,clock,extent,context,witnesses};std::optional<Recipe> r;
      if(auto cached=memo.find(key);cached!=memo.end()){r=cached->second.first;construction.back()=cached->second.second;construction.back()["cachedBoxSolve"]=true;construction.back()["seconds"]=0.;}
      else{
        std::string system_key;r=window_recipe(s,p,report,region,index,family,clock,phase,review.at("peakSpeedThreshold"),route,objects,ticks,construction.back(),&seen_clocks,&system_key);
        if(family!="stationary-placement"&&construction.back().contains("nodeClocks"))seen_clocks.emplace(system_key,construction.back());
        // Duplicate-clock pruning depends on the local sibling order. Keep
        // that cheap decision local instead of caching it as infeasibility.
        if(!construction.back().value("duplicateSelectedClocks",false))memo.emplace(std::move(key),std::make_pair(r,construction.back()));
      }
      if(!r)continue;
      r->urgency=severity;r->last=std::size_t(clock+1);choices.push_back(std::move(*r));
    }
    if(!choices.empty())alternatives.push_back(std::move(choices));
  }
  std::sort(alternatives.begin(),alternatives.end(),[](const auto &a,const auto &b){return std::tuple{-a.front().urgency,-a.front().gain,a.front().first}<std::tuple{-b.front().urgency,-b.front().gain,b.front().first};});
  std::vector<Recipe> out;
  // A physically clearing static candidate may still fail actual red replay.
  // Keep smoothing and both Source clock alternatives in the same bounded
  // search, rather than letting the first geometric proposal suppress them.
  auto compose=[&](std::size_t lo,std::size_t hi,std::size_t variant){
    if(hi-lo<2)return;Recipe r;r.family="composition";r.last=variant;r.id=alternatives[lo].front().id;r.first=alternatives[lo].front().first;r.urgency=alternatives[lo].front().urgency;r.time=alternatives[lo].front().time;r.end_time=alternatives[lo].front().end_time;
    for(auto i=lo;i<hi;++i){const auto &choices=alternatives[i];const auto &one=choices[std::min(variant,choices.size()-1)];r.edits.insert(r.edits.end(),one.edits.begin(),one.edits.end());r.targets.insert(r.targets.end(),one.targets.begin(),one.targets.end());r.gain+=one.gain;r.time=std::min(r.time,one.time);r.end_time=std::max(r.end_time,one.end_time);}
    out.push_back(std::move(r));
  };
  std::size_t variants=0;for(const auto &choices:alternatives)variants=std::max(variants,choices.size());
  for(std::size_t variant=0;variant<variants;++variant)compose(0,alternatives.size(),variant);
  for(const auto &choices:alternatives)out.push_back(choices.front());
  if(alternatives.size()>3){compose(0,alternatives.size()/2,0);compose(alternatives.size()/2,alternatives.size(),0);}
  for(const auto &choices:alternatives)out.insert(out.end(),std::next(choices.begin()),choices.end());
  return out;
}

std::optional<Recipe> without_failed_region(const Recipe &recipe,const json &witness,const json &scope,double phase){
  if(recipe.targets.size()<2||!witness.contains("contact"))return {};
  const std::string id=witness.at("contact");double time=witness.at("sampleTimeMs");
  std::set<std::size_t> removed;
  for(auto target:recipe.targets){const auto &r=scope.at(target-1);if(time<r.at("startMs").get<double>()-phase||time>r.at("endMs").get<double>()+phase)continue;
    for(const auto &member:r.at("contacts"))if(member==id)removed.insert(target);
  }
  if(removed.empty())for(auto target:recipe.targets){const auto &r=scope.at(target-1);if(time>=r.at("startMs").get<double>()-phase&&time<=r.at("endMs").get<double>()+phase)removed.insert(target);}
  // Cross-contact acquisition can move a hit witness away from the edited
  // support. Partition the proposal rather than guessing that contact's role.
  if(removed.empty())for(std::size_t i=recipe.targets.size()/2;i<recipe.targets.size();++i)removed.insert(recipe.targets[i]);
  if(removed.size()==recipe.targets.size())return {};
  auto out=recipe;out.targets.clear();out.edits.clear();out.gain=0;
  for(auto target:recipe.targets)if(!removed.count(target))out.targets.push_back(target);
  for(const auto &e:recipe.edits){bool keep=false;for(auto target:out.targets){const auto &r=scope.at(target-1);if(e.a>=r.at("startMs").get<double>()-eps&&e.b<=r.at("endMs").get<double>()+eps)for(const auto &member:r.at("contacts"))if(member==e.id)keep=true;}if(keep)out.edits.push_back(e);}
  if(out.edits.empty())return {};out.first=out.targets.front();out.id=out.edits.front().id;return out;
}

std::vector<Recipe> eco_recipes(const Source &s,const json &p,const json &report,const json &region,std::size_t index,double phase,double speed_limit){
  std::vector<Recipe> out;std::string bad=region.at("finger"),other=bad=="L.index"?"R.index":"L.index";
  const double lo=region.at("startMs").get<double>()-120,hi=region.at("endMs").get<double>()+120;
  std::map<std::string,const judgment::Object*> objects;for(const auto &o:s.objects)objects[o.id]=&o;
  std::map<std::string,std::vector<const json*>> duties;for(const auto &h:report.at("judgmentHits"))duties[h.at("contact")].push_back(&h);
  std::vector<std::size_t> ordered;for(std::size_t i=0;i<p.at("contacts").size();++i)if(p.at("contacts")[i].at("finger")==bad)ordered.push_back(i);
  std::stable_sort(ordered.begin(),ordered.end(),[&](auto a,auto b){return p.at("contacts")[a].at("startMs")<p.at("contacts")[b].at("startMs");});
  auto tight=[&](const json &a,const json &b){double dt=b.at("startMs").get<double>()-a.at("endMs").get<double>();return dt<60||distance(at(a,a.at("endMs")),at(b,b.at("startMs")))*1000/std::max(eps,dt)>speed_limit;};
  auto add=[&](json candidate,const std::string &kind,const std::vector<std::size_t> &changed){
    Recipe r;r.family=kind;r.first=index;r.targets={index};r.time=lo;r.end_time=hi;r.id=p.at("contacts")[changed.front()].at("id");r.eco=std::move(candidate);
    r.eco_window={{"startMs",lo},{"endMs",hi},{"finger",bad},{"region",region},{"contacts",json::array()}};
    for(auto i:changed){const auto &c=p.at("contacts")[i];r.edits.push_back({c.at("id"),kind,c.at("startMs"),c.at("endMs"),json::array()});r.eco_window["contacts"].push_back(c.at("id"));}out.push_back(std::move(r));
  };
  std::vector<bool> swappable(ordered.size(),false);
  for(std::size_t j=0;j<ordered.size();++j){const auto &c=p.at("contacts")[ordered[j]];double a=c.at("startMs"),b=c.at("endMs");
    if(a<lo||b>hi||!((j&&tight(p.at("contacts")[ordered[j-1]],c))||(j+1<ordered.size()&&tight(c,p.at("contacts")[ordered[j+1]]))))continue;
    bool arc=false,actual=false;for(auto h:duties[c.at("id")]){const auto &o=*objects.at(h->at("source"));arc|=o.kind=="arc";actual=true;}
    for(const auto &id:c.at("sources"))if(objects.count(id)&&objects.at(id)->kind=="arc")arc=true;
    if(arc||!actual)continue;
    bool free=true;for(const auto &d:p.at("contacts"))if(d.at("finger")==other&&d.at("startMs").get<double>()<b+8&&d.at("endMs").get<double>()>a-8)free=false;
    swappable[j]=free;if(free){auto candidate=bare(p);candidate["contacts"][ordered[j]]["finger"]=other;add(std::move(candidate),"eco-hand-swap",{ordered[j]});}
  }
  for(std::size_t j=1;j<ordered.size();++j)if(swappable[j-1]&&swappable[j]){auto candidate=bare(p);candidate["contacts"][ordered[j-1]]["finger"]=other;candidate["contacts"][ordered[j]]["finger"]=other;add(std::move(candidate),"eco-hand-swap",{ordered[j-1],ordered[j]});}
  for(std::size_t j=0;j<ordered.size();++j){auto i=ordered[j];const auto &c=p.at("contacts")[i];double a=c.at("startMs"),b=c.at("endMs");
    // Only the changed clock and removed idle interval may lie in the ECO window.
    if(!c.at("pressSource").is_null()||duties[c.at("id")].empty())continue;
    double first=1e30,last=-1e30;for(auto h:duties[c.at("id")]){double t=h->at("timeMs");first=std::min(first,t);last=std::max(last,t);}
    for(bool tail:{true,false}){
      double edge=tail?std::max(a+8,last+phase+2):std::min(b-8,first-phase-2);
      if(edge<lo||edge>hi||(tail?(b<lo||b>hi):(a<lo||a>hi)))continue;
      if(tail?!(last+phase<b-8&&j+1<ordered.size()&&tight(c,p.at("contacts")[ordered[j+1]])):!(first-phase>a+8&&j&&tight(p.at("contacts")[ordered[j-1]],c)))continue;
      auto candidate=bare(p);auto &d=candidate["contacts"][i];json path=json::array();double start=tail?a:edge,end=tail?edge:b;
      path.push_back({{"timeMs",start},{"point",at(c,start)}});for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()>start&&k.at("timeMs").get<double>()<end)path.push_back(k);path.push_back({{"timeMs",end},{"point",at(c,end)}});
      d["startMs"]=start;d["endMs"]=end;d["path"]=std::move(path);add(std::move(candidate),"eco-clock-relax",{i});
    }
  }return out;
}


json restore_frozen_motion(json candidate,const json &baseline,const json &scope,const Recipe &recipe,const ContactIndex &index,const std::set<std::string> &moved){
  const auto indexed=region_index(scope);
  std::map<std::string,std::pair<double,double>> extent;for(const auto &c:baseline.at("contacts")){std::string f=c.at("finger");auto [i,fresh]=extent.try_emplace(f,std::make_pair(c.at("startMs").get<double>(),c.at("endMs").get<double>()));if(!fresh){i->second.first=std::min(i->second.first,c.at("startMs").get<double>());i->second.second=std::max(i->second.second,c.at("endMs").get<double>());}}
  for(const auto &id:moved){auto &c=candidate["contacts"].at(index.at(id));if(!base(c))continue;const auto &old=baseline.at("contacts").at(index.at(id));if(c==old)continue;
    auto editable=[&](double t){auto it=indexed.find(c.at("id"));if(it==indexed.end())return false;const auto span=extent.at(c.at("finger"));for(auto [a,b]:it->second)if((t>a&&t<b)||(t==a&&t==span.first)||(t==b&&t==span.second))return true;return false;};
    std::map<double,Point> knots;for(const auto &k:c.at("path")){double t=k.at("timeMs");knots[t]=editable(t)?k.at("point").get<Point>():at(old,t);}
    for(const auto &k:old.at("path")){double t=k.at("timeMs");if(t>=c.at("startMs").get<double>()&&t<=c.at("endMs").get<double>()&&!editable(t))knots[t]=k.at("point").get<Point>();}
    for(const auto &e:recipe.edits)if(e.id==c.at("id")){if(e.fixed_a)splice_knot(knots,e.a,at(old,e.a));if(e.fixed_b)splice_knot(knots,e.b,at(old,e.b));}
    json path=json::array();for(const auto &[t,q]:knots)path.push_back({{"timeMs",t},{"point",q}});c["path"]=std::move(path);
  }return candidate;
}
}

json refine_trajectory(const Source &s,const json &input,const json &options){
  const auto settings=judgment::definition("execution").at("search").at("trajectoryRelaxation");
  std::string strength=options.value("strength",std::string("normal"));
  if(!settings.at("budgets").contains(strength))throw std::invalid_argument("Unknown trajectory refinement strength");
  const auto limits=settings.at("budgets").at(strength);Budget budget{limits.at("maximumReplayChecks").get<int>(),0};
  int window_rounds=0;int eco_rounds=std::clamp(options.value("ecoRoundsUsed",0),0,2);json eco_moves=options.value("appliedEcoMoves",json::array()),unreachable_regions=json::array();
  const bool fallback_only=options.value("ecoRoundsUsed",0)>=2&&eco_moves.empty();
  int proposals=0,applied=0;auto started=std::chrono::steady_clock::now();json construction=json::array(),window_replans=json::array();json audit=json::array(),initial_metrics=nullptr,final_metrics=nullptr;auto best=input;bool completed=true,mirror_checked=false;int release_changes=0;json local_scope=json::array(),caller_scope=json::array();bool red_complete=false,yellow_complete=false,search_started=false;
  auto finish=[&](const char *status){if(!construction.empty()&&construction.back().value("status",std::string())=="constructing")construction.back()["status"]="interrupted";best["trajectoryRefinement"]={{"method","local-yellow-trajectory-refinement/3"},{"status",status},{"completed",completed&&red_complete&&yellow_complete},{"searchCompleted",completed&&search_started},{"redLineClear",red_complete},{"yellowLineClear",yellow_complete},{"strength",strength},{"appliedTransactions",applied},{"nominalProposals",proposals},{"replayChecks",budget.replays},{"maximumReplayChecks",budget.limit},{"audit",audit},{"candidateConstruction",construction},{"elapsedSeconds",std::chrono::duration<double>(std::chrono::steady_clock::now()-started).count()},{"nativeReplaySeconds",budget.total_replay_seconds},{"peakNativeReplaySeconds",budget.peak_replay_seconds},{"inputMetrics",initial_metrics},{"outputMetrics",final_metrics},{"ecoRoundsTriggered",eco_rounds},{"unreachableRegionsDetected",unreachable_regions},{"appliedEcoMoves",eco_moves},{"ecoAudit",{{"ecoRoundsTriggered",eco_rounds},{"unreachableRegionsDetected",unreachable_regions},{"appliedEcoMoves",eco_moves},{"windowReplans",window_replans}}},{"fixedTopology",eco_moves.empty()},{"fixedDownClocks",eco_moves.empty()},{"normalMotionFrozen",true},{"localShapeExemptions",caller_scope},{"constructionScope",local_scope},{"constructionScopeGridMs",eps},{"operators",{"stationary-placement","amplitude-smoothing","transition-widening"}},{"releaseChanges",release_changes},{"clockProbeScope",robustness_settings().value("localRefinementProbes",false)?"Actual cumulative edited motion windows only; coherent shift with monotone boundary taper, both orientations, inner nominal replay only":"Global coherent shifts, both orientations, inner nominal replay only; independent endpoint stress disabled"},{"baselineMirrorChecked",mirror_checked},{"acceptedTransactionsHaveMirroredFullReplay",true},{"absoluteRobustnessClaim",false},{"globalOptimalityClaim",false},{"difficultyFeedback",false},{"motionUnit","analyzer coordinate squared per second; free transfers are lower bounds"}};return best;};
  if(!settings.at("enabled").get<bool>())return finish("disabled-by-rule");
  if(!s.issues.empty())return finish("unsupported-source");
  if(input.at("contacts").empty())return finish("empty-plan");
  const double maximum_seconds=std::min(settings.at("maximumSeconds").get<double>(),options.value("maximumSeconds",settings.at("maximumSeconds").get<double>()));
  RepairBudget deadline(std::max(0.,std::min(maximum_seconds,std::chrono::duration<double>(solve_deadline-std::chrono::steady_clock::now()).count())));
  try {
    auto original=bare(input);auto nominal=budget.replay(s,original);
    best["report"]=nominal;
    if(nominal.at("status")!="valid"||!nominal.at("timelineAudit").at("ambiguities").empty())return finish("requires-unambiguous-legal-input");
    auto input_policy=finger_policy(s,best,finger_necessity(s));
    auto motion=review_route_motion(best);caller_scope=motion.at("yellowRegions");red_complete=input_policy.value("accepted",false)&&input_policy.value("fingerScopeSupported",false);yellow_complete=motion.at("yellowLineClear");
    if(red_complete&&yellow_complete){search_started=true;return finish("early-accept");}
    std::unique_ptr<Reflection> reflected_source;
    try {reflected_source=std::make_unique<Reflection>(s);}
    catch(const std::out_of_range &){return finish("unsupported-reflected-source-identity");}
    catch(const std::invalid_argument &){return finish("unsupported-reflected-source-identity");}
    const auto &reflection=*reflected_source;auto mirrored=reflection.plan(original);const Source &ms=*reflection.source;
    auto mn=budget.replay(ms,mirrored);
    mirror_checked=true;
    if(mn.at("status")!="valid"||!mn.at("timelineAudit").at("ambiguities").empty())return finish("requires-legal-reflected-input");
    auto necessity=finger_necessity(s),mirror_necessity=finger_necessity(ms);
    auto r0=reference(s,original,nominal,necessity),r1=reference(ms,mirrored,mn,mirror_necessity);
    if(!r0.policy.at("accepted").get<bool>()||!r1.policy.at("accepted").get<bool>())return finish("requires-supported-finger-policy");
    // Fresh generation may number contacts differently. Use the same
    // Source-content frame as generation rather than an arbitrary contact ID.
    bool canonical_mirror=source_search_mirror(s);
    const Source &cs=canonical_mirror?ms:s;
    // A proposal-only Source has the same identities and authored clocks, with
    // x geometry normalized once. Acceptance always uses the two RAW Sources.
    Source proposal_source(cs.input());
    for(auto &o:proposal_source.objects){o.point=quantized(o.point);o.arc.x0=double(grid(o.arc.x0))/grid_size;o.arc.x1=double(grid(o.arc.x1))/grid_size;}
    auto canonical=canonical_mirror?mirrored:original;
    for(auto &c:canonical["contacts"])for(auto &k:c["path"])k["point"]=quantized(k.at("point").get<Point>());
    auto m0=metrics(s,original),m1=metrics(ms,mirrored),current=m0;
    initial_metrics=final_metrics=summary(current);
    double tol0=judgment::definition("execution").at("cost").at("nearTieFraction").get<double>()*std::max(1.,m0.tail),tol1=judgment::definition("execution").at("cost").at("nearTieFraction").get<double>()*std::max(1.,m1.tail);
    best["report"]=nominal;best["measurements"]=demands(s,original);best["fingerPolicy"]=r0.policy;
    auto frozen_canonical=canonical;auto index=contact_index(canonical);
    std::map<std::string,json> base_routes;for(const std::string f:{"L.index","R.index"})base_routes[f]=finger_route(best,f);
    for(auto &r:caller_scope)std::sort(r["contacts"].begin(),r["contacts"].end());
    auto canonical_finger=[&](const json &r){auto f=r.at("finger").get<std::string>();if(canonical_mirror)f[0]=f[0]=='L'?'R':'L';return f;};
    std::sort(caller_scope.begin(),caller_scope.end(),[&](const json &a,const json &b){return std::tuple{canonical_finger(a),a.at("startMs").get<double>(),a.at("endMs").get<double>(),a.at("contacts").dump()}<std::tuple{canonical_finger(b),b.at("startMs").get<double>(),b.at("endMs").get<double>(),b.at("contacts").dump()};});
    local_scope=caller_scope;if(canonical_mirror)for(auto &r:local_scope)r["finger"]=canonical_finger(r);
    // Continuous-meter root searches may return slightly different RAW
    // extrema after reflection. Use the shared canonical path for proposal
    // clocks; retain the RAW scope for exterior restoration and admission.
    const auto canonical_regions=review_route_motion(canonical).at("yellowRegions");
    auto stable_grid=[](double time){double scaled=time/eps,nearest=std::nearbyint(scaled);
      double ulp=std::abs(std::nextafter(scaled,INFINITY)-scaled);
      return std::abs(scaled-nearest)<=64*ulp?nearest:scaled;
    };
    for(auto &r:local_scope){
      double a=r.at("startMs"),b=r.at("endMs");
      for(const auto &w:canonical_regions)if(w.at("finger")==r.at("finger")&&w.at("startMs").get<double>()<=b&&w.at("endMs").get<double>()>=a){
        bool common=false;for(const auto &id:r.at("contacts"))for(const auto &other:w.at("contacts"))common|=id==other;
        if(common&&std::abs(w.at("startMs").get<double>()-a)<=eps&&std::abs(w.at("endMs").get<double>()-b)<=eps){a=w.at("startMs");b=w.at("endMs");break;}
      }
      double lo=std::ceil(stable_grid(a))*eps,hi=std::floor(stable_grid(b))*eps;
      r["startMs"]=lo;r["endMs"]=std::max(lo,hi);
    }
    auto shape=shape_points(proposal_source,canonical,canonical_mirror?mn:nominal,std::clamp(settings.at("maximumExtremumRetractionFraction").get<double>(),0.,.05));
    shape.erase(std::remove_if(shape.begin(),shape.end(),[&](const auto &q){return in_region(local_scope,q.contact,q.time);}),shape.end());
    const auto margin=judgment::definition("techniques").at("margin");double phase=margin.at("phaseMs");
    std::vector<Offset> offsets{{0,0,0}};auto probes=coherent_offsets();if(probes.size()>=2)std::swap(probes[0],probes[1]);offsets.insert(offsets.end(),probes.begin(),probes.end());
    auto offset=[&](int view,std::size_t i){auto d=offsets[i];if(view!=int(canonical_mirror))d[0]=-d[0];return d;};
    std::array<std::vector<Reference>,2> references;references[0].push_back(std::move(r0));references[1].push_back(std::move(r1));
    RecipeMemo recipe_memo;bool probes_ready=false,eco_phase=false;std::set<std::string> tried,eco_attempted,checked_geometry;
    std::map<std::string,json> rejected_local_windows;
    auto window_signature=[&](const Recipe &r,std::size_t target){json edits=json::array();const auto &w=local_scope.at(target-1);for(const auto &e:r.edits)if(e.a>=w.at("startMs").get<double>()-eps&&e.b<=w.at("endMs").get<double>()+eps)edits.push_back({e.id,e.a,e.b,e.path});return json({target,edits}).dump();};
    auto remember_failure=[&](const Recipe &recipe,const json &failure){
      if(!failure.contains("contact")||!failure.contains("sampleTimeMs"))return;
      const double t=failure.at("sampleTimeMs");
      for(auto target:recipe.targets){const auto &w=local_scope.at(target-1);bool member=false;for(const auto &id:w.at("contacts"))member|=id==failure.at("contact");
        if(member&&t>=w.at("startMs").get<double>()-phase&&t<=w.at("endMs").get<double>()+phase)rejected_local_windows[window_signature(recipe,target)]=failure;
      }
    };json replan_audit=json::array();search_started=true;
    while(proposals<limits.at("maximumNominalProposals").get<int>()){
      repair_checkpoint();const int rounds_before=eco_rounds+window_rounds;auto proposal_report=canonical_mirror?mn:nominal;std::vector<Recipe> pool;
      if(!eco_phase){pool=recipes(proposal_source,canonical,proposal_report,phase,local_scope,construction,recipe_memo);}
      else if(eco_rounds<2||(eco_moves.empty()&&window_rounds<2)){
        // Routing already exhausted the local clearing candidates. ECO may
        // split duties even without a strict all-clock infeasibility proof.
        const auto typed=replan_contacts(canonical);
        const auto active_review=review_route_motion(canonical);
        for(std::size_t ri=0;ri<local_scope.size();++ri){
          const auto &region=local_scope[ri];bool active=false;
          for(const auto &r:active_review.at("yellowRegions"))if(r.at("finger")==region.at("finger")&&r.at("startMs").get<double>()<=region.at("endMs").get<double>()&&r.at("endMs").get<double>()>=region.at("startMs").get<double>())active=true;
          auto key=region.dump();if(!active||!eco_attempted.insert(key).second)continue;
          if(budget.replays+2>budget.limit)throw Exhausted{};
          auto replanned=replan_window(proposal_source,typed,canonical,proposal_report,
              {region.at("startMs"),region.at("endMs"),120},ReplanReason::Motion,replan_audit);
          budget.replays+=replan_audit.back().at("nativeReplays").get<int>();
          if(replanned&&(!fallback_only||replanned->contacts.size()!=typed.size())){
            Recipe r;r.family="eco-task-replan";r.first=ri+1;r.targets={ri+1};r.time=replanned->begin_ms;r.end_time=replanned->end_ms;
            r.eco=std::move(replanned->plan);r.id=region.at("contacts").front();
            r.eco_window={{"startMs",r.time},{"endMs",r.end_time},{"finger",region.at("finger")},{"region",region},{"contacts",json::array()}};
            for(const auto &c:r.eco.at("contacts")){
              auto it=index.find(c.at("id"));if(it!=index.end()&&canonical.at("contacts").at(it->second)==c)continue;
              r.edits.push_back({c.at("id"),r.family,r.time,r.end_time,json::array()});r.eco_window["contacts"].push_back(c.at("id"));
            }
            pool.push_back(std::move(r));
          }
          // Retain the existing clock/whole-task operators as alternatives.
          auto legacy=fallback_only?std::vector<Recipe>{}:eco_recipes(proposal_source,canonical,proposal_report,region,ri+1,phase,route_peak_speed_trigger());
          pool.insert(pool.end(),std::make_move_iterator(legacy.begin()),std::make_move_iterator(legacy.end()));
          if(replan_audit.back().at("tasks")==0&&pool.empty())continue;
          ++window_rounds;if(eco_rounds<2)++eco_rounds;
          unreachable_regions.push_back({{"region",region},{"reason","no-clearing-local-candidate"}});break;
        }
      }
      for(const auto &d:replan_audit){window_replans.push_back(d);construction.push_back({{"region",0},{"family","eco-task-replan"},{"detail",d}});}
      replan_audit=json::array();
      bool progress=false,attempted=false;
      for(std::size_t pi=0;pi<pool.size();++pi){auto recipe=pool[pi];
        const bool eco=!recipe.eco.is_null();
        bool known_failure=false;
        if(!eco){auto targets=recipe.targets;for(auto target:targets){if(std::find(recipe.targets.begin(),recipe.targets.end(),target)==recipe.targets.end())continue;auto known=rejected_local_windows.find(window_signature(recipe,target));if(known==rejected_local_windows.end())continue;
          auto remainder=without_failed_region(recipe,known->second,local_scope,phase);if(!remainder){known_failure=true;break;}recipe=std::move(*remainder);
        }}
        if(known_failure)continue;
        json local_paths=json::array();for(const auto &e:recipe.edits)local_paths.push_back({e.id,e.a,e.b,e.path});
        // Search each distinct local proposal once. Unrelated commits do not
        // regenerate the same rejected geometry; an ECO resets this search.
        json eco_patch=json::array();if(eco)for(const auto &c:recipe.eco.at("contacts")){auto old=index.find(c.at("id"));if(old==index.end()||c!=canonical.at("contacts").at(old->second))eco_patch.push_back(c);}
        std::string signature=json({eco_patch,recipe.family,recipe.id,recipe.first,recipe.last,recipe.time,recipe.end_time,recipe.targets,local_paths}).dump();
        if(!tried.insert(signature).second)continue;
        if(proposals>=limits.at("maximumNominalProposals").get<int>()||budget.replays>=budget.limit)throw Exhausted{};
        ++proposals;attempted=true;auto candidate=apply_recipe(canonical,recipe,index);
        // Interpolated splice endpoints also belong to the canonical integer
        // x frame. Normalize them BEFORE either raw Source replay; doing this
        // only while reflecting a proposal makes the two caller orientations
        // commit slightly different physical coordinates.
        std::set<std::string> moved;std::set<std::string> operator_families;for(const auto &e:recipe.edits){moved.insert(e.id);operator_families.insert(e.family);}
        for(auto &c:candidate["contacts"])if(base(c)&&moved.count(c.at("id")))for(auto &k:c["path"])k["point"]=quantized(k.at("point").get<Point>());
        json witness={{"family",recipe.family},{"contact",recipe.id},{"region",recipe.first},{"variant",recipe.last},{"targetRegions",recipe.targets},{"operatorFamilies",operator_families},{"startMs",recipe.time},{"endMs",recipe.end_time},{"shapeExemption","frozen-input-yellow-region-only"},{"status","rejected"}};
        if(!eco&&(!freezes_normal_motion(candidate,frozen_canonical,local_scope,index,moved)||!preserves_shape(candidate,shape))){witness["reason"]="AFF-extremum-protection";audit.push_back(std::move(witness));continue;}
        auto a=canonical_mirror?reflection.plan(candidate,true):candidate;
        // Unmoved and auxiliary records retain the exact caller representation.
        for(auto &c:a["contacts"])if((!base(c)||!moved.count(c.at("id")))&&index.count(c.at("id")))c=best.at("contacts").at(index.at(c.at("id")));
        if(!eco)a=restore_frozen_motion(std::move(a),eco_moves.empty()?original:best,caller_scope,recipe,index,moved);
        if(recipe.family=="eco-task-replan")for(auto &c:a["contacts"]){
          auto old=index.find(c.at("id"));if(old==index.end()||!moved.count(c.at("id")))continue;
          const auto &frozen=best.at("contacts").at(old->second);
          if(c.at("finger")!=frozen.at("finger")||c.at("startMs")!=frozen.at("startMs")||c.at("endMs")!=frozen.at("endMs"))continue;
          json path=json::array();
          for(const auto &k:frozen.at("path"))if(k.at("timeMs").get<double>()<recipe.time)path.push_back(k);
          if(c.at("startMs").get<double>()<recipe.time&&c.at("endMs").get<double>()>recipe.time)path.push_back({{"timeMs",recipe.time},{"point",at(frozen,recipe.time)}});
          for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()>=recipe.time&&k.at("timeMs").get<double>()<=recipe.end_time){
            if((k.at("timeMs")==recipe.time&&c.at("startMs").get<double>()<recipe.time)||(k.at("timeMs")==recipe.end_time&&c.at("endMs").get<double>()>recipe.end_time))continue;
            path.push_back(k);
          }
          if(c.at("startMs").get<double>()<recipe.end_time&&c.at("endMs").get<double>()>recipe.end_time)path.push_back({{"timeMs",recipe.end_time},{"point",at(frozen,recipe.end_time)}});
          for(const auto &k:frozen.at("path"))if(k.at("timeMs").get<double>()>recipe.end_time)path.push_back(k);
          c["path"]=std::move(path);
        }
        json local_evidence=json::array(),outside_evidence=json::array();bool local_ok=true;
        std::map<std::string,json> before_routes,after_routes;
        if(!eco)for(auto target:recipe.targets){std::string finger=caller_scope.at(target-1).at("finger");if(before_routes.count(finger))continue;before_routes[finger]=base_routes.at(finger);after_routes[finger]=finger_route(a,finger);json proof;bool ok=outside_physics_contract(before_routes.at(finger),after_routes.at(finger),finger,caller_scope,proof);outside_evidence.push_back({{"passed",ok},{"evidence",proof}});local_ok&=ok;}
        if(!eco)for(auto target:recipe.targets){auto one=recipe;one.first=target;std::string finger=caller_scope.at(target-1).at("finger");json proof;bool ok=local_physics_contract(before_routes.at(finger),after_routes.at(finger),one,caller_scope,proof);local_evidence.push_back({{"region",target},{"passed",ok},{"evidence",proof}});local_ok&=ok;}
        if(eco){auto eco_scope=caller_scope;for(const std::string f:{"L.index","R.index"}){auto w=recipe.eco_window;w["finger"]=f;if(canonical_mirror)w["finger"]=f=="L.index"?"R.index":"L.index";eco_scope.push_back(w);}
          for(const std::string f:{"L.index","R.index"}){auto next=finger_route(a,f);if(next.at("path").empty()||base_routes.at(f).at("path").empty())continue;json proof;bool ok=outside_physics_contract(base_routes.at(f),next,f,eco_scope,proof);local_ok&=ok;outside_evidence.push_back({{"passed",ok},{"evidence",proof}});}}
        witness["outsidePhysics"]=outside_evidence;
        if(!local_ok){witness["reason"]="local-yellow-or-outside-physical-contract";witness["localPhysics"]=local_evidence;audit.push_back(std::move(witness));continue;}witness["localPhysics"]=local_evidence;
        json physical_patch=json::array({applied});for(const auto &c:a.at("contacts")){auto old=index.find(c.at("id"));if(old==index.end()||c!=best.at("contacts").at(old->second))physical_patch.push_back(c);}
        if(!checked_geometry.insert(physical_patch.dump()).second){witness["reason"]="duplicate-physical-candidate";audit.push_back(std::move(witness));continue;}
        auto cm=metrics(s,a);const bool physical_progress=cm.yellow<current.yellow-eps||cm.peak<current.peak-eps||cm.motion<current.motion-eps;
        if(!eco&&(cm.yellow>current.yellow+eps||cm.peak>current.peak+eps||cm.motion>current.motion+eps||!physical_progress||!(score(cm)<score(current)))){witness["reason"]="physical-objective";audit.push_back(std::move(witness));continue;}
        // These fixed input gates are already known before either nominal
        // replay. Rejecting here saves proof work, with the same acceptance
        // contract; mirror and complete replay gates remain below.
        if(!gates(cm,m0,tol0)){witness["reason"]="fixed-input-physical-gate";witness["fixedPhysicalGate"]={{"candidateMetrics",summary(cm)},{"initialMetrics",summary(m0)},{"failures",fixed_gate_failures(cm,m0,tol0)},{"nominalReplay","not-run"}};audit.push_back(std::move(witness));continue;}
        // The rule watchdog bounds wall time; every incomplete proof rolls back.
        repair_checkpoint();
        auto b=reflection.plan(a);auto ar=budget.replay(s,a);json br;
        json ta_failure;
        auto ta_reference=[](const json &baseline,const json &candidate){auto out=baseline;std::set<std::string> ids;for(const auto &c:baseline.at("contacts"))ids.insert(c.at("id"));for(const auto &c:candidate.at("contacts"))if(!ids.count(c.at("id")))out["contacts"].push_back(c);return out;};
        auto ta_before=eco?ta_reference(original,a):original,ta_mirror=eco?ta_reference(mirrored,b):mirrored;
        if(!refinement_touch_area_admitted(s,ta_before,references[0][0].report,a,ar,&ta_failure)||
           !refinement_touch_area_admitted(ms,ta_mirror,references[1][0].report,b,(br=budget.replay(ms,b)),&ta_failure)){
          witness["reason"]="touch-area-stability";witness["touchAreaWitness"]=ta_failure;
          // Keep the independent remainder of a composition together. One
          // rejected region must not force a full-chart proof per healthy region.
          if(!eco){const auto &canonical_failure=ta_failure; // Contact IDs and clocks survive reflection.
            remember_failure(recipe,canonical_failure);
            if(auto remainder=without_failed_region(recipe,canonical_failure,local_scope,phase))pool.insert(pool.begin()+pi+1,std::move(*remainder));}
          audit.push_back(std::move(witness));continue;
        }
        if(eco&&!physical_progress){
          // A clock/topology change may make the previously impossible boxes
          // routable before smoothing changes the chart's dominant metrics.
          std::map<std::string,const judgment::Object*> objects;for(const auto &o:proposal_source.objects)objects[o.id]=&o;
          std::map<std::string,const judgment::Tick*> ticks;for(const auto &t:proposal_source.ticks)ticks[t.id]=&t;
          const auto routed=canonical_mirror?b:a;const auto &report=canonical_mirror?br:ar;auto region=local_scope.at(recipe.first-1);auto route=finger_route(routed,region.at("finger"));
          bool reachable=false;for(int clock:{0,-1,1}){json detail;auto fit=window_recipe(proposal_source,routed,report,region,recipe.first,clock?"transition-widening":"amplitude-smoothing",clock,phase,review_route_motion(routed).at("peakSpeedThreshold"),route,objects,ticks,detail);
            if(fit&&detail.value("minimumRequiredPeakSpeed",1e30)<=detail.value("peakSpeedLimit",0.)){reachable=true;witness["ecoRoutabilityProof"]=detail;break;}}
          if(!reachable){witness["reason"]="eco-no-physical-or-routability-progress";audit.push_back(std::move(witness));continue;}
        }
        auto am=cm,bm=metrics(ms,b);
        bool pass=gates(am,m0,tol0)&&gates(bm,m1,tol1)&&admission(s,a,ar,references[0][0],necessity,nullptr,eco)&&admission(ms,b,br,references[1][0],mirror_necessity,nullptr,eco);
        if(!pass){json why0=nullptr,why1=nullptr;admission(s,a,ar,references[0][0],necessity,&why0);admission(ms,b,br,references[1][0],mirror_necessity,&why1);
          witness["reason"]="nominal-full-replay-or-fixed-physical-gate";witness["nominalGate"]={{"originalMetrics",summary(am)},{"mirrorMetrics",summary(bm)},{"originalReplayReason",why0},{"mirrorReplayReason",why1},{"originalPhysicalPass",gates(am,m0,tol0)},{"mirrorPhysicalPass",gates(bm,m1,tol1)}};
          if(!eco&&recipe.targets.size()>1){json failure=nullptr;const auto old_risks=risks(references[0][0].report);
            for(const auto &warning:ar.at("warnings"))if(!old_risks.count(warning.at("rule").get<std::string>()+":"+warning.at("judgment").get<std::string>())){
              for(const auto &h:ar.at("judgmentHits"))if(h.at("judgment")==warning.at("judgment")){failure={{"contact",h.at("contact")},{"sampleTimeMs",warning.at("timeMs")}};break;}if(!failure.is_null())break;
            }
            if(!failure.is_null()){witness["nominalFailureWitness"]=failure;remember_failure(recipe,failure);if(auto remainder=without_failed_region(recipe,failure,local_scope,phase))pool.insert(pool.begin()+pi+1,std::move(*remainder));}
          }
          audit.push_back(std::move(witness));continue;}
        const bool local_probes=robustness_settings().value("localRefinementProbes",false)&&!eco;
        json scope_a=local_probes?changed_motion_windows(original,a):json::array();
        json scope_b=local_probes?changed_motion_windows(mirrored,b):json::array();
        witness["robustnessScope"]=scope_a;witness["robustnessLayer"]="outer-coherent-path/inner-nominal-only";
        if(!local_probes&&!probes_ready){
          for(std::size_t i=1;i<offsets.size();++i){auto x=perturb(original,offset(0,i)),y=perturb(mirrored,offset(1,i));references[0].push_back(reference(s,x,budget.replay(s,x,true),necessity));references[1].push_back(reference(ms,y,budget.replay(ms,y,true),mirror_necessity));}
          probes_ready=true;
        }
        for(std::size_t i=1;i<offsets.size()&&pass;++i){
          auto x=local_probes?coherent_local_perturb(a,scope_a,offset(0,i)):perturb(a,offset(0,i));
          auto y=local_probes?coherent_local_perturb(b,scope_b,offset(1,i)):perturb(b,offset(1,i));
          auto xr=budget.replay(s,x,true);json why0=nullptr,why1=nullptr;
          bool p0=admission(s,x,xr,references[0][local_probes?0:i],necessity,&why0,eco);
          auto yr=p0?budget.replay(ms,y,true):json();
          bool p1=p0&&admission(ms,y,yr,references[1][local_probes?0:i],mirror_necessity,&why1,eco);
          if(local_probes){p0=p0&&xr.at("status")=="valid"&&xr.at("timelineAudit").at("ambiguities").empty();p1=p1&&!yr.is_null()&&yr.at("status")=="valid"&&yr.at("timelineAudit").at("ambiguities").empty();}
          pass=p0&&p1;if(!pass){
            witness["failedProbe"]={{"offset",offset(0,i)},{"originalReason",why0},{"mirrorReason",why1},{"localNominalRedClear",p0&&p1}};
            if(!eco&&recipe.targets.size()>1){const auto &failed=p0?yr:xr;const auto &ref=references[p0?1:0][local_probes?0:i].report;auto retained=hits(failed);json failure=nullptr;
              for(const auto &h:ref.at("judgmentHits"))if(!retained.count(h.at("judgment"))){const auto &nominal_report=p0?br:ar;const json *actual=&h;for(const auto &nh:nominal_report.at("judgmentHits"))if(nh.at("judgment")==h.at("judgment")){actual=&nh;break;}failure={{"contact",actual->at("contact")},{"sampleTimeMs",actual->at("timeMs")}};break;}
              if(failure.is_null())for(const auto &issue:failed.at("issues")){if(stable_rule_events(ref).count(stable_event_key(issue)))continue;
                for(const auto &source:issue.at("sources"))for(const auto &h:ref.at("judgmentHits"))if(h.at("source")==source||h.at("judgment")==source||h.at("contact")==source){failure={{"contact",h.at("contact")},{"sampleTimeMs",issue.at("startMs")}};break;}if(!failure.is_null())break;
              }
              if(!failure.is_null()){witness["failedProbe"]["sourceWitness"]=failure;remember_failure(recipe,failure);if(auto remainder=without_failed_region(recipe,failure,local_scope,phase))pool.insert(pool.begin()+pi+1,std::move(*remainder));}
            }
          }
        }
        witness["metrics"]=summary(cm);
        if(pass){
          // Commit only the complete final composition. No old local proof or
          // intermediate probe report certifies the next transaction.
          for(const auto &id:moved)if(index.count(id)&&a.at("contacts").at(index.at(id)).at("endMs")!=best.at("contacts").at(index.at(id)).at("endMs"))++release_changes;
          auto committed=best;committed["contacts"]=a.at("contacts");committed["report"]=ar;
          committed["measurements"]=demands(s,a);committed["fingerPolicy"]=finger_policy(s,committed,necessity);committed.erase("roleAlternativeClaims");
          // No checked operation follows the checkpoint assignment. A deadline
          // while building metadata leaves both contacts and metrics untouched.
          if(eco){auto record=recipe.eco_window;record["kind"]=recipe.family;record["beforePeak"]=current.peak;record["afterPeak"]=am.peak;record["windowMs"]={recipe.time,recipe.end_time};
            if(canonical_mirror){auto f=record.at("finger").get<std::string>();f[0]=f[0]=='L'?'R':'L';record["finger"]=f;record["region"]["finger"]=f;}eco_moves.push_back(record);
          }
          best=std::move(committed);canonical=canonical_mirror?b:a;nominal=ar;mn=br;index=contact_index(canonical);
          for(auto &c:canonical["contacts"])for(auto &k:c["path"])k["point"]=quantized(k.at("point").get<Point>());
          current=am;final_metrics=summary(am);for(const std::string f:{"L.index","R.index"})base_routes[f]=finger_route(best,f);
          if(eco){
            frozen_canonical=canonical;
            // Explicit bounded ECO supports are the only additional edit
            // authorization. Keep all original normal-motion boundaries.
            for(const std::string f:{"L.index","R.index"}){json ids=json::array();for(const auto &c:best.at("contacts"))if(base(c)&&c.at("finger")==f&&c.at("startMs").get<double>()<=recipe.end_time&&c.at("endMs").get<double>()>=recipe.time)ids.push_back(c.at("id"));
              caller_scope.push_back({{"finger",f},{"startMs",recipe.time},{"endMs",recipe.end_time},{"contacts",ids}});auto w=caller_scope.back();if(canonical_mirror)w["finger"]=f=="L.index"?"R.index":"L.index";local_scope.push_back(w);
            }
            shape.erase(std::remove_if(shape.begin(),shape.end(),[&](const auto &q){return in_region(local_scope,q.contact,q.time);}),shape.end());
            construction=json::array();tried.clear();rejected_local_windows.clear();recipe_memo.clear();
          }
          ++applied;witness["status"]="accepted";witness["changedContacts"]=moved;progress=true;
        }else witness["reason"]="complete-relative-final-plan-probes";
        audit.push_back(std::move(witness));if(progress){auto review=review_route_motion(best);yellow_complete=review.at("yellowLineClear");if(yellow_complete){completed=true;return finish("refined");}break;}
      }
      if(!progress){if(!eco_phase){eco_phase=true;continue;}if((eco_rounds<2||(eco_moves.empty()&&window_rounds<2))&&(attempted||eco_rounds+window_rounds>rounds_before))continue;break;}
      eco_phase=false;
    }
    return finish(applied?"partial-refinement":"no-clearing-local-candidate");
  }catch(const Exhausted &){return finish(applied?"refined-budget-exhausted":"budget-exhausted");}
  catch(const RepairDeadlineReached &){completed=false;return finish("watchdog-interrupted");}
}
}
