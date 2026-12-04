#include "arcaea/execution/motion_frame.hpp"
#include "arcaea/execution/repair_windows.hpp"
#include "arcaea/execution/robustness.hpp"
#include "arcaea/execution/event_identity.hpp"
#include "arcaea/execution/refine.hpp"
#include "arcaea/execution/local_roles.hpp"
#include "arcaea/execution/joint_planner.hpp"
#include "arcaea/execution/window_replan.hpp"
#include "arcaea/execution/planner.hpp"
#include "arcaea/execution/repair_budget.hpp"
#include "arcaea/execution/roles.hpp"
#include "arcaea/execution/schedule.hpp"
#include "arcaea/execution/motion.hpp"
#include "arcaea/execution/entries.hpp"
#include "arcaea/execution/control_roles.hpp"
#include "arcaea/execution/arc_clock_phases.hpp"
#include "arcaea/execution/invocations.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <deque>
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
json bare(const json &p){
  json out={{"format","execution-plan/2"},{"contacts",p.at("contacts")}};
  if(p.contains("techniqueInvocations"))out["techniqueInvocations"]=p.at("techniqueInvocations");
  else if(p.contains("supplement"))out["techniqueInvocations"]=supplement_invocations(p);
  return out;
}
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
    if(out.contains("techniqueInvocations"))for(auto &r:out["techniqueInvocations"])for(auto &binding:r["bindings"]){
      auto name=binding.at("finger").get<std::string>();name[0]=name[0]=='L'?'R':'L';binding["finger"]=name;
      if(binding.contains("source"))binding["source"]=om.at(binding.at("source").get<std::string>());
      if(binding.contains("sources"))for(auto &id:binding["sources"])id=om.at(id.get<std::string>());
    }
    return out;
  }
};
using Offset=std::array<double,3>;
json perturb(json p,Offset d,bool include_extras=false){for(auto &c:p["contacts"])if(base(c)||include_extras){
  c["startMs"]=c.at("startMs").get<double>()+d[2];c["endMs"]=c.at("endMs").get<double>()+d[2];
  for(auto &k:c["path"]){k["timeMs"]=k.at("timeMs").get<double>()+d[2];k["point"][0]=k.at("point")[0].get<double>()+d[0];k["point"][1]=k.at("point")[1].get<double>()+d[1];}
}
return p;}
struct Exhausted {};
struct Budget {
  int limit=0,replays=0,native_calls=0,cache_hits=0;
  double peak_replay_seconds=0,total_replay_seconds=0;
  using Key=std::pair<const Source*,std::string>;
  std::map<Key,json> baseline_reports{};std::deque<std::pair<Key,std::size_t>> baseline_order{};std::size_t baseline_bytes=0;
  json replay(const Source &s,const json &p,bool outer=false,bool reusable_baseline=false){
    if(replays>=limit)throw Exhausted{};repair_checkpoint();++replays;
    // Logical proof checks always consume the same deterministic budget.
    // Only an identical nominal-only BASELINE perturbation can reuse its full
    // native report; candidate admission and every final-plan gate still run.
    std::optional<Key> key;
    if(outer&&reusable_baseline){key=Key{&s,p.dump()};if(auto it=baseline_reports.find(*key);it!=baseline_reports.end()){++cache_hits;return it->second;}}
    ++native_calls;
    auto report=[&]{
      struct Timer{Budget &b;std::chrono::steady_clock::time_point start=std::chrono::steady_clock::now();~Timer(){double elapsed=std::chrono::duration<double>(std::chrono::steady_clock::now()-start).count();b.total_replay_seconds+=elapsed;b.peak_replay_seconds=std::max(b.peak_replay_seconds,elapsed);}} timer{*this};
      if(outer){OuterNominalReplay scope;return check(s,p);}return check(s,p);
    }();
    if(key){
      // Bound both retained report count and serialized payload. Large
      // reports are replayed normally rather than retained in the cache.
      constexpr std::size_t byte_limit=8*1024*1024;
      const auto bytes=2*key->second.size()+report.dump().size();
      if(bytes<=byte_limit){
        while(!baseline_order.empty()&&(baseline_order.size()>=12||baseline_bytes+bytes>byte_limit)){
          baseline_bytes-=baseline_order.front().second;baseline_reports.erase(baseline_order.front().first);baseline_order.pop_front();
        }
        baseline_bytes+=bytes;baseline_order.push_back({*key,bytes});baseline_reports.emplace(std::move(*key),report);
      }
    }
    return report;
  }
};
// Exact same-hand non-regression ruler, with the same pair/clock/integration
// order as execution_ergonomics. Probe admission needs these three scalars,
// not its unrelated whole-chart crossing and motion ledgers.
json gate_same_hand_geometry(const json &plan){
  if(plan.contains("report"))for(const auto &e:plan.at("report").at("issues"))if(e.at("rule")=="E002"||e.at("rule")=="E003"||e.at("rule")=="E005")return nullptr;
  std::vector<const json*> contacts;for(const auto &c:plan.at("contacts"))contacts.push_back(&c);
  std::stable_sort(contacts.begin(),contacts.end(),[](auto a,auto b){return a->at("startMs").template get<double>()<b->at("startMs").template get<double>();});
  std::vector<const json*> active;double coordination=0,exposure=0,peak=0;
  for(auto c:contacts){double start=c->at("startMs");active.erase(std::remove_if(active.begin(),active.end(),[&](auto a){return a->at("endMs").template get<double>()<=start;}),active.end());
    for(auto a:active){if(a->at("finger").template get<std::string>()[0]!=c->at("finger").template get<std::string>()[0])continue;
      double end=std::min(a->at("endMs").template get<double>(),c->at("endMs").template get<double>());if(end<=start)continue;
      coordination+=(end-start)/1000.;std::vector<double> knots{start,end};
      for(auto contact:{a,c})for(const auto &k:contact->at("path")){double t=k.at("timeMs");if(t>start&&t<end)knots.push_back(t);}
      std::sort(knots.begin(),knots.end());knots.erase(std::unique(knots.begin(),knots.end()),knots.end());
      Point previous{};double previous_time=start;
      for(std::size_t i=0;i<knots.size();++i){double t=knots[i];auto x=at(*a,t),y=at(*c,t);Point d{x[0]-y[0],x[1]-y[1]};double square=d[0]*d[0]+d[1]*d[1];peak=std::max(peak,std::sqrt(square));
        if(i)exposure+=(t-previous_time)/3000.*(previous[0]*previous[0]+previous[1]*previous[1]+previous[0]*d[0]+previous[1]*d[1]+square);
        previous=d;previous_time=t;
      }
    }active.push_back(c);
  }
  return {{"sameHandPairSeconds",coordination},{"squaredSpanCoordinateSeconds",exposure},{"peakSpanCoordinates",peak}};
}
struct Reference {
  json report,policy,geometry,extras=json::object(),contacts;
  FrozenExtraBoundary extra_boundary;
  std::set<std::string> extra_ids,hit_ids,risk_ids;
  EventRows rule_events,ambiguities,input_duties,eco_input_duties;
};
Reference reference(const Source &s,const json &p,json report,const Necessity &necessity){
  Reference out;out.contacts=p.at("contacts");out.report=std::move(report);auto checked=p;checked["report"]=out.report;
  // Every candidate/probe compares with the same immutable reference ledger.
  // Build its identities once instead of re-sorting and serializing it at
  // every nominal/probe admission, including strict ECO input identities.
  out.hit_ids=hits(out.report);out.risk_ids=risks(out.report);
  out.rule_events=stable_rule_events(out.report);out.ambiguities=stable_event_rows(out.report.at("timelineAudit").at("ambiguities"));
  auto inputs=out.report.at("timelineAudit").at("physicalInputConsumptions");out.input_duties=stable_event_rows(inputs);
  for(auto &row:inputs){row.erase("contact");row.erase("finger");}out.eco_input_duties=stable_event_rows(inputs);
  out.policy=finger_policy(s,checked,necessity);
  for(const auto &c:p.at("contacts"))if(!base(c)){out.extra_ids.insert(c.at("id"));out.extras[c.at("id").get<std::string>()]=c;}
  if(!out.extra_ids.empty()){
    out.geometry=gate_same_hand_geometry(checked);
    // Reuse the established frozen-extra identity when a base-only probe
    // changes derived occupancy counts. The fresh policy still checks quota.
    auto &b=out.extra_boundary;b.hasExtras=true;b.supported=out.policy.at("fingerScopeSupported");
    b.necessity=necessity;b.ids=out.extra_ids;b.contacts=out.extras;b.policy=out.policy;b.geometry=out.geometry;
    b.consumption=selected_rows(out.report.at("judgmentHits"),b.ids);
    b.physicalConsumption=selected_rows(out.report.at("timelineAudit").at("physicalInputConsumptions"),b.ids);
    b.dye=selected_rows(out.report.at("timelineAudit").at("dye"),b.ids);
  }
  return out;
}
bool admission(const Source &s,const json &p,const json &r,const Reference &old,const Necessity &necessity,json *reason=nullptr,bool strict_eco=false){
  auto fail=[&](const char *why){if(reason)*reason=why;return false;};
  json checked,policy;
  auto checked_plan=[&]()->const json&{if(checked.is_null()){checked=p;checked["report"]=r;}return checked;};
  auto checked_policy=[&]()->const json&{if(policy.is_null())policy=finger_policy(s,checked_plan(),necessity);return policy;};
  if(strict_eco&&(r.at("status")!="valid"||!r.at("timelineAudit").at("ambiguities").empty()))return fail("eco-not-red-clean");
  if(strict_eco&&!checked_policy().value("accepted",false))return fail("eco-finger-policy");
  if(!includes(hits(r),old.hit_ids))return fail("lost-existing-judgment");
  if(!includes(old.risk_ids,risks(r)))return fail("new-precision-risk");
  if(r.at("sourceIssues")!=old.report.at("sourceIssues"))return fail("changed-source-issues");
  if(!includes(old.rule_events,stable_rule_events(r)))return fail("new-rule-issue");
  if(!includes(old.ambiguities,stable_event_rows(r.at("timelineAudit").at("ambiguities"))))return fail("new-dye-ambiguity");
  auto input_duties=[&](const json &report){auto rows=report.at("timelineAudit").at("physicalInputConsumptions");if(strict_eco)for(auto &row:rows){row.erase("contact");row.erase("finger");}return stable_event_rows(rows);};
  if(input_duties(r)!=(strict_eco?old.eco_input_duties:old.input_duties))return fail("changed-physical-inputs");
  if(r.at("physicalContactPeak").get<int>()>old.report.at("physicalContactPeak").get<int>())return fail("increased-contact-peak");
  // Fixed topology/fingers make ordinary two-index scope invariant. Rebuild
  // Source certificates only when actual auxiliary contacts require them.
  if(old.extra_ids.empty()){
    if(old.policy.at("accepted").get<bool>()&&r.at("status")!="valid")return fail("finger-policy-regression");
  }else{
    checked_policy();
    if((old.policy.at("accepted").get<bool>()&&!policy.at("accepted").get<bool>())||
       (old.policy.at("fingerScopeSupported").get<bool>()&&!policy.at("fingerScopeSupported").get<bool>()))return fail("finger-policy-regression");
  }
  bool local_roles=false;
  if(strict_eco){
    local_roles=old.contacts!=p.at("contacts")&&local_roles_scoped(s,old.contacts,p.at("contacts"),necessity)&&
      checked_policy().value("fingerScopeSupported",false)&&same_hand_geometry_compliant(p)&&same_hand_techniques_compliant(s,p);
  }
  if(!old.extra_ids.empty()&&!local_roles){
    json extras=json::object();for(const auto &c:p.at("contacts"))if(!base(c))extras[c.at("id").get<std::string>()]=c;
    if(extras!=old.extras)return fail("changed-extra-contact-or-policy");
    if(rows(policy.at("extraEpisodes"))!=rows(old.policy.at("extraEpisodes"))&&
       !preserves_extra_boundary(s,old.extra_boundary,checked_plan(),r,false))return fail("changed-extra-contact-or-policy");
    for(const char *key:{"judgmentHits","dye","physicalInputConsumptions"}){
      const auto &a=std::string(key)=="judgmentHits"?r.at(key):r.at("timelineAudit").at(key);
      const auto &b=std::string(key)=="judgmentHits"?old.report.at(key):old.report.at("timelineAudit").at(key);
      if(rows(selected_rows(a,old.extra_ids))!=rows(selected_rows(b,old.extra_ids)))return fail("changed-extra-contribution");
    }
    auto g=gate_same_hand_geometry(checked_plan());if(g.is_null()!=old.geometry.is_null())return fail("changed-extra-geometry-scope");
    if(!g.is_null())for(auto it=g.begin();it!=g.end();++it)if(it.value().get<double>()>old.geometry.at(it.key()).get<double>()+eps)return fail("increased-extra-span-or-coordination");
  }
  // A certified duty exchange may introduce a same-hand pair where one
  // index previously made the entire excursion. Its real span limits remain
  // enforced above; frozen geometry and pair-time outside Source support are
  // preserved by local_roles_scoped and the full exterior route audit.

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
  }
  return true;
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
  std::sort(cs.begin(),cs.end(),[](const json *a,const json *b){return a->at("startMs").get<double>()<b->at("startMs").get<double>();});json path=json::array();
  for(auto c:cs)for(const auto &k:c->at("path")){if(!path.empty()&&path.back().at("timeMs")==k.at("timeMs")){if(distance(path.back().at("point"),k.at("point"))>eps)return nullptr;continue;}path.push_back(k);}
  return {{"path",path}};
}
json clipped_route(const json &route,const std::string &finger,double a,double b){json path={{{"timeMs",a},{"point",at(route,a)}}};const auto &raw=route.at("path");auto begin=std::upper_bound(raw.begin(),raw.end(),a,[](double t,const json &k){return t<k.at("timeMs").get<double>();});for(auto it=begin;it!=raw.end()&&it->at("timeMs").get<double>()<b;++it)path.push_back(*it);path.push_back({{"timeMs",b},{"point",at(route,b)}});return {{"contacts",{{{"id","physical-window"},{"finger",finger},{"startMs",a},{"endMs",b},{"path",path}}}}};}
bool local_physics_contract(const json &old,const json &next,const Recipe &recipe,const json &scope,json &evidence){
  const auto &target=scope.at(recipe.first-1);std::string finger=target.at("finger");if(old.is_null()||next.is_null())return false;
  double a=std::max(target.at("startMs").get<double>(),std::min(old.at("path").front().at("timeMs").get<double>(),next.at("path").front().at("timeMs").get<double>())),b=std::min(target.at("endMs").get<double>(),std::max(old.at("path").back().at("timeMs").get<double>(),next.at("path").back().at("timeMs").get<double>()));if(b<=a)return false;
  auto local=review_route_motion(clipped_route(next,finger,a,b));double before=measure_route_motion(clipped_route(old,finger,a,b)).at("motionDemand"),after=local.at("route").at("motionDemand");bool clear=local.at("yellowLineClear");
  evidence={{"targetYellowClear",clear},{"localMotionBefore",before},{"localMotionAfter",after}};return clear&&after<before-eps;
}
struct WindowNode {double time=0;Point low{-1e30,-1e30},high{1e30,1e30},point{};bool constrained=false,fixed=false;};
void intersect(WindowNode &n,Point low,Point high){for(int d=0;d<2;++d){n.low[d]=std::max(n.low[d],low[d]);n.high[d]=std::min(n.high[d],high[d]);}n.constrained=true;}
// Retain an actually occupied exterior half-plane of an opposing Arc box.
// Its nominal center does not identify the safe side at an acquisition edge.
void preserve_exclusive_side(WindowNode &n,Point original,Point target){
  const double rx=1.9/8.5,ry=2.5/8.5;
  Point low{target[0]-rx,target[1]-ry},high{target[0]+rx,target[1]+ry};
  if(target[1]<=5.5/8.5&&target[1]+ry>=5.5/8.5)high[1]=1e30;
  int axis=-1;bool below=false;double clearance=0;
  for(int d=0;d<2;++d){
    double gap=low[d]-original[d];if(gap>clearance){axis=d;below=true;clearance=gap;}
    gap=original[d]-high[d];if(gap>clearance){axis=d;below=false;clearance=gap;}
  }
  if(axis>=0&&clearance>eps){const double guard=std::min(1e-5,clearance/2);
    if(below)n.high[axis]=std::min(n.high[axis],low[axis]-guard);
    else n.low[axis]=std::max(n.low[axis],high[axis]+guard);
    n.constrained=true;
  }
}
bool source_box(const Source &s,const judgment::Object &o,double t,double phase,WindowNode &node,bool stationary_box=true){
  const double rx=1.9/8.5,ry=2.5/8.5,sky=5.5/8.5;
  static const double fraction=judgment::definition("techniques").at("margin").at("spatialRadiusFraction");
  static const double input_inset=judgment::definition("execution").at("search").at("discretePlacement").at("interiorMarginMultiplier");
  if(o.kind=="tap"||o.kind=="hold"){intersect(node,{o.point[0]-.25+input_inset*rx*fraction,-1e30},{o.point[0]+.25-input_inset*rx*fraction,(1+4.5*.4)/8.5-input_inset*ry*fraction});return true;}
  if(o.kind=="sky"){intersect(node,{o.point[0]-rx*o.width+rx*fraction,o.point[1]-ry+ry*fraction},{o.point[0]+rx*o.width-rx*fraction,o.point[1]<=sky&&o.point[1]+ry>=sky?1e30:o.point[1]+ry-ry*fraction});return true;}
  if(o.kind!="arc")return false;
  for(double dt:stationary_box?std::vector<double>{-phase,0.,phase}:std::vector<double>{0.})if(s.present(o,t+dt)){
    auto q=s.target(o,t+dt);intersect(node,{q[0]-rx+rx*fraction,q[1]-ry+ry*fraction},{q[0]+rx-rx*fraction,q[1]<=sky&&q[1]+ry>=sky?1e30:q[1]+ry-ry*fraction});
  }
  return true;
}
// Immutable replay credits are shared by all local fits in one construction.
// Keep report order (including equal-clock ties) and the original JSON values.
struct WindowCredits {
  std::map<std::string,double> first,last;
  std::map<std::string,std::pair<const json*,const json*>> contacts;
  std::vector<std::pair<double,std::size_t>> timeline;
  explicit WindowCredits(const json &report){
    for(const auto &h:report.at("judgmentHits")){
      timeline.emplace_back(h.at("timeMs").get<double>(),timeline.size());
      const std::string source=h.at("source"),contact=h.at("contact");const double t=h.at("timeMs");
      auto [f,fresh]=first.try_emplace(source,1e30);f->second=std::min(f->second,t);
      auto [l,inserted]=last.try_emplace(source,t);if(!inserted)l->second=std::max(l->second,t);
      auto [c,new_contact]=contacts.try_emplace(contact,std::make_pair(&h,&h));
      if(!new_contact){if(h.at("timeMs")<c->second.first->at("timeMs"))c->second.first=&h;if(h.at("timeMs")>c->second.second->at("timeMs"))c->second.second=&h;}
    }
    std::sort(timeline.begin(),timeline.end());
  }
};
std::optional<Recipe> window_recipe(const Source &s,const json &p,const json &report,const json &region,std::size_t region_index,const std::string &family,int clock_variant,double phase,double speed_limit,const json &route,const std::map<std::string,const judgment::Object*> &objects,const std::map<std::string,const judgment::Tick*> &ticks,json &detail,std::map<std::string,json> *seen=nullptr,std::string *system_key=nullptr,bool tightened=false,const WindowCredits *shared_credits=nullptr){
  const bool safe=family.find("safe-box")!=std::string::npos;
  const bool all_present=family.find("all-present")!=std::string::npos;
  const bool exclusive=family.find("original-exclusive")!=std::string::npos;
  const bool interleaved=family.find("interleaved-clock-relaxation")!=std::string::npos;
  const bool independent_arc=family.find("independent-arc-clock-relaxation")!=std::string::npos;
  const bool keep_entries=exclusive||family.find("original-entry")!=std::string::npos;
  const bool seed_only=family.find("seed-contacts")!=std::string::npos;
  const bool transit=family.find("transit")!=std::string::npos;
  const bool y_escape=family.find("y-escape")!=std::string::npos;
  const bool relaxed=independent_arc||interleaved||family.find("zigzag-clock-relaxation")!=std::string::npos||family.find("source-clock-relaxation")!=std::string::npos||family.find("eco-clock-relax")!=std::string::npos;
  const bool release=relaxed&&family.find("-release")!=std::string::npos;
  const bool ta_clock=family.find("ta-clock")!=std::string::npos;
  const judgment::Object *release_source=nullptr;
  std::vector<std::size_t> local_arcs;
  std::optional<WindowCredits> owned_credits;
  if(!shared_credits){owned_credits.emplace(report);shared_credits=&*owned_credits;}
  const auto &first_hits=shared_credits->first;
  const auto &last_scored=shared_credits->last;
  auto competing=[&](const Source &src,const judgment::Object &o,double actual,double knot){
    if(!src.present(o,actual))return false;
    if(all_present)return true;
    if(!src.color_released(o,actual))return true;
    // Released geometry cannot reacquire dye. A real simultaneous press may
    // cross the gray intersection; the continuing controller stays outside
    // the other hand's still-unscored corridor. Keep complete replay as the
    // authority for which contact actually earns each judgment.
    for(const auto &c:p.at("contacts"))if(c.at("finger")==region.at("finger")&&!c.at("pressSource").is_null()&&knot>=c.at("startMs").get<double>()&&knot<=c.at("startMs").get<double>()+phase+8)return false;
    auto it=last_scored.find(o.id);return it==last_scored.end()||actual<=it->second+phase;
  };
  // This wrapper is used only by fallback families. The nominal box and
  // primary family ordering intentionally remain unchanged.
  auto box=[&](const Source &src,const judgment::Object &o,double t,double ph,WindowNode &n,bool stationary=true){
    if(n.fixed)return true;
    if(!safe&&!(relaxed&&o.kind=="arc"))return source_box(src,o,t,ph,n,stationary);
    WindowNode bound;source_box(src,o,t,ph,bound,stationary);
    const double dx=ta_clock&&!tightened?1e-6:1.9/8.5*.1+1e-5,dy=ta_clock&&!tightened?1e-6:2.5/8.5*.1+1e-5;
    for(int d=0;d<2;++d){double inset=d?dy:dx;
      if(bound.high[d]-bound.low[d]<=2*inset)inset=std::max(0.,(bound.high[d]-bound.low[d])/4);
      bound.low[d]+=inset;bound.high[d]-=inset;
    }
    if(o.kind=="arc"&&!exclusive){
      // The proposal Source already uses the canonical mirrored frame.
      // Choose the side occupied by the original physical knot, never a hand.
      for(auto oi:local_arcs){const auto &other=src.objects[oi];if(other.auxiliary||other.arc.color==o.arc.color)continue;
        double first_hit=1e30;if(ta_clock)if(auto it=first_hits.find(other.id);it!=first_hits.end())first_hit=it->second;
        const std::vector<double> box_offsets=(!tightened&&relaxed&&other.end-other.time<2*ph)?std::vector<double>{0.}:std::vector<double>{-ph,0.,ph};
        for(double dt:box_offsets)if(!src.color_released(other,t+dt)&&(tightened?competing(src,other,t+dt,t):(src.present(other,t+dt)&&(!ta_clock||t+dt<=first_hit)))){
          auto q=src.target(other,t+dt);double l=q[0]-1.9/8.5-dx,h=q[0]+1.9/8.5+dx;
          if(bound.low[0]<=std::min(bound.high[0],l)&&(src.target(o,t)[0]<q[0]||std::max(bound.low[0],h)>bound.high[0]))bound.high[0]=std::min(bound.high[0],l);
          else if(std::max(bound.low[0],h)<=bound.high[0])bound.low[0]=std::max(bound.low[0],h);
        }
      }
    }
    bool valid=true;for(int d=0;d<2;++d)valid&=std::max(n.low[d],bound.low[d])<=std::min(n.high[d],bound.high[d]);
    if(tightened||valid)intersect(n,bound.low,bound.high);else source_box(src,o,t,ph,n,stationary);
    return true;
  };
  detail["status"]="constructing";
  struct Timer{json &d;std::chrono::steady_clock::time_point start=std::chrono::steady_clock::now();~Timer(){d["seconds"]=std::chrono::duration<double>(std::chrono::steady_clock::now()-start).count();}} timer{detail};
  auto reject=[&](const char *reason)->std::optional<Recipe>{detail["status"]="rejected";detail["reason"]=reason;return {};};
  std::string finger=region.at("finger");if(route.is_null()||route.at("path").empty())return reject("no-finger-route");
  double a=std::max(region.at("startMs").get<double>(),route.at("path").front().at("timeMs").get<double>()),b=std::min(region.at("endMs").get<double>(),route.at("path").back().at("timeMs").get<double>());if(b<=a)return reject("no-physical-span");
  if(release){
    for(const auto &c:p.at("contacts"))if(c.at("finger")==finger&&c.at("endMs").get<double>()>=a&&c.at("endMs").get<double>()<=b){
      bool member=false;for(const auto &id:region.at("contacts"))member|=id==c.at("id");if(!member)continue;
      for(const auto &id:c.at("sources"))if(objects.count(id)){const auto &o=*objects.at(id);
        if(o.kind!="arc"||o.end-o.time>=2*phase||o.end-o.time<=0||!arc_hand_candidate_allowed(s,o,finger,(o.time+o.end)/2)||std::abs(o.end-c.at("endMs").get<double>())>eps)continue;
        const double middle=(o.time+o.end)/2;bool legal=false;for(auto ti:o.ticks)for(auto w:s.windows(s.ticks[ti]))legal|=middle>=w[0]&&middle<=w[1];
        if(legal&&middle>a&&o.end+phase<=region.at("endMs").get<double>()+eps){b=o.end+phase;release_source=&o;break;}
      }
      if(release_source)break;
    }
    if(!release_source)return reject("no-short-terminal-source-window");
  }
  // Numerical event coincidences only shrink the editable interval inward.
  const auto &raw=route.at("path");auto ai=std::lower_bound(raw.begin(),raw.end(),a,[](const json &k,double t){return k.at("timeMs").get<double>()<t;});
  if(ai!=raw.end()&&ai->at("timeMs").get<double>()-a<=eps)a=ai->at("timeMs");
  auto bi=std::upper_bound(raw.begin(),raw.end(),b,[](double t,const json &k){return t<k.at("timeMs").get<double>();});
  if(bi!=raw.begin()){--bi;if(b-bi->at("timeMs").get<double>()<=eps)b=bi->at("timeMs");}
  if(b<=a)return reject("no-physical-span");detail["startMs"]=a;detail["endMs"]=b;detail["spanMs"]=b-a;
  // Only the separation loops use this index. Source presence is affine
  // between timing knots, so a primitive envelope safely excludes arcs that
  // cannot be present at any local node or coherent phase sample, including
  // reversed/zero scroll. Preserve Source order and round the envelope outward.
  std::map<int,std::pair<double,double>> primitive_ranges;
  const double range_begin=a-phase-5,range_end=b+phase+5;
  for(auto oi:s.arc_objects){const auto &o=s.objects[oi];
    auto it=primitive_ranges.find(o.group);
    if(it==primitive_ranges.end()){
      double low=s.primitive(o.group,range_begin),high=s.primitive(o.group,range_end);if(low>high)std::swap(low,high);
      auto timing=s.timings.find(o.group);if(timing==s.timings.end())timing=s.timings.find(0);
      if(timing!=s.timings.end())for(const auto &k:timing->second)if(k.time>range_begin&&k.time<range_end){double value=s.primitive(o.group,k.time);low=std::min(low,value);high=std::max(high,value);}
      it=primitive_ranges.emplace(o.group,std::make_pair(low,high)).first;
    }
    auto [low,high]=it->second;double guard=eps*std::max({1.,std::abs(low),std::abs(high),std::abs(o.scroll_min),std::abs(o.scroll_max)});
    if(!std::isfinite(low)||!std::isfinite(high)||(o.scroll_max+guard>=low&&o.scroll_min-guard<=high))local_arcs.push_back(oi);
  }
  std::map<double,WindowNode> nodes;
  auto node=[&](double t)->WindowNode&{auto [i,inserted]=nodes.try_emplace(t);if(inserted){i->second.time=t;i->second.point=at(route,t);}return i->second;};
  auto &left=node(a),&right=node(b);
  if(a>route.at("path").front().at("timeMs").get<double>()){left.low=left.high=left.point;left.fixed=true;}
  if(!release&&b<route.at("path").back().at("timeMs").get<double>()){right.low=right.high=right.point;right.fixed=true;}
  if(release_source){right.point=at(route,b);right.low=right.high=right.point;right.constrained=true;}
  std::map<std::string,const json*> contacts;std::vector<std::pair<double,double>> dwells;
  for(const auto &c:p.at("contacts"))if(c.at("finger")==finger&&c.at("startMs").get<double>()<=b&&c.at("endMs").get<double>()>=a){
    bool authorized=false;for(const auto &id:region.at("contacts"))if(id==c.at("id"))authorized=true;
    if(seed_only&&region.contains("seedWindowMs")&&(c.at("endMs").get<double>()<region.at("seedWindowMs")[0].get<double>()||c.at("startMs").get<double>()>region.at("seedWindowMs")[1].get<double>()))authorized=false;
    double start=c.at("startMs"),end=c.at("endMs");node(std::clamp(start,a,b));if(!(release_source&&std::abs(end-release_source->end)<=eps))node(std::clamp(end,a,b));
    if(!authorized){for(const auto &k:c.at("path")){double t=k.at("timeMs");if(t>=a&&t<=b){auto &n=node(t);n.low=n.high=n.point;n.fixed=true;}}continue;}
    contacts[c.at("id")]=&c;
    if(transit&&!relaxed){
      for(const auto &k:c.at("path")){double t=k.at("timeMs");if(t>a&&t<b)node(t);}
      for(auto oi:s.arc_objects){const auto &o=s.objects[oi];if(o.auxiliary||arc_hand_allowed(o,finger))continue;
        for(double edge:{o.time,o.end})for(double dt:{-phase-5,-phase,0.,phase,phase+5}){double t=edge+dt;if(t>a&&t<b&&t>=start&&t<=end&&!arc_hand_candidate_allowed(s,o,finger,t))node(t);}
      }
    }else if(transit&&relaxed){
      if(exclusive)for(const auto &k:c.at("path")){double t=k.at("timeMs");if(t>a&&t<b)node(t);}
      for(auto oi:s.arc_objects){const auto &o=s.objects[oi];if(o.auxiliary||arc_hand_allowed(o,finger))continue;
        for(double edge:{o.time,o.end})for(double dt:(tightened||exclusive)?std::vector<double>{-phase-4,-phase,0.,phase,phase+4}:std::vector<double>{0.}){
          double t=edge+dt;if(t>a&&t<b&&t>=start&&t<=end&&!(release_source&&std::abs(t-release_source->end)<=eps)&&!arc_hand_candidate_allowed(s,o,finger,t))node(t);
        }
      }
    }
    if(keep_entries&&start>=a&&start<=b){
      // Keep an already admitted physical entry out of the edited probe
      // support. Smoothing a later transfer need not retime a healthy down.
      const double stop=std::min({start+8,end,b});
      node(stop);for(const auto &k:c.at("path")){double t=k.at("timeMs");if(t>start&&t<stop)node(t);}
      for(auto &[t,n]:nodes)if(t>=start&&t<=stop){n.low=n.high=at(c,t);n.point=n.low;n.fixed=true;}
    }
    if(!c.at("pressSource").is_null()){
      double stop=std::min(start+8,end);if(stop>=a&&start<=b){dwells.push_back({std::max(a,start),std::min(b,stop)});node(std::clamp(stop,a,b));}
      if(start>=a&&start<=b)box(s,*objects.at(c.at("pressSource")),start,phase,node(start));
    }
  }
  // A virtual point inside unobserved air cannot be stored in the plan.
  // If a transfer crosses the authorization boundary, freeze its real
  // contact endpoints so serialization cannot change motion outside scope.
  std::vector<const json*> ordered;for(const auto &c:p.at("contacts"))if(c.at("finger")==finger)ordered.push_back(&c);
  std::sort(ordered.begin(),ordered.end(),[](auto x,auto y){return x->at("startMs")<y->at("startMs");});
  for(std::size_t i=1;i<ordered.size();++i){double lo=ordered[i-1]->at("endMs"),hi=ordered[i]->at("startMs");if(hi<=lo||hi<a||lo>b||(lo>=a&&hi<=b))continue;
    for(double t:{lo,hi})if((tightened||!safe||transit||ta_clock)&&t>=a&&t<=b&&!(release_source&&std::abs(t-release_source->end)<=eps)){auto &n=node(t);n.low=n.high=n.point;n.fixed=true;}
  }
  struct Incursion {double lo,hi,y_min;};
  std::vector<Incursion> outer_inc,inner_inc;
  double home_x=.5;
  if(y_escape){
    const double rx=1.9/8.5,ry=2.5/8.5,frac=judgment::definition("techniques").at("margin").at("spatialRadiusFraction").get<double>();
    const double dx_probe=rx*frac;
    double cross_sum=0;int cross_count=0;
    for(auto oi:s.arc_objects){const auto &own=s.objects[oi];if(own.auxiliary||!arc_hand_allowed(own,finger)||own.end<a||own.time>b)continue;
      for(auto oj:s.arc_objects){const auto &other=s.objects[oj];if(other.auxiliary||arc_hand_allowed(other,finger)||other.end<=own.time||other.time>=own.end)continue;
        double mid=(std::max(own.time,other.time)+std::min(own.end,other.end))/2;
        if(mid>=a&&mid<=b&&!arc_hand_candidate_allowed(s,other,finger,mid)){cross_sum+=(s.target(own,mid)[0]+s.target(other,mid)[0])/2;++cross_count;}
      }
    }
    if(!cross_count)return reject("no-opposite-crossing-arcs");
    const double x_cross=cross_sum/cross_count;
    const bool left_side=!finger.empty()&&finger[0]=='L';
    const double sep=clock_variant>0?1.+4.2*frac:1.+2.5*frac;
    home_x=left_side?x_cross-rx*sep:x_cross+rx*sep;
    auto collect_inc=[&](double thresh){
      std::vector<Incursion> raw_inc;
      for(auto oj:s.arc_objects){const auto &other=s.objects[oj];if(other.auxiliary||arc_hand_allowed(other,finger)||other.end<a||other.time>b)continue;
        double t0=1e100,t1=-1e100,ymin=1e100;const double span=std::max(0.,other.end-other.time);
        for(int k=0;k<=64;++k){double t=other.time+span*k/64.;if(arc_hand_candidate_allowed(s,other,finger,t))continue;auto q=s.target(other,t);
          if(std::abs(q[0]-home_x)<=thresh){t0=std::min(t0,t);t1=std::max(t1,t);ymin=std::min(ymin,q[1]);}
        }
        if(t0<=t1)raw_inc.push_back({t0,t1,ymin});
      }
      std::sort(raw_inc.begin(),raw_inc.end(),[](const Incursion &x,const Incursion &y){return x.lo<y.lo;});
      std::vector<Incursion> merged;
      for(const auto &in:raw_inc){
        if(!merged.empty()&&in.lo<=merged.back().hi+2.){merged.back().hi=std::max(merged.back().hi,in.hi);merged.back().y_min=std::min(merged.back().y_min,in.y_min);}
        else merged.push_back(in);
      }
      return merged;
    };
    outer_inc=collect_inc(rx+dx_probe);inner_inc=collect_inc(rx+1e-3);
    if(inner_inc.empty())return reject("no-opposite-incursion");
    (void)ry;
  }
  std::optional<double> route_mean;
  auto mean_x=[&]{if(!route_mean){double sum=0,count=0;for(const auto &k:route.at("path")){double t=k.at("timeMs");if(t>=a&&t<=b){sum+=k.at("point")[0].get<double>();++count;}}route_mean=count?sum/count:.5;}return *route_mean;};
  // Only credits inside this exact scoring interval can enter either loop.
  // Restore report order after the time lookup to retain all tie decisions.
  std::vector<std::size_t> local_credits;
  auto begin_credit=std::lower_bound(shared_credits->timeline.begin(),shared_credits->timeline.end(),a,[](const auto &h,double t){return h.first<t;});
  for(auto h=begin_credit;h!=shared_credits->timeline.end()&&h->first<=b;++h)local_credits.push_back(h->second);
  std::sort(local_credits.begin(),local_credits.end());
  std::vector<const json*> credited;
  for(auto i:local_credits){const auto &h=report.at("judgmentHits").at(i);if(contacts.count(h.at("contact")))credited.push_back(&h);}
  std::deque<json> routed_credits;
  // A rejected ECO replay may credit a colored arc to the other hand.
  // Route that obligation through its real same-color episode instead of
  // forcing the wrong acquisition back into the repair proposal.
  for(auto i:local_credits){const auto &h=report.at("judgmentHits").at(i);
    auto oi=objects.find(h.at("source"));if(oi==objects.end()||oi->second->kind!="arc"||!arc_hand_candidate_allowed(s,*oi->second,finger,h.at("timeMs")))continue;
    if(contacts.count(h.at("contact")))continue;
    for(const auto &[id,c]:contacts){double t=h.at("timeMs");if(t<c->at("startMs").get<double>()||t>c->at("endMs").get<double>()||t<a||t>b)continue;
      auto routed=h;routed["contact"]=id;routed_credits.push_back(std::move(routed));credited.push_back(&routed_credits.back());break;
    }
  }
  ArcClockPattern arc_clocks;
  if(independent_arc){std::vector<ArcClockDuty> duties;
    for(const auto *credit:credited){const auto &h=*credit;const auto &o=*objects.at(h.at("source"));if(o.kind!="arc"||!arc_hand_candidate_allowed(s,o,finger,h.at("timeMs")))continue;
      const auto &c=*contacts.at(h.at("contact"));ArcClockDuty duty;duty.judgment=h.at("judgment");duty.source=o.id;duty.preferred=h.at("timeMs");duty.preserveEntry=duty.preferred-c.at("startMs").get<double>()<=phase+8;
      for(auto w:s.windows(*ticks.at(duty.judgment))){double lo=std::max({a,c.at("startMs").get<double>(),w[0]}),hi=std::min({b,c.at("endMs").get<double>(),w[1]});if(!duty.preserveEntry&&hi-lo>=2*phase){lo+=phase;hi-=phase;}if(lo<=hi)duty.windows.push_back({lo,hi});}
      duties.push_back(std::move(duty));
    }
    auto patterns=independent_arc_clock_patterns(s,duties,phase);detail["independentArcPatterns"]=patterns.size();
    if(clock_variant<0||std::size_t(clock_variant)>=patterns.size())return reject("no-independent-arc-clock-pattern");
    arc_clocks=std::move(patterns[clock_variant]);detail["independentArcClocks"]=arc_clocks;
  }
  for(const auto *credit:credited){const auto &h=*credit;
    auto ci=contacts.find(h.at("contact"));if(ci==contacts.end())continue;double old=h.at("timeMs");if(old<a||old>b)continue;
    const auto &o=*objects.at(h.at("source"));if(o.kind!="arc"&&o.kind!="hold")continue;
    if(o.kind=="arc"&&!arc_hand_candidate_allowed(s,o,finger,old))continue;
    auto tick=ticks.find(h.at("judgment"));if(tick==ticks.end())continue;
    double chosen=old,best=1e100;bool found=false;
    for(auto w:s.windows(*tick->second)){
      double lo=std::max({a,ci->second->at("startMs").get<double>(),w[0]}),hi=std::min({b,ci->second->at("endMs").get<double>(),w[1]});if(hi<lo)continue;
      const double actual_lo=lo,actual_hi=hi;
      if(hi-lo>=2*phase){lo+=phase;hi-=phase;}
      double t=clock_variant<0?lo:clock_variant>0?hi:relaxed?(lo+hi)/2:std::clamp(old,lo,hi);double score=std::abs(t-old);
      if(independent_arc&&o.kind=="arc"){
        auto clock=arc_clocks.find(h.at("judgment").get<std::string>());if(clock==arc_clocks.end()||clock->second<actual_lo||clock->second>actual_hi)continue;
        t=clock->second;score=std::abs(t-old);
      }else if(interleaved){
        // Coincident Hold/Arc calendars need separate scoring phases. A
        // single early/middle/late choice can make disjoint vertical cores
        // adjacent even though both full Source windows have real slack.
        const bool early=clock_variant==0||clock_variant==2;
        t=o.kind=="hold"?(early?lo:hi):clock_variant>=2?(early?hi:lo):lo+(hi-lo)*(early?.2:.8);
        if(o.kind=="arc"&&old-ci->second->at("startMs").get<double>()<=phase+8)t=std::clamp(old,actual_lo,actual_hi);
        score=std::abs(t-old);
      }else if(y_escape&&o.kind=="arc"){
        const double rx=1.9/8.5,frac=judgment::definition("techniques").at("margin").at("spatialRadiusFraction").get<double>();
        const double ta_r=rx*(1.-frac)-2e-3;
        double best_key=-1e100;
        for(int sample=0;sample<=64;++sample){double probe=lo+(hi-lo)*sample/64.;
          double clear=1e100;for(const auto &in:inner_inc){if(probe>=in.lo&&probe<=in.hi)clear=std::min(clear,-std::min(probe-in.lo,in.hi-probe));else clear=std::min(clear,probe<in.lo?in.lo-probe:probe-in.hi);}
          bool isolated=(o.end-o.time>=2*phase)||(!s.present(o,probe-phase)&&!s.present(o,probe+phase));
          double dist=std::abs(s.target(o,probe)[0]-home_x);
          bool in_ta=dist<=ta_r;
          double key=(clear>=6.5?1000.:(clear>0.?500.+clear*60.:clear*100.))+(in_ta?300.:0.)+(isolated?200.:0.)+std::min(clear,12.)*6.-dist*40.;
          if(key>best_key+eps){best_key=key;t=probe;}
        }score=-best_key;
      }else if(relaxed&&o.kind=="arc"&&clock_variant==0){
        double mean=mean_x();
        if(!release&&ci->second->at("endMs").get<double>()-old<=2*phase)mean=at(*ci->second,ci->second->at("endMs"))[0];
        if(old-ci->second->at("startMs").get<double>()<=2*phase)mean=at(*ci->second,ci->second->at("startMs"))[0];
        double best_x=1e100;
        for(int sample=0;sample<=16;++sample){double probe=lo+(hi-lo)*sample/16.;double deviation=std::abs(s.target(o,probe)[0]-mean);
          if(ta_clock)for(double dt:{-phase,phase})if(s.present(o,probe+dt))deviation+=.05;
          if(deviation<best_x-eps){best_x=deviation;t=probe;}
        }score=best_x;
      }
      if(!arc_hand_candidate_allowed(s,o,finger,t))continue;
      if(score<best-eps){chosen=t;best=score;found=true;}
    }
    if(!found)return reject("no-source-window-inside-contact");
    bool moving=o.kind=="arc"&&(o.arc.x0!=o.arc.x1||o.arc.y0!=o.arc.y1)&&family!="stationary-placement";
    if(y_escape&&o.kind=="arc"){
      auto &n=node(chosen);source_box(s,o,chosen,0,n,false);
      const double ry=2.5/8.5,frac=judgment::definition("techniques").at("margin").at("spatialRadiusFraction").get<double>();
      n.low[1]=std::max(n.low[1],s.target(o,chosen)[1]-ry*(1.-frac)+1.5e-3);
      const bool left_side=!finger.empty()&&finger[0]=='L';
      const double hx_lo=left_side?home_x-.005:home_x,hx_hi=left_side?home_x:home_x+.005;
      if(n.low[0]<=hx_hi&&n.high[0]>=hx_lo){n.low[0]=std::max(n.low[0],hx_lo);n.high[0]=std::min(n.high[0],hx_hi);}
    }else box(s,o,chosen,phase,node(chosen),!moving||(exclusive&&ta_clock&&!independent_arc));
    if(safe&&!y_escape&&o.kind=="arc"&&(old-ci->second->at("startMs").get<double>()<=phase+5||ci->second->at("endMs").get<double>()-old<=phase+5)){
      auto &n=node(chosen);for(double dt:{-phase,phase}){
        const double probe=std::clamp(chosen+dt,o.time,o.end);
        WindowNode boundary;source_box(s,o,probe,0,boundary,false);
        Point low=n.low,high=n.high;bool valid=true;for(int d=0;d<2;++d){low[d]=std::max(low[d],boundary.low[d]);high[d]=std::min(high[d],boundary.high[d]);valid&=low[d]<=high[d];}
        if(valid)intersect(n,low,high);
      }
    }
    if(moving&&ta_clock)for(double t:{ci->second->at("startMs").get<double>(),ci->second->at("endMs").get<double>()})if(t>=a&&t<=b&&s.present(o,t)){
      bool scores=false;for(auto w:s.windows(*tick->second))scores|=t>=w[0]&&t<=w[1];
      if(scores)box(s,o,t,0,node(t),false);
    }
    if(moving&&(!relaxed||ta_clock))for(double t:{a,b})if(t>=ci->second->at("startMs").get<double>()&&t<=ci->second->at("endMs").get<double>()&&std::abs(t-chosen)<=phase+eps&&t>=o.time&&t<=o.end&&s.present(o,t))box(s,o,t,phase,node(t),false);
    if(moving&&(!relaxed||ta_clock))for(double dt:{-phase,phase}){
      double t=std::clamp(chosen+dt,std::max(a,ci->second->at("startMs").get<double>()),std::min(b,ci->second->at("endMs").get<double>()));
      if(t>a+eps&&t<b-eps&&s.present(o,t))box(s,o,t,phase,node(t),false);
    }
  }
  if(safe){
    for(const auto &[id,c]:contacts){
      const double start=c->at("startMs");
      if(start>=a&&start<=b&&c->at("pressSource").is_null()){
        auto &n=node(start);
        for(const auto &o:s.objects)if((o.kind=="tap"||o.kind=="sky")&&!o.auxiliary){
          bool active=false;for(auto ti:o.ticks)for(auto w:s.windows(s.ticks[ti]))active|=start>=w[0]-phase&&start<=w[1]+phase;
          if(!active)continue;
          const double radius=o.kind=="sky"?1.9/8.5*o.width:.25;
          const double inset=1.9/8.5*.1+1e-6;
          if(n.point[0]<o.point[0]&&n.low[0]<=o.point[0]-radius-inset)n.high[0]=std::min(n.high[0],o.point[0]-radius-inset);
          else if(n.point[0]>o.point[0]&&n.high[0]>=o.point[0]+radius+inset)n.low[0]=std::max(n.low[0],o.point[0]+radius+inset);
        }
      }
      if(!transit){
      const json *first=nullptr,*last=nullptr;
      if(auto hit=shared_credits->contacts.find(id);hit!=shared_credits->contacts.end()){first=hit->second.first;last=hit->second.second;}
      if(first&&first->at("timeMs").get<double>()-c->at("startMs").get<double>()>2*phase){
        auto q=at(*c,first->at("timeMs"));for(auto &[t,n]:nodes)if(!n.fixed&&t>=c->at("startMs").get<double>()&&t<first->at("timeMs").get<double>()){auto target=q;for(int d=0;d<2;++d)target[d]=std::clamp(target[d],n.low[d],n.high[d]);n.low=n.high=target;n.constrained=true;}
      }
      if(last&&c->at("endMs").get<double>()-last->at("timeMs").get<double>()>2*phase){
        auto q=at(*c,last->at("timeMs"));for(auto &[t,n]:nodes)if(!n.fixed&&t<=c->at("endMs").get<double>()&&t>last->at("timeMs").get<double>()){auto target=q;for(int d=0;d<2;++d)target[d]=std::clamp(target[d],n.low[d],n.high[d]);n.low=n.high=target;n.constrained=true;}
      }
      }
    }
    if(y_escape){
      const double ry=2.5/8.5,frac=judgment::definition("techniques").at("margin").at("spatialRadiusFraction").get<double>();
      const double dy_probe=ry*frac;
      const bool left_side=!finger.empty()&&finger[0]=='L';
      const double hx_lo=left_side?home_x-.005:home_x,hx_hi=left_side?home_x:home_x+.005;
      auto apply_escape=[&](const std::vector<Incursion> &incs,double y_margin){
        for(const auto &in:incs){
          if(in.hi<=a+12.||in.lo>=b-12.)continue;
          double t0=std::max(a+12.,in.lo),t1=std::min(b-12.,in.hi);
          if(t1<t0)continue;
          for(double t:{t0,t1}){
            auto &n=node(t);if(n.fixed||n.constrained)continue;
            n.high[1]=std::min(n.high[1],in.y_min-y_margin);
            n.low[0]=std::max(n.low[0],hx_lo);n.high[0]=std::min(n.high[0],hx_hi);
          }
        }
      };
      apply_escape(outer_inc,ry+1.5e-3);
      apply_escape(inner_inc,ry+dy_probe+4e-3);
      for(const auto &in:inner_inc){
        for(double t:{in.lo-5.9,in.hi+5.9}){
          if(t<=a+12.||t>=b-12.)continue;
          bool blocked=false;for(const auto &other_in:outer_inc)blocked|=t>=other_in.lo&&t<=other_in.hi;
          if(blocked)continue;
          auto &n=node(t);if(n.fixed)continue;
          n.low[1]=std::max(n.low[1],in.y_min-ry*(1.-frac)+1.5e-3);
          n.low[0]=std::max(n.low[0],hx_lo);n.high[0]=std::min(n.high[0],hx_hi);
        }
      }
    }else if(exclusive){
      for(auto &[t,n]:nodes)if(!n.fixed)for(const auto &[id,c]:contacts){
        if(t<c->at("startMs").get<double>()||t>c->at("endMs").get<double>())continue;
        for(auto oi:local_arcs){const auto &other=s.objects[oi];
          if(other.auxiliary||arc_hand_candidate_allowed(s,other,finger,t)||!s.present(other,t))continue;
          preserve_exclusive_side(n,at(route,t),s.target(other,t));
        }
      }
    }else for(auto &[t,n]:nodes)if(!n.fixed&&(tightened||!ta_clock||!n.constrained))for(const auto &[id,c]:contacts){
      if(t<c->at("startMs").get<double>()||t>c->at("endMs").get<double>())continue;
      double preferred=n.point[0],sum=0;int active=0;
      if(transit&&relaxed&&!n.constrained){preferred=finger.empty()||finger[0]=='L'?0.:1.;}
      else{
        for(auto oi:local_arcs){const auto &own=s.objects[oi];if(!own.auxiliary&&arc_hand_candidate_allowed(s,own,finger,t)&&s.present(own,t)){sum+=s.target(own,t)[0];++active;}}
        if(active)preferred=sum/active;
      }
      for(auto oi:local_arcs){const auto &other=s.objects[oi];if(other.auxiliary||arc_hand_allowed(other,finger))continue;
        const std::vector<double> offsets=(!tightened&&relaxed&&other.end-other.time<2*phase)?std::vector<double>{0.}:std::vector<double>{-phase-5,-phase,0.,phase,phase+5};
        for(double dt:offsets)if(!arc_hand_candidate_allowed(s,other,finger,t+dt)&&(tightened?competing(s,other,t+dt,t):s.present(other,t+dt))){
          auto q=s.target(other,t+dt);const double dx=1.9/8.5+(transit?.025:1.9/8.5*.1),dy=2.5/8.5+(transit?.025:2.5/8.5*.1);
          // Preserve the original separation axis in the canonical frame.
          if(n.point[1]<q[1]-2.5/8.5&&n.low[1]<=q[1]-dy)n.high[1]=std::min(n.high[1],q[1]-dy);
          else if(n.point[1]>q[1]+2.5/8.5&&n.high[1]>=q[1]+dy)n.low[1]=std::max(n.low[1],q[1]+dy);
          else if(n.low[0]<=q[0]-dx&&(preferred<q[0]||n.high[0]<q[0]+dx))n.high[0]=std::min(n.high[0],q[0]-dx);
          else if(n.high[0]>=q[0]+dx)n.low[0]=std::max(n.low[0],q[0]+dx);
        }
      }
    }
  }
  detail["constraintSeconds"]=std::chrono::duration<double>(std::chrono::steady_clock::now()-timer.start).count();
  json clocks=json::array();for(const auto &[t,n]:nodes)clocks.push_back(t);detail["nodeClocks"]=clocks;
  json constraints=json::array();for(const auto &[t,n]:nodes)constraints.push_back({t,n.low,n.high,n.fixed});
  const auto key=json({constraints,safe&&tightened}).dump();if(system_key)*system_key=key;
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
  const bool camera_motion=!motion_projection_description().at("keys").empty();
  double required_peak=0;std::size_t from=0,to=0;Point required_delta{};
  const auto bound_started=std::chrono::steady_clock::now();
  for(std::size_t i=0;i<groups.size();++i)for(std::size_t j=i+1;j<groups.size();++j){
    if(seed_only){bool fixed=true;for(auto g:{i,j})for(std::size_t k=groups[g].first;k<=groups[g].last;++k)fixed&=v[k].fixed;if(fixed)continue;}
    // Invalid intersections cannot serve as speed-bound premises. A bound
    // using two remaining valid groups is still independently necessary.
    if(groups[i].low[0]>groups[i].high[0]||groups[i].low[1]>groups[i].high[1]||groups[j].low[0]>groups[j].high[0]||groups[j].low[1]>groups[j].high[1])continue;
    const double ti=v[groups[i].last].time,tj=v[groups[j].first].time;
    auto ilow=screen_motion_point(groups[i].low,ti),ihigh=screen_motion_point(groups[i].high,ti);
    auto jlow=screen_motion_point(groups[j].low,tj),jhigh=screen_motion_point(groups[j].high,tj);
    Point delta{};for(int d=0;d<2;++d)delta[d]=std::max({0.,jlow[d]-ihigh[d],ilow[d]-jhigh[d]});
    // A world-stationary down dwell can move on screen while the camera
    // changes. Use full elapsed time for a conservative screen-space bound;
    // subtracting that dwell would make an invalid infeasibility premise.
    double available=camera_motion?tj-ti:static_cast<double>(movement_time[j]-movement_time[i]);if(available<=0)continue;
    double minimum_distance=compat::hypot(delta[0],delta[1]);
    // Round the pruning premise outward. This only leaves more candidates
    // for the unchanged exact motion review; it never relaxes acceptance.
    double bound=std::max(0.,minimum_distance-eps*std::max(1.,minimum_distance))*1000/(available+eps*std::max(1.,available));
    if(bound>required_peak){required_peak=bound;from=i;to=j;required_delta=delta;}
  }
  detail["speedBoundSeconds"]=std::chrono::duration<double>(std::chrono::steady_clock::now()-bound_started).count();
  detail["minimumRequiredPeakSpeed"]=required_peak;detail["peakSpeedLimit"]=speed_limit;
  if(required_peak>speed_limit+eps){
    detail["peakBoundWitness"]={{"fromMs",v[groups[from].last].time},{"toMs",v[groups[to].first].time},{"availableMovementMs",camera_motion?v[groups[to].first].time-v[groups[from].last].time:static_cast<double>(movement_time[to]-movement_time[from])},{"minimumDisplacement",required_delta},{"fromLow",groups[from].low},{"fromHigh",groups[from].high},{"toLow",groups[to].low},{"toHigh",groups[to].high}};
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
  if(safe&&tightened){
    bool fast=false;for(std::size_t i=1;i<groups.size();++i){
      fast|=screen_speed_excess(groups[i-1].q,v[groups[i-1].last].time,groups[i].q,v[groups[i].first].time,speed_limit)>eps;
    }
    if(fast){
      // Energy minimization alone can leave a short seam just above the
      // speed ruler. Project against the actual adjacent speed discs while
      // retaining every inset box and fixed boundary. Exact motion review
      // and the complete replay/probe gates still decide admission.
      detail["speedDiscProjection"]=true;
      for(int pass=0;pass<192;++pass){repair_checkpoint();for(int reverse:{0,1})for(std::size_t j=0;j<groups.size();++j){const auto i=reverse?groups.size()-1-j:j;auto &g=groups[i];
        for(int side:{-1,1}){if((side<0&&i==0)||(side>0&&i+1==groups.size()))continue;const auto k=side<0?i-1:i+1;const auto &neighbor=groups[k];
          const double dt=side<0?v[g.first].time-v[neighbor.last].time:v[neighbor.first].time-v[g.last].time;
          const double time=side<0?v[g.first].time:v[g.last].time;
          const double other_time=side<0?v[neighbor.last].time:v[neighbor.first].time;
          auto here=screen_motion_point(g.q,time),there=screen_motion_point(neighbor.q,other_time);
          const double radius=speed_limit*.995*dt/1000,length=distance(here,there);
          if(length>radius&&length>0){
            const auto origin=screen_motion_point({0,0},time),unit=screen_motion_point({1,1},time);
            for(int axis=0;axis<2;++axis)g.q[axis]=(there[axis]+(here[axis]-there[axis])*radius/length-origin[axis])/(unit[axis]-origin[axis]);
          }
          for(int axis=0;axis<2;++axis)g.q[axis]=std::clamp(g.q[axis],g.low[axis],g.high[axis]);
        }
      }}
    }
  }
  for(const auto &g:groups){bool fixed=false;for(std::size_t i=g.first;i<=g.last;++i)fixed|=v[i].fixed;for(std::size_t i=g.first;i<=g.last;++i){v[i].point=g.q;v[i].fixed=fixed;}}
  json fitted=json::array();for(const auto &n:v)fitted.push_back({{"timeMs",n.time},{"point",n.point}});json fitted_route={{"path",fitted}};
  auto local_plan=[&](const json &path){return json{{"contacts",{{{"id","local-window"},{"finger",finger},{"startMs",a},{"endMs",b},{"path",path}}}}};};
  auto candidate_review=review_route_motion(local_plan(fitted));
  if(seed_only){double lo=b,hi=a;for(const auto &[id,c]:contacts){lo=std::min(lo,c->at("startMs").get<double>());hi=std::max(hi,c->at("endMs").get<double>());}candidate_review=review_route_motion(clipped_route(fitted_route,finger,std::max(a,lo),std::min(b,hi)));}
  if(!candidate_review.at("yellowLineClear").get<bool>()){detail["peakSpeed"]=candidate_review.at("route").at("peakSpeed");return reject("continuous-window-yellow-remains");}
  json old_path=clipped_route(route,finger,a,b).at("contacts")[0].at("path");
  double gain=measure_route_motion(local_plan(old_path)).at("motionDemand").get<double>()-measure_route_motion(local_plan(fitted)).at("motionDemand").get<double>();if(gain<=eps&&family.find("eco-safety")==std::string::npos)return reject("no-local-motion-reduction");
  Recipe out;out.family=tightened?"tightened-"+family:family;out.first=region_index;out.time=a;out.end_time=b;out.targets={region_index};out.gain=gain;
  for(const auto &[id,ptr]:contacts){const auto &c=*ptr;double lo=std::max(a,c.at("startMs").get<double>()),hi=release_source&&std::abs(c.at("endMs").get<double>()-release_source->end)<=eps?b:std::min(b,c.at("endMs").get<double>());if(hi<=lo)continue;json path={{{"timeMs",lo},{"point",at(fitted_route,lo)}}};
    for(const auto &k:fitted)if(k.at("timeMs").get<double>()>lo&&k.at("timeMs").get<double>()<hi)path.push_back(k);
    path.push_back({{"timeMs",hi},{"point",at(fitted_route,hi)}});auto fixed_at=[&](double t){auto i=std::lower_bound(v.begin(),v.end(),t,[](const WindowNode &n,double x){return n.time<x;});return i!=v.end()&&i->time==t&&i->fixed;};out.edits.push_back({id,out.family,lo,hi,path,fixed_at(lo),fixed_at(hi)});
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
// Keep the same polyline and its endpoints. A speed cap gives each edge a
// minimum duration. After subtracting cumulative minimum durations, the
// remaining clock slack must be nondecreasing. Isotonic regression finds
// the feasible knot clocks nearest to the original clocks in squared error.
std::optional<Recipe> retime_peak_edges(const json &p,const ContactIndex &indices,
    const json &events,const json &region,std::size_t target,double phase,bool late_phase){
  if(!region.contains("seedWindowMs"))return {};
  const double seed_a=region.at("seedWindowMs")[0],seed_b=region.at("seedWindowMs")[1];
  std::string id;
  for(const auto &e:events){
    if(e.at("finger")!=region.at("finger")||e.at("kind")!="peak-speed"||
       e.at("startMs").get<double>()>=seed_b||e.at("endMs").get<double>()<=seed_a)continue;
    if(e.value("freeTransferLowerBound",false)||e.at("contacts").size()!=1)return {};
    const auto owner=e.at("contacts")[0].get<std::string>();
    if(!id.empty()&&owner!=id)return {};
    id=owner;
  }
  if(id.empty())return {};
  const auto &c=p.at("contacts").at(indices.at(id));
  const double down=c.at("startMs"),up=c.at("endMs");
  const double a=std::max({down+(c.at("pressSource").is_null()?0.:8.),region.at("startMs").get<double>(),seed_a-phase});
  const double b=std::min({up,region.at("endMs").get<double>(),seed_b+phase});
  if(b<=a)return {};
  std::vector<double> time{a};std::vector<Point> points{at(c,a)};
  for(const auto &k:c.at("path")){
    const double t=k.at("timeMs");
    if(t>a&&t<b){time.push_back(t);points.push_back(k.at("point"));}
  }
  time.push_back(b);points.push_back(at(c,b));
  const double speed=route_peak_speed_trigger()*(1.-1e-4);bool fast=false;
  std::vector<double> minimum{a};
  for(std::size_t i=1;i<time.size();++i){
    const double dt=time[i]-time[i-1],travel=distance(points[i-1],points[i])*1000./speed;
    fast|=travel>dt+eps;
    minimum.push_back(minimum.back()+std::max(travel,std::min(dt,1e-5)));
  }
  if(!fast||minimum.back()>b)return {};
  struct Block {std::size_t count;double slack;};
  std::vector<Block> blocks;
  for(std::size_t i=1;i+1<time.size();++i){
    blocks.push_back({1,time[i]-minimum[i]});
    while(blocks.size()>1){
      auto &right=blocks.back(),&left=blocks[blocks.size()-2];
      if(left.slack<=right.slack)break;
      left.slack=(left.slack*left.count+right.slack*right.count)/(left.count+right.count);
      left.count+=right.count;blocks.pop_back();
    }
  }
  json path={{{"timeMs",a},{"point",points.front()}}};std::size_t i=1;bool crosses_phase=false;
  for(const auto &block:blocks){
    const double slack=std::clamp(block.slack,0.,b-minimum.back());
    for(std::size_t j=0;j<block.count;++j,++i){
      const double t=minimum[i]+slack;
      crosses_phase|=std::abs(t-time[i])>phase;
      path.push_back({{"timeMs",t},{"point",points[i]}});
    }
  }
  // Search larger phase shifts after the incumbent independent Source-clock fits.
  if(crosses_phase!=late_phase)return {};
  path.push_back({{"timeMs",b},{"point",points.back()}});
  Recipe r;r.family="speed-limited-knot-clocks";r.first=target;r.targets={target};r.id=id;
  r.time=a;r.end_time=b;r.edits.push_back({id,r.family,a,b,std::move(path),true,true});
  return r;
}
struct CachedRecipe {std::optional<Recipe> recipe;json detail;std::string system_key;};
using RecipeMemo=std::map<json,CachedRecipe>;
std::vector<Recipe> recipes(const Source &s,const json &p,const json &report,double phase,const json &scope,json &construction,RecipeMemo &memo,const std::set<std::size_t> &composition_excluded_targets,bool fallback=false,bool tightened=false,bool exclusive_phase=false){
  const WindowCredits credits(report);
  std::vector<std::vector<Recipe>> alternatives;std::vector<Recipe> independent_choices,tail_releases,terminal_extensions,gap_reentries,sky_exchanges,slow_recoveries;auto review=review_route_motion(p);std::size_t index=0;
  std::map<std::string,json> routes;for(const std::string finger:{"L.index","R.index"})routes[finger]=finger_route(p,finger);
  std::map<std::string,const judgment::Object*> objects;for(const auto &o:s.objects)objects[o.id]=&o;
  std::map<std::string,const judgment::Tick*> ticks;for(const auto &t:s.ticks)ticks[t.id]=&t;
  std::map<std::string,std::pair<double,double>> source_clocks;
  std::map<std::string,std::pair<json,json>> contact_clocks;
  std::map<std::string,std::vector<const json*>> actual_by_contact;
  for(const auto &h:report.at("judgmentHits")){
    actual_by_contact[h.at("contact")].push_back(&h);
    const double t=h.at("timeMs");auto [it,fresh]=source_clocks.try_emplace(h.at("source"),std::make_pair(t,t));
    if(!fresh){it->second.first=std::min(it->second.first,t);it->second.second=std::max(it->second.second,t);}
    auto [ci,inserted]=contact_clocks.try_emplace(h.at("contact"),std::make_pair(h,h));
    if(!inserted){if(t<ci->second.first.at("timeMs").get<double>())ci->second.first=h;if(t>ci->second.second.at("timeMs").get<double>())ci->second.second=h;}
  }
  const auto indices=contact_index(p);
  std::vector<Recipe> clock_fits;
  for(const auto &region:scope){
    ++index;if(region.at("finger")!="L.index"&&region.at("finger")!="R.index")continue;double severity=0;
    for(const auto &e:review.at("yellowEvents"))if(e.at("finger")==region.at("finger")&&e.at("startMs").get<double>()<=region.at("endMs").get<double>()&&e.at("endMs").get<double>()>=region.at("startMs").get<double>())severity=std::max(severity,e.at("ratio").get<double>());
    if(!severity)continue;
    if((!fallback&&!tightened)||exclusive_phase){
      if(auto r=retime_peak_edges(p,indices,review.at("yellowEvents"),region,index,phase,exclusive_phase))
        clock_fits.push_back(std::move(*r));
    }
    // A discrete press followed by a single credited Hold tick has two independent
    // clocks. The press keeps its full dwell; the Hold can land later inside
    // its actual scoring window, with a complete coherent-clock shoulder.
    if(!fallback&&!tightened&&!exclusive_phase)for(const auto &event:review.at("yellowEvents")){
      if(event.at("finger")!=region.at("finger")||event.at("kind")!="peak-speed"||
         !event.value("freeTransferLowerBound",false)||event.at("contacts").size()!=2)continue;
      const double old_up=event.at("witnessStartMs"),old_down=event.at("witnessEndMs");
      if(old_up<region.at("startMs").get<double>()||old_down>region.at("endMs").get<double>()||old_down-old_up>phase)continue;
      const auto ci=contact_index(p);
      const auto &press=p.at("contacts").at(ci.at(event.at("contacts")[0]));
      const auto &hold=p.at("contacts").at(ci.at(event.at("contacts")[1]));
      const auto &press_hits=actual_by_contact[press.at("id")],&hold_hits=actual_by_contact[hold.at("id")];
      if(press.at("pressSource").is_null()||!hold.at("pressSource").is_null()||
         press_hits.size()!=1||hold_hits.size()!=1||press_hits.front()->at("source")!=press.at("pressSource")||
         press.at("endMs")!=old_up||hold.at("startMs")!=old_down)continue;
      const auto &button=*objects.at(press.at("pressSource")),&ground=*objects.at(hold_hits.front()->at("source"));
      if((button.kind!="sky"&&button.kind!="tap")||ground.kind!="hold")continue;
      const auto *tick=ticks.at(hold_hits.front()->at("judgment"));
      Point a=at(press,old_up),b=at(hold,old_down);
      bool stationary=true;for(const auto &[contact,point]:{std::make_pair(&press,a),std::make_pair(&hold,b)})
        for(const auto &k:contact->at("path"))stationary&=distance(point,k.at("point"))<eps;
      if(!stationary)continue;
      const double radius=judgment::definition("execution").at("motionReview").at("touchAreaStability").at("radiusFraction");
      const double ground_top=(1+4.5*.4)/8.5;
      const double guard=1e-4;
      for(bool inset:{false,true}){
        Point from=a,to=b;
        if(inset){
          const double hx=(button.kind=="sky"?1.9/8.5*button.width:.25)*(1-radius)-guard;
          const double hy=2.5/8.5*(1-radius)-guard,ground_x=.25*(1-radius)-guard,ceiling=ground_top-2.5/8.5*radius-guard;
          if(hx<=0||hy<=0||ground_x<=0)continue;
          const Point center=s.target(button,press.at("startMs")),target=s.target(ground,old_down);
          const Point middle{(center[0]+target[0])/2,(center[1]+target[1])/2};
          from={std::clamp(middle[0],center[0]-hx,center[0]+hx),button.kind=="sky"?std::clamp(middle[1],center[1]-hy,center[1]+hy):std::min(middle[1],ceiling)};
          to={std::clamp(middle[0],target[0]-ground_x,target[0]+ground_x),std::min(middle[1],ceiling)};
        }
        // Leave enough transfer time even with one changed boundary at either
        // coherent probe; retain a stable Hold dwell through the late probe.
        const double travel=distance(from,to)*1000/route_peak_speed_trigger();
        const double earliest=std::ceil(old_up+phase+std::max(8.,travel*(1+1e-4)));
        double down=INFINITY;
        for(const auto &window:s.windows(*tick)){
          const double t=std::max(earliest,window[0]+phase);
          if(t<=window[1]-phase)down=std::min(down,t);
        }
        const double up=std::max(hold.at("endMs").get<double>(),down+phase+8);
        if(!std::isfinite(down)||down<=old_down||up>region.at("endMs").get<double>())continue;
        bool free=true;for(const auto &c:p.at("contacts"))if(c.at("finger")==hold.at("finger")&&c.at("id")!=hold.at("id")&&
            c.at("startMs").get<double>()>=old_down&&c.at("startMs").get<double>()<up+8)free=false;
        if(!free)continue;
        auto candidate=bare(p);auto &moved=candidate["contacts"].at(ci.at(hold.at("id")));
        moved["startMs"]=down;moved["endMs"]=up;moved["path"]={{{"timeMs",down},{"point",to}},{{"timeMs",up},{"point",to}}};
        auto &press_path=candidate["contacts"].at(ci.at(press.at("id")))["path"];
        if(inset)for(auto &k:press_path)k["point"]=from;
        Recipe r;r.family="eco-task-replan";r.id=hold.at("id");r.first=index;r.targets={index};r.time=region.at("startMs");r.end_time=region.at("endMs");r.urgency=severity;r.eco=std::move(candidate);
        json changed={r.id};if(inset)changed.push_back(press.at("id"));
        for(const auto &id:changed)r.edits.push_back({id,"press-hold-return",r.time,r.end_time,json::array()});
        r.eco_window={{"startMs",r.time},{"endMs",r.end_time},{"finger",region.at("finger")},{"region",region},{"contacts",changed},{"holdReturnDownMs",down},{"insetPress",inset}};
        tail_releases.push_back(std::move(r));break;
      }
    }
    // A real unobserved tail can consume the following transfer's whole
    // clock shoulder. Try clipping the CURRENT credited path before a box
    // fit changes its scoring clocks or spends both reconstruction attempts.
    // Connected multi-transfer packets retain their existing joint portfolio.
    // This remains an ordinary ECO proposal under all cumulative budgets.
    if(region.at("contacts").size()==2)for(const auto &e:review.at("yellowEvents")){
      if(e.at("finger")!=region.at("finger")||!e.value("freeTransferLowerBound",false)||e.at("startMs").get<double>()<region.at("startMs").get<double>()||e.at("endMs").get<double>()>region.at("endMs").get<double>())continue;
      const json *tail=nullptr,*next=nullptr;
      for(const auto &c:p.at("contacts"))if(c.at("finger")==region.at("finger")){
        if(std::abs(c.at("endMs").get<double>()-e.at("witnessStartMs").get<double>())<=eps)tail=&c;
        if(std::abs(c.at("startMs").get<double>()-e.at("witnessEndMs").get<double>())<=eps)next=&c;
      }
      if(!tail||!next||!contact_clocks.count(tail->at("id")))continue;
      const auto &hit=contact_clocks.at(tail->at("id")).second;
      if(objects.at(hit.at("source"))->kind!="arc")continue;
      double edge=std::max(tail->at("startMs").get<double>()+8,hit.at("timeMs").get<double>()+phase+4);
      if(edge<region.at("startMs").get<double>()||edge>=tail->at("endMs").get<double>()-8||next->at("startMs").get<double>()-edge<=phase)continue;
      auto candidate=bare(p);auto &c=candidate["contacts"].at(contact_index(p).at(tail->at("id")));std::map<double,Point> knots;
      for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()<edge)knots[k.at("timeMs")]=k.at("point").get<Point>();
      const double last=hit.at("timeMs");const auto from=at(*tail,edge),to=at(*next,next->at("startMs"));
      const double length=distance(from,to),allowed=(next->at("startMs").get<double>()-edge)*route_peak_speed_trigger()*(1-1e-6)/1000;
      const double fraction=length>eps?std::max(0.,1-allowed/length):0.;knots[edge]=from;
      // The scoring pose stays exact. Spend only the genuinely unobserved
      // tail on a small egress when clipping alone leaves a fast transfer.
      if(fraction>0&&edge>last){splice_knot(knots,last,at(*tail,last));for(auto &[t,q]:knots)if(t>last){double weight=(t-last)/(edge-last);for(int axis=0;axis<2;++axis)q[axis]+=fraction*weight*(to[axis]-from[axis]);}}
      c["path"]=json::array();for(const auto &[t,q]:knots)c["path"].push_back({{"timeMs",t},{"point",q}});c["endMs"]=edge;
      bool recovered=false,following_tail=false;double scope_end=region.at("endMs");
      auto &follow=candidate["contacts"].at(contact_index(p).at(next->at("id")));auto &recovery=follow["path"];
      if(!next->at("pressSource").is_null())for(std::size_t j=1;j+1<recovery.size();++j){
        const auto &a=recovery[j-1],&b=recovery[j],&rest=recovery[j+1];double start=a.at("timeMs"),stop=b.at("timeMs");
        if(start<next->at("startMs").get<double>()+8-eps||start<region.at("startMs").get<double>()||stop<=start)continue;
        double required=start+distance(a.at("point").get<Point>(),b.at("point").get<Point>())*1000/route_peak_speed_trigger()*(1+1e-6);
        if(required<=stop+eps||required>rest.at("timeMs").get<double>()||required>scope_end||distance(b.at("point"),rest.at("point"))>eps)continue;
        bool observed=false;for(const auto &h:report.at("judgmentHits"))observed|=h.at("contact")==next->at("id")&&h.at("timeMs").get<double>()>start+eps&&h.at("timeMs").get<double>()<=required+eps;
        if(observed)continue;recovery[j]["timeMs"]=required;recovered=true;break;
      }
      if(recovered&&contact_clocks.count(next->at("id"))){const auto &h=contact_clocks.at(next->at("id")).second;double up=h.at("timeMs").get<double>()+phase+4,old_up=next->at("endMs");
        const auto &heuristic=judgment::definition("execution").at("search").at("trajectoryRelaxation").at("windowHeuristic");
        if(objects.at(h.at("source"))->kind=="arc"&&h.contains("nativeColorReleased")&&!h.at("nativeColorReleased").get<bool>()&&up<old_up-8&&old_up<=scope_end+heuristic.at("minimumSpanMs").get<double>()&&old_up-region.at("startMs").get<double>()<=heuristic.at("maximumSpanMs").get<double>()){
          const auto q=at(follow,up);json clipped=json::array();for(const auto &k:follow.at("path"))if(k.at("timeMs").get<double>()<up)clipped.push_back(k);clipped.push_back({{"timeMs",up},{"point",q}});follow["endMs"]=up;follow["path"]=std::move(clipped);scope_end=std::max(scope_end,old_up);following_tail=true;
        }
      }
      Recipe r;r.family="eco-task-replan";r.id=tail->at("id");r.first=index;r.targets={index};r.urgency=severity;
      r.time=region.at("startMs");r.end_time=scope_end;r.eco=std::move(candidate);
      r.edits.push_back({r.id,"credited-idle-tail-release",r.time,r.end_time,json::array()});
      if(recovered)r.edits.push_back({next->at("id"),"unobserved-down-recovery",r.time,r.end_time,json::array()});
      json changed={r.id};if(recovered)changed.push_back(next->at("id"));
      r.eco_window={{"startMs",r.time},{"endMs",r.end_time},{"finger",region.at("finger")},{"region",region},{"contacts",changed},{"creditedIdleTailRelease",true},{"idleTailEgress",fraction>0},{"postPressRecoveryRetimed",recovered},{"followingTailReleased",following_tail},{"postScoreTailHeadroom",true},{"transferPhaseHeadroom",next->at("startMs").get<double>()-tail->at("endMs").get<double>()<=phase+eps}};
      // Prefer keeping a gray owner until near its original up when that
      // already provides movement room. Retain early release as a fallback.
      const double late=tail->at("endMs").get<double>()-phase-4,gap=next->at("startMs").get<double>()-late;
      if(hit.value("nativeColorReleased",false)&&late>edge+8&&gap>phase&&distance(at(*tail,late),to)*1000/gap<route_peak_speed_trigger()){
        auto late_recipe=r;auto &late_tail=late_recipe.eco["contacts"].at(contact_index(p).at(tail->at("id")));late_tail=*tail;json path=json::array();for(const auto &k:tail->at("path"))if(k.at("timeMs").get<double>()<late)path.push_back(k);path.push_back({{"timeMs",late},{"point",at(*tail,late)}});late_tail["path"]=std::move(path);late_tail["endMs"]=late;late_recipe.last=1;late_recipe.eco_window["lateGrayOwnerRelease"]=true;late_recipe.eco_window["idleTailEgress"]=false;tail_releases.push_back(std::move(late_recipe));
      }
      tail_releases.push_back(std::move(r));
      break;
    }
    // Cache a box solve only when its real contacts, adjacent free-transfer
    // endpoints and credited scoring clocks are unchanged. Unrelated region
    // commits then need neither reconstruction nor a repeated 96-pass fit.
    json context=json::array(),witnesses=json::array();std::set<std::string> members;
    const json *before=nullptr,*after=nullptr;const double lo=region.at("startMs"),hi=region.at("endMs");
    auto local_context=[&](const json &c){
      // A distant edit on the same long controller cannot change this solve.
      // Retain its clocks/identity, the exact clipped physical path, and the
      // first/last credited idle anchors used by the box constructor.
      json path=json::array();double a=std::max(lo,c.at("startMs").get<double>()),b=std::min(hi,c.at("endMs").get<double>());
      if(b>=a){path.push_back({{"timeMs",a},{"point",at(c,a)}});for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()>a&&k.at("timeMs").get<double>()<b)path.push_back(k);if(b>a)path.push_back({{"timeMs",b},{"point",at(c,b)}});}
      json idle=json::array();if(auto it=contact_clocks.find(c.at("id"));it!=contact_clocks.end())for(const auto *h:{&it->second.first,&it->second.second})idle.push_back({*h,at(c,h->at("timeMs"))});
      return json{{"id",c.at("id")},{"finger",c.at("finger")},{"startMs",c.at("startMs")},{"endMs",c.at("endMs")},{"pressSource",c.at("pressSource")},{"sources",c.at("sources")},{"path",path},{"endpoints",{c.at("path").front(),c.at("path").back()}},{"idleAnchors",idle}};
    };
    for(const auto &c:p.at("contacts"))if(c.at("finger")==region.at("finger")){
      if(c.at("endMs").get<double>()<lo){if(!before||c.at("endMs")>before->at("endMs"))before=&c;}
      else if(c.at("startMs").get<double>()>hi){if(!after||c.at("startMs")<after->at("startMs"))after=&c;}
      else{context.push_back(local_context(c));members.insert(c.at("id"));}
    }
    if(before)context.push_back(local_context(*before));if(after)context.push_back(local_context(*after));
    // Only first/last credits near this window can change opposite-color
    // separation decisions. Preserve the outside classification explicitly.
    json clock_context=json::array();const double pad=4*phase+16;
    std::map<int,std::pair<double,double>> present_ranges;
    const double begin=lo-phase-5,end=hi+phase+5;
    for(auto oi:s.arc_objects){const auto &o=s.objects[oi];auto credit=source_clocks.find(o.id);if(credit==source_clocks.end())continue;
      auto found=present_ranges.find(o.group);
      if(found==present_ranges.end()){
        double low=s.primitive(o.group,begin),high=s.primitive(o.group,end);if(low>high)std::swap(low,high);
        auto timing=s.timings.find(o.group);if(timing==s.timings.end())timing=s.timings.find(0);
        if(timing!=s.timings.end())for(const auto &k:timing->second)if(k.time>begin&&k.time<end){double value=s.primitive(o.group,k.time);low=std::min(low,value);high=std::max(high,value);}
        found=present_ranges.emplace(o.group,std::make_pair(low,high)).first;
      }
      auto [low,high]=found->second;double guard=eps*std::max({1.,std::abs(low),std::abs(high),std::abs(o.scroll_min),std::abs(o.scroll_max)});
      if(!std::isfinite(low)||!std::isfinite(high)||(o.scroll_max+guard>=low&&o.scroll_min-guard<=high)){
        const auto &range=credit->second;clock_context.push_back({o.id,std::clamp(range.first,lo-pad,hi+pad),std::clamp(range.second,lo-pad,hi+pad)});
      }
    }
    for(const auto &h:report.at("judgmentHits"))if(members.count(h.at("contact"))&&h.at("timeMs").get<double>()>=lo&&h.at("timeMs").get<double>()<=hi)witnesses.push_back(h);
    const auto &route=routes.at(region.at("finger"));
    // Terminal singleton Arcs may first receive credit at a crossing while
    // their continuations diverge. Keep the two colors in the same replay
    // transaction and give each its own stationary approach to the tail.
    if(!fallback&&!tightened&&!exclusive_phase&&region.contains("seedWindowMs")&&
       region.at("seedWindowMs")[1]>=route.at("path").back().at("timeMs")){
      const auto last_knot=route.at("path").back().at("timeMs").get<double>();
      std::vector<const json*> terminal;
      for(const auto &c:p.at("contacts")){
        if(!base(c)||!c.at("pressSource").is_null()||c.at("sources").size()!=1||
           actual_by_contact[c.at("id")].size()!=1||std::abs(c.at("endMs").get<double>()-last_knot)>eps)continue;
        const auto &hit=*actual_by_contact.at(c.at("id")).front();const auto &o=*objects.at(hit.at("source"));
        const double down=c.at("startMs"),up=c.at("endMs");
        if(o.kind!="arc"||o.ticks.size()!=1||o.end<=o.time||o.id!=c.at("sources")[0]||
           std::abs(o.end-up)>eps||down<=o.time||std::abs(hit.at("timeMs").get<double>()-down)>eps||
           down<region.at("seedWindowMs")[0].get<double>()||up>region.at("seedWindowMs")[1].get<double>())continue;
        if(routes.at(c.at("finger")).at("path").back().at("timeMs")!=up)continue;
        terminal.push_back(&c);
      }
      if(terminal.size()==2&&terminal[0]->at("finger")!=terminal[1]->at("finger")){
        auto candidate=bare(p);json changed=json::array();
        for(auto c:terminal){
          const auto &o=*objects.at(c->at("sources")[0]);const double up=c->at("endMs");
          const double down=up-phase-4;bool room=false;
          for(auto w:s.windows(s.ticks[o.ticks.front()]))room|=down-phase>=w[0]&&up<=w[1]+eps;
          if(!room||down<=c->at("startMs").get<double>())continue;
          auto a=s.target(o,down),b=s.target(o,up);
          Point q{(a[0]+b[0])/2,(a[1]+b[1])/2};
          auto &tail=candidate["contacts"].at(indices.at(c->at("id")));
          tail["startMs"]=down;tail["path"]={{{"timeMs",down},{"point",q}},{{"timeMs",up},{"point",q}}};
          changed.push_back(c->at("id"));
        }
        if(changed.size()==2){
          Recipe r;r.family="eco-task-replan";r.id=changed[0];r.first=index;r.targets={index};r.time=lo;r.end_time=hi;r.urgency=severity;r.eco=std::move(candidate);
          for(const auto &id:changed)r.edits.push_back({id,"paired-singleton-tail-entry",lo,hi,json::array()});
          r.eco_window={{"startMs",lo},{"endMs",hi},{"finger",region.at("finger")},{"region",region},{"contacts",changed},{"pairedSingletonTailEntry",true}};
          terminal_extensions.push_back(std::move(r));
        }
      }
    }
    // A short Arc-only touch may already score at its real down, then race
    // toward its authored tail. Retain the scoring pose and complete path,
    // using the reconstructed real up shoulder to finish that recovery.
    if(!fallback&&!tightened&&!exclusive_phase)for(const auto &c:p.at("contacts")){
      if(!members.count(c.at("id"))||!c.at("pressSource").is_null()||actual_by_contact[c.at("id")].size()!=1)continue;
      const auto &hit=*actual_by_contact.at(c.at("id")).front();const auto &o=*objects.at(hit.at("source"));
      const double down=c.at("startMs"),up=c.at("endMs"),clock=hit.at("timeMs"),end=clock+phase+4;
      if(o.kind!="arc"||!arc_hand_allowed_at(o,c.at("finger"),hit.value("nativeColorReleased",false))||std::abs(clock-down)>eps||up-down>=phase||end<=up+eps||down<lo||end>hi)continue;
      bool hot=false,free=true;for(const auto &e:review.at("yellowEvents"))if(!e.value("freeTransferLowerBound",false)&&e.at("finger")==c.at("finger"))for(const auto &id:e.at("contacts"))hot|=id==c.at("id");
      for(const auto &n:p.at("contacts"))if(n.at("id")!=c.at("id")&&n.at("finger")==c.at("finger")&&n.at("startMs").get<double>()>=up-eps&&n.at("startMs").get<double>()<end+8)free=false;
      if(!hot||!free||up<=down)continue;auto candidate=bare(p);auto &extended=candidate["contacts"].at(contact_index(p).at(c.at("id")));
      extended["endMs"]=end;for(auto &k:extended["path"])k["timeMs"]=down+(k.at("timeMs").get<double>()-down)*(end-down)/(up-down);extended.erase("judgmentHits");
      Recipe r;r.family="eco-task-replan";r.id=c.at("id");r.first=index;r.targets={index};r.time=lo;r.end_time=hi;r.urgency=severity;r.eco=std::move(candidate);
      r.edits.push_back({c.at("id"),"single-tick-arc-tail-shoulder",lo,hi,json::array()});
      r.eco_window={{"startMs",lo},{"endMs",hi},{"finger",region.at("finger")},{"region",region},{"contacts",{c.at("id")}},{"singleTickArcTailShoulder",true},{"terminalArcPhaseExtension",true}};terminal_extensions.push_back(std::move(r));
    }
    // A short interior recovery can be only slightly too fast after an
    // acquisition margin. Borrow the smallest preceding interval within one
    // existing phase, keeping its old end pose/clock and all physical epochs.
    // This direct proposal does not multiply the box-fit portfolio.
    if(!fallback&&!tightened&&!exclusive_phase)for(const auto &c:p.at("contacts")){
      if(!members.count(c.at("id")))continue;const auto &path=c.at("path");bool offered=false;
      for(std::size_t j=1;j<path.size();++j){const double a=path[j-1].at("timeMs"),b=path[j].at("timeMs"),dt=b-a;
        const auto q=path[j].at("point").get<Point>();const double limit=route_peak_speed_trigger()*(1.-1e-3),speed=distance(path[j-1].at("point"),q)*1000/std::max(eps,dt);
        if(dt<=eps||dt>2*phase+eps||speed<=route_peak_speed_trigger()+eps||speed>1.2*route_peak_speed_trigger()||a<lo||b>hi)continue;
        double left=std::max({lo,c.at("startMs").get<double>(),a-phase}),right=a;if(!c.at("pressSource").is_null())left=std::max(left,c.at("startMs").get<double>()+8);
        auto feasible=[&](double t){return distance(at(c,t),q)*1000<=limit*(b-t);};if(left>=right||!feasible(left))continue;
        for(int pass=0;pass<48;++pass){const double t=(left+right)/2;if(feasible(t))left=t;else right=t;}
        Recipe r;r.family="short-recovery-phase-headroom";r.id=c.at("id");r.first=index;r.targets={index};r.time=left;r.end_time=b;r.urgency=severity;
        r.edits.push_back({c.at("id"),r.family,left,b,json::array({{{"timeMs",left},{"point",at(c,left)}},{{"timeMs",b},{"point",q}}}),true,true});
        const auto candidate=apply_recipe(p,r,contact_index(p));json evidence;
        if(local_physics_contract(route,finger_route(candidate,c.at("finger")),r,scope,evidence)){r.gain=evidence.at("localMotionBefore").get<double>()-evidence.at("localMotionAfter").get<double>();slow_recoveries.push_back(std::move(r));offered=true;}
        if(offered)break;
      }
    }
    if(!fallback&&!tightened&&!exclusive_phase)for(const auto &solo:p.at("contacts")){
      if(!members.count(solo.at("id"))||solo.at("pressSource").is_null()||actual_by_contact[solo.at("id")].size()!=1)continue;
      const auto &sky_a=*objects.at(solo.at("pressSource"));if(sky_a.kind!="sky"||actual_by_contact.at(solo.at("id")).front()->at("source")!=sky_a.id)continue;
      const double down=solo.at("startMs"),dwell=solo.at("endMs");if(down<lo||dwell>hi)continue;
      for(const auto &donor:p.at("contacts")){
        if(!base(donor)||donor.at("finger")==solo.at("finger")||donor.at("pressSource").is_null()||std::abs(donor.at("startMs").get<double>()-down)>eps||donor.at("endMs").get<double>()>hi)continue;
        const auto &sky_b=*objects.at(donor.at("pressSource"));if(sky_b.kind!="sky"||std::abs(sky_a.time-sky_b.time)>eps)continue;
        const judgment::Object *body=nullptr;double first=1e30,last=-1e30;bool other=false,sky_hit=false;
        for(auto h:actual_by_contact[donor.at("id")]){if(h->at("source")==sky_b.id){sky_hit=true;continue;}const auto &o=*objects.at(h->at("source"));
          if(o.kind!="arc"||o.arc.x0!=o.arc.x1||o.arc.y0!=o.arc.y1||!arc_hand_color_preferred(o,donor.at("finger"))||(body&&body!=&o)){other=true;break;}
          body=&o;first=std::min(first,h->at("timeMs").get<double>());last=std::max(last,h->at("timeMs").get<double>());
        }
        if(other||!sky_hit||!body||first-phase-4<=dwell||last+phase+4>donor.at("endMs").get<double>())continue;
        const json *prefix=nullptr;for(const auto &c:p.at("contacts"))if(c.at("finger")==solo.at("finger")&&c.at("id")!=solo.at("id")&&c.at("endMs").get<double>()<=down&&(!prefix||c.at("endMs")>prefix->at("endMs")))prefix=&c;
        if(!prefix||!contact_clocks.count(prefix->at("id")))continue;const auto &hit=contact_clocks.at(prefix->at("id")).second;const auto &arc=*objects.at(hit.at("source"));
        if(arc.kind!="arc"||arc.arc.x0!=arc.arc.x1||arc.arc.y0!=arc.arc.y1||!arc_hand_color_preferred(arc,solo.at("finger")))continue;
        const double up=hit.at("timeMs").get<double>()+phase+4;if(up<lo||up>prefix->at("endMs").get<double>()||down-up<=phase)continue;
        const auto before=at(*prefix,up),a=s.target(sky_a,down),b=s.target(sky_b,down),target=s.target(*body,first);
        if(distance(before,b)>=distance(before,a)-eps||distance(target,a)>=distance(target,b)-eps)continue;
        const double core=std::max(0.,1-judgment::definition("execution").at("motionReview").at("touchAreaStability").at("radiusFraction").get<double>()-1e-6);
        Point entry{std::clamp(before[0],b[0]-1.9/8.5*sky_b.width*core,b[0]+1.9/8.5*sky_b.width*core),std::clamp(before[1],b[1]-2.5/8.5*core,b[1]+2.5/8.5*core)};
        if(distance(before,entry)*1000/(down-up)>=route_peak_speed_trigger()||distance(a,target)*1000/(first-phase-4-dwell)>=route_peak_speed_trigger())continue;
        auto candidate=bare(p);const auto ci=contact_index(p);auto &old_prefix=candidate["contacts"].at(ci.at(prefix->at("id")));json clipped=json::array();
        for(const auto &k:prefix->at("path"))if(k.at("timeMs").get<double>()<up)clipped.push_back(k);clipped.push_back({{"timeMs",up},{"point",before}});old_prefix["path"]=std::move(clipped);old_prefix["endMs"]=up;old_prefix.erase("judgmentHits");
        auto &new_body=candidate["contacts"].at(ci.at(solo.at("id")));new_body["finger"]=donor.at("finger");new_body["endMs"]=last+phase+4;new_body["sources"]={sky_a.id,body->id};new_body.erase("judgmentHits");
        new_body["path"]={{{"timeMs",down},{"point",a}},{{"timeMs",dwell},{"point",a}},{{"timeMs",first-phase-4},{"point",target}},{{"timeMs",last+phase+4},{"point",target}}};
        auto &new_sky=candidate["contacts"].at(ci.at(donor.at("id")));new_sky["finger"]=solo.at("finger");new_sky["endMs"]=dwell;new_sky["sources"]={sky_b.id};new_sky["path"]={{{"timeMs",down},{"point",entry}},{{"timeMs",dwell},{"point",entry}}};new_sky.erase("judgmentHits");
        Recipe r;r.family="eco-task-replan";r.id=solo.at("id");r.first=index;r.targets={index};r.time=lo;r.end_time=hi;r.urgency=severity;r.eco=std::move(candidate);json changed={prefix->at("id"),solo.at("id"),donor.at("id")};
        for(const auto &id:changed)r.edits.push_back({id,"paired-sky-arc-role-exchange",lo,hi,json::array()});
        r.eco_window={{"startMs",lo},{"endMs",hi},{"finger",region.at("finger")},{"region",region},{"contacts",changed},{"pairedSkyArcRoleExchange",true}};sky_exchanges.push_back(std::move(r));break;
      }
    }
    if(!fallback&&!tightened&&!exclusive_phase)for(const auto &c:p.at("contacts")){
      if(!members.count(c.at("id")))continue;
      std::set<std::string> seen;std::vector<const judgment::Object*> own;
      for(const auto &h:report.at("judgmentHits"))if(h.at("contact")==c.at("id")&&seen.insert(h.at("source")).second){const auto &o=*objects.at(h.at("source"));
        if(o.kind=="arc"&&(o.arc.color==0||o.arc.color==1)&&arc_hand_color_preferred(o,c.at("finger"))&&o.arc.x0==o.arc.x1&&o.arc.y0==o.arc.y1)own.push_back(&o);}
      std::sort(own.begin(),own.end(),[](auto a,auto b){return a->time<b->time;});
      for(std::size_t i=1;i<own.size();++i){const auto &a=*own[i-1],&b=*own[i];const auto center=s.target(b,b.time);
        if(b.time<=a.end+eps||b.time-a.end>phase||distance(s.target(a,a.end),center)>eps||c.at("pressSource")==b.id)continue;
        bool hot=false;for(const auto &e:review.at("yellowEvents"))if(e.at("finger")==c.at("finger")&&e.at("startMs").get<double>()<=b.time+phase&&e.at("endMs").get<double>()>=a.end-phase)for(const auto &id:e.at("contacts"))hot|=id==c.at("id");
        if(!hot)continue;const judgment::Object *foreign=nullptr;
        for(auto oi:s.arc_objects){const auto &o=s.objects[oi];if(o.arc.color==a.arc.color||(o.arc.color!=0&&o.arc.color!=1)||o.arc.x0!=o.arc.x1||o.arc.y0!=o.arc.y1)continue;
          if(o.time<=a.end&&o.end>a.end+eps&&o.end<b.time-eps&&distance(s.target(o,o.end),center)<=eps){foreign=&o;break;}}
        if(!foreign)continue;
        double last=-1e30;bool later_source=false;
        for(const auto &h:report.at("judgmentHits"))if(h.at("contact")==c.at("id")&&h.at("source")!=b.id){const auto &o=*objects.at(h.at("source"));later_source|=o.time>=b.time;last=std::max(last,h.at("timeMs").get<double>());}
        const double up=last+phase+4,down=b.time+phase+4,end=c.at("endMs");
        if(later_source||up<lo||up+phase>=a.end||down+phase>=std::min(end,b.end)||end>hi)continue;
        const std::string id="motion-color-gap-"+c.at("id").get<std::string>()+"-"+b.id;const auto ci=contact_index(p);if(ci.count(id))continue;
        auto candidate=bare(p);auto &prefix=candidate["contacts"].at(ci.at(c.at("id")));json path=json::array(),sources=json::array();
        for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()<up)path.push_back(k);path.push_back({{"timeMs",up},{"point",at(c,up)}});
        for(const auto &source:c.at("sources"))if(source!=b.id)sources.push_back(source);
        prefix["endMs"]=up;prefix["path"]=std::move(path);prefix["sources"]=std::move(sources);prefix.erase("judgmentHits");
        candidate["contacts"].push_back({{"id",id},{"finger",c.at("finger")},{"startMs",down},{"endMs",end},{"pressSource",nullptr},{"sources",{b.id}},{"path",{{{"timeMs",down},{"point",center}},{{"timeMs",end},{"point",center}}}}});
        Recipe r;r.family="eco-task-replan";r.id=c.at("id");r.first=index;r.targets={index};r.time=lo;r.end_time=hi;r.urgency=severity;r.eco=std::move(candidate);
        for(const auto &changed:{c.at("id").get<std::string>(),id})r.edits.push_back({changed,"color-gap-release-reentry",lo,hi,json::array()});
        r.eco_window={{"startMs",lo},{"endMs",hi},{"finger",region.at("finger")},{"region",region},{"contacts",{c.at("id"),id}},{"colorGapReleaseReentry",true},{"foreignSource",foreign->id},{"prefixUpMs",up},{"suffixDownMs",down}};
        gap_reentries.push_back(std::move(r));break;
      }
    }
    if(!fallback&&!tightened&&!exclusive_phase)for(const auto &c:p.at("contacts")){
      if(!members.count(c.at("id"))||!contact_clocks.count(c.at("id")))continue;
      const auto &hit=contact_clocks.at(c.at("id")).second;const auto &o=*objects.at(hit.at("source"));
      const double edge=hit.at("timeMs").get<double>()+phase+4,old_end=c.at("endMs");
      if(o.kind!="arc"||edge<=old_end+eps||edge>hi||old_end<lo)continue;
      const json *next=nullptr;for(const auto &n:p.at("contacts"))if(n.at("finger")==c.at("finger")&&n.at("id")!=c.at("id")&&n.at("startMs").get<double>()>=old_end-eps&&(!next||n.at("startMs")<next->at("startMs")))next=&n;
      if(!next||edge>next->at("startMs").get<double>()-8||next->at("startMs").get<double>()>hi)continue;
      auto calendar=bare(p);auto &extended=calendar["contacts"].at(contact_index(p).at(c.at("id")));extended["endMs"]=edge;extended["path"].push_back({{"timeMs",edge},{"point",at(c,old_end)}});
      construction.push_back({{"region",index},{"family","terminal-arc-phase-extension"},{"contact",c.at("id")},{"lastActualMs",hit.at("timeMs")},{"oldUpMs",old_end},{"candidateUpMs",edge}});
      const std::string family="safe-box-transit-amplitude-smoothing-eco-safety";json detail;
      auto fit=window_recipe(s,calendar,report,region,index,family,0,phase,route_peak_speed_trigger(),finger_route(calendar,region.at("finger")),objects,ticks,detail,nullptr,nullptr,false,&credits);
      if(!fit)fit=window_recipe(s,calendar,report,region,index,family,0,phase,route_peak_speed_trigger(),finger_route(calendar,region.at("finger")),objects,ticks,detail,nullptr,nullptr,true,&credits);
      construction.back()["fit"]=std::move(detail);if(!fit)continue;
      auto r=*fit;r.family="eco-task-replan";r.urgency=severity;r.eco=apply_recipe(calendar,*fit,contact_index(calendar));r.edits.clear();json changed=json::array();
      const auto pi=contact_index(p);for(const auto &n:r.eco.at("contacts"))if(n!=p.at("contacts").at(pi.at(n.at("id")))){r.edits.push_back({n.at("id"),"terminal-arc-phase-extension",r.time,r.end_time,json::array()});changed.push_back(n.at("id"));}
      r.eco_window={{"startMs",r.time},{"endMs",r.end_time},{"finger",region.at("finger")},{"region",region},{"contacts",changed},{"terminalArcPhaseExtension",true}};
      terminal_extensions.push_back(std::move(r));break;
    }
    json extent={route.at("path").front().at("timeMs"),route.at("path").back().at("timeMs")};
    std::vector<Recipe> choices;std::map<std::string,json> seen_clocks;
    for(const std::string &family:exclusive_phase?std::vector<std::string>{"safe-box-transit-ta-clock-independent-arc-clock-relaxation-original-exclusive","safe-box-transit-ta-clock-interleaved-clock-relaxation-original-exclusive","safe-box-transit-ta-clock-source-clock-relaxation-original-exclusive","safe-box-original-exclusive-zigzag-clock-relaxation","safe-box-transit-original-exclusive-zigzag-clock-relaxation","safe-box-original-exclusive-transition-widening","safe-box-transit-original-exclusive-amplitude-smoothing"}:fallback?std::vector<std::string>{"safe-box-transit-ta-clock-source-clock-relaxation-all-present","safe-box-transit-ta-clock-source-clock-relaxation","safe-box-amplitude-smoothing","safe-box-transition-widening","zigzag-clock-relaxation","safe-box-zigzag-clock-relaxation","safe-box-zigzag-clock-relaxation-release-window","safe-box-y-escape-zigzag-clock-relaxation-release-window","safe-box-y-escape-zigzag-clock-relaxation","safe-box-transit-amplitude-smoothing","safe-box-transit-zigzag-clock-relaxation","safe-box-transit-zigzag-clock-relaxation-release-window","safe-box-transit-ta-clock-interleaved-clock-relaxation-original-exclusive","safe-box-transit-ta-clock-independent-arc-clock-relaxation-original-exclusive"}:std::vector<std::string>{"stationary-placement","amplitude-smoothing","transition-widening","safe-box-transit-ta-clock-interleaved-clock-relaxation-original-exclusive","safe-box-transit-ta-clock-independent-arc-clock-relaxation-original-exclusive"})for(int clock:(family.find("independent-arc-clock-relaxation")!=std::string::npos||family.find("interleaved-clock-relaxation")!=std::string::npos)?std::vector<int>{0,1,2,3}:family.find("transition-widening")!=std::string::npos?std::vector<int>{-1,1}:family.find("source-clock-relaxation")!=std::string::npos?std::vector<int>{0,-1,1}:family.find("y-escape")!=std::string::npos?std::vector<int>{0,1}:family.find("release-window")!=std::string::npos?std::vector<int>{-1,0,1}:std::vector<int>{0}){
      if(family.find("independent-arc-clock-relaxation")!=std::string::npos){
        std::size_t arcs=0;bool hold=false,blocked=false,incumbent=false;
        for(const auto &h:witnesses){const auto &o=*objects.at(h.at("source"));arcs+=o.kind=="arc";hold|=o.kind=="hold";}
        for(const auto &[key,d]:seen_clocks){const auto why=d.value("reason",std::string{});blocked|=why=="unreachable-selected-clock-boxes"||why=="source-window-candidate-boxes-conflict";}
        for(const auto &choice:choices)incumbent|=choice.family.find("independent-arc-clock-relaxation")==std::string::npos;
        if(arcs<2||hold||(!exclusive_phase&&(incumbent||!blocked)))continue;
      }
      if(family.find("interleaved-clock-relaxation")!=std::string::npos){
        // A failed selected-clock rectangle system is constructive evidence
        // for separate Source phases. Preserve every incumbent valid fit.
        bool arc=false,hold=false,blocked=false,incumbent=false;
        for(const auto &h:witnesses){const auto &o=*objects.at(h.at("source"));arc|=o.kind=="arc";hold|=o.kind=="hold";}
        for(const auto &[key,d]:seen_clocks){const auto why=d.value("reason",std::string{});blocked|=why=="unreachable-selected-clock-boxes"||why=="source-window-candidate-boxes-conflict";}
        for(const auto &choice:choices)incumbent|=choice.family.find("interleaved-clock-relaxation")==std::string::npos;
        if(!arc||!hold||(!exclusive_phase&&(incumbent||!blocked)))continue;
      }
      if(family.find("zigzag-clock-relaxation")!=std::string::npos){
        std::set<std::string> acute_contacts;
        for(const auto &e:review.at("yellowEvents"))if(e.at("finger")==region.at("finger")&&e.value("kind",std::string{})=="acute-reversal"&&e.at("startMs").get<double>()<=hi&&e.at("endMs").get<double>()>=lo)for(const auto &id:e.at("contacts"))acute_contacts.insert(id);
        std::map<std::string,std::map<double,bool>> moving_ticks;
        for(const auto &h:witnesses){const auto &o=*objects.at(h.at("source"));bool moving=o.kind=="arc"&&(o.arc.x0!=o.arc.x1||o.arc.y0!=o.arc.y1);
          auto [it,fresh]=moving_ticks[h.at("contact")].try_emplace(h.at("timeMs").get<double>(),moving);if(!fresh)it->second&=moving;}
        bool chain=false;for(const auto &id:acute_contacts){int consecutive=0;for(const auto &[t,moving]:moving_ticks[id]){consecutive=moving?consecutive+1:0;chain|=consecutive>=4;}}
        if(!chain)continue;
      }
      construction.push_back({{"region",index},{"finger",region.at("finger")},{"family",family},{"clockVariant",clock},{"tightenedFallback",tightened}});repair_checkpoint();
      json key={index,region,family,clock,extent,context,witnesses,clock_context,tightened};std::optional<Recipe> r;
      if(auto cached=memo.find(key);cached!=memo.end()){
        r=cached->second.recipe;construction.back()=cached->second.detail;construction.back()["cachedBoxSolve"]=true;construction.back()["seconds"]=0.;
        if(family!="stationary-placement"&&construction.back().contains("nodeClocks")){
          const auto &system=cached->second.system_key;
          if(auto prior=seen_clocks.find(system);prior!=seen_clocks.end()){
            r.reset();construction.back()["duplicateSelectedClocks"]=true;construction.back()["status"]="rejected";
            const bool unreachable=prior->second.value("reason",std::string())=="unreachable-selected-clock-boxes";
            construction.back()["reason"]=unreachable?"unreachable-selected-clock-boxes":"duplicate-selected-clocks";
            if(unreachable)for(const char *name:{"minimumRequiredPeakSpeed","peakSpeedLimit","peakBoundWitness","infeasibilityScope"})construction.back()[name]=prior->second.at(name);
          }else seen_clocks.emplace(system,construction.back());
        }
      }
      else{
        std::string system_key;r=window_recipe(s,p,report,region,index,family,clock,phase,review.at("peakSpeedThreshold"),route,objects,ticks,construction.back(),&seen_clocks,&system_key,tightened,&credits);
        if(family!="stationary-placement"&&construction.back().contains("nodeClocks"))seen_clocks.emplace(system_key,construction.back());
        // Duplicate-clock pruning depends on the local sibling order. Keep
        // that cheap decision local instead of caching it as infeasibility.
        if(!construction.back().value("duplicateSelectedClocks",false))memo.emplace(std::move(key),CachedRecipe{r,construction.back(),system_key});
      }
      if(!r)continue;
      if(family.find("-release")!=std::string::npos){
        auto candidate=apply_recipe(p,*r,contact_index(p));json changed=json::array();
        for(auto &c:candidate["contacts"])for(const auto &e:r->edits)if(c.at("id")==e.id&&c.at("startMs").get<double>()<r->end_time&&c.at("endMs").get<double>()<r->end_time){
          c["endMs"]=r->end_time;json path=json::array();for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()<=r->end_time)path.push_back(k);c["path"]=std::move(path);changed.push_back(c.at("id"));
        }
        if(changed.empty())continue;
        r->eco=std::move(candidate);r->family="eco-task-replan";r->end_time=region.at("endMs");
        r->eco_window={{"startMs",r->time},{"endMs",r->end_time},{"finger",region.at("finger")},{"region",region},{"contacts",changed}};
      }
      r->urgency=severity;r->last=std::size_t(clock+1);choices.push_back(std::move(*r));
    }
    // Independent clocks are complete local fits. Keep their finite direct
    // patterns, but do not multiply them through the incumbent composition
    // and opposite-hand pairing portfolio before its tightened fallback.
    for(auto it=choices.begin();it!=choices.end();)if(it->family.find("independent-arc-clock-relaxation")!=std::string::npos){
      independent_choices.push_back(std::move(*it));it=choices.erase(it);
    }else ++it;
    if(!choices.empty())alternatives.push_back(std::move(choices));
  }
  std::sort(alternatives.begin(),alternatives.end(),[](const auto &a,const auto &b){return std::tuple{-a.front().urgency,-a.front().gain,a.front().first}<std::tuple{-b.front().urgency,-b.front().gain,b.front().first};});
  std::vector<Recipe> out=std::move(gap_reentries);
  out.insert(out.end(),std::make_move_iterator(sky_exchanges.begin()),std::make_move_iterator(sky_exchanges.end()));
  out.insert(out.end(),std::make_move_iterator(tail_releases.begin()),std::make_move_iterator(tail_releases.end()));
  out.insert(out.end(),std::make_move_iterator(terminal_extensions.begin()),std::make_move_iterator(terminal_extensions.end()));
  out.insert(out.end(),std::make_move_iterator(slow_recoveries.begin()),std::make_move_iterator(slow_recoveries.end()));
  if(clock_fits.size()>1){
    auto joined=clock_fits.front();
    for(auto it=std::next(clock_fits.begin());it!=clock_fits.end();++it){
      const auto &edit=it->edits.front();
      if(std::any_of(joined.edits.begin(),joined.edits.end(),[&](const auto &e){return e.id==edit.id&&e.a<=edit.b&&edit.a<=e.b;}))continue;
      joined.edits.push_back(edit);joined.targets.push_back(it->first);
      joined.time=std::min(joined.time,it->time);joined.end_time=std::max(joined.end_time,it->end_time);
    }
    if(joined.targets.size()>1)out.push_back(std::move(joined));
  }
  out.insert(out.end(),std::make_move_iterator(clock_fits.begin()),std::make_move_iterator(clock_fits.end()));
  // A physically clearing static candidate may still fail actual red replay.
  // Keep smoothing and both Source clock alternatives in the same bounded
  // search, rather than letting the first geometric proposal suppress them.
  // Adjacent tight transfers share one bounded physical transaction. Fit
  // only the real seed episodes, so overlapping context cannot create
  // conflicting edits or spend separate ECO rounds on the same corridor.
  std::vector<std::size_t> tight_seeds;std::map<std::size_t,std::pair<double,double>> seed_spans;
  for(std::size_t i=0;i<scope.size();++i){const auto &w=scope[i];if(!w.contains("seedWindowMs"))continue;
    std::vector<const json*> members;for(const auto &c:p.at("contacts"))if(base(c)&&c.at("finger")==w.at("finger")&&c.at("endMs").get<double>()>=w.at("seedWindowMs")[0].get<double>()&&c.at("startMs").get<double>()<=w.at("seedWindowMs")[1].get<double>())members.push_back(&c);
    std::sort(members.begin(),members.end(),[](auto x,auto y){return x->at("startMs")<y->at("startMs");});
    bool tight=false;for(std::size_t j=1;j<members.size();++j){double gap=members[j]->at("startMs").get<double>()-members[j-1]->at("endMs").get<double>();tight|=gap>0&&gap<=phase+eps;}
    if(tight){tight_seeds.push_back(i);seed_spans[i]={members.front()->at("startMs").get<double>(),members.back()->at("endMs").get<double>()};}
  }
  std::sort(tight_seeds.begin(),tight_seeds.end(),[&](auto i,auto j){return std::tie(scope[i].at("finger"),scope[i].at("startMs"))<std::tie(scope[j].at("finger"),scope[j].at("startMs"));});
  const double maximum_span=judgment::definition("execution").at("search").at("trajectoryRelaxation").at("windowHeuristic").value("maximumSpanMs",2000.);
  for(std::size_t begin=0;begin<tight_seeds.size();){std::size_t end=begin+1;const auto first=tight_seeds[begin];double lo=seed_spans.at(first).first,hi=seed_spans.at(first).second,closure_hi=scope[first].at("endMs");
    while(end<tight_seeds.size()&&end-begin<4){const auto &next=scope[tight_seeds[end]];double next_hi=std::max(hi,seed_spans.at(tight_seeds[end]).second);
      if(next.at("finger")!=scope[first].at("finger")||next.at("startMs").get<double>()>closure_hi||next_hi-lo>maximum_span)break;hi=next_hi;closure_hi=std::max(closure_hi,next.at("endMs").get<double>());++end;
    }
    if(end-begin>=2)for(int clock:{-1,0,1}){Recipe joined;joined.family="seed-window-composition";joined.first=first+1;joined.time=lo;joined.end_time=hi;joined.last=clock+1;std::set<std::string> ids;bool valid=true;
      for(std::size_t j=begin;j<end;++j){auto target=tight_seeds[j];const std::string family="safe-box-transit-ta-clock-source-clock-relaxation-original-exclusive-seed-contacts";
        construction.push_back({{"region",target+1},{"family",family},{"clockVariant",clock},{"connectedSeedComposition",true}});
        auto fit=window_recipe(s,p,report,scope[target],target+1,family,clock,phase,review.at("peakSpeedThreshold"),routes.at(scope[target].at("finger")),objects,ticks,construction.back(),nullptr,nullptr,false,&credits);
        if(!fit){valid=false;break;}for(const auto &e:fit->edits)if(!ids.insert(e.id).second)valid=false;if(!valid)break;
        joined.edits.insert(joined.edits.end(),fit->edits.begin(),fit->edits.end());joined.targets.push_back(target+1);joined.gain+=fit->gain;
      }
      if(valid&&!joined.edits.empty()){joined.id=joined.edits.front().id;out.push_back(std::move(joined));}
    }
    begin=end;
  }
  auto compose=[&](std::size_t lo,std::size_t hi,std::size_t variant){
    if(hi-lo<2)return;for(auto i=lo;i<hi;++i)if(!alternatives[i][std::min(variant,alternatives[i].size()-1)].eco.is_null())return;Recipe r;r.family=tightened?"tightened-safe-box-composition":fallback?"safe-box-composition":"composition";r.last=variant;r.id=alternatives[lo].front().id;r.first=alternatives[lo].front().first;r.urgency=alternatives[lo].front().urgency;r.time=alternatives[lo].front().time;r.end_time=alternatives[lo].front().end_time;
    for(auto i=lo;i<hi;++i){const auto &choices=alternatives[i];if(!fallback&&composition_excluded_targets.count(choices.front().first))continue;const auto &one=choices[std::min(variant,choices.size()-1)];bool overlap=false;for(const auto &e:one.edits)for(const auto &prior:r.edits)overlap|=e.id==prior.id&&e.a<prior.b-eps&&e.b>prior.a+eps;if(overlap)continue;
      r.edits.insert(r.edits.end(),one.edits.begin(),one.edits.end());r.targets.insert(r.targets.end(),one.targets.begin(),one.targets.end());r.gain+=one.gain;r.time=std::min(r.time,one.time);r.end_time=std::max(r.end_time,one.end_time);}
    if(r.targets.size()>1)out.push_back(std::move(r));
  };
  std::size_t variants=0;for(const auto &choices:alternatives)variants=std::max(variants,choices.size());
  // Independent release-window fits of both hands form one proof. Replaying
  // just one side can move the other side's first acquisition/TA witness.
  for(std::size_t variant=0;variant<variants;++variant){
    Recipe combined;combined.family="eco-task-replan";combined.eco=bare(p);
    std::set<std::string> changed;bool initialized=false,conflict=false;
    const auto original_index=contact_index(p);
    for(const auto &choices:alternatives){const auto &one=choices[std::min(variant,choices.size()-1)];
      if(one.eco.is_null()||one.eco.at("contacts").size()!=p.at("contacts").size())continue;
      if(initialized&&(one.time>combined.end_time||one.end_time<combined.time))continue;
      if(!initialized){combined.first=one.first;combined.id=one.id;combined.time=one.time;combined.end_time=one.end_time;combined.last=one.last;initialized=true;}
      else{combined.time=std::min(combined.time,one.time);combined.end_time=std::max(combined.end_time,one.end_time);}
      for(const auto &c:one.eco.at("contacts")){auto it=original_index.find(c.at("id"));
        if(it==original_index.end()){conflict=true;break;}if(c==p.at("contacts").at(it->second))continue;
        if(!changed.insert(c.at("id")).second){conflict=true;break;}
        combined.eco["contacts"].at(it->second)=c;
      }
      if(conflict)break;
      combined.edits.insert(combined.edits.end(),one.edits.begin(),one.edits.end());
      combined.targets.insert(combined.targets.end(),one.targets.begin(),one.targets.end());combined.gain+=one.gain;
    }
    if(!conflict&&combined.targets.size()>1){
      combined.eco_window={{"startMs",combined.time},{"endMs",combined.end_time},{"finger",scope.at(combined.first-1).at("finger")},{"region",scope.at(combined.first-1)},{"contacts",changed}};
      out.push_back(std::move(combined));
    }
  }
  for(std::size_t variant=0;variant<variants;++variant)compose(0,alternatives.size(),variant);
  // Overlapping hands need independent scoring clocks. Matching sibling
  // indices alone misses an early fit on one hand paired with a late fit on
  // the other, even though neither single-hand replay can retain acquisition.
  if(fallback&&scope.size()<=8)for(std::size_t i=0;i<alternatives.size();++i)for(std::size_t j=i+1;j<alternatives.size();++j){
    const auto &left=alternatives[i],&right=alternatives[j];
    if(scope.at(left.front().first-1).at("finger")==scope.at(right.front().first-1).at("finger")||left.front().time>right.front().end_time||right.front().time>left.front().end_time)continue;
    for(std::size_t x=0;x<std::min<std::size_t>(4,left.size());++x)for(std::size_t y=0;y<std::min<std::size_t>(4,right.size());++y){
      if(x==y||!left[x].eco.is_null()||!right[y].eco.is_null())continue;
      auto paired=left[x];paired.family="safe-box-paired-source-clocks";paired.last=100+4*x+y;
      paired.time=std::min(paired.time,right[y].time);paired.end_time=std::max(paired.end_time,right[y].end_time);
      paired.edits.insert(paired.edits.end(),right[y].edits.begin(),right[y].edits.end());
      paired.targets.insert(paired.targets.end(),right[y].targets.begin(),right[y].targets.end());paired.gain+=right[y].gain;
      out.push_back(std::move(paired));
    }
  }
  for(const auto &choices:alternatives)out.push_back(choices.front());
  if(alternatives.size()>3){compose(0,alternatives.size()/2,0);compose(alternatives.size()/2,alternatives.size(),0);}
  for(const auto &choices:alternatives)out.insert(out.end(),std::next(choices.begin()),choices.end());
  // Single-pattern blends remain useful when a full fit crosses a real
  // acquisition corridor. They receive the same existing blend fractions,
  // without generating cross-pattern or cross-contact combinations.
  out.insert(out.end(),std::make_move_iterator(independent_choices.begin()),std::make_move_iterator(independent_choices.end()));
  // A minimum-energy fit can cross an opposite-color acquisition corridor.
  // Retain the original bends as well as fitted knots when approaching that
  // fit, so intermediate proposals preserve the real physical calendar.
  // These are proposals only: local yellow clearance and every replay/probe
  // still have to pass independently.
  if(fallback&&!tightened&&scope.size()<=8){
    const auto originals=out;
    const auto ci=contact_index(p);
    for(double fraction:{.875,.75,.5,.9375})for(const auto &recipe:originals){
      repair_checkpoint();if(!recipe.eco.is_null())continue;
      auto blended=recipe;blended.family+="-reference-blend";
      blended.last+=std::size_t(fraction*16)*100;
      for(auto &edit:blended.edits){
        const auto &old=p.at("contacts").at(ci.at(edit.id));
        json fitted={{"path",edit.path}};std::set<double> clocks;
        for(const auto &k:edit.path)clocks.insert(k.at("timeMs").get<double>());
        for(const auto &k:old.at("path"))if(k.at("timeMs").get<double>()>edit.a&&k.at("timeMs").get<double>()<edit.b)clocks.insert(k.at("timeMs").get<double>());
        edit.path=json::array();
        for(double t:clocks){auto x=at(old,t),y=at(fitted,t);Point q;
          for(int d=0;d<2;++d)q[d]=x[d]+fraction*(y[d]-x[d]);
          edit.path.push_back({{"timeMs",t},{"point",q}});
        }
      }
      out.push_back(std::move(blended));
    }
  }
  // Keep short-controller placement proposals out of the composition,
  // pairing and reference-blend portfolios, after all incumbent fits.
  if(exclusive_phase)for(std::size_t i=0;i<scope.size();++i){
    const auto &region=scope[i];if(!region.contains("seedWindowMs"))continue;
    const std::string finger=region.at("finger");if(finger!="L.index"&&finger!="R.index")continue;
    // A short controller entirely inside the seed may have inherited a
    // needless entry jump. The preceding real endpoint is a finite physical
    // placement proposal; moving Arc clocks remain actual replay witnesses.
    for(const auto &c:p.at("contacts")){
      if(c.at("finger")!=finger||!c.at("pressSource").is_null()||c.at("startMs").get<double>()<region.at("seedWindowMs")[0].get<double>()||c.at("endMs").get<double>()>region.at("seedWindowMs")[1].get<double>())continue;
      bool only_arcs=true;std::set<std::string> sources;
      for(const auto &h:report.at("judgmentHits"))if(h.at("contact")==c.at("id")){
        const auto &o=*objects.at(h.at("source"));only_arcs&=o.kind=="arc"&&arc_hand_candidate_allowed(s,o,finger,h.at("timeMs"));sources.insert(o.id);
      }
      if(!only_arcs||sources.size()<2)continue;
      const json *previous=nullptr;
      for(const auto &other:p.at("contacts"))if(other.at("finger")==finger&&other.at("endMs")<=c.at("startMs")&&(!previous||other.at("endMs")>previous->at("endMs")))previous=&other;
      if(!previous)continue;
      const Point point=at(*previous,previous->at("endMs"));const double a=c.at("startMs"),b=c.at("endMs");
      Recipe stationary;stationary.family="seed-stationary-entry";stationary.first=i+1;stationary.targets={i+1};stationary.id=c.at("id");stationary.time=a;stationary.end_time=b;
      stationary.edits.push_back({c.at("id"),stationary.family,a,b,json::array({{{"timeMs",a},{"point",point}},{{"timeMs",b},{"point",point}}})});
      auto next=apply_recipe(p,stationary,contact_index(p));json evidence;
      if(local_physics_contract(routes.at(finger),finger_route(next,finger),stationary,scope,evidence)){
        stationary.gain=evidence.at("localMotionBefore").get<double>()-evidence.at("localMotionAfter").get<double>();out.push_back(std::move(stationary));
      }
    }
    // Keep healthy acquisition approaches in a long closure intact. One
    // endpoint chord over the actual seed can remove a local detour without
    // replacing the rest of that controller's admitted route.
    for(bool advance_acquisition:{false,true}){
    bool advanced=false;
    Recipe chord;chord.family=advance_acquisition?"seed-acquisition-chord":"seed-chord-smoothing";chord.first=i+1;chord.targets={i+1};chord.time=region.at("seedWindowMs")[0];chord.end_time=region.at("seedWindowMs")[1];
    for(const auto &c:p.at("contacts")){
      if(c.at("finger")!=finger)continue;bool affected=false;
      for(const auto &event:review.at("yellowEvents"))if(event.at("finger")==finger&&event.at("startMs").get<double>()<=chord.end_time&&event.at("endMs").get<double>()>=chord.time)
        for(const auto &id:event.at("contacts"))affected|=id==c.at("id");
      if(!affected)continue;
      const double a=std::max(chord.time,c.at("startMs").get<double>()),b=std::min(chord.end_time,c.at("endMs").get<double>());if(b<=a)continue;
      if(chord.edits.empty())chord.id=c.at("id");
      json path=json::array({{{"timeMs",a},{"point",at(c,a)}}});
      if(advance_acquisition)for(const auto &event:report.at("timelineAudit").at("dye")){
        if(event.value("kind",std::string{})!="acquire"||event.at("contact")!=c.at("id"))continue;
        const double t=event.at("timeMs");auto oi=objects.find(event.at("source"));
        if(t-phase<=a||t>=b||oi==objects.end()||oi->second->kind!="arc"||!arc_hand_allowed(*oi->second,finger))continue;
        // Reach the already admitted acquisition pose one existing phase
        // earlier, retaining the real endpoints and all input clocks.
        path.push_back({{"timeMs",t-phase},{"point",at(c,t)}});advanced=true;break;
      }
      path.push_back({{"timeMs",b},{"point",at(c,b)}});
      chord.edits.push_back({c.at("id"),chord.family,a,b,std::move(path),true,true});
    }
    if(!chord.edits.empty()&&(!advance_acquisition||advanced)){
      auto next=apply_recipe(p,chord,contact_index(p));json evidence;
      if(local_physics_contract(routes.at(finger),finger_route(next,finger),chord,scope,evidence)){
        chord.gain=evidence.at("localMotionBefore").get<double>()-evidence.at("localMotionAfter").get<double>();out.push_back(std::move(chord));
      }
    }
    }
  }
  return out;
}

std::optional<Recipe> without_failed_region(const Recipe &recipe,const json &witness,const json &scope,double phase){
  if(recipe.targets.size()<2)return {};
  const json failures=witness.is_array()?witness:json::array({witness});
  std::set<std::size_t> removed;
  for(const auto &failure:failures){
  if(!failure.contains("contact")||!failure.contains("sampleTimeMs"))continue;
  const std::string id=failure.at("contact");double time=failure.at("sampleTimeMs");
  // A coherent contact shift also moves its unchanged down boundary. A
  // failing hit may precede the edited suffix, but still implicates that
  // contact's target regions. Retain all such witnesses across composition.
  for(auto target:recipe.targets){const auto &r=scope.at(target-1);
    for(const auto &member:r.at("contacts"))if(member==id)removed.insert(target);
  }
  if(removed.empty())for(auto target:recipe.targets){const auto &r=scope.at(target-1);if(time>=r.at("startMs").get<double>()-phase&&time<=r.at("endMs").get<double>()+phase)removed.insert(target);}
  }
  // Cross-contact acquisition can move a hit witness away from the edited
  // support. Partition the proposal rather than guessing that contact's role.
  if(removed.empty())for(std::size_t i=recipe.targets.size()/2;i<recipe.targets.size();++i)removed.insert(recipe.targets[i]);
  if(removed.size()==recipe.targets.size())return {};
  auto out=recipe;out.targets.clear();out.edits.clear();out.gain=0;
  for(auto target:recipe.targets)if(!removed.count(target))out.targets.push_back(target);
  for(const auto &e:recipe.edits){bool keep=false;for(auto target:out.targets){const auto &r=scope.at(target-1);if(e.a>=r.at("startMs").get<double>()-eps&&e.b<=r.at("endMs").get<double>()+eps)for(const auto &member:r.at("contacts"))if(member==e.id)keep=true;}if(keep)out.edits.push_back(e);}
  if(out.edits.empty())return {};out.first=out.targets.front();out.id=out.edits.front().id;return out;
}

std::vector<Recipe> eco_recipes(const Source &s,const json &p,const json &report,const json &region,std::size_t index,double phase,double speed_limit,json *audit=nullptr){
  std::vector<Recipe> out;std::string bad=region.at("finger"),other=bad=="L.index"?"R.index":"L.index";
  double lo=region.at("startMs").get<double>()-250;
  double hi=region.at("endMs").get<double>()+250;
  for(const auto &c:p.at("contacts"))if(base(c)&&c.at("startMs").get<double>()<=region.at("endMs").get<double>()&&c.at("endMs").get<double>()>=region.at("startMs").get<double>()&&c.at("endMs").get<double>()<=region.at("endMs").get<double>()+1000)hi=std::max(hi,c.at("endMs").get<double>());
  std::map<std::string,const judgment::Object*> objects;for(const auto &o:s.objects)objects[o.id]=&o;
  std::map<std::string,std::vector<const json*>> duties;for(const auto &h:report.at("judgmentHits"))duties[h.at("contact")].push_back(&h);
  std::vector<std::size_t> ordered;for(std::size_t i=0;i<p.at("contacts").size();++i)if(p.at("contacts")[i].at("finger")==bad)ordered.push_back(i);
  std::stable_sort(ordered.begin(),ordered.end(),[&](auto a,auto b){return p.at("contacts")[a].at("startMs")<p.at("contacts")[b].at("startMs");});
  auto tight=[&](const json &a,const json &b){double dt=b.at("startMs").get<double>()-a.at("endMs").get<double>();return dt<60||distance(at(a,a.at("endMs")),at(b,b.at("startMs")))*1000/std::max(eps,dt)>speed_limit;};
  auto add=[&](json candidate,const std::string &kind,const std::vector<std::size_t> &changed){
    Recipe r;r.family=kind;r.first=index;r.targets={index};r.time=lo;r.end_time=hi;r.id=p.at("contacts")[changed.front()].at("id");r.eco=std::move(candidate);
    if(kind=="eco-local-layer-reassignment"){
      for(auto i:changed){r.time=std::min(r.time,p.at("contacts")[i].at("startMs").get<double>());r.end_time=std::max(r.end_time,p.at("contacts")[i].at("endMs").get<double>());}
      for(const auto &c:r.eco.at("contacts")){auto old=std::find_if(p.at("contacts").begin(),p.at("contacts").end(),[&](const json &v){return v.at("id")==c.at("id");});if(old==p.at("contacts").end()||*old!=c){r.time=std::min(r.time,c.at("startMs").get<double>());r.end_time=std::max(r.end_time,c.at("endMs").get<double>());}}
    }
    r.eco_window={{"startMs",r.time},{"endMs",r.end_time},{"finger",bad},{"region",region},{"contacts",json::array()}};
    for(auto i:changed){const auto &c=p.at("contacts")[i];r.edits.push_back({c.at("id"),kind,c.at("startMs"),c.at("endMs"),json::array()});r.eco_window["contacts"].push_back(c.at("id"));}out.push_back(std::move(r));
  };
  const auto necessity=finger_necessity(s);auto observed=p;observed["report"]=report;
  for(auto &candidate:local_layer_candidates(s,observed,necessity,lo,hi)){
    std::vector<std::size_t> changed;
    const auto next_index=contact_index(candidate);
    for(std::size_t i=0;i<p.at("contacts").size();++i){const auto &c=p.at("contacts")[i];auto next=next_index.find(c.at("id"));if(next==next_index.end()||candidate.at("contacts")[next->second]!=c)changed.push_back(i);}
    if(changed.empty())continue;
    add(std::move(candidate),"eco-local-layer-reassignment",changed);
  }
  if(bad!="L.index"&&bad!="R.index")return out;
  // A release exactly at a color-group boundary is nominally legal but has
  // no -phase shoulder. Reconstruct that release and the following transfer
  // together, using the preceding real scoring interval for movement room.
  std::map<std::size_t,double> release_shoulders;
  const double initial_lo=lo;
  for(std::size_t i=0;i<p.at("contacts").size();++i){const auto &c=p.at("contacts")[i];if(!base(c))continue;
    const double end=c.at("endMs");if(end<initial_lo||end>hi)continue;
    for(const auto &up:report.at("timelineAudit").at("dye"))if(up.value("kind",std::string{})=="protected-up"&&up.value("contact",std::string{})==c.at("id").get<std::string>()){
      double protection=-1e30;for(const auto &e:report.at("timelineAudit").at("dye"))if(e.at("color")==up.at("color")&&e.at("kind")=="group-protection"&&e.at("timeMs").get<double>()<=end+eps)protection=std::max(protection,e.at("timeMs").get<double>());
      const double next_end=protection+std::max(20.,phase)+4;
      if(protection<end-phase||next_end<=end||next_end>hi)continue;
      bool free=true;for(const auto &other:p.at("contacts"))if(other.at("id")!=c.at("id")&&other.at("finger")==c.at("finger")&&other.at("startMs").get<double>()>=end&&other.at("startMs").get<double>()<next_end+phase)free=false;
      if(!free)continue;
      release_shoulders[i]=next_end;lo=std::min(lo,std::max(c.at("startMs").get<double>(),region.at("startMs").get<double>()-1000));
    }
  }
  if(!release_shoulders.empty()){
    auto candidate=bare(p);
    for(const auto &[i,end]:release_shoulders){auto &c=candidate["contacts"][i];const auto q=at(c,c.at("endMs"));c["endMs"]=end;c["path"].push_back({{"timeMs",end},{"point",q}});}
    // A near-limit horizontal zigzag needs finite turning time. Preserve its
    // real release reconstruction while rounding the authored extrema; a
    // quarter of the configured probe margin reserves the final color exit.
    for(const auto &[i,extended_end]:release_shoulders){const auto &old=p.at("contacts")[i];if(old.at("finger")!=bad)continue;
      const double seed_begin=region.contains("seedWindowMs")?region.at("seedWindowMs")[0].get<double>():region.at("startMs").get<double>();
      std::vector<const judgment::Object*> chain;
      for(auto h:duties[old.at("id")]){const auto *o=objects.at(h->at("source"));
        if(o->kind!="arc"||o->auxiliary||!arc_hand_allowed(*o,bad)||o->time<seed_begin||o->end>old.at("endMs").get<double>()+eps)continue;
        if(std::find(chain.begin(),chain.end(),o)==chain.end())chain.push_back(o);
      }
      std::sort(chain.begin(),chain.end(),[](auto a,auto b){return a->time<b->time;});if(chain.size()<4)continue;
      bool horizontal=true;double peak=0,xmin=1e100,xmax=-1e100;const double y=s.target(*chain.front(),chain.front()->time)[1];
      for(std::size_t j=0;j<chain.size();++j){const auto &o=*chain[j];auto a=s.target(o,o.time),b=s.target(o,o.end);
        horizontal&=o.arc.curve=="s"&&std::abs(a[1]-y)<eps&&std::abs(b[1]-y)<eps&&o.end>o.time;
        if(j){const auto &prev=*chain[j-1];horizontal&=std::abs(prev.end-o.time)<eps&&distance(s.target(prev,prev.end),a)<eps;
          horizontal&=(prev.arc.x1-prev.arc.x0)*(o.arc.x1-o.arc.x0)<0;}
        peak=std::max(peak,distance(a,b)*1000/std::max(eps,o.end-o.time));xmin=std::min({xmin,a[0],b[0]});xmax=std::max({xmax,a[0],b[0]});
      }
      const double scale=speed_limit*(1.-1e-3)/peak;if(!horizontal||scale>=1||scale<.9)continue;
      const double begin=std::max(old.at("startMs").get<double>(),chain.front()->time-2*phase),end=chain.back()->end;
      if(begin>=chain.front()->time||end>=extended_end)continue;
      const double fraction=judgment::definition("techniques").at("margin").at("spatialRadiusFraction"),center=(xmin+xmax)/2;
      std::vector<std::pair<double,Point>> anchors{{begin,at(old,begin)}};
      for(std::size_t j=0;j<chain.size();++j){auto q=s.target(*chain[j],chain[j]->time);q[0]=center+scale*(q[0]-center);
        anchors.push_back({chain[j]->time+(j+1==chain.size()?phase*fraction/4:0),q});}
      auto tail=at(old,end);tail[0]-=std::copysign((1.9/8.5)*fraction/4,chain.back()->arc.x1-chain.back()->arc.x0);anchors.push_back({end,tail});
      std::map<double,Point> rounded;for(const auto &[t,q]:anchors)rounded[t]=q;
      for(std::size_t j=2;j+1<anchors.size();++j){auto [t,q]=anchors[j];auto [ta,qa]=anchors[j-1];auto [tb,qb]=anchors[j+1];
        const double ma=(q[0]-qa[0])/(t-ta),mb=(qb[0]-q[0])/(tb-t);if(ma*mb>=0)continue;
        const double radius=std::min({8.,(t-ta)/4,(tb-t)/4});if(radius<=eps)continue;rounded.erase(t);
        const int samples=std::max(2,int(std::ceil(2*radius)));
        for(int k=0;k<=samples;++k){const double u=double(k)/samples;rounded[t-radius+2*radius*u]={(1-u)*(1-u)*(q[0]-radius*ma)+2*u*(1-u)*q[0]+u*u*(q[0]+radius*mb),y};}
      }
      auto rounded_candidate=candidate;auto &contact=rounded_candidate["contacts"][i];json path=json::array();
      for(const auto &k:old.at("path"))if(k.at("timeMs").get<double>()<begin)path.push_back(k);
      for(const auto &[t,q]:rounded)path.push_back({{"timeMs",t},{"point",q}});path.push_back({{"timeMs",extended_end},{"point",tail}});contact["path"]=std::move(path);
      std::vector<std::size_t> changed;for(std::size_t j=0;j<p.at("contacts").size();++j)if(rounded_candidate.at("contacts")[j]!=p.at("contacts")[j])changed.push_back(j);
      add(std::move(rounded_candidate),"eco-task-replan",changed);out.back().eco_window["releaseShoulder"]=true;out.back().eco_window["roundedSourceTurns"]=true;
    }
    std::map<std::string,const judgment::Tick*> ticks;for(const auto &t:s.ticks)ticks[t.id]=&t;
    const auto candidate_index=contact_index(candidate);
    for(const std::string finger:{"L.index","R.index"}){
      json ids=json::array();for(const auto &c:candidate.at("contacts"))if(c.at("finger")==finger&&c.at("startMs").get<double>()<=hi&&c.at("endMs").get<double>()>=lo)ids.push_back(c.at("id"));
      if(ids.empty())continue;
      json scope={{"finger",finger},{"startMs",lo},{"endMs",hi},{"contacts",ids}},detail;
      auto fit=window_recipe(s,candidate,report,scope,index,"safe-box-transit-amplitude-smoothing-eco-safety",0,phase,speed_limit,finger_route(candidate,finger),objects,ticks,detail);
      if(!fit){auto primary=detail;
        fit=window_recipe(s,candidate,report,scope,index,"safe-box-transit-amplitude-smoothing-eco-safety",0,phase,speed_limit,finger_route(candidate,finger),objects,ticks,detail,nullptr,nullptr,true);
        detail["primaryConstruction"]=std::move(primary);detail["tightenedFallback"]=true;
      }
      if(audit){detail["releaseShoulderFit"]=true;detail["finger"]=finger;audit->push_back(detail);}
      if(fit)candidate=apply_recipe(candidate,*fit,candidate_index);
    }
    std::vector<std::size_t> changed;for(std::size_t i=0;i<p.at("contacts").size();++i)if(candidate.at("contacts")[i]!=p.at("contacts")[i])changed.push_back(i);
    add(std::move(candidate),"eco-task-replan",changed);
    out.back().eco_window["releaseShoulder"]=true;
  }
  // Both hands participate in the complete-window clock probes. Retain a
  // full phase after every last scoring duty, while removing unobserved tails
  // together so auxiliary-finger overlap has the same release headroom.
  {
    auto candidate=bare(p);std::vector<std::size_t> changed;
    for(std::size_t i=0;i<p.at("contacts").size();++i){const auto &c=p.at("contacts")[i];
      if(!base(c)||duties[c.at("id")].empty())continue;
      double last=c.at("startMs").get<double>()+8;
      for(auto h:duties[c.at("id")])last=std::max(last,h->at("timeMs").get<double>()+std::max(20.,phase)+4);
      if(last<lo||c.at("endMs").get<double>()>hi||last>=c.at("endMs").get<double>()-8)continue;
      auto &d=candidate["contacts"][i];json path=json::array();
      for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()<last)path.push_back(k);
      path.push_back({{"timeMs",last},{"point",at(c,last)}});d["endMs"]=last;d["path"]=std::move(path);changed.push_back(i);
    }
    if(changed.size()>1){
      // Frozen auxiliary contacts also constrain the outer spatial probes.
      // Move the edited base controller slightly toward its same-hand peer,
      // with the same boundary taper as the probe, reserving both axes before
      // replay rather than accepting an increased peak hand span afterwards.
      for(std::size_t i=0;i<candidate.at("contacts").size();++i){auto &c=candidate["contacts"][i];if(!base(c))continue;
        const double start=c.at("startMs"),end=c.at("endMs");if(end<=lo||start>=hi)continue;
        std::vector<const json*> peers;for(const auto &extra:p.at("contacts"))if(!base(extra)&&extra.at("finger").get<std::string>()[0]==c.at("finger").get<std::string>()[0]&&extra.at("startMs").get<double>()<end&&extra.at("endMs").get<double>()>start)peers.push_back(&extra);
        if(peers.empty())continue;
        const auto frozen=c;const double a=std::max(lo,start),b=std::min(hi,end),ramp=std::min((b-a)/2,40.);
        if(ramp<=0)continue;
        std::set<double> clocks;for(const auto &k:c.at("path"))clocks.insert(k.at("timeMs").get<double>());clocks.insert({a,b,a+ramp,b-ramp});
        json path=json::array();for(double t:clocks){auto q=at(frozen,t);double weight=0;
          if(t>=a&&t<=b){weight=1;if(a>start)weight=std::min(weight,(t-a)/ramp);if(b<end)weight=std::min(weight,(b-t)/ramp);}
          for(auto peer:peers)if(t>=peer->at("startMs").get<double>()&&t<=peer->at("endMs").get<double>()){
            auto target=at(*peer,t);for(int axis=0;axis<2;++axis){double delta=target[axis]-q[axis],reserve=(axis?2.5:1.9)/8.5*.1+.002;q[axis]+=std::copysign(std::min(std::abs(delta),reserve),delta)*weight;}
          }
          path.push_back({{"timeMs",t},{"point",q}});
        }
        c["path"]=std::move(path);if(std::find(changed.begin(),changed.end(),i)==changed.end())changed.push_back(i);
      }
      add(std::move(candidate),"eco-task-replan",changed);
    }
  }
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
    if(duties[c.at("id")].empty())continue;
    double first=1e30,last=-1e30;for(auto h:duties[c.at("id")]){double t=h->at("timeMs");first=std::min(first,t);last=std::max(last,t);}
    // A short moving Source first observed at the down boundary needs real
    // entry room for the coherent positive phase. Extend the episode within
    // the ECO buffer, then rebuild its observed continuous duties. Native
    // replay and TA still decide whether this calendar is usable.
    if(c.at("pressSource").is_null()&&first-a<=phase+5&&a>=lo&&b<=hi){
      const json *initial=nullptr;for(auto h:duties[c.at("id")])if(h->at("timeMs").get<double>()==first){initial=h;break;}
      if(initial){const auto &o=*objects.at(initial->at("source"));
        double edge=std::max(lo,o.time+2);
        if(j)edge=std::max(edge,p.at("contacts")[ordered[j-1]].at("endMs").get<double>()+4);
        if(o.kind=="arc"&&o.end-a<30&&a-o.time>=15&&edge<a){
          std::map<double,Point> knots;knots[edge]=s.target(o,first);knots[b]=at(c,b);
          auto terminal=s.target(o,o.end),initial_point=s.target(o,first);
          for(int axis=0;axis<2;++axis){double delta=initial_point[axis]-terminal[axis];double radius=(axis?2.5:1.9)/8.5;
            terminal[axis]+=std::clamp(delta,-radius*.3,radius*.3);
            knots[edge][axis]+=std::clamp(delta,-radius*.05,radius*.05);}
          knots[o.end]=terminal;
          auto candidate=bare(p);auto &next=candidate["contacts"][i];next["startMs"]=edge;next["path"]=json::array();
          for(const auto &[t,q]:knots)next["path"].push_back({{"timeMs",t},{"point",q}});
          add(std::move(candidate),"eco-clock-relax",{i});
        }
      }
    }
    for(bool tail:{true,false}){
      if(!tail&&!c.at("pressSource").is_null())continue;
      double edge=tail?std::max(a+8,last+phase+2):std::min(b-8,first-phase-2);
      if(edge<lo||edge>hi||(tail?(b<lo||b>hi):(a<lo||a>hi)))continue;
      if(tail?!(last+std::max(50.,phase)<b-8):!(first-std::max(50.,phase)>a+8))continue;
      auto candidate=bare(p);auto &d=candidate["contacts"][i];json path=json::array();double start=tail?a:edge,end=tail?edge:b;
      auto idle_point=[&](double t){return at(c,tail?std::min(t,last):std::max(t,first));};
      path.push_back({{"timeMs",start},{"point",idle_point(start)}});for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()>start&&k.at("timeMs").get<double>()<end){auto knot=k;knot["point"]=idle_point(k.at("timeMs"));path.push_back(knot);}path.push_back({{"timeMs",end},{"point",idle_point(end)}});
      d["startMs"]=start;d["endMs"]=end;d["path"]=std::move(path);add(std::move(candidate),"eco-clock-relax",{i});
    }
  }
  // A transit near an authorization edge may need the ECO buffer to stay
  // outside the opposite color under phase shifts. Refit the actual source
  // duties there, retaining the real exterior path and full replay admission.
  json members=json::array();for(const auto &c:p.at("contacts"))if(c.at("finger")==bad&&c.at("startMs").get<double>()<=hi&&c.at("endMs").get<double>()>=lo)members.push_back(c.at("id"));
  json expanded={{"finger",bad},{"startMs",lo},{"endMs",hi},{"contacts",members}};
  std::map<std::string,const judgment::Tick*> ticks;for(const auto &t:s.ticks)ticks[t.id]=&t;
  for(int clock:{0,-1,1,2,3}){
    const std::string family=clock>=2?"safe-box-ta-clock-eco-clock-relax":clock?"safe-box-transit-transition-widening":"safe-box-transit-amplitude-smoothing";
    json local_detail;if(audit)audit->push_back({{"region",index},{"family",family},{"clockVariant",clock},{"ecoConstruction",true}});
    json &detail=audit?audit->back():local_detail;
    bool tightened_fit=false;
    auto fit=window_recipe(s,p,report,clock==3?region:expanded,index,family,clock>=2?0:clock,phase,speed_limit,finger_route(p,bad),objects,ticks,detail);
    if(!fit){auto primary=detail;tightened_fit=true;
      fit=window_recipe(s,p,report,clock==3?region:expanded,index,family,clock>=2?0:clock,phase,speed_limit,finger_route(p,bad),objects,ticks,detail,nullptr,nullptr,true);
      detail["primaryConstruction"]=std::move(primary);detail["tightenedFallback"]=true;
    }
    if(!fit)continue;auto candidate=apply_recipe(p,*fit,contact_index(p));std::vector<std::size_t> changed;
    const auto next_index=contact_index(candidate);
    for(std::size_t i=0;i<p.at("contacts").size();++i){const auto &c=p.at("contacts")[i];auto next=next_index.find(c.at("id"));if(next==next_index.end()||candidate.at("contacts")[next->second]!=c)changed.push_back(i);}
    if(!changed.empty()){
      add(std::move(candidate),"eco-task-replan",changed);
      out.back().eco_window["boxFamily"]=family;
      out.back().eco_window["boxClockVariant"]=clock>=2?0:clock;
      out.back().eco_window["boxOriginalRegion"]=clock==3;
      out.back().eco_window["tightenedFallback"]=tightened_fit;
    }
  }
  // Lazy, fail-only joint calendars. The primary candidates above are all
  // tried first; materialize a paired Source-clock fit only after they fail.
  // Opposite colored duties can require different early/late scoring clocks.
  for(bool conservative:{false,true})for(auto clocks:std::vector<std::array<int,2>>{{0,0},{-1,1},{1,-1},{-1,-1},{1,1},{0,-1},{0,1},{-1,0},{1,0}}){
    Recipe r;r.family="eco-task-replan";r.first=index;r.targets={index};r.time=lo;r.end_time=hi;r.id=region.at("contacts").front();r.eco=bare(p);
    r.eco_window={{"startMs",lo},{"endMs",hi},{"finger",bad},{"region",region},{"contacts",json::array()},{"jointClockVariants",clocks},{"conservativeOpposite",conservative}};
    out.push_back(std::move(r));
  }
  return out;
}


// Register the complete physical support of an endpoint edit. A free transfer
// has no stored air knot; its entire adjacent interval moves with that endpoint.
json register_transfer_support(json window,const json &baseline,const json &candidate,double lo,double hi){
  const auto old_index=contact_index(baseline),new_index=contact_index(candidate);
  double registered_lo=lo,registered_hi=hi;
  // Compare the cumulative transaction with its original physical input.
  // A later hand assignment can expose a previously edited endpoint across
  // the edge of this window. Register that entire real free transfer in
  // both calendars, even when the endpoint itself lies just outside lo/hi.
  for(const auto *plan:{&baseline,&candidate})for(const std::string finger:{"L.index","R.index"}){
    std::vector<const json*> ordered;for(const auto &c:plan->at("contacts"))if(c.at("finger")==finger)ordered.push_back(&c);
    std::stable_sort(ordered.begin(),ordered.end(),[](auto x,auto y){return x->at("startMs")<y->at("startMs");});
    auto changed_endpoint=[&](const json &c,bool front){
      const auto oi=old_index.find(c.at("id")),ni=new_index.find(c.at("id"));
      if(oi==old_index.end()||ni==new_index.end())return true;
      const auto &old=baseline.at("contacts").at(oi->second),&next=candidate.at("contacts").at(ni->second);
      const char *clock=front?"startMs":"endMs";
      return old.at("finger")!=next.at("finger")||old.at(clock)!=next.at(clock)||
        distance((front?old.at("path").front():old.at("path").back()).at("point"),
                 (front?next.at("path").front():next.at("path").back()).at("point"))>eps;
    };
    for(std::size_t i=1;i<ordered.size();++i){const auto &left=*ordered[i-1],&right=*ordered[i];
      const double a=left.at("endMs"),b=right.at("startMs");
      if(b<a||a>hi||b<lo||(!changed_endpoint(left,false)&&!changed_endpoint(right,true)))continue;
      registered_lo=std::min(registered_lo,a);registered_hi=std::max(registered_hi,b);
    }
  }
  window["startMs"]=registered_lo;window["endMs"]=registered_hi;window["windowMs"]={registered_lo,registered_hi};return window;
}

// Reserve the coherent spatial envelope against frozen same-hand extras.
// This constructs another candidate only; unchanged admission measures its
// actual pair span, coordination, scoring and every final-plan probe.
json reserve_extra_span(json candidate,double lo,double hi){
  for(auto &c:candidate["contacts"]){
    if(!base(c))continue;
    const double start=c.at("startMs"),end=c.at("endMs"),a=std::max(lo,start),b=std::min(hi,end);
    if(b<=a)continue;
    std::vector<json> peers;for(const auto &extra:candidate.at("contacts"))
      if(!base(extra)&&extra.at("finger").get<std::string>()[0]==c.at("finger").get<std::string>()[0]&&extra.at("startMs").get<double>()<b&&extra.at("endMs").get<double>()>a)peers.push_back(extra);
    if(peers.empty())continue;
    const auto old=c;const double ramp=std::min((b-a)/2,40.);
    std::set<double> clocks{a,b,a+ramp,b-ramp};
    for(const auto &k:c.at("path"))clocks.insert(k.at("timeMs").get<double>());
    for(const auto &peer:peers)for(const auto &k:peer.at("path"))if(k.at("timeMs").get<double>()>a&&k.at("timeMs").get<double>()<b)clocks.insert(k.at("timeMs").get<double>());
    json path=json::array();
    for(double t:clocks){auto q=at(old,t);double weight=0;
      if(t>=a&&t<=b){weight=1;if(a>start)weight=std::min(weight,(t-a)/ramp);if(b<end)weight=std::min(weight,(b-t)/ramp);}
      for(int axis=0;axis<2;++axis){double lower=1e30,upper=-1e30;bool active=false;
        for(const auto &peer:peers)if(t>=peer.at("startMs").get<double>()&&t<=peer.at("endMs").get<double>()){
          const auto target=at(peer,t);lower=std::min(lower,target[axis]);upper=std::max(upper,target[axis]);active=true;
        }
        if(active){double target=(lower+upper)/2,delta=target-q[axis],reserve=(axis?2.5:1.9)/8.5*.1+.002;
          q[axis]+=std::copysign(std::min(std::abs(delta),reserve),delta)*weight;
        }
      }
      path.push_back({{"timeMs",t},{"point",q}});
    }
    c["path"]=std::move(path);
  }
  return candidate;
}

// Try a path-only alternative when fixed auxiliary peers block a probe.
// Project local knots toward their baseline separation discs for every outer
// spatial/clock probe; the exact continuous full-plan gates remain authoritative.
json project_extra_span(json candidate,const json &baseline,double lo,double hi,double phase){
  const auto index=contact_index(baseline);
  const double dx=1.9/8.5*.1,dy=2.5/8.5*.1;
  for(auto &c:candidate["contacts"]){
    auto old=index.find(c.at("id"));if(!base(c)||old==index.end())continue;
    const auto &frozen=baseline.at("contacts").at(old->second);
    if(c.at("finger")!=frozen.at("finger")||c.at("startMs")!=frozen.at("startMs")||c.at("endMs")!=frozen.at("endMs"))continue;
    const double start=c.at("startMs"),end=c.at("endMs"),a=std::max(lo,start),b=std::min(hi,end);if(b<=a)continue;
    std::vector<const json*> peers;for(const auto &peer:baseline.at("contacts"))if(!base(peer)&&peer.at("finger").get<std::string>()[0]==c.at("finger").get<std::string>()[0]&&peer.at("startMs").get<double>()<b+phase&&peer.at("endMs").get<double>()>a-phase)peers.push_back(&peer);
    if(peers.empty())continue;
    const auto proposed=c;std::set<double> clocks{a,b};
    for(const auto *path:{&proposed,&frozen})for(const auto &k:path->at("path"))clocks.insert(k.at("timeMs").get<double>());
    for(auto peer:peers)for(const auto &k:peer->at("path"))for(double dt:{-phase,0.,phase}){double t=k.at("timeMs").get<double>()-dt;if(t>a&&t<b)clocks.insert(t);}
    json path=json::array();
    for(double t:clocks){if(t<start||t>end)continue;auto q=at(proposed,t);
      if(t>a&&t<b){const auto reference=at(frozen,t);
        for(int pass=0;pass<8;++pass)for(auto peer:peers)for(double dt:{-phase,0.,phase}){
          if(t+dt<peer->at("startMs").get<double>()||t+dt>peer->at("endMs").get<double>())continue;
          const auto target=at(*peer,t+dt);
          for(Point offset:std::array<Point,5>{{{0,0},{-dx,0},{dx,0},{0,-dy},{0,dy}}}){
            Point center{target[0]-offset[0],target[1]-offset[1]};double radius=distance(reference,center),length=distance(q,center);
            if(length>radius&&length>0)for(int axis=0;axis<2;++axis)q[axis]=center[axis]+(q[axis]-center[axis])*radius/length;
          }
        }
      }
      path.push_back({{"timeMs",t},{"point",q}});
    }
    c["path"]=std::move(path);
  }
  return candidate;
}

json restore_frozen_motion(json candidate,const json &baseline,const json &scope,const Recipe &recipe,const ContactIndex &index,const std::set<std::string> &moved){
  const auto indexed=region_index(scope);
  std::map<std::string,std::pair<double,double>> extent;for(const auto &c:baseline.at("contacts")){std::string f=c.at("finger");auto [i,fresh]=extent.try_emplace(f,std::make_pair(c.at("startMs").get<double>(),c.at("endMs").get<double>()));if(!fresh){i->second.first=std::min(i->second.first,c.at("startMs").get<double>());i->second.second=std::max(i->second.second,c.at("endMs").get<double>());}}
  for(const auto &id:moved){auto &c=candidate["contacts"].at(index.at(id));if(!base(c))continue;const auto &old=baseline.at("contacts").at(index.at(id));if(c==old)continue;
    auto editable=[&](double t){auto it=indexed.find(c.at("id"));if(it==indexed.end())return false;const auto span=extent.at(c.at("finger"));for(auto [a,b]:it->second)if((t>a&&t<b)||(t==a&&t==span.first)||(t==b&&t==span.second))return true;return false;};
    std::map<double,Point> knots;for(const auto &k:c.at("path")){double t=k.at("timeMs");knots[t]=editable(t)?k.at("point").get<Point>():at(old,t);}
    for(const auto &k:old.at("path")){double t=k.at("timeMs");if(t>=c.at("startMs").get<double>()&&t<=c.at("endMs").get<double>()&&!editable(t))knots[t]=k.at("point").get<Point>();}
    if(auto it=indexed.find(c.at("id"));it!=indexed.end())for(auto [a,b]:it->second)for(double t:{a,b})
      if(t>c.at("startMs").get<double>()&&t<c.at("endMs").get<double>()&&!editable(t))knots[t]=at(old,t);
    for(const auto &e:recipe.edits)if(e.id==c.at("id")){if(e.fixed_a)splice_knot(knots,e.a,at(old,e.a));if(e.fixed_b)splice_knot(knots,e.b,at(old,e.b));}
    json path=json::array();for(const auto &[t,q]:knots)path.push_back({{"timeMs",t},{"point",q}});c["path"]=std::move(path);
  }return candidate;
}

// Canonical frame rounding is useful inside a fitted edit, but its sub-nano
// changes must not turn unchanged context into a physical clock-probe window.
// Recover the caller's complete path outside the explicit edits, including
// earlier accepted transactions on the same long controller.
json restore_recipe_context(json candidate,const json &baseline,const Recipe &recipe,const ContactIndex &index,const std::set<std::string> &moved){
  for(const auto &id:moved){auto &c=candidate["contacts"].at(index.at(id));if(!base(c))continue;
    const auto &old=baseline.at("contacts").at(index.at(id));
    auto edited=[&](double t){for(const auto &e:recipe.edits)if(e.id==id&&t>=e.a&&t<=e.b)return true;return false;};
    std::map<double,Point> knots;
    for(const auto &k:c.at("path")){double t=k.at("timeMs");knots[t]=edited(t)?k.at("point").get<Point>():at(old,t);}
    for(const auto &k:old.at("path")){double t=k.at("timeMs");if(!edited(t)&&t>=c.at("startMs").get<double>()&&t<=c.at("endMs").get<double>())knots[t]=k.at("point").get<Point>();}
    json path=json::array();for(const auto &[t,q]:knots)path.push_back({{"timeMs",t},{"point",q}});c["path"]=std::move(path);
  }return candidate;
}

// Work in the Source-content frame. Keep topology/clocks and freeze both
// support endpoints; independent replay and coherent probes authorize a commit.
json ta_nudge(const Source &s,json candidate,json &windows,Budget &budget,const std::set<std::string> &allowed={},double maximum_support=160.){
  const auto cfg=judgment::definition("execution").at("motionReview").at("touchAreaStability");
  const double radius=cfg.at("radiusFraction"),threshold=cfg.at("minimumStability");
  std::map<std::string,const judgment::Object*> objects;for(const auto &o:s.objects)objects[o.id]=&o;
  std::map<std::string,const judgment::Tick*> ticks;for(const auto &t:s.ticks)ticks[t.id]=&t;
  std::size_t prev_below=std::size_t(-1);std::string prev_witness;
  for(int iteration=0;iteration<6;++iteration){
    repair_checkpoint();auto report=budget.replay(s,candidate,true);
    if(!allowed.empty()){json selected=json::array();for(const auto &h:report.at("judgmentHits"))if(allowed.count(h.at("contact")))selected.push_back(h);report["judgmentHits"]=std::move(selected);}
    auto failing=failing_touch_area_witnesses(s,candidate,report);
    const std::size_t cur_below=failing.size();
    if(cur_below==0)break;
    const std::string cur_witness=json(failing).dump();
    if(iteration>0&&cur_below==prev_below&&cur_witness==prev_witness)break;
    prev_below=cur_below;prev_witness=cur_witness;
    // Collect ALL below-threshold hits in one O(N) pass so one replay fixes a whole zigzag!
    std::vector<json> eligible;
    auto index=contact_index(candidate);
    for(auto &w:failing){
      auto it=index.find(w.at("contact"));if(it==index.end())continue;
      const auto &c=candidate.at("contacts").at(it->second);if(!base(c))continue;
      const auto &o=*objects.at(w.at("source"));
      if(o.kind=="arc"&&!arc_hand_candidate_allowed(s,o,c.at("finger"),w.at("witnessTimeMs")))continue;
      eligible.push_back(std::move(w));
    }
    if(eligible.empty())break;
    bool any_fitted=false;
    for(const auto &h:eligible){
      const auto &o=*objects.at(h.at("source"));
      auto &c=candidate["contacts"].at(index.at(h.at("contact")));
      json fit_rejections=json::object(),first_replay_failure;
      double hit=h.at("witnessTimeMs");
      // The chronological ledger may round an entry one ULP outside its
      // physical contact. Snap only that numerical sliver, not a real clock
      // discrepancy, before constructing a support at the actual down.
      const double begin=c.at("startMs"),end=c.at("endMs");
      if(hit<begin&&begin-hit<=eps)hit=begin;
      if(hit>end&&hit-end<=eps)hit=end;
      // A continuous judgment window can span an entire arc. A late best
      // witness may use the existing pair of bounded 40 ms supports, but
      // must not force TA-only edits beyond their 80 ms combined extent.
      if(maximum_support<=80.&&std::abs(hit-h.at("timeMs").get<double>())>80.)hit=std::clamp(h.at("timeMs").get<double>(),begin,end);
      double support=hit,lo=0,hi=0;
      auto before=c;bool fitted=false,has_before=false,has_after=false;
      for(const auto &other:candidate.at("contacts"))if(other.at("id")!=c.at("id")&&other.at("finger")==c.at("finger")){
        has_before|=std::abs(other.at("endMs").get<double>()-c.at("startMs").get<double>())<=eps;
        has_after|=std::abs(other.at("startMs").get<double>()-c.at("endMs").get<double>())<=eps;
      }
      const double phase=o.kind=="arc"&&(o.arc.x0!=o.arc.x1||o.arc.y0!=o.arc.y1)?judgment::definition("techniques").at("margin").at("phaseMs").get<double>():0.;
      const double speed=route_peak_speed_trigger()*(1-1e-6);
      for(double support_radius:{40.,80.,160.}){
      if(support_radius>maximum_support)break;
      support=hit;lo=std::max(c.at("startMs").get<double>(),support-support_radius);hi=std::min(c.at("endMs").get<double>(),support+support_radius);
      if(maximum_support<=80.){lo=std::max(lo,h.at("timeMs").get<double>()-80.);hi=std::min(hi,h.at("timeMs").get<double>()+80.);}
      std::vector<double> shifts{0.,4.,8.,12.,-4.,-8.,-12.,16.,-16.,18.,-18.,20.,-20.};
      for(auto w:s.windows(*ticks.at(h.at("judgment"))))shifts.push_back((w[0]+w[1])/2-support);
      if(o.kind=="tap"||o.kind=="sky")shifts={0.};
      for(double shift:shifts){
        const double center=support+shift;
        bool scores=false;for(auto w:s.windows(*ticks.at(h.at("judgment"))))scores|=center>=w[0]&&center<=w[1];
        if(!scores||!s.present(o,center)||center<lo||center>hi)continue;
        if((s.present(o,center-phase)&&center-phase<lo)||(s.present(o,center+phase)&&center+phase>hi))continue;
        std::map<double,Point> knots;knots[lo]=at(before,lo);knots[hi]=at(before,hi);
        for(const auto &k:before.at("path"))if(k.at("timeMs").get<double>()>lo&&k.at("timeMs").get<double>()<hi)knots[k.at("timeMs")]=k.at("point").get<Point>();
        for(double dt:{-phase,0.,phase})if(s.present(o,center+dt)&&center+dt>=lo&&center+dt<=hi)knots[center+dt]=at(before,center+dt);
        // Resolve the real release/acquisition edge instead of interpolating
        // from a gray box through the instant it becomes colored again.
        if(o.kind=="arc")for(auto oi:s.arc_objects)for(double edge:{s.objects[oi].time,s.objects[oi].end})for(double dt:{-1e-5,1e-5}){
          double t=edge+dt;if(t>lo&&t<hi)knots[t]=at(before,t);
        }
        std::vector<WindowNode> nodes;
        for(const auto &[t,q]:knots){WindowNode n;n.time=t;n.point=q;
          if((t==center-phase||t==center||t==center+phase)&&s.present(o,t)){
            // Use the TA ruler's actual axes, including ground half-width and
            // width-scaled sky taps, at the actual discrete judgment clock.
            auto q=s.target(o,t);const double rx=1.9/8.5,ry=2.5/8.5;
            const bool ground=o.kind=="tap"||o.kind=="hold";
            const double hx=ground?.25:rx*(o.kind=="sky"?o.width:1.);
            Point low{q[0]-hx*(1-radius)+1e-4,ground?-1e30:q[1]-ry*(1-radius)+1e-4};
            Point high{q[0]+hx*(1-radius)-1e-4,ground?(1+4.5*.4)/8.5-ry*radius-1e-4:q[1]+ry*(1-radius)-1e-4};
            if(!ground&&q[1]<=5.5/8.5&&q[1]+ry>=5.5/8.5)high[1]=1e30;
            intersect(n,low,high);
          }
          // A TA correction must not smooth a formerly exclusive knot into
          // the other hand's Arc box. In particular, keep the exit corridor
          // after the scored color ends; a tiny upward fit can otherwise
          // acquire the overlapping opposite color at that exact boundary.
          for(auto oi:s.arc_objects){const auto &other=s.objects[oi];
            if(other.auxiliary||arc_hand_candidate_allowed(s,other,c.at("finger"),t)||!s.present(other,t))continue;
            preserve_exclusive_side(n,q,s.target(other,t));
          }
          if((t==lo&&(lo>c.at("startMs").get<double>()||has_before))||(t==hi&&(hi<c.at("endMs").get<double>()||has_after))){n.low=n.high=q;n.fixed=true;}
          nodes.push_back(n);
        }
        bool reachable=true;
        for(auto &n:nodes)for(int axis=0;axis<2;++axis){
          if(n.low[axis]>n.high[axis])reachable=false;
          else n.point[axis]=std::clamp(n.point[axis],n.low[axis],n.high[axis]);
        }
        if(!reachable){fit_rejections["source-boxes"]=fit_rejections.value("source-boxes",0)+1;continue;}
        // Changing a real down/up point also changes the adjacent unobserved
        // transfer. Keep that transfer's old distance bound while fitting the
        // TA rectangle, so a local correction cannot speed up normal motion.
        auto transfer_endpoint=[&](WindowNode &n,bool entry){
          if(n.fixed)return true;
          const json *peer=nullptr;
          for(const auto &other:candidate.at("contacts")){
            if(other.at("id")==c.at("id")||other.at("finger")!=c.at("finger"))continue;
            if(entry&&other.at("endMs").get<double>()<begin-eps&&(!peer||other.at("endMs").get<double>()>peer->at("endMs").get<double>()))peer=&other;
            if(!entry&&other.at("startMs").get<double>()>end+eps&&(!peer||other.at("startMs").get<double>()<peer->at("startMs").get<double>()))peer=&other;
          }
          if(!peer)return true;
          Point anchor=at(*peer,entry?peer->at("endMs").get<double>():peer->at("startMs").get<double>());
          const double radius=distance(anchor,at(before,entry?begin:end));
          if(distance(anchor,n.point)>radius){
            Point inside;for(int d=0;d<2;++d)inside[d]=std::clamp(anchor[d],n.low[d],n.high[d]);
            if(distance(anchor,inside)>radius)return false;
            const auto outside=n.point;double a=0,b=1;
            for(int pass=0;pass<64;++pass){double r=(a+b)/2;Point q;for(int d=0;d<2;++d)q[d]=outside[d]+r*(inside[d]-outside[d]);
              if(distance(anchor,q)<=radius)b=r;else a=r;
            }
            for(int d=0;d<2;++d)n.point[d]=outside[d]+b*(inside[d]-outside[d]);
          }
          n.low=n.high=n.point;n.fixed=true;return true;
        };
        if(lo==begin)reachable&=transfer_endpoint(nodes.front(),true);
        if(hi==end)reachable&=transfer_endpoint(nodes.back(),false);
        if(!reachable){fit_rejections["endpoint-transfer"]=fit_rejections.value("endpoint-transfer",0)+1;continue;}
        const auto box_nodes=nodes;
        // Reserve the other axis's actual displacement. Independent full-speed
        // axis bounds otherwise produce diagonal steps above the Euclidean
        // speed limit and discard feasible local TA corrections.
        auto axis_radius=[&](std::size_t i,int axis){
          double length=speed*(nodes[i].time-nodes[i-1].time)/1000;
          double other=nodes[i].point[1-axis]-nodes[i-1].point[1-axis];
          return std::sqrt(std::max(0.,length*length-other*other));
        };
        for(int axis=0;axis<2&&reachable;++axis){
          for(std::size_t i=1;i<nodes.size();++i){double r=axis_radius(i,axis);
            nodes[i].low[axis]=std::max(nodes[i].low[axis],nodes[i-1].low[axis]-r);
            nodes[i].high[axis]=std::min(nodes[i].high[axis],nodes[i-1].high[axis]+r);
          }
          for(std::size_t i=nodes.size()-1;i>0;--i){double r=axis_radius(i,axis);
            nodes[i-1].low[axis]=std::max(nodes[i-1].low[axis],nodes[i].low[axis]-r);
            nodes[i-1].high[axis]=std::min(nodes[i-1].high[axis],nodes[i].high[axis]+r);
          }
          for(std::size_t i=0;i<nodes.size();++i){double low=nodes[i].low[axis],high=nodes[i].high[axis];
            if(i){double r=axis_radius(i,axis);low=std::max(low,nodes[i-1].point[axis]-r);high=std::min(high,nodes[i-1].point[axis]+r);}
            if(low>high){reachable=false;break;}nodes[i].point[axis]=std::clamp(nodes[i].point[axis],low,high);
          }
        }
        if(!reachable){
          // Axis propagation reserves the other axis's old displacement.
          // Both axes may move together in a feasible diagonal correction;
          // retry the original boxes against Euclidean speed discs instead.
          nodes=box_nodes;reachable=true;
          for(const auto &n:nodes)for(int axis=0;axis<2;++axis)reachable&=n.low[axis]<=n.high[axis];
          if(!reachable)continue;
          for(int pass=0;pass<96;++pass){repair_checkpoint();for(int reverse:{0,1})for(std::size_t j=0;j<nodes.size();++j){
            const auto i=reverse?nodes.size()-1-j:j;auto &n=nodes[i];
            for(int side:{-1,1}){if((side<0&&i==0)||(side>0&&i+1==nodes.size()))continue;
              const auto k=side<0?i-1:i+1;const auto &other=nodes[k];
              const double r=speed*std::abs(n.time-other.time)/1000,length=distance(n.point,other.point);
              if(length>r&&length>0)for(int axis=0;axis<2;++axis)n.point[axis]=other.point[axis]+(n.point[axis]-other.point[axis])*r/length;
              for(int axis=0;axis<2;++axis)n.point[axis]=std::clamp(n.point[axis],n.low[axis],n.high[axis]);
            }
          }}
        }
        // Minimize the actual time-weighted local motion inside the same
        // boxes. Retaining every old bend after a TA clamp can unnecessarily
        // increase fixed-input W even when the yellow repair saved motion.
        for(int pass=0;pass<24;++pass)for(int reverse:{0,1})for(std::size_t j=1;j+1<nodes.size();++j){
          const auto i=reverse?nodes.size()-1-j:j;auto &n=nodes[i];if(n.fixed)continue;
          const double left=n.time-nodes[i-1].time,right=nodes[i+1].time-n.time;
          if(left<=0||right<=0)continue;
          for(int d=0;d<2;++d)n.point[d]=std::clamp((right*nodes[i-1].point[d]+left*nodes[i+1].point[d])/(left+right),n.low[d],n.high[d]);
        }
        bool valid=true;for(std::size_t i=0;i<nodes.size();++i){const auto &n=nodes[i];
          for(int d=0;d<2;++d)valid&=n.point[d]>=n.low[d]-1e-10&&n.point[d]<=n.high[d]+1e-10;
          if(i)valid&=distance(n.point,nodes[i-1].point)*1000/(n.time-nodes[i-1].time)<=route_peak_speed_trigger()+eps;
        }
        if(!valid)continue;
        std::map<double,Point> path;for(const auto &k:before.at("path"))if(k.at("timeMs").get<double>()<lo||k.at("timeMs").get<double>()>hi)path[k.at("timeMs")]=k.at("point").get<Point>();
        for(const auto &n:nodes)path[n.time]=n.fixed?n.point:quantized(n.point);
        c["path"]=json::array();for(const auto &[t,q]:path)c["path"].push_back({{"timeMs",t},{"point",q}});
        auto local=review_route_motion(json{{"contacts",json::array({c})}});bool yellow=false;
        for(const auto &r:local.at("yellowRegions"))yellow|=r.at("startMs").get<double>()<=hi&&r.at("endMs").get<double>()>=lo;
        if(yellow){c=before;continue;}
        if(touch_area_stability(s,o,at(c,center),center,radius)<threshold){c=before;continue;}
        // A TA fit can move a continuous witness outside another scoring
        // window. Try the remaining clocks/supports instead of returning the
        // first geometric fit only to lose it at the complete admission gate.
        const auto trial=budget.replay(s,candidate,true);
        if(!includes(hits(trial),hits(report))||!refinement_nominal_clean(trial)){
          fit_rejections["nominal-replay"]=fit_rejections.value("nominal-replay",0)+1;
          if(first_replay_failure.is_null())first_replay_failure={{"centerMs",center},{"startMs",lo},{"endMs",hi},{"issues",trial.at("issues")},{"ambiguities",trial.at("timelineAudit").at("ambiguities")}};
          c=before;continue;
        }
        fitted=true;break;
      }
      if(fitted)break;
      }
      if(fitted){any_fitted=true;
        if(maximum_support<=80.){
          // Two bounded 40 ms supports cover a wider fit while each audit
          // anchor remains within 40 ms of the actual baseline judgment.
          double actual=h.at("timeMs"),split=std::clamp(actual,lo,hi);
          for(auto span:std::vector<std::pair<double,double>>{{lo,split},{split,hi}})if(span.second>span.first){
            double anchor=std::clamp((span.first+span.second)/2,std::max(span.first,actual-40.),std::min(span.second,actual+40.));
            windows.push_back({{"contact",c.at("id")},{"finger",c.at("finger")},{"startMs",span.first},{"endMs",span.second},{"hitTimeMs",anchor}});
          }
        }else windows.push_back({{"contact",c.at("id")},{"finger",c.at("finger")},{"startMs",lo},{"endMs",hi},{"hitTimeMs",support}});
      }
      else{c=before;candidate["taNudgeFailure"]=h;candidate["taNudgeFailure"]["fitRejections"]=fit_rejections;if(!first_replay_failure.is_null())candidate["taNudgeFailure"]["firstReplayFailure"]=first_replay_failure;}
    }
    if(!any_fitted)break;
  }
  return candidate;
}

}

json refine_trajectory(const Source &s,const json &input,const json &options){
  MotionFrame motion_frame(s);
  const auto settings=judgment::definition("execution").at("search").at("trajectoryRelaxation");
  std::string strength=options.value("strength",std::string("normal"));
  if(!settings.at("budgets").contains(strength))throw std::invalid_argument("Unknown trajectory refinement strength");
  const auto limits=settings.at("budgets").at(strength);
  const int replay_limit=4*limits.at("maximumReplayChecks").get<int>()*std::clamp(options.value("workScale",1),1,16);
  Budget budget{std::clamp(options.value("maximumReplayChecks",replay_limit),0,replay_limit),0};
  int window_rounds=0;int eco_rounds=std::clamp(options.value("ecoRoundsUsed",0),0,8);json eco_moves=options.value("appliedEcoMoves",json::array()),unreachable_regions=json::array();
  json eco_attempts=json::array();
  if(!eco_moves.empty())eco_attempts=eco_moves.back().value("regionAttempts",json::array());
  if(eco_attempts.empty())for(const auto &move:eco_moves)if(move.contains("region"))eco_attempts.push_back(move.at("region"));
  auto overlapping=[](const json &a,const json &b){
    if(a.at("startMs").get<double>()>b.at("endMs").get<double>()||a.at("endMs").get<double>()<b.at("startMs").get<double>())return false;
    if(a.at("finger")==b.at("finger"))return true;
    for(const auto &id:a.at("contacts"))for(const auto &other:b.at("contacts"))if(id==other)return true;
    return false;
  };
  auto support_overlap=[](const json &a,const json &b){
    if(a.at("startMs").get<double>()>b.at("endMs").get<double>()||a.at("endMs").get<double>()<b.at("startMs").get<double>())return false;
    for(const auto &id:a.at("contacts"))for(const auto &other:b.at("contacts"))if(id==other)return true;
    return false;
  };
  auto overlapping_count=[&](const json &region,const json &prior,bool moves=false,bool supports=false){
    std::vector<const json*> connected{&region};std::vector<bool> used(prior.size(),false);
    for(std::size_t i=0;i<connected.size();++i)for(std::size_t j=0;j<prior.size();++j)if(!used[j]){
      const auto &r=moves?prior.at(j).at("region"):prior.at(j);
      if(supports?support_overlap(*connected[i],r):overlapping(*connected[i],r)){used[j]=true;connected.push_back(&r);}
    }
    return int(connected.size()-1);
  };
  std::vector<std::size_t> active_attempts;json ta_progress=nullptr;
  // Historical failed proofs describe the old physical input. They remain
  // in the audit, while each invocation searches its current checkpoint.
  // Committed ECO overlap/round caps below remain cumulative and unchanged.
  const auto attempt_begin=eco_attempts.size();json invocation_attempts=json::array();
  auto begin_attempt=[&](const json &region){
    const int count=overlapping_count(region,invocation_attempts);if(count>2)return false;
    for(std::size_t i=attempt_begin;i<eco_attempts.size();++i)if(!eco_attempts.at(i).value("attemptCompleted",true)&&overlapping(region,eco_attempts.at(i))){active_attempts.push_back(i);return true;}
    if(count>=2)return false;
    auto record=region;record["attemptCompleted"]=false;eco_attempts.push_back(record);invocation_attempts.push_back(record);active_attempts.push_back(eco_attempts.size()-1);return true;
  };
  auto complete_attempts=[&](){for(auto i:active_attempts)eco_attempts.at(i)["attemptCompleted"]=true;active_attempts.clear();};
  const bool fallback_only=options.value("ecoRoundsUsed",0)>=2&&eco_moves.empty();
  std::map<std::string,double> stage_seconds;
  int proposals=0,applied=0;auto started=std::chrono::steady_clock::now();json construction=json::array(),window_replans=json::array();json audit=json::array(),initial_metrics=nullptr,final_metrics=nullptr;auto best=input;bool completed=true,mirror_checked=false;int release_changes=0;json local_scope=json::array(),caller_scope=json::array(),original_caller_scope=json::array();bool red_complete=false,yellow_complete=false,search_started=false;
  auto timed=[&](const char *stage,auto &&function){
    struct Timer{double &seconds;std::chrono::steady_clock::time_point begin=std::chrono::steady_clock::now();~Timer(){seconds+=std::chrono::duration<double>(std::chrono::steady_clock::now()-begin).count();}} timer{stage_seconds[stage]};
    return function();
  };
  auto finish=[&](const char *status){if(!eco_moves.empty())eco_moves.back()["regionAttempts"]=eco_attempts;if(!construction.empty()&&construction.back().value("status",std::string())=="constructing")construction.back()["status"]="interrupted";best["trajectoryRefinement"]={{"method","local-yellow-trajectory-refinement/3"},{"status",status},{"completed",completed&&red_complete&&yellow_complete},{"searchCompleted",completed&&search_started},{"redLineClear",red_complete},{"yellowLineClear",yellow_complete},{"strength",strength},{"appliedTransactions",applied},{"nominalProposals",proposals},{"replayChecks",budget.replays},{"maximumReplayChecks",std::max(1,budget.limit)},{"nativeReplayCalls",budget.native_calls},{"cachedReplayChecks",budget.cache_hits},{"audit",audit},{"candidateConstruction",construction},{"elapsedSeconds",std::chrono::duration<double>(std::chrono::steady_clock::now()-started).count()},{"stageSeconds",stage_seconds},{"nativeReplaySeconds",budget.total_replay_seconds},{"peakNativeReplaySeconds",budget.peak_replay_seconds},{"inputMetrics",initial_metrics},{"outputMetrics",final_metrics},{"ecoRoundsTriggered",eco_rounds},{"regionAttempts",eco_attempts},{"unreachableRegionsDetected",unreachable_regions},{"appliedEcoMoves",eco_moves},{"ecoAudit",{{"ecoRoundsTriggered",eco_rounds},{"unreachableRegionsDetected",unreachable_regions},{"appliedEcoMoves",eco_moves},{"windowReplans",window_replans}}},{"fixedTopology",eco_moves.empty()},{"fixedDownClocks",eco_moves.empty()},{"normalMotionFrozen",true},{"windowSelection","idle-boundary-dependency-closure"},{"taPolishWindows",best.value("taPolishWindows",json::array())},{"localShapeExemptions",caller_scope},{"constructionScope",local_scope},{"constructionScopeGridMs",eps},{"operators",{"stationary-placement","amplitude-smoothing","transition-widening"}},{"releaseChanges",release_changes},{"clockProbeScope",robustness_settings().value("localRefinementProbes",false)?"Actual cumulative edited motion windows only; coherent shift with monotone boundary taper, both orientations, inner nominal replay only":"Global coherent shifts, both orientations, inner nominal replay only; independent endpoint stress disabled"},{"baselineMirrorChecked",mirror_checked},{"acceptedTransactionsHaveMirroredFullReplay",true},{"absoluteRobustnessClaim",false},{"globalOptimalityClaim",false},{"difficultyFeedback",false},{"motionUnit","analyzer coordinate squared per second; free transfers are lower bounds"}};if(!ta_progress.is_null())best["trajectoryRefinement"]["taProgress"]=ta_progress;return best;};
  if(!settings.at("enabled").get<bool>())return finish("disabled-by-rule");
  if(!s.issues.empty())return finish("unsupported-source");
  if(input.at("contacts").empty())return finish("empty-plan");
  if(budget.limit==0){completed=false;return finish("work-budget-exhausted");}
  const double maximum_seconds=std::min(settings.at("maximumSeconds").get<double>(),options.value("maximumSeconds",settings.at("maximumSeconds").get<double>()));
  RepairBudget deadline(std::max(0.,std::min(maximum_seconds,std::chrono::duration<double>(solve_deadline-std::chrono::steady_clock::now()).count())));
  try {
    auto original=bare(input);auto nominal=budget.replay(s,original);
    best["report"]=nominal;
    if(nominal.at("status")!="valid"||!nominal.at("timelineAudit").at("ambiguities").empty())return finish("requires-unambiguous-legal-input");
    auto input_policy=finger_policy(s,best,finger_necessity(s));
    auto motion=review_route_motion(best);caller_scope=heuristic_repair_windows(best,motion.at("yellowRegions"),settings.at("windowHeuristic"));red_complete=input_policy.value("accepted",false)&&input_policy.value("fingerScopeSupported",false);yellow_complete=motion.at("yellowLineClear");
    original_caller_scope=eco_moves.empty()?caller_scope:eco_moves.front().value("originalCallerScope",json::array());
    const auto burst_windows=idle_index_burst_windows(s,best);
    for(const auto &w:burst_windows)caller_scope.push_back(w);
    auto polish_clear=[&](){
      const auto before_ta=measure_touch_area_stability(s,best,nominal);
      if(before_ta.at("belowThresholdCount")==0)return;
      Reflection reflection(s);bool flip=source_search_mirror(s);const auto &cs=flip?*reflection.source:s;
      auto canonical=flip?reflection.plan(best):bare(best);
      auto n=finger_necessity(s),mn=finger_necessity(*reflection.source);
      auto r=reference(s,best,nominal,n);auto old_b=reflection.plan(best);auto old_br=budget.replay(*reflection.source,old_b);auto mr=reference(*reflection.source,old_b,old_br,mn);
      const auto before_mirror_ta=measure_touch_area_stability(*reflection.source,old_b,old_br);
      const auto original_index=contact_index(best);
      // Keep every TA-only support within the independent audit bounds;
      // the wider fit is split into two authorized hit-centered supports.
      for(double support:{40.,80.}){
        json windows=json::array();
        auto next=ta_nudge(cs,canonical,windows,budget,{},support);
        const auto first_failure=next.value("taNudgeFailure",json());
        auto opposite=flip?reflection.plan(next,true):reflection.plan(next);json other_windows=json::array();
        opposite=ta_nudge(flip?s:*reflection.source,std::move(opposite),other_windows,budget,{},support);
        const auto second_failure=opposite.value("taNudgeFailure",json());
        next=flip?reflection.plan(opposite):reflection.plan(opposite,true);
        for(auto w:other_windows){auto f=w.at("finger").get<std::string>();f[0]=f[0]=='L'?'R':'L';w["finger"]=f;windows.push_back(std::move(w));}
        audit.push_back({{"family","ta-polish"},{"status","rejected"},{"reason","construction"},{"windows",windows},{"failure",first_failure},{"mirrorFailure",second_failure}});
        if(windows.empty())continue;
        auto a=flip?reflection.plan(next,true):next;
        // Undo round-trip reflection noise at unchanged knots, especially on
        // sub-microsecond baseline segments outside the authorized supports.
        for(auto &c:a["contacts"]){const auto &old=best.at("contacts").at(original_index.at(c.at("id")));
          const auto &old_path=old.at("path");
          for(auto &k:c["path"]){double t=k.at("timeMs");auto it=std::lower_bound(old_path.begin(),old_path.end(),t,[](const json &k,double time){return k.at("timeMs").get<double>()<time;});
            if(it!=old_path.end()&&it->at("timeMs")==k.at("timeMs")&&distance(it->at("point"),k.at("point"))<=1e-12)k["point"]=it->at("point");
          }
        }
        auto b=reflection.plan(a);
        auto ar=budget.replay(s,a),br=budget.replay(*reflection.source,b);
        audit.back()["reason"]="no-TA-progress";audit.back()["ta"]=measure_touch_area_stability(s,a,ar);
        const auto mirror_ta=measure_touch_area_stability(*reflection.source,b,br);audit.back()["mirrorTa"]=mirror_ta;
        const auto old_bad=before_ta.at("belowThresholdCount").get<std::size_t>(),old_mirror_bad=before_mirror_ta.at("belowThresholdCount").get<std::size_t>();
        const auto bad=audit.back()["ta"].at("belowThresholdCount").get<std::size_t>(),mirror_bad=mirror_ta.at("belowThresholdCount").get<std::size_t>();
        if(bad>old_bad||mirror_bad>old_mirror_bad||(bad==old_bad&&mirror_bad==old_mirror_bad))continue;
        // Unchanged unstable hits may remain for a later Source-role repair.
        // Every edited hit/phase still meets the original TA floor, and every
        // unedited judgment retains its old stability in both orientations.
        audit.back()["reason"]="touch-area-ledger";json ta_reason;
        if(!refinement_touch_area_admitted(s,best,nominal,a,ar,&ta_reason)||!refinement_touch_area_admitted(*reflection.source,old_b,old_br,b,br,&ta_reason)){audit.back()["witness"]=ta_reason;continue;}
        audit.back()["taProgress"]={{"beforeBelowThresholdCount",old_bad},{"afterBelowThresholdCount",bad},{"beforeMirrorBelowThresholdCount",old_mirror_bad},{"afterMirrorBelowThresholdCount",mirror_bad},{"partial",bad!=0||mirror_bad!=0}};
        auto motion=review_route_motion(a);
        audit.back()["reason"]="motion";if(!motion.at("yellowLineClear").get<bool>()||motion.at("route").at("peakSpeed").get<double>()>route_peak_speed_trigger()+eps)continue;
        audit.back()["reason"]="nominal-replay";json reason; if(!admission(s,a,ar,r,n,&reason)||!admission(*reflection.source,b,br,mr,mn,&reason)){audit.back()["witness"]=reason;continue;}
        auto scope=changed_motion_windows(best,a),mscope=changed_motion_windows(old_b,b);
        bool probes_ok=true;
        for(auto d:coherent_offsets()){
          if(flip)d[0]=-d[0];
          auto md=d;md[0]=-md[0];
          auto probe_ok=[&](const Source &src,const json &candidate,const json &baseline,const json &windows,PhysicalOffset offset,const Reference &ref,const Necessity &need){
            auto x=coherent_local_perturb(candidate,windows,offset);auto xr=budget.replay(src,x,true);
            if(admission(src,x,xr,ref,need,&reason)&&refinement_nominal_clean(xr))return true;
            auto bx=coherent_local_perturb(baseline,windows,offset);auto bxr=budget.replay(src,bx,true,true);
            return failed_probe_non_regression(xr,bxr,&reason);
          };
          audit.back()["reason"]="coherent-probe";
          if(!probe_ok(s,a,best,scope,d,r,n)||!probe_ok(*reflection.source,b,old_b,mscope,md,mr,mn)){
            audit.back()["witness"]=reason;audit.back()["offset"]=d;probes_ok=false;break;
          }
        }
        if(!probes_ok)continue;
        auto committed=best;committed["contacts"]=a.at("contacts");committed["report"]=ar;committed["measurements"]=demands(s,a);
        committed["fingerPolicy"]=finger_policy(s,committed,n);final_metrics=summary(metrics(s,a));best=std::move(committed);
        for(auto &w:windows)if(flip){auto f=w.at("finger").get<std::string>();f[0]=f[0]=='L'?'R':'L';w["finger"]=f;}
        best["taPolishWindows"]=windows;ta_progress=audit.back().at("taProgress");mirror_checked=true;++applied;audit.back()["status"]="accepted";audit.back().erase("reason");
        return;
      }
    };
    if(red_complete&&yellow_complete&&measure_touch_area_stability(s,best,nominal).at("belowThresholdCount")!=0){
      // TA recovery has its own bounded supports and complete admission.
      // Idle-index burst exploration must not consume its replay budget.
      search_started=true;polish_clear();return finish(applied?"refined":"no-clearing-local-candidate");
    }
    if(red_complete&&yellow_complete&&burst_windows.empty()){search_started=true;polish_clear();return finish(applied?"refined":"early-accept");}
    std::unique_ptr<Reflection> reflected_source;
    try {reflected_source=std::make_unique<Reflection>(s);}
    catch(const std::out_of_range &){return finish("unsupported-reflected-source-identity");}
    catch(const std::invalid_argument &){return finish("unsupported-reflected-source-identity");}
    const auto &reflection=*reflected_source;auto mirrored=reflection.plan(original);const Source &ms=*reflection.source;
    auto mn=budget.replay(ms,mirrored);
    mirror_checked=true;
    if(mn.at("status")!="valid"||!mn.at("timelineAudit").at("ambiguities").empty()){
      audit.push_back({{"family","reflected-input"},{"status","rejected"},{"issues",mn.at("issues")},{"ambiguities",mn.at("timelineAudit").at("ambiguities")}});
      return finish("requires-legal-reflected-input");
    }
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
    std::map<std::string,json> base_routes;for(const std::string f:{"L.index","R.index","L.thumb","R.thumb","L.middle","R.middle","L.ring","R.ring"})base_routes[f]=finger_route(best,f);
    for(auto &r:caller_scope)std::sort(r["contacts"].begin(),r["contacts"].end());
    auto canonical_finger=[&](const json &r){auto f=r.at("finger").get<std::string>();if(canonical_mirror)f[0]=f[0]=='L'?'R':'L';return f;};
    auto severity=[&](const json &r){double ratio=0;
      for(const auto &e:motion.at("yellowEvents"))if(e.at("finger")==r.at("finger")&&e.at("startMs").get<double>()<=r.at("endMs").get<double>()&&e.at("endMs").get<double>()>=r.at("startMs").get<double>())ratio=std::max(ratio,e.at("ratio").get<double>());
      return std::nearbyint(ratio*1e7)/1e7;
    };
    std::stable_sort(caller_scope.begin(),caller_scope.end(),[&](const json &a,const json &b){
      const double x=severity(a),y=severity(b);
      return std::tuple{x>10?0:1,-x,canonical_finger(a),a.at("startMs").get<double>(),a.at("endMs").get<double>()}<
             std::tuple{y>10?0:1,-y,canonical_finger(b),b.at("startMs").get<double>(),b.at("endMs").get<double>()};
    });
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
    RecipeMemo recipe_memo;bool probes_ready=false,eco_phase=false,fallback_phase=false,tightened_phase=false,exclusive_phase=false;
    bool short_arc_eco_attempted=false,short_arc_eco_active=false;std::set<std::string> tried,eco_attempted,checked_geometry,seed_retries;
    std::map<std::string,const judgment::Object*> short_arc_objects;for(const auto &o:proposal_source.objects)short_arc_objects[o.id]=&o;
    // A reconstruction region gets at most two independent proof rounds in
    // one invocation. TA-adjusted versions belong to their original round.
    // Keep failed regions across unrelated commits; a new call gets a fresh
    // budget and can reconsider its changed physical input.
    std::map<std::size_t,int> reconstruction_proofs;
    std::set<std::size_t> exhausted_reconstructions;
    std::map<std::string,json> rejected_local_windows;
    std::set<std::size_t> composition_excluded_targets;
    // A replay witness rejects this geometry, not every fit using the same
    // operator. Different selected clocks and sibling compositions must keep
    // their independent complete replay opportunity.
    auto window_signature=[&](const Recipe &r,std::size_t target){json edits=json::array();const auto &w=local_scope.at(target-1);for(const auto &e:r.edits)if(e.a>=w.at("startMs").get<double>()-eps&&e.b<=w.at("endMs").get<double>()+eps)edits.push_back({e.id,e.family,e.a,e.b,e.path});return json({target,edits}).dump();};
    auto remember_failure=[&](const Recipe &recipe,const json &failure){
      const json failures=failure.is_array()?failure:json::array({failure});
      for(const auto &item:failures){
      if(!item.contains("contact")||!item.contains("sampleTimeMs"))continue;
      for(auto target:recipe.targets){const auto &w=local_scope.at(target-1);bool member=false;for(const auto &id:w.at("contacts"))member|=id==item.at("contact");
        if(member){rejected_local_windows[window_signature(recipe,target)]=item;if(recipe.family=="composition")composition_excluded_targets.insert(target);}
      }
      }
    };json replan_audit=json::array();search_started=true;
    std::set<std::tuple<bool,bool,bool,bool,std::size_t,int,int,std::size_t>> searched_states;
    stage_seconds["setup"]=std::chrono::duration<double>(std::chrono::steady_clock::now()-started).count();
    try {while(proposals<(limits.at("maximumNominalProposals").get<int>()*std::clamp(options.value("workScale",1),1,16))){
      repair_checkpoint();
      // A failed phase may advance to another phase or another region, but
      // cannot spend the watchdog rebuilding an already exhausted state.
      if(!searched_states.emplace(eco_phase,fallback_phase,tightened_phase,exclusive_phase,eco_attempted.size(),eco_rounds,window_rounds,tried.size()).second)break;
      std::optional<json> reconstruction_region;const int rounds_before=eco_rounds+window_rounds;auto proposal_report=canonical_mirror?mn:nominal;std::vector<Recipe> pool;
      const auto live_review=review_route_motion(canonical);
      auto late_short_arcs=[&](const json &region){json evidence=json::array();
        for(const auto &c:canonical.at("contacts")){
          if(!base(c)||c.at("finger")!=region.at("finger")||!c.at("pressSource").is_null()||c.at("sources").size()!=1||c.at("endMs")<region.at("startMs")||c.at("startMs")>region.at("endMs"))continue;
          auto oi=short_arc_objects.find(c.at("sources")[0].get<std::string>());if(oi==short_arc_objects.end())continue;const auto &o=*oi->second;
          if(o.kind!="arc"||o.auxiliary||o.ticks.size()!=1||o.end<=o.time||o.end-o.time>2*phase||c.at("startMs").get<double>()<=o.time)continue;
          bool room=false;double last=-1e30;for(auto w:proposal_source.windows(proposal_source.ticks[o.ticks.front()])){last=std::max(last,w[1]);room|=c.at("startMs").get<double>()+phase<=w[1];}
          if(room)continue;bool yellow=false,credited=false,other_credit=false;
          for(const auto &event:live_review.at("yellowEvents"))for(const auto &id:event.at("contacts"))yellow|=id==c.at("id");
          for(const auto &h:proposal_report.at("judgmentHits"))if(h.at("contact")==c.at("id")){credited|=h.at("source")==o.id&&arc_hand_candidate_allowed(proposal_source,o,c.at("finger"),h.at("timeMs"));other_credit|=h.at("source")!=o.id;}
          if(yellow&&credited&&!other_credit)evidence.push_back({{"contact",c.at("id")},{"source",o.id},{"actualDownMs",c.at("startMs")},{"sourceHeadMs",o.time},{"sourceEndMs",o.end},{"latestSourceWindowMs",last}});
        }return evidence;
      };
      bool extreme=false;for(const auto &e:live_review.at("yellowEvents"))extreme|=e.at("ratio").get<double>()>10;
      if(live_review.at("yellowLineClear").get<bool>()&&!idle_index_burst_windows(proposal_source,canonical).empty())eco_phase=true;
      if(!eco_phase){pool=timed("localConstruction",[&]{return recipes(proposal_source,canonical,proposal_report,phase,local_scope,construction,recipe_memo,composition_excluded_targets,fallback_phase,tightened_phase,exclusive_phase);});
        if(extreme)pool.erase(std::remove_if(pool.begin(),pool.end(),[&](const Recipe &r){
          for(auto target:r.targets){const auto &w=local_scope.at(target-1);for(const auto &e:live_review.at("yellowEvents"))if(e.at("ratio").get<double>()>10&&e.at("finger")==w.at("finger")&&e.at("startMs").get<double>()<=w.at("endMs").get<double>()&&e.at("endMs").get<double>()>=w.at("startMs").get<double>())return false;}return true;
        }),pool.end());
      }
      else if(eco_rounds<8||(eco_moves.empty()&&window_rounds<2)){
        // Try bounded reconstruction after the primary local fits, before
        // spending the watchdog on every fallback smoothing family.
        const auto typed=replan_contacts(canonical);
        const auto active_review=review_route_motion(canonical);
        // Reconstruction targets actual remaining defects. An appended ECO
        // authorization can span several independent defects; retrying that
        // whole support both wastes rounds and makes their counters alias.
        json active_regions=heuristic_repair_windows(canonical,active_review.at("yellowRegions"),settings.at("windowHeuristic"));
        if(yellow_complete)for(const auto &w:idle_index_burst_windows(proposal_source,canonical))active_regions.push_back(w);
        auto active_severity=[&](const json &region){double value=0;
          for(const auto &e:active_review.at("yellowEvents"))if(e.at("finger")==region.at("finger")&&e.at("startMs").get<double>()<=region.at("endMs").get<double>()&&e.at("endMs").get<double>()>=region.at("startMs").get<double>())value=std::max(value,e.at("ratio").get<double>());
          return std::nearbyint(value*1e7)/1e7;
        };
        std::stable_sort(active_regions.begin(),active_regions.end(),[&](const json &a,const json &b){
          return std::tuple{-active_severity(a),a.at("finger").get<std::string>(),a.at("startMs").get<double>(),a.at("endMs").get<double>()}<std::tuple{-active_severity(b),b.at("finger").get<std::string>(),b.at("startMs").get<double>(),b.at("endMs").get<double>()};
        });
        for(auto region:active_regions){
          if(short_arc_eco_active&&late_short_arcs(region).empty())continue;
          double lo=std::ceil(stable_grid(region.at("startMs")))*eps,hi=std::floor(stable_grid(region.at("endMs")))*eps;
          region["startMs"]=lo;region["endMs"]=std::max(lo,hi);std::sort(region["contacts"].begin(),region["contacts"].end());
          std::size_t ri=0;for(;ri<local_scope.size();++ri){const auto &old=local_scope.at(ri);if(old.at("finger")==region.at("finger")&&std::abs(old.at("startMs").get<double>()-lo)<=eps&&std::abs(old.at("endMs").get<double>()-hi)<=eps&&old.at("contacts")==region.at("contacts"))break;}
          if(ri==local_scope.size()){
            local_scope.push_back(region);auto caller_region=region;caller_region["finger"]=canonical_finger(region);caller_scope.push_back(caller_region);
          }
          auto caller_region=region;caller_region["finger"]=canonical_finger(region);
          auto key=region.dump();if(!eco_attempted.insert(key).second||!begin_attempt(caller_region))continue;
          reconstruction_region=region;
          if(budget.replays+2>budget.limit)throw Exhausted{};
          auto replanned=timed("ecoWindowReplan",[&]{return replan_window(proposal_source,typed,canonical,proposal_report,
              {region.at("startMs"),region.at("endMs"),250,region.value("trigger",std::string{})=="idle-opposite-index-rapid-burst"},ReplanReason::Motion,replan_audit);});
          if(short_arc_eco_active)replan_audit.back()["earlyShortArcEntry"]=true;
          const int replan_checks=replan_audit.back().at("nativeReplays").get<int>();budget.replays+=replan_checks;budget.native_calls+=replan_checks;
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
          auto legacy=(fallback_only||short_arc_eco_active)?std::vector<Recipe>{}:timed("ecoConstruction",[&]{return eco_recipes(proposal_source,canonical,proposal_report,region,ri+1,phase,route_peak_speed_trigger(),&construction);});
          pool.insert(pool.end(),std::make_move_iterator(legacy.begin()),std::make_move_iterator(legacy.end()));
          std::stable_sort(pool.begin(),pool.end(),[](const Recipe &a,const Recipe &b){return a.eco_window.value("releaseShoulder",false)>b.eco_window.value("releaseShoulder",false);});
          if(replan_audit.back().at("tasks")==0&&pool.empty()){complete_attempts();if(short_arc_eco_active)break;continue;}
          ++window_rounds;
          break;
        }
      }
      for(const auto &d:replan_audit){window_replans.push_back(d);construction.push_back({{"region",0},{"family","eco-task-replan"},{"detail",d}});}
      replan_audit=json::array();
      bool progress=false,attempted=false;
      std::set<std::size_t> reconstruction_round;
      std::map<std::tuple<std::size_t,double,double,std::string,int,bool>,std::pair<std::optional<Recipe>,json>> joint_fit_cache;
      for(std::size_t pi=0;pi<pool.size();++pi){auto recipe=pool[pi];
        if(!recipe.eco.is_null()&&(exhausted_reconstructions.count(recipe.first)||
            (recipe.last<10&&!reconstruction_round.count(recipe.first)&&reconstruction_proofs[recipe.first]>=2))){
          exhausted_reconstructions.insert(recipe.first);continue;
        }
        if(!recipe.eco_window.is_null()&&recipe.eco_window.contains("jointClockVariants")){
          auto joint=bare(canonical);bool fitted=true;
          const auto clocks=recipe.eco_window.at("jointClockVariants").get<std::array<int,2>>();
          const bool conservative=recipe.eco_window.value("conservativeOpposite",false);
          const std::string family=conservative?"safe-box-transit-ta-clock-zigzag-clock-relaxation-all-present-eco-safety":"safe-box-transit-ta-clock-zigzag-clock-relaxation-eco-safety";
          std::map<std::string,const judgment::Object*> objects;for(const auto &o:proposal_source.objects)objects[o.id]=&o;
          std::map<std::string,const judgment::Tick*> ticks;for(const auto &t:proposal_source.ticks)ticks[t.id]=&t;
          for(int hand=0;hand<2;++hand){const std::string finger=hand?"R.index":"L.index";
            json ids=json::array();for(const auto &c:canonical.at("contacts"))if(c.at("finger")==finger&&c.at("startMs").get<double>()<=recipe.end_time&&c.at("endMs").get<double>()>=recipe.time)ids.push_back(c.at("id"));
            if(ids.empty())continue;
            json scope={{"finger",finger},{"startMs",recipe.time},{"endMs",recipe.end_time},{"contacts",ids}},detail;
            std::optional<Recipe> fit;const auto key=std::make_tuple(recipe.first,recipe.time,recipe.end_time,finger,clocks[hand],conservative);
            if(auto cached=joint_fit_cache.find(key);cached!=joint_fit_cache.end()){fit=cached->second.first;detail=cached->second.second;detail["cachedJointFit"]=true;detail["seconds"]=0.;}
            else{fit=window_recipe(proposal_source,canonical,proposal_report,scope,recipe.first,family,clocks[hand],phase,route_peak_speed_trigger(),finger_route(canonical,finger),objects,ticks,detail,nullptr,nullptr,true);joint_fit_cache.emplace(key,std::make_pair(fit,detail));}
            detail["family"]=family;detail["finger"]=finger;detail["jointClockVariants"]=clocks;detail["afterPrimaryFailure"]=true;construction.push_back(std::move(detail));
            if(!fit){fitted=false;break;}
            joint=apply_recipe(joint,*fit,index);
          }
          if(!fitted)continue;
          recipe.eco=std::move(joint);recipe.eco_window.erase("jointClockVariants");recipe.eco_window["jointSourceClockFit"]=clocks;
          for(const auto &c:recipe.eco.at("contacts")){auto old=index.find(c.at("id"));if(old!=index.end()&&c==canonical.at("contacts").at(old->second))continue;
            recipe.edits.push_back({c.at("id"),family,recipe.time,recipe.end_time,json::array()});recipe.eco_window["contacts"].push_back(c.at("id"));
          }
          if(recipe.edits.empty())continue;
        }
        // A later call can discover a new yellow seam. Its caller yellow set
        // is not an authorization from the original independent shape audit.
        // Register the exact bounded support of the path-only reconstruction.
        // Keep its fixed-topology physics and complete final-plan probe gates;
        // the independent audit receives the additional support explicitly.
        if(recipe.eco.is_null()&&!eco_moves.empty()){
          std::optional<LocalEdit> seam;
          for(const auto &e:recipe.edits){
            auto f=canonical.at("contacts").at(index.at(e.id)).at("finger").get<std::string>();if(canonical_mirror)f[0]=f[0]=='L'?'R':'L';
            std::vector<std::pair<double,double>> windows;
            for(const auto &w:original_caller_scope)if(w.at("finger")==f)windows.push_back({w.at("startMs"),w.at("endMs")});
            for(const auto &w:eco_moves)windows.push_back({w.at("startMs"),w.at("endMs")});
            std::sort(windows.begin(),windows.end());double edge=e.a;
            for(auto [lo,hi]:windows)if(lo<=edge+eps&&hi>=edge)edge=std::max(edge,hi);
            if(edge<e.b-eps){seam=e;break;}
          }
          if(seam){
            // Register one local support, never a chart-spanning composition.
            for(auto target:recipe.targets){const auto &w=local_scope.at(target-1);
              if(seam->a>=w.at("startMs").get<double>()-eps&&seam->b<=w.at("endMs").get<double>()+eps){recipe.first=target;break;}
            }
            const auto region=local_scope.at(recipe.first-1);
            recipe.targets={recipe.first};recipe.time=region.at("startMs");recipe.end_time=region.at("endMs");
            recipe.edits.erase(std::remove_if(recipe.edits.begin(),recipe.edits.end(),[&](const LocalEdit &e){return e.a<recipe.time-eps||e.b>recipe.end_time+eps;}),recipe.edits.end());
            if(recipe.edits.empty())continue;
            json ids=json::array();for(const auto &e:recipe.edits)ids.push_back(e.id);
            recipe.eco_window={{"startMs",recipe.time},{"endMs",recipe.end_time},{"finger",region.at("finger")},{"region",region},{"contacts",ids},{"seamReconstruction",true}};
          }
        }
        const bool eco=!recipe.eco.is_null();
        const bool seam_reconstruction=!recipe.eco_window.is_null()&&recipe.eco_window.value("seamReconstruction",false);
        const bool eco_context=eco||!eco_moves.empty();
        bool known_failure=false;
        if(!eco){
          if(recipe.family=="composition"){
            json failures=json::array();for(auto target:recipe.targets)if(composition_excluded_targets.count(target)){
              const auto &r=local_scope.at(target-1);for(const auto &id:r.at("contacts"))failures.push_back({{"contact",id},{"sampleTimeMs",r.at("startMs")}});
            }
            if(!failures.empty()){auto remainder=without_failed_region(recipe,failures,local_scope,phase);if(!remainder)continue;recipe=std::move(*remainder);}
          }
          auto targets=recipe.targets;for(auto target:targets){if(std::find(recipe.targets.begin(),recipe.targets.end(),target)==recipe.targets.end())continue;auto known=rejected_local_windows.find(window_signature(recipe,target));if(known==rejected_local_windows.end())continue;
          auto remainder=without_failed_region(recipe,known->second,local_scope,phase);if(!remainder){known_failure=true;break;}recipe=std::move(*remainder);
        }}
        if(known_failure)continue;
        json local_paths=json::array();for(const auto &e:recipe.edits)local_paths.push_back({e.id,e.a,e.b,e.path});
        // Search each distinct local proposal once. Unrelated commits do not
        // regenerate the same rejected geometry; an ECO resets this search.
        json eco_patch=json::array();if(eco)for(const auto &c:recipe.eco.at("contacts")){auto old=index.find(c.at("id"));if(old==index.end()||c!=canonical.at("contacts").at(old->second))eco_patch.push_back(c);}
        std::string signature=json({eco_patch,recipe.family,recipe.id,recipe.first,recipe.last,recipe.time,recipe.end_time,recipe.targets,local_paths}).dump();
        if(tried.count(signature))continue;
        // Exhaust the original ordered families before entering fallback.
        tried.insert(signature);
        if(proposals>=(limits.at("maximumNominalProposals").get<int>()*std::clamp(options.value("workScale",1),1,16))||budget.replays>=budget.limit)throw Exhausted{};
        if(eco||seam_reconstruction){
          if(eco_rounds>=8)continue;
          auto region=recipe.eco_window.at("region");region["finger"]=canonical_finger(region);
          if(overlapping_count(region,eco_moves,true)>=2)continue;
          if(!eco_attempted.count(recipe.eco_window.at("region").dump())){
            if(!begin_attempt(region))continue;
            eco_attempted.insert(recipe.eco_window.at("region").dump());
          }
        }
        ++proposals;attempted=true;auto candidate=apply_recipe(canonical,recipe,index);
        // Interpolated splice endpoints also belong to the canonical integer
        // x frame. Normalize them BEFORE either raw Source replay; doing this
        // only while reflecting a proposal makes the two caller orientations
        // commit slightly different physical coordinates.
        std::set<std::string> moved;std::set<std::string> operator_families;for(const auto &e:recipe.edits){moved.insert(e.id);operator_families.insert(e.family);}
        for(auto &c:candidate["contacts"])if(base(c)&&moved.count(c.at("id")))for(auto &k:c["path"])k["point"]=quantized(k.at("point").get<Point>());
        json witness={{"family",recipe.family},{"contact",recipe.id},{"region",recipe.first},{"variant",recipe.last},{"targetRegions",recipe.targets},{"operatorFamilies",operator_families},{"startMs",recipe.time},{"endMs",recipe.end_time},{"shapeExemption","frozen-input-yellow-region-only"},{"status","rejected"}};
        bool tightened_queued=false;
        auto queue_tightened=[&](){
          if(tightened_queued||!eco||!recipe.eco_window.contains("boxFamily")||recipe.eco_window.value("tightenedFallback",false))return false;
          tightened_queued=true;
          auto scope=recipe.eco_window.at("region");
          if(!recipe.eco_window.value("boxOriginalRegion",false)){
            scope["startMs"]=recipe.time;scope["endMs"]=recipe.end_time;scope["contacts"]=json::array();
            for(const auto &c:canonical.at("contacts"))if(c.at("finger")==scope.at("finger")&&c.at("startMs").get<double>()<=recipe.end_time&&c.at("endMs").get<double>()>=recipe.time)scope["contacts"].push_back(c.at("id"));
          }
          std::map<std::string,const judgment::Object*> objects;for(const auto &o:proposal_source.objects)objects[o.id]=&o;
          std::map<std::string,const judgment::Tick*> ticks;for(const auto &t:proposal_source.ticks)ticks[t.id]=&t;
          json detail;const auto family=recipe.eco_window.at("boxFamily").get<std::string>();
          // Retry the same original calendar/clock system, rather than fitting
          // an already rejected path whose credited clocks may have changed.
          auto fit=window_recipe(proposal_source,canonical,proposal_report,scope,recipe.first,family,recipe.eco_window.at("boxClockVariant"),phase,route_peak_speed_trigger(),finger_route(canonical,scope.at("finger")),objects,ticks,detail,nullptr,nullptr,true);
          detail["family"]=family;detail["tightenedFallback"]=true;detail["afterPrimaryFailure"]=true;construction.push_back(std::move(detail));
          if(!fit)return false;
          auto next=recipe;next.eco=apply_recipe(canonical,*fit,index);next.edits.clear();next.eco_window["contacts"]=json::array();next.eco_window["tightenedFallback"]=true;
          for(const auto &c:next.eco.at("contacts")){auto old=index.find(c.at("id"));if(old!=index.end()&&c==canonical.at("contacts").at(old->second))continue;
            next.edits.push_back({c.at("id"),fit->family,recipe.time,recipe.end_time,json::array()});next.eco_window["contacts"].push_back(c.at("id"));
          }
          pool.insert(pool.begin()+pi+1,std::move(next));return true;
        };
        if(!eco&&(!freezes_normal_motion(candidate,frozen_canonical,local_scope,index,moved)||!preserves_shape(candidate,shape))){witness["reason"]="AFF-extremum-protection";queue_tightened();audit.push_back(std::move(witness));continue;}
        auto a=canonical_mirror?reflection.plan(candidate,true):candidate;
        // Unmoved and auxiliary records retain the exact caller representation.
        for(auto &c:a["contacts"])if(((!base(c)&&recipe.family!="eco-local-layer-reassignment")||!moved.count(c.at("id")))&&index.count(c.at("id")))c=best.at("contacts").at(index.at(c.at("id")));
        if(!eco){
          if(fallback_phase){json exact_scope=json::array();for(auto target:recipe.targets)exact_scope.push_back(caller_scope.at(target-1));
            a=restore_frozen_motion(std::move(a),best,exact_scope,recipe,index,moved);
          }else a=restore_frozen_motion(std::move(a),eco_moves.empty()?original:best,caller_scope,recipe,index,moved);
          a=restore_recipe_context(std::move(a),best,recipe,index,moved);
        }
        if(recipe.family=="eco-task-replan"||recipe.family=="eco-clock-relax")for(auto &c:a["contacts"]){
          auto old=index.find(c.at("id"));if(old==index.end()||!moved.count(c.at("id")))continue;
          const auto &frozen=best.at("contacts").at(old->second);
          if(c.at("finger")!=frozen.at("finger"))continue;
          if(c.at("startMs")!=frozen.at("startMs")&&!(std::min(c.at("startMs").get<double>(),frozen.at("startMs").get<double>())>=recipe.time&&std::max(c.at("startMs").get<double>(),frozen.at("startMs").get<double>())<=recipe.end_time+eps))continue;
          if(c.at("endMs")!=frozen.at("endMs")&&!(std::min(c.at("endMs").get<double>(),frozen.at("endMs").get<double>())>=recipe.time&&std::max(c.at("endMs").get<double>(),frozen.at("endMs").get<double>())<=recipe.end_time+eps))continue;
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
        if(eco||seam_reconstruction){
          recipe.eco_window=register_transfer_support(recipe.eco_window,original,a,recipe.time,recipe.end_time);
          if(overlapping_count(recipe.eco_window,eco_moves,false,true)>=2){witness["reason"]="eco-overlapping-window-round-cap";queue_tightened();audit.push_back(std::move(witness));continue;}
        }
        json local_evidence=json::array(),outside_evidence=json::array();bool local_ok=true;
        std::map<std::string,json> before_routes,after_routes;
        if(!eco)for(auto target:recipe.targets){std::string finger=caller_scope.at(target-1).at("finger");if(before_routes.count(finger))continue;before_routes[finger]=base_routes.at(finger);after_routes[finger]=finger_route(a,finger);json proof;bool ok=outside_physics_contract(before_routes.at(finger),after_routes.at(finger),finger,caller_scope,proof);outside_evidence.push_back({{"passed",ok},{"evidence",proof}});local_ok&=ok;}
        if(!eco)for(auto target:recipe.targets){auto one=recipe;one.first=target;std::string finger=caller_scope.at(target-1).at("finger");json proof;bool ok=local_physics_contract(before_routes.at(finger),after_routes.at(finger),one,caller_scope,proof);local_evidence.push_back({{"region",target},{"passed",ok},{"evidence",proof}});local_ok&=ok;}
        if(eco){auto eco_scope=caller_scope;std::set<std::string> eco_fingers{"L.index","R.index"};
          if(recipe.family=="eco-local-layer-reassignment")for(const auto *plan:{&best,&a})for(const auto &c:plan->at("contacts"))eco_fingers.insert(c.at("finger"));
          for(const auto *plan:{&best,&a})for(const auto &f:eco_fingers){
            std::vector<const json*> ordered;for(const auto &c:plan->at("contacts"))if(c.at("finger")==f)ordered.push_back(&c);
            std::sort(ordered.begin(),ordered.end(),[](auto x,auto y){return x->at("startMs")<y->at("startMs");});
            for(std::size_t i=1;i<ordered.size();++i){double lo=ordered[i-1]->at("endMs"),hi=ordered[i]->at("startMs");
              bool touches=(moved.count(ordered[i-1]->at("id"))&&lo>=recipe.time&&lo<=recipe.end_time)||(moved.count(ordered[i]->at("id"))&&hi>=recipe.time&&hi<=recipe.end_time);
              if(touches&&hi>=lo)eco_scope.push_back({{"finger",f},{"startMs",lo},{"endMs",hi}});
            }
          }
          for(const auto &f:eco_fingers){auto w=recipe.eco_window;w["startMs"]=recipe.time;w["endMs"]=recipe.end_time;w["finger"]=f;if(canonical_mirror){auto reflected=f;reflected[0]=f[0]=='L'?'R':'L';w["finger"]=reflected;}eco_scope.push_back(w);}
          for(const auto &f:eco_fingers){auto next=finger_route(a,f),previous=finger_route(best,f);if(next.is_null()||previous.is_null()){local_ok=false;continue;}if(next.at("path").empty()||previous.at("path").empty())continue;json proof;bool ok=outside_physics_contract(previous,next,f,eco_scope,proof);local_ok&=ok;outside_evidence.push_back({{"passed",ok},{"evidence",proof}});}}
        witness["outsidePhysics"]=outside_evidence;
        if(!local_ok){witness["reason"]="local-yellow-or-outside-physical-contract";witness["localPhysics"]=local_evidence;queue_tightened();audit.push_back(std::move(witness));continue;}witness["localPhysics"]=local_evidence;
        json physical_patch=json::array({applied});for(const auto &c:a.at("contacts")){auto old=index.find(c.at("id"));if(old==index.end()||c!=best.at("contacts").at(old->second))physical_patch.push_back(c);}
        if(!checked_geometry.insert(physical_patch.dump()).second){witness["reason"]="duplicate-physical-candidate";queue_tightened();audit.push_back(std::move(witness));continue;}
        auto enqueue_eco_safe=[&](const json &report){
          if(queue_tightened())return;
          if(!eco||recipe.last%10>=3||recipe.last>=20)return;
          auto routed=canonical_mirror?reflection.plan(a):a;
          if(witness.contains("failedProbe")&&(witness.at("failedProbe").value("originalAdmissionReason",std::string{})=="increased-extra-span-or-coordination"||witness.at("failedProbe").value("mirrorAdmissionReason",std::string{})=="increased-extra-span-or-coordination")){
            auto projected=project_extra_span(routed,canonical,recipe.time,recipe.end_time,phase);
            if(projected!=routed){auto next=recipe;next.eco=std::move(projected);next.last=31;next.eco_window["extraSpanProjection"]=true;next.edits.clear();next.eco_window["contacts"]=json::array();
              for(const auto &c:next.eco.at("contacts")){auto old=index.find(c.at("id"));if(old!=index.end()&&c==canonical.at("contacts").at(old->second))continue;
                next.edits.push_back({c.at("id"),"extra-span-projection",recipe.time,recipe.end_time,json::array()});next.eco_window["contacts"].push_back(c.at("id"));
              }
              pool.insert(pool.begin()+pi+1,std::move(next));
            }
          }
          if(!recipe.eco_window.value("extraSpanReserve",false)){
            auto reserved=reserve_extra_span(routed,recipe.time,recipe.end_time);
            if(reserved!=routed){auto next=recipe;next.eco=std::move(reserved);next.last=30;next.eco_window["extraSpanReserve"]=true;next.edits.clear();next.eco_window["contacts"]=json::array();
              for(const auto &c:next.eco.at("contacts")){auto old=index.find(c.at("id"));if(old!=index.end()&&c==canonical.at("contacts").at(old->second))continue;
                next.edits.push_back({c.at("id"),"extra-span-reserve",recipe.time,recipe.end_time,json::array()});next.eco_window["contacts"].push_back(c.at("id"));
              }
              pool.insert(pool.begin()+pi+1,std::move(next));
            }
          }
          const auto routed_index=contact_index(routed);
          std::map<std::string,const judgment::Object*> objects;for(const auto &o:proposal_source.objects)objects[o.id]=&o;
          std::map<std::string,const judgment::Tick*> ticks;for(const auto &t:proposal_source.ticks)ticks[t.id]=&t;
          bool changed=false;const std::string family=recipe.last>=10?"safe-box-transit-ta-clock-zigzag-clock-relaxation-eco-safety":recipe.last?"safe-box-transit-transition-widening-eco-safety":"safe-box-transit-amplitude-smoothing-eco-safety";
          const int clock=recipe.last==1?-1:recipe.last==2?1:0;
          for(const std::string finger:{"L.index","R.index"}){
            json members=json::array();for(const auto &c:routed.at("contacts"))if(c.at("finger")==finger&&c.at("startMs").get<double>()<=recipe.end_time&&c.at("endMs").get<double>()>=recipe.time)members.push_back(c.at("id"));
            if(members.empty())continue;
            json scope={{"finger",finger},{"startMs",recipe.time},{"endMs",recipe.end_time},{"contacts",members}},detail;
            auto route=finger_route(routed,finger);
            auto fit=window_recipe(proposal_source,routed,report,scope,recipe.first,family,clock,phase,route_peak_speed_trigger(),route,objects,ticks,detail,nullptr,nullptr,true);
            detail["finger"]=finger;witness["ecoSafetyFits"].push_back(detail);
            if(fit){routed=apply_recipe(routed,*fit,routed_index);changed=true;}
          }
          if(!changed)return;
          auto next=recipe;next.eco=std::move(routed);++next.last;next.edits.clear();next.eco_window["contacts"]=json::array();
          for(const auto &c:next.eco.at("contacts")){auto it=index.find(c.at("id"));if(it!=index.end()&&canonical.at("contacts").at(it->second)==c)continue;
            next.edits.push_back({c.at("id"),family,recipe.time,recipe.end_time,json::array()});next.eco_window["contacts"].push_back(c.at("id"));
          }
          pool.insert(pool.begin()+pi+1,std::move(next));
        };
        const auto route_screen=measure_route_motion(a);
        if(route_screen.at("untimedDisplacements")!=0||!route_screen.at("peakSpeed").is_number()||
            !route_screen.at("motionDemand").is_number()||
            !std::isfinite(route_screen.at("peakSpeed").get<double>())||
            !std::isfinite(route_screen.at("motionDemand").get<double>())||
            (!eco&&(route_screen.at("peakSpeed").get<double>()>m0.peak+eps||
                    route_screen.at("motionDemand").get<double>()>m0.motion+eps))){
          witness["reason"]="local-motion-prefilter";queue_tightened();audit.push_back(std::move(witness));continue;
        }
        auto cm=timed("candidateMetrics",[&]{return metrics(s,a);});const bool physical_progress=cm.yellow<current.yellow-eps||cm.peak<current.peak-eps||cm.motion<current.motion-eps;
        if(!eco&&(cm.yellow>current.yellow+eps||cm.peak>current.peak+eps||cm.motion>current.motion+eps||!physical_progress||!(score(cm)<score(current)))){witness["reason"]="physical-objective";queue_tightened();audit.push_back(std::move(witness));continue;}
        // These fixed input gates are already known before either nominal
        // replay. Rejecting here saves proof work, with the same acceptance
        // contract; mirror and complete replay gates remain below.
        auto physical_gate=[&](const Metrics &m,const Metrics &initial,double tolerance){
          if(!eco&&eco_moves.empty())return gates(m,initial,tolerance);
          auto before=review_route_motion(best),after=review_route_motion(a);
          bool improves=after.at("yellowRegionCount")<before.at("yellowRegionCount")||(m.yellow<=current.yellow+eps&&m.motion<current.motion-eps);
          return improves&&after.at("yellowRegionCount")<=before.at("yellowRegionCount")&&std::isfinite(m.motion)&&m.motion<=initial.motion+eps&&m.peak<=initial.peak+eps;
        };
        if(!physical_gate(cm,m0,tol0)){if(eco)enqueue_eco_safe(proposal_report);witness["reason"]="fixed-input-physical-gate";witness["fixedPhysicalGate"]={{"candidateMetrics",summary(cm)},{"initialMetrics",summary(m0)},{"failures",fixed_gate_failures(cm,m0,tol0)},{"nominalReplay","not-run"}};queue_tightened();audit.push_back(std::move(witness));continue;}
        if(eco&&!physical_progress){witness["reason"]="eco-no-physical-progress";queue_tightened();audit.push_back(std::move(witness));continue;}
        if(eco){
          const auto &target=caller_scope.at(recipe.first-1);std::string finger=target.at("finger");
          auto old_route=finger_route(best,finger),next_route=finger_route(a,finger);
          if(old_route.is_null()||next_route.is_null()||old_route.at("path").empty()){witness["reason"]="eco-missing-local-route";queue_tightened();audit.push_back(std::move(witness));continue;}
          auto old_local=review_route_motion(clipped_route(old_route,finger,recipe.time,recipe.end_time));
          auto next_local=review_route_motion(next_route.at("path").empty()?json{{"contacts",json::array()}}:clipped_route(next_route,finger,recipe.time,recipe.end_time));
          auto severity=[](const json &r){return std::max({r.at("peakSpeedRatio").get<double>(),r.at("maximumDisplacementRatio").get<double>(),r.at("maximumReversalRatio").get<double>()});};
          bool yellow_progress=refinement_yellow_progress(old_local,next_local);
          if(target.value("trigger",std::string{})=="idle-opposite-index-rapid-burst"){
            auto count_bursts=[&](const json &plan){std::size_t count=0;for(const auto &w:idle_index_burst_windows(s,plan))count+=w.at("contacts").size()-1;return count;};
            const auto before=count_bursts(best),after=count_bursts(a);
            witness["ecoBurstProgress"]={{"before",before},{"after",after}};
            // The burst objective is independent of crossing a yellow line.
            // It still needs lower motion and nonincreasing local yellow
            // severity, in addition to the unchanged fixed-input gates.
            yellow_progress=after<before&&next_local.at("yellowRegionCount")<=old_local.at("yellowRegionCount")&&severity(next_local)<=severity(old_local)+eps&&
              next_local.at("route").at("motionDemand").get<double>()<old_local.at("route").at("motionDemand").get<double>()-eps;
          }
          witness["ecoYellowProgress"]={{"beforeSeverity",severity(old_local)},{"afterSeverity",severity(next_local)},{"beforeRegions",old_local.at("yellowRegionCount")},{"afterRegions",next_local.at("yellowRegionCount")}};
          if(!yellow_progress){witness["reason"]="eco-no-local-yellow-progress";queue_tightened();audit.push_back(std::move(witness));continue;}
        }
        if(eco){
          if(exhausted_reconstructions.count(recipe.first)){
            witness["reason"]="no-clearing-local-candidate";audit.push_back(std::move(witness));continue;
          }
          if(recipe.last<10&&reconstruction_round.insert(recipe.first).second&&++reconstruction_proofs[recipe.first]>2){
            exhausted_reconstructions.insert(recipe.first);
            witness["reason"]="no-clearing-local-candidate";audit.push_back(std::move(witness));continue;
          }
        }
        // The rule watchdog bounds wall time; every incomplete proof rolls back.
        repair_checkpoint();
        auto b=reflection.plan(a);auto ar=budget.replay(s,a);auto br=budget.replay(ms,b);
        // Invalid nominal candidates cannot be rescued by geometry-only TA work.
        // Precision warnings alone remain eligible for a TA nudge.
        if(!refinement_nominal_clean(ar)||!refinement_nominal_clean(br)){
          if(eco)enqueue_eco_safe(canonical_mirror?br:ar);
          json why0=nullptr,why1=nullptr;
          admission(s,a,ar,references[0][0],necessity,&why0,eco_context);
          admission(ms,b,br,references[1][0],mirror_necessity,&why1,eco_context);
          witness["reason"]="nominal-full-replay-or-fixed-physical-gate";
          witness["nominalGate"]={{"originalReplayReason",why0},{"mirrorReplayReason",why1},{"originalIssues",ar.at("issues")},{"mirrorIssues",br.at("issues")},{"touchAreaChecks","not-run"}};
          if(!eco&&recipe.targets.size()==1&&!recipe.edits.empty()&&recipe.family.find("seed-contacts")==std::string::npos){
            const auto target=recipe.targets.front();const auto &scope=local_scope.at(target-1);bool exterior_failure=false;
            if(scope.contains("seedWindowMs"))for(const auto *rp:{&ar,&br})for(const auto &issue:rp->at("issues"))for(const auto &id:issue.at("sources")){
              auto old=index.find(id.get<std::string>());if(old==index.end())continue;const auto &c=canonical.at("contacts").at(old->second);
              exterior_failure|=c.at("finger")==scope.at("finger")&&(c.at("endMs").get<double>()<scope.at("seedWindowMs")[0].get<double>()||c.at("startMs").get<double>()>scope.at("seedWindowMs")[1].get<double>());
            }
            if(exterior_failure){std::string family=recipe.edits.front().family;bool tightened=family.find("tightened-")==0;if(tightened)family=family.substr(10);family+="-seed-contacts";
              if(seed_retries.insert(json({applied,target,family,scope}).dump()).second){
                std::map<std::string,const judgment::Object*> objects;for(const auto &o:proposal_source.objects)objects[o.id]=&o;
                std::map<std::string,const judgment::Tick*> ticks;for(const auto &t:proposal_source.ticks)ticks[t.id]=&t;
                for(int clock:{1,0,-1}){
                  construction.push_back({{"region",target},{"family",family},{"clockVariant",clock},{"freezeHealthyContext",true}});
                  auto fit=window_recipe(proposal_source,canonical,proposal_report,scope,target,family,clock,phase,route_peak_speed_trigger(),finger_route(canonical,scope.at("finger")),objects,ticks,construction.back(),nullptr,nullptr,tightened);
                  if(fit){fit->last=clock+1;pool.insert(pool.begin()+pi+1,std::move(*fit));}
                }
              }
            }
          }
          if(!eco){
            json failure=json::array();
            for(const auto *pair_report:{&ar,&br}){
              const auto &ref=pair_report==&ar?references[0][0].report:references[1][0].report;
              auto retained=hits(*pair_report);
              for(const auto &h:ref.at("judgmentHits"))if(!retained.count(h.at("judgment")))failure.push_back({{"contact",h.at("contact")},{"sampleTimeMs",h.at("timeMs")}});
              for(const auto &issue:pair_report->at("issues"))for(const auto &source:issue.at("sources"))
                for(const auto &h:ref.at("judgmentHits"))if(h.at("source")==source||h.at("judgment")==source||h.at("contact")==source){failure.push_back({{"contact",h.at("contact")},{"sampleTimeMs",issue.at("startMs")}});break;}
            }
            if(!failure.empty()){witness["nominalFailureWitness"]=failure;remember_failure(recipe,failure);if(auto remainder=without_failed_region(recipe,failure,local_scope,phase))pool.insert(pool.begin()+pi+1,std::move(*remainder));}
          }
          queue_tightened();audit.push_back(std::move(witness));continue;
        }
        json ta_failure;
        auto ta_reference=[](const json &baseline,const json &candidate){auto out=baseline;std::set<std::string> ids;for(const auto &c:baseline.at("contacts"))ids.insert(c.at("id"));for(const auto &c:candidate.at("contacts"))if(!ids.count(c.at("id")))out["contacts"].push_back(c);return out;};
        auto ta_before=eco_context?ta_reference(original,a):original,ta_mirror=eco_context?ta_reference(mirrored,b):mirrored;
        auto trim_ta_reference=[&](json &reference,const json &candidate){
          if(!eco)return;
          const auto next_index=contact_index(candidate);
          for(auto &c:reference["contacts"]){const auto &next=candidate.at("contacts").at(next_index.at(c.at("id")));
            if(c.at("finger")!=next.at("finger")||c.at("startMs")!=next.at("startMs")||next.at("endMs")==c.at("endMs")||std::min(next.at("endMs").get<double>(),c.at("endMs").get<double>())<recipe.time||std::max(next.at("endMs").get<double>(),c.at("endMs").get<double>())>recipe.end_time+eps)continue;
            double end=next.at("endMs");auto q=at(c,end);json path=json::array();for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()<end)path.push_back(k);path.push_back({{"timeMs",end},{"point",q}});c["endMs"]=end;c["path"]=std::move(path);
          }
        };
        trim_ta_reference(ta_before,a);trim_ta_reference(ta_mirror,b);
        json ta_failure0,ta_failure1;
        const bool ta0=refinement_touch_area_admitted(s,ta_before,references[0][0].report,a,ar,&ta_failure0);
        const bool ta1=refinement_touch_area_admitted(ms,ta_mirror,references[1][0].report,b,br,&ta_failure1);
        if(!ta0||!ta1){
          ta_failure=(!ta0&&!ta1)?(canonical_mirror?ta_failure1:ta_failure0):(!ta0?ta_failure0:ta_failure1);
          bool ta_nudged=false;
          if((recipe.last<10||(eco&&recipe.last<20))&&(eco||recipe.family.find("zigzag")!=std::string::npos||recipe.family=="safe-box-composition")){
            json windows=json::array();auto routed=canonical_mirror?reflection.plan(a):a;
            std::set<std::string> edited;for(const auto &e:recipe.edits)edited.insert(e.id);
            auto nudged=ta_nudge(cs,routed,windows,budget,edited);
            auto opposite=canonical_mirror?reflection.plan(nudged,true):reflection.plan(nudged);
            json other_windows=json::array();
            opposite=ta_nudge(canonical_mirror?s:ms,std::move(opposite),other_windows,budget,edited);
            nudged=canonical_mirror?reflection.plan(opposite):reflection.plan(opposite,true);
            for(auto w:other_windows){auto f=w.at("finger").get<std::string>();f[0]=f[0]=='L'?'R':'L';w["finger"]=f;windows.push_back(std::move(w));}
            witness["taNudge"]={{"windows",windows},{"failure",nudged.value("taNudgeFailure",json())}};
            if(!windows.empty()){
              auto next=recipe;next.last+=10;
              if(eco)next.eco=nudged;
              else for(auto &edit:next.edits){const auto &c=nudged.at("contacts").at(index.at(edit.id));edit.path=json::array();for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()>=edit.a&&k.at("timeMs").get<double>()<=edit.b)edit.path.push_back(k);}
              pool.insert(pool.begin()+pi+1,std::move(next));
              ta_nudged=true;
            }
          }

          witness["reason"]="touch-area-stability";witness["touchAreaWitness"]=ta_failure;
          if(eco)enqueue_eco_safe(canonical_mirror?br:ar);
          // Keep the independent remainder of a composition together. One
          // rejected region must not force a full-chart proof per healthy region.
          if(!eco&&!ta_nudged){const auto &canonical_failure=ta_failure; // Contact IDs and clocks survive reflection.
            remember_failure(recipe,canonical_failure);
            if(auto remainder=without_failed_region(recipe,canonical_failure,local_scope,phase))pool.insert(pool.begin()+pi+1,std::move(*remainder));}
          queue_tightened();audit.push_back(std::move(witness));continue;
        }
        auto am=cm,bm=metrics(ms,b);
        bool pass=physical_gate(am,m0,tol0)&&physical_gate(bm,m1,tol1)&&admission(s,a,ar,references[0][0],necessity,nullptr,eco_context)&&admission(ms,b,br,references[1][0],mirror_necessity,nullptr,eco_context);
        if(!pass){if(eco)enqueue_eco_safe(canonical_mirror?br:ar);json why0=nullptr,why1=nullptr;admission(s,a,ar,references[0][0],necessity,&why0);admission(ms,b,br,references[1][0],mirror_necessity,&why1);
          witness["reason"]="nominal-full-replay-or-fixed-physical-gate";witness["nominalGate"]={{"warnings",ar.at("warnings")},{"originalIssues",ar.at("issues")},{"mirrorIssues",br.at("issues")},{"originalMetrics",summary(am)},{"mirrorMetrics",summary(bm)},{"originalReplayReason",why0},{"mirrorReplayReason",why1},{"originalPhysicalPass",gates(am,m0,tol0)},{"mirrorPhysicalPass",gates(bm,m1,tol1)}};
          if(!eco&&recipe.targets.size()>1){json failure=json::array();const auto old_risks=risks(references[0][0].report);
            for(const auto &warning:ar.at("warnings"))if(!old_risks.count(warning.at("rule").get<std::string>()+":"+warning.at("judgment").get<std::string>())){
              for(const auto &h:ar.at("judgmentHits"))if(h.at("judgment")==warning.at("judgment")){failure.push_back({{"contact",h.at("contact")},{"sampleTimeMs",warning.at("timeMs")}});break;}
            }
            if(!failure.empty()){witness["nominalFailureWitness"]=failure;remember_failure(recipe,failure);if(auto remainder=without_failed_region(recipe,failure,local_scope,phase))pool.insert(pool.begin()+pi+1,std::move(*remainder));}
          }
          queue_tightened();audit.push_back(std::move(witness));continue;}
        const bool local_probes=robustness_settings().value("localRefinementProbes",false);
        const bool all_digit_global_probes=!local_probes&&recipe.family=="eco-local-layer-reassignment";
        auto probe_scope=[&](const json &baseline,const json &candidate){
          auto reference=eco_context?ta_reference(baseline,candidate):baseline;
          auto windows=changed_motion_windows(reference,candidate);
          if(eco){
            // Clock shifts belong to the complete local two-hand transaction,
            // including unchanged press episodes sharing that time window.
            windows=json::array();for(const auto &c:candidate.at("contacts"))if(base(c)||recipe.family=="eco-local-layer-reassignment"){
              double lo=std::max(recipe.time,c.at("startMs").get<double>()),hi=std::min(recipe.end_time,c.at("endMs").get<double>());
              if(hi>lo)windows.push_back({{"contact",c.at("id")},{"finger",c.at("finger")},{"startMs",lo},{"endMs",hi}});
            }
          }return windows;
        };
        json scope_a=local_probes?probe_scope(original,a):json::array();
        json scope_b=local_probes?probe_scope(mirrored,b):json::array();
        witness["editedEntries"]=json::array();for(const auto &c:a.at("contacts"))if(moved.count(c.at("id")))witness["editedEntries"].push_back({{"contact",c.at("id")},{"timeMs",c.at("startMs")},{"point",c.at("path").front().at("point")}});
        witness["robustnessScope"]=scope_a;witness["robustnessLayer"]="outer-coherent-path/inner-nominal-only";
        if(!local_probes&&!all_digit_global_probes&&!probes_ready){
          for(std::size_t i=1;i<offsets.size();++i){auto x=perturb(original,offset(0,i)),y=perturb(mirrored,offset(1,i));references[0].push_back(reference(s,x,budget.replay(s,x,true),necessity));references[1].push_back(reference(ms,y,budget.replay(ms,y,true),mirror_necessity));}
          probes_ready=true;
        }
        auto clip_scope=[](const json &plan,const json &scope){
          auto idx=contact_index(plan);json out=json::array();
          for(const auto &w:scope){auto it=idx.find(w.at("contact"));if(it==idx.end())continue;
            const auto &c=plan.at("contacts").at(it->second);
            double lo=std::max(w.at("startMs").get<double>(),c.at("startMs").get<double>()),hi=std::min(w.at("endMs").get<double>(),c.at("endMs").get<double>());
            if(hi>lo)out.push_back({{"contact",c.at("id")},{"finger",c.at("finger")},{"startMs",lo},{"endMs",hi}});
          }return out;
        };
        for(std::size_t i=1;i<offsets.size()&&pass;++i){
          // Honor the configured global contract as well. A reassigned extra
          // must be perturbed with the indices, including in its independent
          // baseline replay; it cannot silently become a local-only proof.
          std::optional<Reference> role_ref0,role_ref1;
          if(all_digit_global_probes){
            auto bx=perturb(original,offset(0,i),true),by=perturb(mirrored,offset(1,i),true);
            role_ref0=reference(s,bx,budget.replay(s,bx,true),necessity);
            role_ref1=reference(ms,by,budget.replay(ms,by,true),mirror_necessity);
          }
          const auto &probe_ref0=role_ref0?*role_ref0:references[0][local_probes?0:i];
          const auto &probe_ref1=role_ref1?*role_ref1:references[1][local_probes?0:i];
          auto x=local_probes?coherent_local_perturb(a,scope_a,offset(0,i)):perturb(a,offset(0,i),all_digit_global_probes);
          auto y=local_probes?coherent_local_perturb(b,scope_b,offset(1,i)):perturb(b,offset(1,i),all_digit_global_probes);
          auto xr=budget.replay(s,x,true);json why0=nullptr,why1=nullptr;
          bool p0=admission(s,x,xr,probe_ref0,necessity,&why0,eco_context);
          auto yr=budget.replay(ms,y,true);
          bool p1=admission(ms,y,yr,probe_ref1,mirror_necessity,&why1,eco_context);
          const auto admission_reason0=why0,admission_reason1=why1;
          if(local_probes){p0=p0&&xr.at("status")=="valid"&&xr.at("timelineAudit").at("ambiguities").empty();p1=p1&&!yr.is_null()&&yr.at("status")=="valid"&&yr.at("timelineAudit").at("ambiguities").empty();}
          if(local_probes&&eco&&!(p0&&p1)){
            // If the unmodified baseline already fails this exact local coherent
            // perturbation (e.g. a fast <2*phase crossing zigzag), hold the
            // candidate to strict relative non-regression against that baseline
            // perturbation rather than an impossible absolute validity gate.
            auto base_a=bare(best),base_b=reflection.plan(base_a);
            if(!p0){auto bx=coherent_local_perturb(base_a,clip_scope(base_a,scope_a),offset(0,i));auto bxr=budget.replay(s,bx,true,true);
              p0=failed_probe_non_regression(xr,bxr,&why0);
            }
            if(!p1){auto by=coherent_local_perturb(base_b,clip_scope(base_b,scope_b),offset(1,i));auto byr=budget.replay(ms,by,true,true);
              p1=failed_probe_non_regression(yr,byr,&why1);
            }
          }
          pass=p0&&p1;if(!pass){
            witness["failedProbe"]={{"issues",(p0?yr:xr).at("issues")},{"offset",offset(0,i)},{"originalReason",why0},{"mirrorReason",why1},{"originalAdmissionReason",admission_reason0},{"mirrorAdmissionReason",admission_reason1},{"localNominalRedClear",p0&&p1}};
            if(admission_reason0=="changed-extra-contact-or-policy"){
              auto checked=x;checked["report"]=xr;const auto policy=finger_policy(s,checked,necessity);
              std::map<std::string,json> old_episodes;
              for(const auto &e:probe_ref0.policy.at("extraEpisodes"))old_episodes[e.at("contact")]=e;
              json differences=json::array();
              for(const auto &e:policy.at("extraEpisodes")){auto old=old_episodes.find(e.at("contact"));
                if(old==old_episodes.end()||old->second!=e){differences.push_back({{"contact",e.at("contact")},{"before",old==old_episodes.end()?json():old->second},{"after",e}});if(differences.size()>=3)break;}
              }
              witness["failedProbe"]["extraPolicyDifferences"]=std::move(differences);
              json contact_differences=json::array();
              const auto &frozen_extras=probe_ref0.extras;
              for(const auto &c:x.at("contacts"))if(!base(c)){
                auto old=frozen_extras.find(c.at("id").get<std::string>());
                if(old==frozen_extras.end()||*old==c)continue;
                json changed={{"contact",c.at("id")},{"fields",json::array()}};
                for(auto field=c.begin();field!=c.end();++field)if(!old->contains(field.key())||old->at(field.key())!=field.value()){
                  changed["fields"].push_back(field.key());
                  if(field.key()=="path"&&old->contains("path")){
                    const auto &before=old->at("path");const auto &after=field.value();
                    for(std::size_t k=0;k<std::min(before.size(),after.size());++k)if(before[k]!=after[k]){changed["firstPathDifference"]={{"index",k},{"before",before[k]},{"after",after[k]}};break;}
                  }
                }
                contact_differences.push_back(std::move(changed));if(contact_differences.size()>=3)break;
              }
              witness["failedProbe"]["extraContactDifferences"]=std::move(contact_differences);
            }
            if(admission_reason0=="changed-extra-contribution"){
              const auto &ref=probe_ref0;json differences=json::object();
              for(const char *key:{"judgmentHits","dye","physicalInputConsumptions"}){
                const auto &before=std::string(key)=="judgmentHits"?ref.report.at(key):ref.report.at("timelineAudit").at(key);
                const auto &after=std::string(key)=="judgmentHits"?xr.at(key):xr.at("timelineAudit").at(key);
                auto a=rows(selected_rows(before,ref.extra_ids)),b=rows(selected_rows(after,ref.extra_ids));
                if(a==b)continue;
                auto only=[](const auto &left,auto right){json out=json::array();for(const auto &v:left){auto found=right.find(v);if(found!=right.end())right.erase(found);else{out.push_back(json::parse(v));if(out.size()>=3)break;}}return out;};
                differences[key]={{"beforeOnly",only(a,b)},{"afterOnly",only(b,a)}};
              }
              witness["failedProbe"]["extraContributionDifferences"]=std::move(differences);
            }
            if(!eco){const bool failed_mirror=(!p0&&!p1)?canonical_mirror:!p1;
              const auto &failed=failed_mirror?yr:xr;const auto &ref=(failed_mirror?probe_ref1:probe_ref0).report;auto retained=hits(failed);json failure=json::array();
              for(const auto &h:ref.at("judgmentHits"))if(!retained.count(h.at("judgment"))){const auto &nominal_report=failed_mirror?br:ar;const json *actual=&h;for(const auto &nh:nominal_report.at("judgmentHits"))if(nh.at("judgment")==h.at("judgment")){actual=&nh;break;}failure.push_back({{"contact",actual->at("contact")},{"sampleTimeMs",actual->at("timeMs")}});}
              for(const auto &issue:failed.at("issues")){if(stable_rule_events(ref).count(stable_event_key(issue)))continue;
                for(const auto &source:issue.at("sources"))for(const auto &h:ref.at("judgmentHits"))if(h.at("source")==source||h.at("judgment")==source||h.at("contact")==source){failure.push_back({{"contact",h.at("contact")},{"sampleTimeMs",issue.at("startMs")}});break;}
              }
              if(!failure.empty()){witness["failedProbe"]["sourceWitness"]=failure;remember_failure(recipe,failure);if(auto remainder=without_failed_region(recipe,failure,local_scope,phase))pool.insert(pool.begin()+pi+1,std::move(*remainder));}
            }
          }
        }
        bool early_entry_miss=false;
        if(!pass&&!eco&&witness.contains("failedProbe")){
          const auto &failed=witness.at("failedProbe");
          bool lost=failed.value("originalReason",json())=="lost-existing-judgment"||failed.value("mirrorReason",json())=="lost-existing-judgment";
          // Strict ECO admission reports red failure before its missing-hit
          // reason; the actual E001 witness still identifies the same entry.
          for(const auto &issue:failed.value("issues",json::array()))lost|=issue.value("rule",std::string{})=="E001";
          if(lost)for(const auto &h:failed.value("sourceWitness",json::array()))if(h.contains("contact")&&h.contains("sampleTimeMs")&&moved.count(h.at("contact"))){
            const auto &old=best.at("contacts").at(index.at(h.at("contact")));
            const auto &next=a.at("contacts").at(index.at(h.at("contact")));
            const double start=old.at("startMs"),time=h.at("sampleTimeMs");
            if(time>=start-eps&&time<=start+phase+8&&distance(at(old,start),at(next,start))>eps)early_entry_miss=true;
          }
        }
        if(!pass&&!eco&&witness.contains("failedProbe")&&
           (early_entry_miss||witness.at("failedProbe").value("originalReason",json())=="changed-extra-contact-or-policy"||witness.at("failedProbe").value("mirrorReason",json())=="changed-extra-contact-or-policy")){
          bool retried=false;for(const auto &e:recipe.edits)retried|=e.family.find("original-entry")!=std::string::npos;
          if(!retried){
            Recipe preserved=recipe;preserved.family="entry-preserving-composition";preserved.edits.clear();preserved.gain=0;preserved.last=0;
            std::map<std::string,const judgment::Object*> objects;for(const auto &o:proposal_source.objects)objects[o.id]=&o;
            std::map<std::string,const judgment::Tick*> ticks;for(const auto &t:proposal_source.ticks)ticks[t.id]=&t;
            bool fitted=true;
            for(auto target:recipe.targets){const auto &region=local_scope.at(target-1);std::string family;
              for(const auto &e:recipe.edits)if(e.a>=region.at("startMs").get<double>()-eps&&e.b<=region.at("endMs").get<double>()+eps){family=e.family;break;}
              if(family.empty()){fitted=false;break;}
              const bool tighten=family.find("tightened-")==0;
              if(tighten)family=family.substr(10);
              family+="-original-entry";
              construction.push_back({{"region",target},{"family",family},{"clockVariant",0},{"entryPolicyRepair",true},{"entryJudgmentRepair",early_entry_miss}});
              auto fit=window_recipe(proposal_source,canonical,proposal_report,region,target,family,0,phase,route_peak_speed_trigger(),finger_route(canonical,region.at("finger")),objects,ticks,construction.back(),nullptr,nullptr,tighten);
              if(!fit){fitted=false;break;}
              preserved.edits.insert(preserved.edits.end(),fit->edits.begin(),fit->edits.end());preserved.gain+=fit->gain;
            }
            if(fitted&&!preserved.edits.empty())pool.insert(pool.begin()+pi+1,std::move(preserved));
          }
        }
        bool phase_transfer_collision=false;
        if(!pass&&!eco&&witness.contains("failedProbe"))for(const auto &issue:witness.at("failedProbe").value("issues",json::array()))
          if(issue.value("rule",std::string{})=="E003"&&issue.value("reason",std::string{})=="Displaced transfer has no time"&&
             issue.at("startMs").get<double>()>=recipe.time&&issue.at("endMs").get<double>()<=recipe.end_time)
            for(const auto &id:issue.at("sources"))phase_transfer_collision|=moved.count(id)>0;
        if(!pass&&!eco&&(recipe.targets.size()==1||(phase_transfer_collision&&recipe.family=="seed-window-composition"))&&witness.contains("failedProbe")&&
           (phase_transfer_collision||witness.at("failedProbe").value("originalReason",std::string{})=="increased-extra-span-or-coordination"||witness.at("failedProbe").value("mirrorReason",std::string{})=="increased-extra-span-or-coordination"||
            witness.at("failedProbe").value("originalReason",std::string{})=="changed-extra-contribution"||witness.at("failedProbe").value("mirrorReason",std::string{})=="changed-extra-contribution")){
          // A coherent up shift can consume a later group-end token or
          // collide with a fixed following down, or lengthen overlap with a
          // frozen thumb. Spend
          // genuine post-score tail time in a bounded ECO before attempting
          // the same path; all real hits, TA and extra ledgers replay again.
          auto released=canonical_mirror?reflection.plan(a):a;
          // Reflection round trips must not create unrelated edits. Restore
          // every frozen record in this exact proposal frame before diffing.
          for(auto &c:released["contacts"])if((!base(c)||!moved.count(c.at("id")))&&index.count(c.at("id")))c=canonical.at("contacts").at(index.at(c.at("id")));
          const auto &credited=canonical_mirror?br:ar;
          std::map<std::string,std::pair<double,std::string>> last;
          for(const auto &h:credited.at("judgmentHits")){auto [it,fresh]=last.try_emplace(h.at("contact"),std::make_pair(h.at("timeMs").get<double>(),h.at("source").get<std::string>()));
            if(!fresh&&h.at("timeMs").get<double>()>it->second.first)it->second={h.at("timeMs").get<double>(),h.at("source").get<std::string>()};}
          bool trimmed=false;json group_clocks=json::array();
          for(auto &c:released["contacts"]){auto hit=last.find(c.at("id"));
            if(!base(c)||!moved.count(c.at("id"))||hit==last.end())continue;
            const double last_credit=hit->second.first,old_end=c.at("endMs");
            double end=std::max(c.at("startMs").get<double>()+8,last_credit+phase+4);
            for(const auto &group:proposal_source.color_groups){bool member=false;for(auto oi:group.members)member|=proposal_source.objects[oi].id==hit->second.second;
              if(!member)continue;
              const bool before=old_end<=group.end+eps;
              if(before)end=std::min(end,group.end-phase-1);else end=std::max(end,group.end+phase+1);
              group_clocks.push_back({{"contact",c.at("id")},{"lastCreditMs",last_credit},{"groupEndMs",group.end},{"upBeforeGroupEnd",before},{"candidateUpMs",end}});break;
            }
            if(end<last_credit+phase||end<recipe.time||end>=c.at("endMs").get<double>()-8||c.at("endMs").get<double>()>recipe.end_time)continue;
            auto point=at(c,end);json path=json::array();for(const auto &k:c.at("path"))if(k.at("timeMs").get<double>()<end)path.push_back(k);
            path.push_back({{"timeMs",end},{"point",point}});c["endMs"]=end;c["path"]=std::move(path);trimmed=true;
          }
          if(trimmed){auto next=recipe;next.family="eco-task-replan";next.last=4;next.eco=std::move(released);next.edits.clear();json changed=json::array();
            for(const auto &c:next.eco.at("contacts")){auto old=index.find(c.at("id"));if(old==index.end()||c==canonical.at("contacts").at(old->second))continue;
              next.edits.push_back({c.at("id"),"post-score-tail-headroom",recipe.time,recipe.end_time,json::array()});changed.push_back(c.at("id"));
            }
            auto region=local_scope.at(recipe.first-1);if(recipe.targets.size()>1){region["startMs"]=recipe.time;region["endMs"]=recipe.end_time;region["contacts"]=changed;region["connectedSeedTargets"]=recipe.targets;}
            next.eco_window={{"startMs",recipe.time},{"endMs",recipe.end_time},{"finger",region.at("finger")},{"region",region},{"contacts",changed},{"postScoreTailHeadroom",true},{"transferPhaseHeadroom",phase_transfer_collision},{"sourceGroupEndClocks",group_clocks}};
            pool.insert(pool.begin()+pi+1,std::move(next));
          }
        }
        witness["metrics"]=summary(cm);
        if(pass){
          bool topology_changed=false;
          if(eco){const auto old_index=contact_index(best);topology_changed=best.at("contacts").size()!=a.at("contacts").size();
            for(const auto &c:a.at("contacts")){auto old=old_index.find(c.at("id"));
              if(old==old_index.end()){topology_changed=true;continue;}
              const auto &prior=best.at("contacts").at(old->second);
              for(const char *key:{"finger","pressSource","sources"})topology_changed|=c.at(key)!=prior.at(key);
            }
          }
          // Commit only the complete final composition. No old local proof or
          // intermediate probe report certifies the next transaction.
          for(const auto &id:moved)if(index.count(id)&&a.at("contacts").at(index.at(id)).at("endMs")!=best.at("contacts").at(index.at(id)).at("endMs"))++release_changes;
          auto committed=best;committed["contacts"]=a.at("contacts");committed["report"]=ar;
          committed["measurements"]=demands(s,a);committed["fingerPolicy"]=finger_policy(s,committed,necessity);committed.erase("roleAlternativeClaims");
          // No checked operation follows the checkpoint assignment. A deadline
          // while building metadata leaves both contacts and metrics untouched.
          complete_attempts();
          if(eco||seam_reconstruction){++eco_rounds;auto record=recipe.eco_window;record["kind"]=seam_reconstruction?"eco-task-replan":recipe.family;if(seam_reconstruction)record["constructionFamily"]=recipe.family;record["beforePeak"]=current.peak;record["afterPeak"]=am.peak;record["windowMs"]={record.at("startMs"),record.at("endMs")};
            if(canonical_mirror){auto f=record.at("finger").get<std::string>();f[0]=f[0]=='L'?'R':'L';record["finger"]=f;record["region"]["finger"]=f;}if(eco_moves.empty())record["originalCallerScope"]=original_caller_scope;
            eco_moves.push_back(record);
          }
          best=std::move(committed);canonical=canonical_mirror?b:a;nominal=ar;mn=br;index=contact_index(canonical);
          for(auto &c:canonical["contacts"])for(auto &k:c["path"])k["point"]=quantized(k.at("point").get<Point>());
          current=am;final_metrics=summary(am);for(const std::string f:{"L.index","R.index","L.thumb","R.thumb","L.middle","R.middle","L.ring","R.ring"})base_routes[f]=finger_route(best,f);
          if(eco||seam_reconstruction){
            frozen_canonical=canonical;
            // Explicit bounded ECO supports are the only additional edit
            // authorization. Keep all original normal-motion boundaries.
            for(const std::string f:{"L.index","R.index"}){json ids=json::array();for(const auto &c:best.at("contacts"))if(base(c)&&c.at("finger")==f&&c.at("startMs").get<double>()<=recipe.end_time&&c.at("endMs").get<double>()>=recipe.time)ids.push_back(c.at("id"));
              caller_scope.push_back({{"finger",f},{"startMs",recipe.time},{"endMs",recipe.end_time},{"contacts",ids}});auto w=caller_scope.back();if(canonical_mirror)w["finger"]=f=="L.index"?"R.index":"L.index";local_scope.push_back(w);
            }
            shape.erase(std::remove_if(shape.begin(),shape.end(),[&](const auto &q){return in_region(local_scope,q.contact,q.time);}),shape.end());
            construction=json::array();tried.clear();rejected_local_windows.clear();if(topology_changed)composition_excluded_targets.clear();recipe_memo.clear();
          }
          ++applied;witness["status"]="accepted";witness["changedContacts"]=moved;progress=true;
        }else {
          if(eco)enqueue_eco_safe(canonical_mirror?br:ar);
          witness["reason"]="complete-relative-final-plan-probes";
        }
        audit.push_back(std::move(witness));if(progress){auto review=review_route_motion(best);yellow_complete=review.at("yellowLineClear");if(yellow_complete&&idle_index_burst_windows(s,best).empty()){completed=true;polish_clear();return finish("refined");}break;}
      }
      complete_attempts();
      if(!progress){
        if(reconstruction_region)unreachable_regions.push_back({{"region",*reconstruction_region},{"reason","no-clearing-local-candidate"}});
        bool has_extreme=false;
        for(const auto &e:review_route_motion(best).at("yellowEvents"))if(e.at("ratio").get<double>()>10){has_extreme=true;break;}
        if(short_arc_eco_active){short_arc_eco_active=false;eco_phase=false;fallback_phase=true;continue;}
        // A late singleton shorter than two clock shoulders cannot retain its
        // positive phase inside the Source window. After all primary fits,
        // give the existing reconstruction one bounded turn before the
        // fallback Cartesian portfolio can exhaust the same nominal quota.
        if(strength=="deep"&&!has_extreme&&!eco_phase&&!fallback_phase&&!exclusive_phase&&!short_arc_eco_attempted&&eco_rounds<8){
          json eligible=json::array();for(const auto &region:local_scope)for(const auto &e:late_short_arcs(region))eligible.push_back(e);
          if(!eligible.empty()){short_arc_eco_attempted=true;short_arc_eco_active=true;eco_phase=true;
            construction.push_back({{"family","late-short-arc-eco-entry"},{"status","scheduled"},{"contacts",eligible},{"nominalProposalsUsed",proposals},{"replayChecksUsed",budget.replays},{"maximumRegions",1}});continue;}
        }
        if(!eco_phase&&fallback_phase&&!tightened_phase){tightened_phase=true;continue;}
        if(has_extreme){
          if(!eco_phase){eco_phase=true;continue;}
          if((eco_rounds<8||(eco_moves.empty()&&window_rounds<2))&&(attempted||eco_rounds+window_rounds>rounds_before))continue;
          if(!fallback_phase){fallback_phase=true;eco_phase=false;continue;}
          if(!exclusive_phase){exclusive_phase=true;tightened_phase=false;eco_phase=false;continue;}
          break;
        }
        if(!eco_phase&&!fallback_phase){fallback_phase=true;continue;}
        if(!eco_phase){eco_phase=true;continue;}
        if((eco_rounds<8||(eco_moves.empty()&&window_rounds<2))&&(attempted||eco_rounds+window_rounds>rounds_before))continue;
        // Preserve the complete incumbent search before trying a new exterior
        // corridor. Extra proposals must not spend an existing fit's credits.
        if(!exclusive_phase){exclusive_phase=true;tightened_phase=false;eco_phase=false;continue;}
        break;
      }
      searched_states.clear();eco_phase=false;fallback_phase=false;tightened_phase=false;exclusive_phase=false;short_arc_eco_active=false;
    }
    }catch(const Exhausted &){
      if(!red_complete||!yellow_complete)throw;
    }catch(const RepairDeadlineReached &){
      if(!red_complete||!yellow_complete)throw;
    }
    if(red_complete&&yellow_complete){
      completed=true;
      try {polish_clear();}catch(const Exhausted &){}catch(const RepairDeadlineReached &){}
      return finish(applied?"refined":"unchanged");
    }
    return finish(applied?"partial-refinement":"no-clearing-local-candidate");
  }catch(const Exhausted &){
    if(red_complete&&yellow_complete){completed=true;return finish(applied?"refined":"unchanged");}
    return finish(applied?"refined-budget-exhausted":"budget-exhausted");
  }catch(const RepairDeadlineReached &){
    if(red_complete&&yellow_complete){completed=true;return finish(applied?"refined":"unchanged");}
    completed=false;return finish("work-budget-exhausted");
  }
}
}
