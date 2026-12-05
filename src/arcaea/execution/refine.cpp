#include "arcaea/execution/eda/pnr_constraints.hpp"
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
using namespace eda::pnr_detail;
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
      auto fit=window_recipe(s,candidate,report,scope,index,"safe-box-transit-amplitude-smoothing-eco-safety",ConstraintMode{ClockPolicy::Aligned,RouteShape::Smooth,SafeBox|Transit|EcoSafety,false,false},0,phase,speed_limit,finger_route(candidate,finger),objects,ticks,detail);
      if(!fit){auto primary=detail;
        fit=window_recipe(s,candidate,report,scope,index,"safe-box-transit-amplitude-smoothing-eco-safety",ConstraintMode{ClockPolicy::Aligned,RouteShape::Smooth,SafeBox|Transit|EcoSafety,false,false},0,phase,speed_limit,finger_route(candidate,finger),objects,ticks,detail,nullptr,nullptr,true);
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
    const std::string family=clock>=2?"safe-box-ta-clock-eco-clock-relax":clock?"safe-box-transit-transition-widening":"safe-box-transit-amplitude-smoothing";const auto mode=clock>=2?ConstraintMode{ClockPolicy::Eco,RouteShape::Smooth,SafeBox|TAClock,false,false}:clock?ConstraintMode{ClockPolicy::Aligned,RouteShape::Widen,SafeBox|Transit,false,false}:ConstraintMode{ClockPolicy::Aligned,RouteShape::Smooth,SafeBox|Transit,false,false};
    json local_detail;if(audit)audit->push_back({{"region",index},{"family",family},{"clockVariant",clock},{"ecoConstruction",true}});
    json &detail=audit?audit->back():local_detail;
    bool tightened_fit=false;
    auto fit=window_recipe(s,p,report,clock==3?region:expanded,index,family,mode,clock>=2?0:clock,phase,speed_limit,finger_route(p,bad),objects,ticks,detail);
    if(!fit){auto primary=detail;tightened_fit=true;
      fit=window_recipe(s,p,report,clock==3?region:expanded,index,family,mode,clock>=2?0:clock,phase,speed_limit,finger_route(p,bad),objects,ticks,detail,nullptr,nullptr,true);
      detail["primaryConstruction"]=std::move(primary);detail["tightenedFallback"]=true;
    }
    if(!fit)continue;auto candidate=apply_recipe(p,*fit,contact_index(p));std::vector<std::size_t> changed;
    const auto next_index=contact_index(candidate);
    for(std::size_t i=0;i<p.at("contacts").size();++i){const auto &c=p.at("contacts")[i];auto next=next_index.find(c.at("id"));if(next==next_index.end()||candidate.at("contacts")[next->second]!=c)changed.push_back(i);}
    if(!changed.empty()){
      add(std::move(candidate),"eco-task-replan",changed);
      out.back().mode=mode;out.back().eco_window["boxFamily"]=family;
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
          const std::string family=conservative?"safe-box-transit-ta-clock-zigzag-clock-relaxation-all-present-eco-safety":"safe-box-transit-ta-clock-zigzag-clock-relaxation-eco-safety";const auto mode=conservative?ConstraintMode{ClockPolicy::Zigzag,RouteShape::Smooth,SafeBox|AllPresent|Transit|TAClock|EcoSafety,false,false}:ConstraintMode{ClockPolicy::Zigzag,RouteShape::Smooth,SafeBox|Transit|TAClock|EcoSafety,false,false};
          std::map<std::string,const judgment::Object*> objects;for(const auto &o:proposal_source.objects)objects[o.id]=&o;
          std::map<std::string,const judgment::Tick*> ticks;for(const auto &t:proposal_source.ticks)ticks[t.id]=&t;
          for(int hand=0;hand<2;++hand){const std::string finger=hand?"R.index":"L.index";
            json ids=json::array();for(const auto &c:canonical.at("contacts"))if(c.at("finger")==finger&&c.at("startMs").get<double>()<=recipe.end_time&&c.at("endMs").get<double>()>=recipe.time)ids.push_back(c.at("id"));
            if(ids.empty())continue;
            json scope={{"finger",finger},{"startMs",recipe.time},{"endMs",recipe.end_time},{"contacts",ids}},detail;
            std::optional<Recipe> fit;const auto key=std::make_tuple(recipe.first,recipe.time,recipe.end_time,finger,clocks[hand],conservative);
            if(auto cached=joint_fit_cache.find(key);cached!=joint_fit_cache.end()){fit=cached->second.first;detail=cached->second.second;detail["cachedJointFit"]=true;detail["seconds"]=0.;}
            else{fit=window_recipe(proposal_source,canonical,proposal_report,scope,recipe.first,family,mode,clocks[hand],phase,route_peak_speed_trigger(),finger_route(canonical,finger),objects,ticks,detail,nullptr,nullptr,true);joint_fit_cache.emplace(key,std::make_pair(fit,detail));}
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
          json detail;const auto family=recipe.eco_window.at("boxFamily").get<std::string>();const auto mode=recipe.mode;
          // Retry the same original calendar/clock system, rather than fitting
          // an already rejected path whose credited clocks may have changed.
          auto fit=window_recipe(proposal_source,canonical,proposal_report,scope,recipe.first,family,mode,recipe.eco_window.at("boxClockVariant"),phase,route_peak_speed_trigger(),finger_route(canonical,scope.at("finger")),objects,ticks,detail,nullptr,nullptr,true);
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
          bool changed=false;const std::string family=recipe.last>=10?"safe-box-transit-ta-clock-zigzag-clock-relaxation-eco-safety":recipe.last?"safe-box-transit-transition-widening-eco-safety":"safe-box-transit-amplitude-smoothing-eco-safety";const auto mode=recipe.last>=10?ConstraintMode{ClockPolicy::Zigzag,RouteShape::Smooth,SafeBox|Transit|TAClock|EcoSafety,false,false}:recipe.last?ConstraintMode{ClockPolicy::Aligned,RouteShape::Widen,SafeBox|Transit|EcoSafety,false,false}:ConstraintMode{ClockPolicy::Aligned,RouteShape::Smooth,SafeBox|Transit|EcoSafety,false,false};
          const int clock=recipe.last==1?-1:recipe.last==2?1:0;
          for(const std::string finger:{"L.index","R.index"}){
            json members=json::array();for(const auto &c:routed.at("contacts"))if(c.at("finger")==finger&&c.at("startMs").get<double>()<=recipe.end_time&&c.at("endMs").get<double>()>=recipe.time)members.push_back(c.at("id"));
            if(members.empty())continue;
            json scope={{"finger",finger},{"startMs",recipe.time},{"endMs",recipe.end_time},{"contacts",members}},detail;
            auto route=finger_route(routed,finger);
            auto fit=window_recipe(proposal_source,routed,report,scope,recipe.first,family,mode,clock,phase,route_peak_speed_trigger(),route,objects,ticks,detail,nullptr,nullptr,true);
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
          if(!eco&&recipe.targets.size()==1&&!recipe.edits.empty()&&!recipe.mode.has(SeedContacts)){
            const auto target=recipe.targets.front();const auto &scope=local_scope.at(target-1);bool exterior_failure=false;
            if(scope.contains("seedWindowMs"))for(const auto *rp:{&ar,&br})for(const auto &issue:rp->at("issues"))for(const auto &id:issue.at("sources")){
              auto old=index.find(id.get<std::string>());if(old==index.end())continue;const auto &c=canonical.at("contacts").at(old->second);
              exterior_failure|=c.at("finger")==scope.at("finger")&&(c.at("endMs").get<double>()<scope.at("seedWindowMs")[0].get<double>()||c.at("startMs").get<double>()>scope.at("seedWindowMs")[1].get<double>());
            }
            if(exterior_failure){std::string family=recipe.edits.front().family;auto mode=recipe.edits.front().mode;bool tightened=mode.tightened;if(tightened)family=family.substr(10);family+="-seed-contacts";mode.flags|=SeedContacts;
              if(seed_retries.insert(json({applied,target,family,scope}).dump()).second){
                std::map<std::string,const judgment::Object*> objects;for(const auto &o:proposal_source.objects)objects[o.id]=&o;
                std::map<std::string,const judgment::Tick*> ticks;for(const auto &t:proposal_source.ticks)ticks[t.id]=&t;
                for(int clock:{1,0,-1}){
                  construction.push_back({{"region",target},{"family",family},{"clockVariant",clock},{"freezeHealthyContext",true}});
                  auto fit=window_recipe(proposal_source,canonical,proposal_report,scope,target,family,mode,clock,phase,route_peak_speed_trigger(),finger_route(canonical,scope.at("finger")),objects,ticks,construction.back(),nullptr,nullptr,tightened);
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
          if((recipe.last<10||(eco&&recipe.last<20))&&(eco||recipe.mode.clock==ClockPolicy::Zigzag||(recipe.mode.composition&&recipe.mode.has(SafeBox)&&!recipe.mode.tightened))){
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
          bool retried=false;for(const auto &e:recipe.edits)retried|=e.mode.entry_retry;
          if(!retried){
            Recipe preserved=recipe;preserved.family="entry-preserving-composition";preserved.edits.clear();preserved.gain=0;preserved.last=0;
            std::map<std::string,const judgment::Object*> objects;for(const auto &o:proposal_source.objects)objects[o.id]=&o;
            std::map<std::string,const judgment::Tick*> ticks;for(const auto &t:proposal_source.ticks)ticks[t.id]=&t;
            bool fitted=true;
            for(auto target:recipe.targets){const auto &region=local_scope.at(target-1);std::string family;ConstraintMode mode;
              for(const auto &e:recipe.edits)if(e.a>=region.at("startMs").get<double>()-eps&&e.b<=region.at("endMs").get<double>()+eps){family=e.family;mode=e.mode;break;}
              if(family.empty()){fitted=false;break;}
              const bool tighten=mode.tightened;
              if(tighten)family=family.substr(10);
              family+="-original-entry";mode.flags|=PreserveEntry;mode.entry_retry=true;
              construction.push_back({{"region",target},{"family",family},{"clockVariant",0},{"entryPolicyRepair",true},{"entryJudgmentRepair",early_entry_miss}});
              auto fit=window_recipe(proposal_source,canonical,proposal_report,region,target,family,mode,0,phase,route_peak_speed_trigger(),finger_route(canonical,region.at("finger")),objects,ticks,construction.back(),nullptr,nullptr,tighten);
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
